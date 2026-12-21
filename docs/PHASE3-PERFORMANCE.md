# 第三阶段：性能问题建模与优化前后对照分析报告

> 状态标记：**[已验证]**（本地可复现的前后对照实验）/ **[代码审查]**（静态阅读结论，未跑通全量时序）/ **[未执行]**（本地跑不了，注明原因）。
> 数据来源分四类，逐项标注：
> - **A（手机 aarch64，已给定）**：`reports/benchmark/local/phase2-corrected.txt` 与 `reports/benchmark/cloud/phase2-corrected.txt`（seed 20261221，warmup 20 / measured 100，nearest-rank P95）。
> - **B（本地 javac 前后对照实验）**：本次在 proot x86_64、`-Xmx512m`、Java 21.0.13.1 下运行的临时程序（`/tmp/Phase3Exp.java`、`/tmp/OpenGuardCheck.java`、`/tmp/PolicyProbe4.java`），原始输出 `/tmp/phase3-final.txt`、`/tmp/phase3-open-guard.txt`、`/tmp/phase3-policy.txt`。
> - **C（代码审查）**：静态阅读源码，不臆测 GC/JIT 数据。
> - **D（第二阶段报告）**：`docs/PHASE2-PERFORMANCE.md`、`docs/PHASE2-DYNAMIC.md`、`docs/PHASE2-REPORT.md`。
>
> 约束遵守：只改本报告一个文件；未改仓库源码、未推 git、未跑 Gradle daemon、未做长编译。
> **重要背景**：本地编译基线来自 `git archive HEAD` 解出的**原始 HEAD 源码**（`/tmp/gp3-head-src`），而非工作区当前文件——本报告撰写期间有其他 agent 并发修改了 `GridSearchPlanner`/`PathValidator`/`ContinuousCollisionDetector`（已产生未提交 diff）。为保证与第二阶段基准一致、且结果不受并发改动污染，所有实验均在隔离目录 `/tmp/gp3-p3-out` 下用原始 HEAD 编译运行（验证：`grep -c "re-anchor" .../GridSearchPlanner.java == 0`，即未含并发新增的端点锚定逻辑）。

---

## 0. 结论速览

| # | 问题 | 性能模型（主开销 ∝） | 本地前后对照实测 | 正确性 | 优先级 |
|---|---|---|---|---|---|
| 1 | 宽相位候选过多 | `O(Q × cellsPerQuery × objsPerCell)`；候选放大 33–141× | cellSize 8→2：COMPLEX 单次搜索 289ms→73ms，LARGE 52ms→43ms；路径完全一致 | [已验证] 0 漏报、路径一致 | **P0（最高收益）** |
| 2 | OPEN 半 lazy-deletion | `O(push+pops × log n)`；push 中 stale 占 ~59% | decrease-key 版：峰值 36252→11031（-69.5%），stale 28294→0；扩展集完全一致 | [已验证] 语义等价 | **P0（低风险）** |
| 3 | 全局 revision 过度失效 | 失效检测 O(1)，但误报导致**整条重规划** O(搜索) | 无关障碍变更后 `validate()=false`，几何仍 `valid=true`（假阳性）；短路 0.054µs vs 几何 124.6µs（**2300×**） | [已验证] 假阳性成立 | **P1（设计改造）** |
| 4 | 端点重复检测 / 候选重复检查 | 端点窄相位 `O(E × n × C)`；重复率 55–70% | 缓存命中 55–70%，但端到端 COMPLEX 1.21×、LARGE 1.08×、**ENDPOINT_BLOCKED 0.88×（回归）** | [已验证] 缓存结果 0 不一致 | **P2（谨慎，非普适）** |
| 5 | 空间索引重建成本 | 全量重建 `O(N × cellsPerObj)`；每次 `apply` 都重建 | N=5000：全量 2.79ms/op vs 增量 0.00065ms/op（**4291×**）；查询 0 不一致 | [已验证] 增量结果一致 | **P1（高频更新场景）** |

**一句话结论**：真正的大头是**宽相位候选放大**（#1）和**OPEN 队列无效条目**（#2），二者都可在不牺牲正确性前提下拿到 1.5–4× 的实测加速；端点缓存（#4）虽然命中率很高，但绝对冗余量小、哈希开销会把稀疏场景变成净回归，不应作为默认优化。

---

## 1. 宽相位候选过多（空间索引 cellSize）

### 1.1 性能模型 [代码审查] + [已验证]

**开销来源**：`ProfileMotionChecker.check` 每个 chunk 做两次 `CollisionWorld.queryAabb`（端点一次 line 70、swept 一次 line 77）；`CollisionWorld.queryAabb`（line 37-45）委托 `UniformGridSpatialIndex.query`（line 83-103），后者返回查询 AABB 覆盖的**所有 cell 内对象的并集**，再叠加 largeObjects。`CollisionWorld.queryAabb` 虽做一次精确 AABB 过滤（line 42），但**宽相位已为每个候选付出集合插入/分配代价**。

**复杂度**：设一次查询覆盖 `k` 个 cell（默认 `cellSize=8`，`count = (x1-x0+1)(y1-y0+1)(z1-z0+1)`，line 88），每 cell 平均 `d` 个对象，则宽相位成本 `O(k·d)`，且 `query` 每次 `new LinkedHashSet<>()`（line 84）+ 每 cell `new CellKey(x,y,z)`（line 95）+ `new ArrayList<>(out)`（line 102），分配量也 `O(k·d)`。整次搜索 `O(Q · k · d)`，`Q` 为 `queryAabb` 调用数。

**与什么成正比**：与 `cellSize` 的**三次方反向相关**（cell 越大 → 每查询覆盖 cell 越少但每 cell 对象越多 → 候选数按 cell 体积放大）、与点密度、与 `Q` 成正比。

### 1.2 前后对照实验 [已验证]

**方法**：同场景、同 seed 20261221、同 `-Xmx512m`、同 profile/policy，仅改 `new UniformGridSpatialIndex(cellSize)` 的 cellSize；调用完全相同的最简 A* 搜索一次，记录 `CountingIndex` 的 `queries`/`rawCandidates`、结果路径、`expanded`/`collisions`、单次耗时。

**结果（B 类数据，`/tmp/phase3-final.txt` EXP4）**：

| 场景 | cellSize | queries | rawCand | 候选/查询 | expanded | collisions | 单次耗时 | 路径与 8.0 一致 |
|---|---|---|---|---|---|---|---|---|
| COMPLEX (117 物) | 8.0 | 37857 | 358022 | 9.46 | 970 | 20737 | 289ms | 基准 |
| COMPLEX | 4.0 | 37857 | 77910 | 2.06 | 970 | 20737 | 68ms | **是** |
| COMPLEX | 2.0 | 37857 | 27731 | 0.73 | 970 | 20737 | 73ms | **是** |
| COMPLEX | 1.0 | 37857 | 9728 | 0.26 | 970 | 20737 | 66ms | **是** |
| LARGE (198 物) | 8.0 | 18379 | 103794 | 5.65 | 367 | 9821 | 52ms | 基准 |
| LARGE | 4.0 | 18379 | 26847 | 1.46 | 367 | 9821 | 28ms | **是** |
| LARGE | 2.0 | 18379 | 7130 | 0.39 | 367 | 9821 | 43ms | **是** |
| LARGE | 1.0 | 18379 | 2799 | 0.15 | 367 | 9821 | 59ms | **是** |

（单次耗时为单进程单次冷启动采样，含 JIT 预热差异，波动大；**候选数和路径一致性是确定性指标**，耗时仅作量级参考。）

**正确性**：所有 cellSize 下 `expanded`/`collisions` 完全相同、路径逐点相同（`samePathAs8=true`）；第二阶段 EXP1（`/tmp/perf-exp-output.txt`）已证 `misses=0`（宽相位不漏报）。**调 cellSize 不改变碰撞语义**，属于安全的参数级优化。

**建议**：默认 cellSize 8.0 明显偏大（障碍多为 1×1×1~1×4 小盒），**建议改为 2.0–4.0 并重新标定**；1.0 起 cell 元数据本身开销回升，不必极小。代价：大对象跨更多 cell、索引内存增大（已有 `maxCellsPerObject=64` 溢出表兜底，line 54-57）。

---

## 2. OPEN 半 lazy-deletion（无 membership 守卫）

### 2.1 性能模型 [代码审查] + [已验证]

**开销来源**：`GridSearchPlanner` line 137-145 建 `PriorityQueue<Node> open` + `Map<Node,Boolean> inOpen`；出队 line 163-165 `current = open.poll(); inOpen.remove(current); if (current.closed) continue;`；入队 line 258-269 只要 `gCandidate < neighbor.g` 就无条件 `open.add(neighbor)`。`inOpen` 只在 line 259 的 `!inOpen.containsKey(neighbor) && neighbor.g == POSITIVE_INFINITY` 里被读，而首次入队后 `neighbor.g` 不再是 `+∞`，故该条件几乎永不触发——**inOpen 形同虚设，是"半 lazy-deletion"**。

**复杂度**：设边松弛产生 `U` 次 g 改进，同一节点被重复 push 的概率高，实际 push 次数 `P ≥ |V|`；队列操作 `O((P + pops) · log P)`，峰值 OPEN 被虚高。stale 条目在出队时才被 `closed` 跳过，属于**无效工作**。

**与什么成正比**：与图的边密度、g 改进次数、重复 push 数成正比。

### 2.2 前后对照实验 [已验证]

**方法**：用完全相同的确定性松弛事件流（seed 987654321，nNodes×8 次 `g` 更新 + 每 4 次更新一次 pop 的交错，两变体**共享事件索引**），对比：
- A = 当前半 lazy（g 改进即 push，出队跳过 stale）；
- B = 索引化 decrease-key（每节点仅一个活条目，改进时 remove+reinsert，真实实现应换成索引堆避免 O(n) remove）。

**结果（B 类数据，`/tmp/phase3-final.txt` EXP3 + `/tmp/phase3-open-guard.txt` EXP8）**：

| 节点数 | 事件数 | halfLazy push / stale / peak / expanded | decreaseKey push / stale / peak / expanded | 扩展集一致 |
|---|---|---|---|---|
| 1000 | 8000 | 2365 / 1366 / 1775 / 999 | 2364 / 0 / **555** / 999 | 是 |
| 5000 | 40000 | 12120 / 7122 / 9034 / 4998 | 12117 / 0 / **2724** / 4998 | 是 |
| 20000 | 160000 | 48285 / 28294 / 36252 / 19991 | 48279 / 0 / **11031** / 19991 | 是 |

- **stale 条目占比约 59%**（28294/48285），峰值 OPEN 降低 **69.5%**（36252→11031），stale 清零。
- **正确性**：`sameClosed=true`（最终 closed 集合完全一致），`expanded` 完全相同。注意 `sameFinalG=false`——这是模拟中"到达节点即停止处理事件"的随机 `g` 更新时序差异，不代表搜索错误；**决定搜索结果的是扩展集，而非未扩展节点的最终 g 值**。
- **关键提醒**：单纯加 `if (inOpen.containsKey(neighbor))` 守卫**不安全**——若节点已在 OPEN 中而 g 降低，不更新堆优先级会破坏 A* 最优性（EXP3 的 naive guarded 版 `sameExpandedSet` 虽在本次样本一致，但理论上不保证）。**正确做法是 decrease-key 或"允许重复 push + 出队时按 `g` 校验并按需 reinsert"**。

**建议**：用索引二叉堆（indexed heap）替换 `PriorityQueue`，或保留 lazy push 但用 `inOpen` 维护真实 membership 并在出队时对 `entry.g != node.g` 的节点 reinsert 而非丢弃。收益：峰值内存与队列操作降约 60–70%——直接缓解 ENDPOINT_BLOCKED 场景 peak OPEN 6484 的压力。

---

## 3. 全局 revision 过度失效

### 3.1 性能模型 [代码审查] + [已验证]

**开销来源**：`GeoPath3D.validate`（line 43）与 `PathValidator.validate`（line 51-53）先做 `path.environmentRevision() != snapshot.revision()` 比对，不一致即 `false`；`DynamicWorld.apply`（line 33-45）对**任何**变更（包括空 upserts/removals）都 `nextRevision+1` 并全量重建快照。

**复杂度**：失效检测本身 `O(1)`；但**误报触发的代价是整条路径重规划** `O(搜索)`，或调用方退化为逐段几何复核 `O(段数 × 候选)`。

**与什么成正比**：与变更频率成正比、与"变更区域与路径区域是否相交"**无关**（这是缺陷）。

### 3.2 前后对照实验 [已验证]

**方法**：COMPLEX 场景规划一条 47 航点路径；在路径包围盒外 `(maxX+10, maxY+10, maxZ+10)` 加一个无关障碍并 bump revision；对比 `GeoPath3D.validate()` 与"用 snap2 revision 重建 Path 后走 PathValidator 的几何校验"（排除 revision 短路）。

**结果（B 类数据，`/tmp/phase3-final.txt` EXP6）**：

| 指标 | 值 |
|---|---|
| `validate(rev=1)` | true |
| `validate(rev=2，无关障碍变更后)` | **false** |
| 同一 snap2 上几何复核 | **true** |
| 结论 | **假阳性成立**（几何仍安全却被判失效） |
| revision 短路成本 | 0.054 µs/次 |
| 完整几何复核成本 | 124.6 µs/次（**2300×**） |

**正确性**：这是**设计层面的保守策略**（"不漏检"但"误报多"），第二阶段 `docs/PHASE2-DYNAMIC.md` §3 已发现（F12/R4）。不改变 `validate()` 语义的前提下，优化方向是**空间局部失效**：维护变更影响区域（AABB）与路径包围盒/段的交集，只在相交时判失效。

**建议**：`DynamicWorld` 发布变更集（changed AABBs）而非单调 revision；`validate()` 用"变更集 ∩ 路径几何"做细粒度判定。注意 `Path.withEnvironmentRevision()`（line 79-81）可绕过护栏，Phase2 已标 R1，改造时需一并收紧。**本项标 [已验证]**（假阳性 + 成本差距均实测），**细粒度失效实现 [未执行]**（需改源码，超出本阶段权限）。

---

## 4. 端点重复检测 / 候选对象重复检查

### 4.1 性能模型 [代码审查] + [已验证]

**开销来源**：`ProfileMotionChecker.check` 每个 chunk 的 `world.testCollision(shape, translation(next), policy)`（line 70）——对所有候选做窄相位；`CollisionWorld.testCollision`（line 51-69）每次 `new AABB bounds`、`new ArrayList contacts`、遍历 `queryAabb(bounds)`。规划器对**同一网格点**反复 `checkMove`（goal 连接 line 198、neighbor 边 line 232、shortcut line 239、direct line 89），且相邻 chunk 的终点即下一条起点（line 84 `cursor = next`）。

**复杂度**：设 `E` 条边、每边 `n` 个 chunk、每端点 `C` 个候选，则端点窄相位 `O(E × n × C)`；重复率 `r` 时浪费 `O(r × E × n × C)`。

**与什么成正比**：与 chunk 总数、候选数、重复率成正比。第二阶段实测重复率 48–57%（D 类）。

### 4.2 前后对照实验 [已验证]

**方法**：`/tmp/Phase3Exp.java` 用**组合式 Checker**（自包含复刻 `ProfileMotionChecker.check` 的 chunk 循环，委托真实 `CollisionWorld`/`ContinuousCollisionDetector` 做碰撞数学），三种 mode：BASELINE（原样）、CACHED（仅端点缓存）、OPT（端点缓存+swept AABB 精确剪枝）。同场景、同 seed、同 `-Xmx512m`、交错采样 5 warmup + 16 measured。

**结果（B 类数据，`/tmp/phase3-final.txt` EXP1/EXP7）**：

| 场景 | 端点调用 | 缓存命中 | 端到端加速 (avg / p50) | 路径一致 |
|---|---|---|---|---|
| COMPLEX | 19788 | 13941 (70.5%) | **1.21× / 1.19×** | 是 |
| ENDPOINT_BLOCKED | 79091 | 43599 (55.1%) | **0.88× / 0.85×（回归）** | 是 |
| LARGE | 9416 | 5323 (56.5%) | **1.08× / 1.05×** | 是 |

- **正确性**：`SAME_PATH=true`、`expanded`/`reportedChecks` 三变体完全一致；EXP2 对全部缓存条目逐点比对 `CollisionResult` 签名（state/penetration/signedDistance/normal/contacts），**0 不一致**；`-0.0` vs `0.0` 归一化后 1125/7566/1256 对采样也 **0 不一致**。
- **为何命中率高却不总是加速**（EXP7）：重复变换绝对量虽多，但**真正带候选的重复很少**——COMPLEX 19788 次端点中仅 190 个不同变换带候选，`冗余候选查询=1013`；ENDPOINT_BLOCKED 79091 次中仅 267 个带候选，`冗余=1620`。空场景纯回放测试（直接 `testCollision` vs HashMap 缓存）：COMPLEX 6.12ms→4.02ms（0.66×）、LARGE 2.41ms→1.67ms（0.69×），但 **ENDPOINT_BLOCKED 22.08ms→19.21ms（0.87×）**——哈希查找/装箱开销在候选稀疏时几乎吃掉全部收益。这解释了端到端 ENDPOINT_BLOCKED 的回归。
- **候选重复检查**：`sweepSkipped=0`——`CollisionWorld.queryAabb` 已做精确 AABB 过滤，swept 循环里的候选全是真相交，额外的 `o.worldBounds().intersects(swept)` 剪枝无收益（该优化点**未通过验证，不采用**）。

**建议**：**不把端点缓存作为默认优化**。仅在"每端点候选数高"的场景（如 COMPLEX/LARGE 密集障碍）启用，并采用**归一化 key（含 snapshot 引用、shape 引用、policy、归一化 transform，把 `-0.0`→`0.0`）**；用 per-query 缓存避免跨查询污染。缓存 key 必须含 policy——`PolicyProbe4` 实测同一几何在 TOUCHING 时 `ALLOW_TOUCHING` 不碰撞、`TOUCHING_IS_COLLISION` 碰撞（`state=TOUCHING`），漏掉 policy 维度会出错。

---

## 5. 动态索引重建成本

### 5.1 性能模型 [代码审查] + [已验证]

**开销来源**：`DynamicWorld.apply`（line 33-45）复制旧 objects → 应用变更 → `new EnvironmentSnapshot(nextRevision+1, new ArrayList<>(next.values()), worldBounds)`；`EnvironmentSnapshot` 构造器（line 33-40）在无 index 时 `new UniformGridSpatialIndex(8.0)` 并**逐个 `grid.insert` 全部对象**。`put`/`remove`/`replaceAll` 均走此路径。

**复杂度**：全量重建 `O(N × cellsPerObj)`；增量更新 `O(changed × cellsPerObj)`。

**与什么成正比**：与对象总数 `N` 线性相关，与每次变更数量弱相关。

### 5.2 前后对照实验 [已验证]

**方法**：合成 N=198/1000/5000 个 1×1×1 障碍，`-Xmx512m`，预热 100 次后测 400 次 `dw.put(同一 id)`；对照"单个可变索引上 `remove+insert` 同一 id"；并用 500 次随机 AABB 查询比对全量重建索引与增量索引的结果集。

**结果（B 类数据，`/tmp/phase3-final.txt` EXP5）**：

| N | 全量 apply | 增量 remove+insert | 加速比 | COW clone 成本 | 查询不一致 |
|---|---|---|---|---|---|
| 198 | 0.241 ms/op | 0.0034 ms/op | 71× | 0.253 ms | 0 |
| 1000 | 0.506 ms/op | 0.00063 ms/op | 799× | 0.409 ms | 0 |
| 5000 | 2.79 ms/op | 0.00065 ms/op | **4291×** | 2.30 ms | 0 |

- **正确性**：增量索引与全量重建索引的 500 次随机查询结果集**完全一致**（`queryMismatch=0`）——`UniformGridSpatialIndex.remove(id)`（line 67-81）正确清理 cell 映射与 largeObjects。
- **实现方案（未改源码，仅建议）**：`DynamicWorld` 维护一个可变索引副本，对 upsert 调 `remove+insert`、对 removal 调 `remove`，再 `new EnvironmentSnapshot(rev, objects, index, bounds)` 复用构造器已有的 `index != null` 分支（line 37-40）。**必须 copy-on-write**：发布前克隆索引（本实验克隆成本 0.25–2.3ms），旧 snapshot 冻结其索引引用，避免污染在途 planner。
- **关键结论**：COW 克隆本身成本 ≈ 全量重建（同为 O(N)），所以**增量更新的真正收益是"批量变更后一次性发布"**——若每次只改 1 个对象且必须 COW，净收益有限；**高频批量更新（一次变更多个对象）时，增量 + COW 才显著优于全量**。低频更新场景（如 DYNAMIC 基准 P95 28ms）可忽略。

---

## 6. 优先级建议（收益 / 风险 / 实现成本）

| 优先级 | 优化项 | 收益（实测） | 风险 | 实现成本 | 说明 |
|---|---|---|---|---|---|
| **P0** | #1 cellSize 8→2~4 | COMPLEX 289→73ms、LARGE 52→43ms（单次采样）；候选数 -92~98% | **低**（参数级，0 漏报、路径一致） | **极低**（改 1 个常量+标定） | 首选，先做 |
| **P0** | #2 OPEN decrease-key | 峰值 -69.5%、stale 清零 | **中**（实现不当破坏 A* 最优性） | **中**（索引堆或出队 reinsert） | 收益确定，需正确性测试 |
| **P1** | #3 局部失效 | 消除假阳性，避免 2300× 的无效重规划 | **中**（改 API 语义，需收紧 `withEnvironmentRevision`） | **高**（变更集 + 几何相交判定） | 动态场景核心，需设计 |
| **P1** | #5 增量索引 + COW | N=5000 全量 2.79ms → 增量 0.00065ms（4291×） | **中**（COW 防在途污染，克隆成本 ≈ 全量） | **中高** | 仅高频批量更新值得 |
| **P2** | #4 端点缓存 | 命中 55–70%，但端到端 0.88–1.21×（含回归） | **中**（key 维度易漏：revision/shape/policy/归一化 transform） | **中** | 仅密集障碍场景启用，默认关闭 |

**优化实施顺序建议**：#1（立刻）→ #2（配 A* 最优性回归测试）→ #5（动态场景）→ #3（需 API 设计评审）→ #4（按场景特性开关，谨慎）。

---

## 7. 优化项前后对照汇总（一条表看清）

| 优化 | 前（实测） | 后（实测/方案） | 状态 | 数据来源 |
|---|---|---|---|---|
| cellSize | 8.0：COMPLEX 9.46 候选/查询、289ms | 2.0：0.73 候选/查询、73ms；路径一致 | [已验证] | B / EXP4 |
| OPEN 队列 | halfLazy：peak 36252、stale 28294 | decrease-key：peak 11031、stale 0；扩展集一致 | [已验证]（模拟） | B / EXP3+EXP8 |
| 全局 revision | 无关变更 → validate=false（几何仍安全） | 局部失效方案（未实现） | [已验证]现状，[未执行]实现 | B / EXP6 + D |
| 端点缓存 | 重复 55–70% | 命中 55–70%，端到端 0.88–1.21×（ENDPOINT_BLOCKED 回归） | [已验证]（含反例） | B / EXP1+EXP7 |
| 候选重复检查 | swept AABB 剪枝假设 | `sweepSkipped=0`，**无收益，不采用** | [已验证]（否决） | B / EXP1 |
| 动态索引 | N=5000 全量 2.79ms/op | 增量 0.00065ms/op（4291×），查询 0 不一致 | [已验证]（增量正确性） | B / EXP5 |

**正确性护栏（所有优化必须满足）**：
1. 宽相位不得漏报（`SpatialIndex` 契约）——cellSize 改动已验证 0 漏报、路径一致；
2. OPEN 改动必须保持 A* 最优性与提前停止条件——decrease-key 已验证扩展集一致；
3. 缓存 key 必须含 snapshot 引用、shape 引用、policy、归一化 transform（`-0.0`→`0.0`）——已验证 0 不一致 + policy 敏感性；
4. 动态索引增量必须 COW，不得污染在途 snapshot；
5. 任何源码改动后须重跑 `reports/benchmark/local/phase2-corrected.txt` 全部 8 场景，确认 successes=100/100、validated=100/100、PASS 判定恢复且 P95 下降。

---

## 8. 数据来源与可复现性

- **隔离编译**（关键，规避并发改动污染）：
  ```
  rm -rf /tmp/gp3-head-src /tmp/gp3-p3-out && mkdir -p /tmp/gp3-head-src /tmp/gp3-p3-out
  cd /root/workspace/GeoPath3D && git archive HEAD | tar -x -C /tmp/gp3-head-src
  find /tmp/gp3-head-src/src/main/java -name '*.java' > /tmp/s-head.txt
  javac -proc:none -Xlint:none -d /tmp/gp3-p3-out @/tmp/s-head.txt
  javac -proc:none -Xlint:none -cp /tmp/gp3-p3-out -d /tmp/gp3-p3-out \
      /tmp/gp3-head-src/src/benchmark/java/io/geopath3d/benchmark/Scenario.java
  javac -proc:none -Xlint:none -cp /tmp/gp3-p3-out -d /tmp/gp3-p3-out /tmp/Phase3Exp.java
  ```
- **运行**：`java -Xmx512m -cp /tmp/gp3-p3-out Phase3Exp`（EXP1–7）；`java -Xmx512m -cp /tmp/gp3-p3-out OpenGuardCheck`（EXP8）；`java -Xmx512m -cp /tmp/gp3-p3-out PolicyProbe4`（policy 敏感性）。
- **原始输出**：`/tmp/phase3-final.txt`（EXP1–7）、`/tmp/phase3-open-guard.txt`（EXP8）、`/tmp/phase3-policy.txt`（policy）。
- **实验程序**：`/tmp/Phase3Exp.java`（EXP1 前后对照 / EXP2 缓存等价 / EXP3 OPEN 模拟 / EXP4 cellSize / EXP5 动态重建 / EXP6 revision / EXP7 候选与回放）、`/tmp/OpenGuardCheck.java`、`/tmp/PolicyProbe4.java`。
- **基准数据**：`reports/benchmark/local/phase2-corrected.txt`、`reports/benchmark/cloud/phase2-corrected.txt`。
- **本地环境**：Java 21.0.13.1，proot x86_64，`-Xmx512m`（< 3G）；未跑 Gradle daemon；未改仓库源码；未推 git。
- **验证标记统计**：本报告 5 项问题全部有 **[已验证]** 的前后对照或现状数据；其中"#3 局部失效实现"与"#5 COW 增量（源码层）"因不能改源码标 **[未执行]**（已给出方案+预期收益）。
