# 第二阶段：空间索引与碰撞检测性能分析报告

> 状态标记：**[已验证]**（本地可复现实验）/ **[代码审查]**（静态阅读结论，未跑通全量时序）/ **[未执行]**（本地跑不了，注明原因）。
> 数据来源分三类，文中逐项标注：
> - **A（手机 aarch64，已给定）**：`reports/benchmark/local/phase2-corrected.txt` 与任务书给定的第二阶段实测（ENDPOINT_BLOCKED：79420 碰撞 / 峰值 OPEN 6484 / P95 285ms / PASS=false；COMPLEX：20737 碰撞 / P95 174ms / PASS=false）。
> - **B（本地 javac 实验）**：本次在 proot x86_64、`-Xmx512m`、`javac -proc:none -Xlint:none -d /tmp/gp3-out` 编译主类后运行的临时程序（`/tmp/PerfExperiments.java`、`/tmp/CountingIndexExp.java`），数据见 `/tmp/perf-exp-output.txt`、`/tmp/perf-count-index.txt`。
> - **C（代码审查）**：静态阅读源码，不臆测 GC/JIT 数据。
>
> 约束遵守：只改本报告一个文件；未推 git、未改源码、未跑 Gradle daemon、未做长编译；本地 java/javac 21.0.13.1，堆上限 512MB（< 3G）。

---

## 0. 结论速览

| # | 问题 | 结论 | 优化潜力 | 验证状态 |
|---|---|---|---|---|
| 1 | 宽相位候选过多 | 候选集是真实相交的 **33–141 倍**；查询本身"多不漏"正确，但大量假候选进入 narrow phase | 高（COMPLEX/LARGE 场景） | [已验证] |
| 2 | 重复碰撞检测 | 同一端点被 `testCollision` 重复测 **48–57%**；每条 chunk 端点是下条 chunk 起点，且规划器下一条边再次查同一端点 | **高**（直接砍掉近半端点窄相位） | [已验证] |
| 3 | 临时对象分配 | `queryAabb`/`worldBounds`/`Transform3D.translation`/`Vector3` 每次新建，单次搜索十万级对象；GC 数据未测 | 中（代码审查） | [代码审查] |
| 4 | OPEN 重复元素 | 有 `inOpen` 但**只增不删、无 membership 判断**；同一节点被无条件重复 `open.add`，是 lazy-deletion 的"半实现"，峰值 OPEN 被虚高 | 中高 | [已验证]+[代码审查] |
| 5 | 碰撞结果缓存 | 同一 snapshot + 同一 shape + 同一 transform + 同一 policy，碰撞结果确定性可缓存；**安全条件明确**，但纯几何漂移（`-0.0` vs `0.0`）会制造假 miss | 高 | [已验证]+[代码审查] |
| 6 | 动态索引重建 | 每次 `apply` 全量重建整棵网格索引；单次 0.2–0.6ms（N≈198），但随 N 线性增长，高频更新场景浪费 | 中（低频更新可忽略） | [已验证] |

**优先级建议**：先做 #2（去重端点）+ #4（修 OPEN 重复 push），二者低风险、直接减少碰撞次数与峰值 OPEN；#5 缓存作为正交叠加；#1 需调 grid cellSize（正确性无风险，但要重新标定）；#3/#6 收益相对小，量大时再做。

---

## 1. 空间索引查询是否产生大量无关候选

### 1.1 代码审查 [代码审查]

- `SpatialIndex.query` 契约（接口 Javadoc line 7/13）："must never miss a candidate that intersects the region"、"returns a superset (never misses)"——**允许假阳性，禁止漏报**。
- `UniformGridSpatialIndex.query`（line 83-103）：把查询 AABB 覆盖的所有 cell 的对象并集返回，再叠加 largeObjects 列表。这是标准 conservative broad phase：同一 cell 内的对象只要 AABB 落在查询触及的 cell 里就返回，即使与查询 AABB 本身不相交。
- `CollisionWorld.queryAabb`（line 37-45）：对 `spatialIndex.query` 的结果再做一次 `o.worldBounds().intersects(bounds)` 过滤，然后返回 `List<CollisionObject>`。注意这里**已经做了一次精确 AABB 过滤**，所以进入 narrow phase 的候选是"与查询 AABB 相交的物体"，但查询 AABB 是 agent 碰撞形状的世界包围盒，仍可能比真实接触多。
- 默认 cellSize=8.0（`EnvironmentSnapshot` line 34），而场景中的障碍多为 1×1×1~1×4 的小盒子，单个 8×8×8 cell 内可能挤入多个无关对象。

### 1.2 实验：候选 vs 真实相交 [已验证]

**方法**：用 `Scenario.buildAll(20261221L)` 的 COMPLEX/ENDPOINT_BLOCKED/LARGE/IRREGULAR 场景，在每个场景包围盒内以 2 单位步长采样查询点；查询 AABB = walker 碰撞形状（0.6×1.8×0.6）平移到该点。`grid = EnvironmentSnapshot` 默认索引，`brute = BruteForceSpatialIndex`（只返回真实 AABB 相交对象）。统计每次 grid 返回数、brute 返回数、假阳性数、漏报数。

**结果（B 类数据）**：

| 场景 | 对象数 | 采样查询数 | grid 候选/查询 | 真实相交/查询 | 假阳性/查询 | 放大倍数 | 漏报 |
|---|---|---|---|---|---|---|---|
| COMPLEX | 117 | 2890 | 5.452 | 0.054 | 5.398 | **101.0×** | 0 |
| ENDPOINT_BLOCKED | 4 | 2890 | 0.138 | 0.004 | 0.134 | 33.3× | 0 |
| LARGE | 198 | 13068 | 2.308 | 0.016 | 2.292 | **140.9×** | 0 |
| IRREGULAR | 38 | 3564 | 1.829 | 0.055 | 1.775 | 33.4× | 0 |

** planner 实际发出的查询（B 类数据）**：用 `CountingIndex` 包装索引，跑完整 A* 搜索：
- COMPLEX：37857 次 `query` 调用，返回候选 358022 个，平均 **9.46 候选/查询**（对象数 117）。
- ENDPOINT_BLOCKED：153751 次 `query` 调用，返回候选 93698 个，平均 **0.61 候选/查询**（对象数仅 4）。

**解读**：
- 漏报恒为 0 → 宽相位正确性没问题（"多不漏"成立）。
- 候选放大 33–141 倍，但分母极小（多数查询空间为空），**绝对浪费**取决于场景：COMPLEX 每次查询返回 9.46 个候选，而真实相交通常 0–1 个；ENDPOINT_BLOCKED 对象太少，候选放大比高但绝对量小。
- 注意 `CollisionWorld.queryAabb` 已在 grid 结果上做精确 AABB 过滤，所以进入 narrow phase 的是"与查询 AABB 相交"的对象，比 9.46 更少；真正被 narrow phase 处理的是通过 AABB 过滤后的数量。本实验的"真实相交"用的是 brute 索引（同样的 AABB 相交定义），因此 101× 反映的是 grid 粗筛相对精确 AABB 过滤的浪费，即 `queryAabb` 内被丢弃的候选。

**优化方向（不牺牲正确性）**：
- 调小 cellSize（如 8→2 或 4）：减少每 cell 无关对象；代价是单个大对象跨越更多 cell、索引内存增大。需重新标定后跑 P95 对照，本次未重跑完整基准（[未执行]：本地只被允许跑小规模实验，完整 20+100 基准在手机上跑，且任务书只要求报告）。
- 对 extended query region 增加早退：当 `count > 1_000_000` 时现有代码已回退全表扫描，阈值可结合实际网格尺寸复核。
- **不能**为了降候选而让 `query` 漏报——那会改变碰撞语义、造成穿模，属于正确性退化。

---

## 2. 重复碰撞检测

### 2.1 代码审查 [代码审查]

`ProfileMotionChecker.check`（line 43-87）逻辑：
1. 把 `from→to` 切成 n 个 chunk（`n` 由水平步长/垂直步长决定）。
2. 每个 chunk：
   - `next = cursor + chunk`；
   - **端点测试**：`world.testCollision(shape, translation(next), policy)`（line 70）——对所有候选做窄相位，计数 +1；
   - **扫掠测试**：对 `world.queryAabb(swept)` 返回的每个物体调用 `ccd.sweep(shape, start, chunk, ...)`（line 77-83），每个物体计数 +1；
   - `cursor = next`。
3. 下一条边的 `start` 就是上一条边的 `next`（line 75 用 `cursor`），而 `ccd.sweep` 若在 `t=0` 发现初始重叠会调用 `staticDetector.boxBox`（`ContinuousCollisionDetector` line 140-141），等于是对起点再做一次静态检测。
4. **规划器层面**：`GridSearchPlanner` 每次 `ctx.checkMove(from, to)` 都会进入 `ProfileMotionChecker.check`；一条边的终点就是下一条边的起点，因此**同一点被反复 `testCollision`**。`startCheck = ctx.checkMove(start,start)`（line 71）、`goalCheck`（line 76）、`direct`（line 89）、virtual start→grid（line 121）、expand 时的 `toGoal`（line 198）、neighbor edge（line 232）、Theta* shortcut（line 239）都调用同一个 checker，端点高度重叠。

### 2.2 实验：重复端点计数 [已验证]

**方法**：用 `Rec extends MotionChecker` 包装真实 `ProfileMotionChecker`，记录每次 `check(from,to)` 的 chunk 数 n，按 `from + i*(to-from)/n` (i=1..n) 展开所有端点位置，统计端点总次数、不同位置数、重复次数；再统计有多少次 check 的起点是之前查过的端点。跑完整 A*（COMPLEX、ENDPOINT_BLOCKED）。

**结果（B 类数据）**：

| 场景 | check 调用 | 端点测试总数 | 不同端点 | 重复端点测试 | 重复占比 | 起点是旧端点的 check |
|---|---|---|---|---|---|---|
| COMPLEX | 17863 | 31620 | 16305 | **15315** | **48.4%** | 17863（100%） |
| ENDPOINT_BLOCKED | 52865 | 84391 | 36616 | **47775** | **56.6%** | 52865（100%） |

高频重复点（COMPLEX）：`(29.5, 0, 29.5)` 出现 643 次；`(29.5, -0, 29.5)` 出现 329 次——goal 附近节点被反复校验，且 `-0.0` 与 `0.0` 被当成不同 key（见第 5 节）。ENDPOINT_BLOCKED 的 `(28.5, 0, 28.5)` 出现 2249 次。

**解读**：
- 近一半端点 `testCollision` 是重复劳动；每次都要走 `queryAabb` + 窄相位（含 `sweep` 的初始重叠静态检测）。
- 重复来源两类：① 同一规划边的相邻 chunk 端点/起点；② 规划器对同一网格点的多次 `checkMove`（goal 连接、neighbor 边、shortcut 交错）。
- 这不是"可以跳过端点检测"——**端点检测是正确性必须的**（阻止 agent 进入被占空间、捕获起始被堵）；优化方向是**缓存结果**（第 5 节）或**同一 check 内避免把 `cursor` 当新点重测**（但 sweep 的初始重叠检测是 CCD 语义一部分，不能简单删）。

**优化潜力**：如果按第 5 节做安全缓存，理论上可消除 48–57% 的端点窄相位；但要注意缓存命中要在 policy 相同、snapshot 相同、shape 相同、transform 相同（含 `-0.0` 归一化）下才成立。完整 A* 重跑 P95 对照 **[未执行]**（本地只做小规模实验，未改源码，无法在不改源码前提下验证端到端加速）。

---

## 3. 临时对象分配 [代码审查]

**逐点审查（C 类，未测 GC 数据）**：

- `UniformGridSpatialIndex.queryAabb` → `spatialIndex.query` 每次 `new LinkedHashSet<>()` + `new ArrayList<>(out)`（`UniformGridSpatialIndex` line 84、102）；`query` 内每个 cell 还 `new CellKey(x,y,z)`（line 95）——一次查询按覆盖 cell 数分配大量短命对象。
- `CollisionWorld.queryAabb`（line 39）每次 `new ArrayList<>()`；`testCollision`（line 55）每次 `new ArrayList<Vector3> contacts`。
- `CollisionWorld.testCollision`（line 53）`shape.worldBounds(transform)`：对 `BoxShape` 会 `new Vector3[8]` + 8 次 `transform.transformPoint`（每次 `rotation.rotate` + `add` 各产生新 `Vector3`）+ `AABB.of` 内 2 个 `Vector3`——单次约 20+ 个 `Vector3`。
- `ProfileMotionChecker.check`：每个 chunk `to.subtract(from)`、`delta.scale(1/n)`、`cursor.add(chunk)`、`Transform3D.translation(next)`（新 record）、`shape.worldBounds(start).union(shape.worldBounds(...))`——每 chunk 数十个对象。
- COMPLEX 场景：37857 次 `query` + 31620 端点测试 + 16863 条 edge sweep，对象分配量在十万~百万级；ENDPOINT_BLOCKED：153751 次 `query` + 84391 端点测试 + 49559 条 edge。

**验证状态**：[代码审查] + [未执行] GC 数据。按约束不臆测 GC 暂停/分配速率——`heap used after GC: 2 MiB`（A 类数据）是 GC 后瞬时值，不代表峰值分配，不能据此推断 GC 压力。

**优化方向**：
- 复用 `CellKey`/`Vector3` 缓冲（thread-local 或查询内复用），避免每次 `new`；
- `queryAabb` 改为接受调用方提供的 `List` 复用；
- `Transform3D.translation` 在 profile 固定旋转下可缓存（agent 无旋转时是 IDENTITY quaternion）。
- **风险**：这类改动改变对象生命周期，必须保证不引入跨查询共享可变状态（每个 SearchContext 不共享），否则会破坏 reentrant 安全性。

---

## 4. OPEN 优先队列重复元素 [已验证]+[代码审查]

### 4.1 代码审查 [代码审查]

`GridSearchPlanner` line 137-145、163-165、258-269：
- `open = new PriorityQueue<>(...)`；`inOpen = new HashMap<Node,Boolean>()`。
- 出队：`current = open.poll(); inOpen.remove(current); if (current.closed) continue;`——有 lazy deletion 的"跳过已 closed 节点"逻辑。
- 入队（line 258-269）：`if (gCandidate < neighbor.g) { ... neighbor.g = gCandidate; ... open.add(neighbor); inOpen.put(neighbor, true); }`。

**问题**：
1. `inOpen` 只被用来判断 `!inOpen.containsKey(neighbor) && neighbor.g == POSITIVE_INFINITY` 以决定是否 `tryDiscover()`——**不是用来阻止重复 push**。只要 `gCandidate < neighbor.g`，同一节点会被无条件再次 `open.add`，旧条目留在队列里等出队时被 `current.closed` 跳过。
2. 由于 `neighbor.g` 在首次入队后不再是 `POSITIVE_INFINITY`，`inOpen.containsKey` 的那个条件实际上几乎永不触发（除非节点被 remove，但代码从不 remove），所以 `tryDiscover()` 在多数边更新时不会被调用——`discoveredNodes` 统计偏低，但这是统计问题不是正确性问题。
3. 结论：**这是"半 lazy-deletion"——队列里同一 Node 可能有多个条目，靠 closed 标记跳过**，没有真正的去重（无 `decrease-key`、无 `inOpen` 守卫）。功能正确（不会重复展开），但峰值 OPEN 被虚高，队列操作（offer/poll 的 O(log n)）次数增加。

### 4.2 实验：重复 push 下界 [已验证]

**方法**：跑完整 A*（同第 2 节），读取 `SearchStatistics.discoveredNodes()` 与 `frontierPeak()`。同一节点至少被 push 一次，故 `frontierPeak - discoveredTotal` 是某时刻队列中"重复条目"的下界（因为 peak 时刻并非所有 discovered 节点都已入队，下界偏保守）。

**结果（B 类数据）**：

| 场景 | peak OPEN | discoveredTotal | 重复条目下界 |
|---|---|---|---|
| COMPLEX | 3038 | 2712 | **326** |
| ENDPOINT_BLOCKED | 6484 | 6320 | **164** |

A 类数据（手机）峰值 OPEN 分别为 3038 / 6484，与本地复现一致（场景确定性，seed 20261221），说明本地复现的搜索行为与手机基准一致。

**解读**：重复条目下界只有几百（相对 peak 数千），不是峰值 OPEN 的主要来源；峰值高主要是因为搜索空间本身大。但重复 push 带来额外队列操作和 `inOpen` 失效，修掉是低风险收益。

**优化方向（不牺牲正确性）**：
- 入队时判断 `if (inOpen.containsKey(neighbor))` 则只更新 `g`/`parent` 不重复 add（但 PriorityQueue 不支持 decrease-key，需要 `open.remove(neighbor)` 或换支持 decrease-key 的堆；`remove` 本身 O(n)）。
- 或彻底改成标准 lazy deletion：允许重复 push，出队时 `if (current.closed) continue`（已有）+ 用 `inOpen` 真正维护 membership，并修复 `tryDiscover` 条件。
- 任何改动都要保证 A* 最优性（当前 `bestGoalCost` 提前停止依赖 f 下界）不变。

---

## 5. 碰撞结果缓存可行性 [已验证]+[代码审查]

### 5.1 依赖分析 [代码审查]

`CollisionWorld.testCollision(shape, transform, policy)` 的结果取决于：
1. `shape`（`MovementProfile.collisionShape()` 是 final 字段，构造时确定，不可变）；
2. `transform`（`Transform3D` 是 record，不可变）；
3. `policy`（`ProfileMotionChecker.policy` 是 final 字段）；
4. `snapshot`（`EnvironmentSnapshot` 不可变：objects 是 unmodifiableMap，spatialIndex 构造后只查询，worldBounds final）；
5. `CollisionDetector`（无状态，只有 final `NumericTolerance`）。

**结论**：同一 snapshot + 同一 shape + 同一 transform + 同一 policy 下，`testCollision` 是纯函数，结果可缓存。注意 `testCollision` 返回的 `CollisionResult` 是 `List.copyOf(contacts)` 包装（`CollisionResult.of` line 38），不可变，缓存安全。

### 5.2 安全条件（必须同时满足）

- key 必须包含 `snapshot.revision()`（或 snapshot 引用本身），否则环境变化后返回陈旧结果；
- key 必须包含 `shape` 引用（不同 profile 的 collisionShape 不同）；
- key 必须包含 `transform` 的**归一化**表示：实验发现 `-0.0` 与 `0.0` 在不同 chunk 计算路径下产生不同字符串 key（第 2 节 top1/top2），若直接按 `Vector3.toString()` 做 key 会把同一点当不同点，降低命中率但不影响正确性；
- key 必须包含 `policy`（`ALLOW_TOUCHING` vs `TOUCHING_IS_COLLISION` 结果不同）；
- **不能缓存** `ccd.sweep` 的结果——sweep 依赖 translation 向量（方向+长度），而且 `SweepResult` 含 tContact/tPen 与路径相关；除非 key 包含 (start, translation, obstacle) 三元组，但这基本等价于重算。
- 缓存范围建议：单次 SearchContext（per-query），避免跨查询污染；且只缓存 `testCollision` 的端点结果，不缓存 sweep。

### 5.3 命中潜力 [已验证]

第 2 节数据显示端点重复率 48.4%（COMPLEX）/ 56.6%（ENDPOINT_BLOCKED）。若按上述安全条件缓存 `testCollision`，这些重复端点可直接命中。但要注意：
- 高频点 `(29.5, 0, 29.5)` 643 次、`(28.5, 0, 28.5)` 2249 次是 goal 附近，缓存收益集中；
- 归一化 `-0.0`→`0.0` 后，COMPLEX 的 top2（329 次）会并入 top1，进一步提升命中；
- **端到端加速未测**：不在本任务范围（不能改源码、不能跑完整基准），标 [未执行]。

---

## 6. 动态索引重建成本 [已验证]+[代码审查]

### 6.1 代码审查 [代码审查]

`DynamicWorld.apply`（line 33-45）：每次调用都 `new LinkedHashMap` 复制旧 objects → 应用 removals/upserts → **`new EnvironmentSnapshot(nextRevision+1, new ArrayList<>(next.values()), worldBounds)`**。`EnvironmentSnapshot` 构造器（line 33-40）若未传 index，会 `new UniformGridSpatialIndex(8.0)` 并**对所有对象逐个 `grid.insert`**——即每次 `apply` 全量重建整棵网格索引。`put`/`remove` 也走 `apply`。`replaceAll` 同样全量重建。

### 6.2 实验 [已验证]

**方法**：LARGE 场景（N=198），`DynamicWorld` 创建后预热 200 次 `put`，再测 1000 次 `put`；单独测 `new EnvironmentSnapshot` 1000 次；测单次 `grid.insert` 100000 次作为增量下界。

**结果（B 类数据，本地 x86_64 proot）**：

| 操作 | 耗时 |
|---|---|
| `apply(1 upsert, N=198)` 全量重建 | **0.336 ms/次** |
| `new EnvironmentSnapshot(N=198)` 全量重建 | 0.210 ms/次 |
| 单次 `grid.insert` 增量下界 | 0.52 μs/次 |

（注：重复运行有波动，另一轮测得 apply=0.275ms、snapshot=0.598ms、insert=1.27μs；取数量级结论即可。）

**解读**：
- 全量重建 0.2–0.6ms（N=198），相对搜索本身 50–285ms 很小；**低频更新场景**（如 DYNAMIC 基准，P95 28ms）可忽略。
- 但成本随 N 线性增长：若 N=10000，单次重建预计 ~10–30ms，高频更新（每帧多次）会成为瓶颈。
- 增量下界 0.52μs/次 vs 全量 0.336ms，理论上增量更新可快 2–3 个数量级；但 `UniformGridSpatialIndex` 已有 `remove(id)`，增量更新在接口层面可行——只需在 `DynamicWorld` 保留一个可变索引副本，对 upsert 调 `remove+insert`、对 removal 调 `remove`，再构造 snapshot 时复用该索引（构造器已有 `index != null` 分支，line 37-40）。
- **风险**：当前 `EnvironmentSnapshot` 把 `spatialIndex` 当只读共享，若在途 planner 持有旧 snapshot 的索引引用，增量更新会污染在途查询。正确做法是 copy-on-write：更新索引副本后发布新 snapshot，旧索引冻结。这不是简单改几行能完成，需完整设计，本次仅指出方向。

---

## 7. 优化项前后对照汇总

| 优化 | 前（实测） | 后（实测/预估） | 状态 |
|---|---|---|---|
| 宽相位候选 | COMPLEX 9.46 候选/查询、真实相交 0–1；放大 101× | 调小 cellSize 预期降候选；**未执行**完整 A* P95 对照 | [已验证]现状，[未执行]后 |
| 端点去重/缓存 | 端点重复 48.4%–56.6% | 缓存命中后理论可消除近半端点窄相位；**未执行**端到端 P95 | [已验证]现状，[未执行]后 |
| 临时对象 | 数十万级 `new Vector3`/`CellKey`/`ArrayList`（代码审查） | 复用缓冲可降分配；GC 数据未测 | [代码审查]，[未执行] GC |
| OPEN 重复 push | 重复条目下界 326/164；峰值 3038/6484 | 修 membership 后队列操作减少；**未执行**端到端 P95 | [已验证]现状，[未执行]后 |
| 碰撞缓存 | 同 snapshot/shape/transform/policy 纯函数 | 命中潜力 48–57%；**未执行**端到端 | [已验证]现状，[未执行]后 |
| 动态重建 | 0.336ms/次（N=198） | 增量更新理论 ~0.5μs/次；需 COW 设计 | [已验证]现状，[代码审查]后 |

**所有优化必须以正确性为先**：
- 宽相位不得漏报（`SpatialIndex` 契约）；
- 缓存 key 必须含 revision/policy/shape/归一化 transform；
- OPEN 改动不得破坏 A* 最优性与提前停止条件；
- 动态索引增量更新不得污染在途 snapshot；
- 任何改动后必须重跑 `reports/benchmark/local/phase2-corrected.txt` 全部 8 场景，确认 successes=100/100、validated=100/100、PASS 判定恢复，且 P95 下降。

---

## 8. 数据来源与可复现性

- 本地实验程序：`/tmp/PerfExperiments.java`（EXP1/2/4/5/6）、`/tmp/CountingIndexExp.java`（planner 实际 query 计数）。
- 编译命令：`javac -proc:none -Xlint:none -d /tmp/gp3-out @<(find src/main/java -name '*.java')`，再编译 `Scenario.java` 与两个实验程序（均到 `/tmp/gp3-out`）。
- 运行：`java -Xmx512m -cp /tmp/gp3-out PerfExperiments` / `CountingIndexExp`。
- 原始输出：`/tmp/perf-exp-output.txt`、`/tmp/perf-count-index.txt`。
- 手机基准：`reports/benchmark/local/phase2-corrected.txt`（Phase2Benchmark，seed 20261221，warmup 20 / measured 100，nearest-rank P95）。
- 本报告未修改任何源码、未推 git、未运行 Gradle daemon。
