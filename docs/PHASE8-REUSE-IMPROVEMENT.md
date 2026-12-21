# 第八阶段：搜索复用与路径改善报告

> 日期：2026-12-21。范围：**只写本文**，不改源码、不改其它文件、不推 git（除本报告外未写仓库任何文件；工作区其它改动均为他人/并行任务，非本阶段产生）。
> 原则：把「当前代码里真实存在的机制」与「可安全复用的设计推断」严格分开；每条结论标**状态**并给出**数据来源**。实验只在 `/tmp`，驱动**真实项目类**，未改任何仓库类。
> 状态标记：`[已验证]` / `[部分验证]` / `[未验证]` / `[已发现问题]` / `[设计结论]` / `[未执行+原因]`。
> 环境：JDK 21.0.13.1，手机 proot（≤3G 内存，无 Gradle daemon）；`javac -proc:none -Xlint:none -J-Xmx512m` / `java -Xmx512m`。复用主类 `/tmp/gp3-out`（`.class` 时间戳 22:11，晚于全部源码，为当前版本）。实验程序 `/tmp/gp8-reuse/{ReuseExperiment,CounterexampleSearch,ImproveExperiment,RevCheck}.java`，输出 `/tmp/gp8-reuse/{output,counter,improve,revcheck}.txt`，全部退出码 0。

## 0. 数据来源

| 编号 | 来源 | 内容 |
|---|---|---|
| S1 | 源码静态阅读（本阶段指定 8 个文件 + 必要旁证） | `planning/{GridSearchPlanner,SearchContext,SearchBudget}.java`、`optimization/{PathOptimizer,OptimizationWeights}.java`、`replan/PathReplanner.java`、`trajectory/{TrajectoryGenerator,VelocityProfile,Trajectory}.java`、`dynamic/DynamicWorld.java`、`environment/{EnvironmentSnapshot,CollisionObject}.java`；旁证 `path/Path.java`、`validation/{PathValidator,ProfileMotionChecker,SupportModel}.java`、`movement/MovementProfile.java`、`api/GeoPath3D.java`、`collision/ContactPolicy.java`。 |
| S2 | `/tmp/gp8-reuse/ReuseExperiment.java` → `output.txt` | 真实 `GeoPath3D`/`PathValidator`/`PathReplanner`/`PathOptimizer`/`TrajectoryGenerator` 驱动的失效判定 + 优化 + 轨迹实测。 |
| S3 | `/tmp/gp8-reuse/CounterexampleSearch.java` → `counter.txt` | 真实 `TrajectoryGenerator` + `VelocityProfile` 扫描转向速率，找几何更短但轨迹时间更长的同端点反例。 |
| S4 | `/tmp/gp8-reuse/ImproveExperiment.java` → `improve.txt` | 完整 7 条件改善实测（几何合法/CCD/支撑/PathValidator/轨迹生成/轨迹再验/代价更低）。 |
| S5 | `/tmp/gp8-reuse/RevCheck.java` → `revcheck.txt` | 复核 `PathReplanner` 的 `ALREADY_VALID` 返回路径的 revision 值。 |
| S6 | 既有文档 | `docs/PHASE7-STATE-DOMINANCE.md`、`docs/PHASE7-REPORT.md` §2.6、`docs/PHASE6-COST-MODEL.md` §2、`docs/PHASE3-REPLAN.md`。 |

**S1 关键事实（逐行核对）**：

- `GridSearchPlanner.plan` 的搜索状态是**每次查询全新创建**的：`nodes = new HashMap<>()`、`open = new PriorityQueue<>()`、`seq = 0`（S1 `GridSearchPlanner.java:124,154,158`）；`Node` 含 `g/parent/closed/virtual/seq`，`OpenEntry` 存 push 时的不可变 `f/g/seq` 快照，用 `isStale()` 丢弃陈旧条目（S1 `:42-73,180-181`）。**当前没有任何跨查询的搜索结构复用**（也见 `PathReplanner.java:21-23` 注释明确「no persistent search graph is maintained」）。
- `SearchContext` 是 **per-query** 对象，持有 budget/cancellation/stats/profile/snapshot/neighbors/checker，`checkMove` 每次都调用真实 `checker.check`（S1 `SearchContext.java:12-16,92-97`）；没有已验证边缓存。
- `Path` 不可变，携带 `environmentRevision` 与 `validationStatus`；`PathValidator.validate(path, ignoreRevision=false)` 默认把 revision 不符当硬失败（S1 `PathValidator.java:47-63`）。`validate(path, true)` 只验几何/CCD/支撑（S1 `:57-113`）。
- `PathReplanner.replan` 先用 `validate(oldPath, true)` 做几何判定：`valid → ALREADY_VALID`（不重规划），否则逐段找首个失效段、保留前缀、从 pivot 局部重规划，失败回退全量重规划（S1 `PathReplanner.java:47-107`）。
- `PathOptimizer.optimize` 只接受 VALID 路径，依次做「共线冗余点删除 + 可见段合并 + （可选）view」，候选**必过** `PathValidator`，失败回退原路径（S1 `PathOptimizer.java:44-54,76-118`）。`cost()` 实现 `J = wL·L + wT·Σθ + wV·viewCost`（`clearance` 项恒为 0；S1 `:56-73`）。
- `TrajectoryGenerator.generate` 用梯形/转向速率限制生成时间参数轨迹，生成后**再验**一次，失败回退到原路径 30% 速度的保守轨迹（S1 `TrajectoryGenerator.java:31-88`）。`VelocityProfile` 是轨迹层全局能力参数（S1 `VelocityProfile.java:9-30`）。
- `DynamicWorld` 原子发布快照：`apply/put/remove/replaceAll` 每次 `revision+1`，revision 由管理器单调自增（S1 `DynamicWorld.java:23-57`）。`EnvironmentSnapshot` 是 revision + 碰撞对象 + 空间索引 + 世界边界的不可变集合（S1 `EnvironmentSnapshot.java:16-56`）。

---

## 1. 搜索复用 vs 路径复用

**结论先行**：这是两个不同层级的概念。搜索复用复用的是「搜索过程结构」（OPEN/CLOSED/g 值/父节点/路径前缀），目标是省掉重复搜索计算；路径复用复用的是「已产出的结果路径」，目标是省掉重新规划。当前代码**只有路径复用**（且是保守的几何复核式），**没有搜索复用**。

### 1.1 逐候选的安全性

| 候选复用项 | 类别 | 状态 | 判断与依据 |
|---|---|---|---|
| 已验证边结果（边 `a→b` 的 MoveCheck/SweepResult） | 搜索 | `[设计结论]` 安全，但需按几何判定失效 | 边的合法性只由「形状 + MovementProfile + 碰撞几何 + 接触策略」决定，与“哪次搜索算的”无关；缓存键必须含 profile 身份与几何指纹（见 §2）。当前 `SearchContext.checkMove` 每次现算，无缓存（S1）。 |
| 路径前缀（valid prefix） | 路径 | `[已验证]` 安全（有条件） | `PathReplanner` 逐段验证前缀、保留到首个失效段前、从 pivot 局部重规划，最后对合并路径**全量再验**（S1 `PathReplanner.java:60-95`）；S2 A4 实测 e2 场景 preserved=0、合并路径 VALID。安全性来自「全量再验」兜底，不是前缀本身。 |
| g 值 / 父节点（OPEN/CLOSED 中的最优子结构） | 搜索 | `[设计结论]` 不安全，除非满足 D1 恒等支配 | 沿用 PHASE7 定理 D1：仅「版本一致 + 同完全状态 + `g(A)≤g(B)`」可安全剪枝；P7 §3 反例证明「g 小就支配」会剪掉唯一可行解（S6）。g/父节点依赖启发式、目标位置、搜索参数，任一变化即失效。 |
| OPEN 队列（优先队列内容） | 搜索 | `[设计结论]` 不安全跨查询复用 | OPEN 中的 `f = g + h(·, goal)` 绑定具体 goal 与启发式；goal 变则 f 全失效；`OpenEntry` 的 stale 判定依赖本次 `seq`，跨查询 seq 重置会误判（S1 `:63-73,158`）。 |
| CLOSED 集合 | 搜索 | `[设计结论]` 不安全跨查询复用 | CLOSED 表示「该节点已按当前 g/目标扩展完毕」；目标或参数变化后，旧 CLOSED 节点可能需重新扩展。跨查询复用等于用旧最优性结论剪新搜索。 |
| 整条已验证路径（结果复用） | 路径 | `[已验证]` 安全（几何仍合法时） | `PathValidator.validate(path, true)` 给出几何判定；e3「revision 变但几何同」场景 `geo.valid=true`（S2 A3）；`PathReplanner` 对几何仍有效时返回 ALREADY_VALID（S2 A4）。 |

> 一句话：**「结果」可复用（带几何复核），「过程」不能跨查询裸复用**；过程内部结构中只有「边验证结果」在严格失效键下有可能安全缓存，g/父/OPEN/CLOSED 全部依赖目标与参数，跨查询复用不安全。

---

## 2. 失效判定：不能只看 revision 相等

**结论先行**：revision 是「世界被发布过变更」的信号，既非充分也非必要。实证：**同 revision 几何可以不同**（S2 A2：rev=1 加墙 → 路径collide）；**revision 不同几何可以相同**（S2 A3：rev 1→9 空世界 → 几何仍 valid）。因此复用判定必须走「几何重验」而非版本号比较。

### 2.1 `/tmp` 实验验证（S2）

| 实验 | 设置 | 结果 | 状态 |
|---|---|---|---|
| A2 | 同一条直线路径，env `rev=1` 空世界 vs `rev=1` 加墙挡路 | `strict.valid=false` `geo.valid=false`，失败 `segment 0 collides (t=0.4875)` | `[已验证]` 同 revision 几何变 → **必须失效** |
| A3 | 同一条直线路径，`rev=1` 空世界 vs `rev=9` 空世界（几何相同） | `strict.valid=false`（`path environmentRevision 1 != snapshot 9`），`geo.valid=true` | `[已验证]` revision 变但几何同 → **几何可复用** |
| A4 | `PathReplanner.replan` 对 e2/e3 | e2：`SUCCESS`，preserved=0，合并路径 VALID；e3：`ALREADY_VALID`，preserved=1 | `[已验证]` 真实重规划器用几何判定而非 revision |
| S5 | 复核 e3 的 ALREADY_VALID 返回路径 | `oldRev=9 newRev=9`，但 `path.environmentRevision=1`、`validationStatus=VALID`；`strict.valid=false`，`ignoreRev.valid=true` | `[已发现问题]` 见下 |

> `[已发现问题]`（S5）：`PathReplanner` 的 `ALREADY_VALID` 分支（`PathReplanner.java:58`）返回**原始 oldPath 未改其 `environmentRevision`**（仍是旧值 1），而诊断里 `newRev=9`。调用方若随后用默认 `validate`（ignoreRevision=false）复核会失败。这是「几何复用」与「版本标签」不一致的接口瑕疵：复用几何时路径的版本戳应同步到当前快照（或调用方必须显式 `validate(path, true)`）。本报告不改源码，仅记录。

### 2.2 失效判定规则（受影响节点/边失效重验）

`[设计结论]` 一套保守可直接落地的规则（任何一条命中即**拒绝复用或标记失效**）：

1. **几何重验为准**：任何复用前对路径/边跑 `PathValidator.validate(path, true)`（忽略 revision，只看几何/CCD/支撑）；不通过即失效。`rev` 相等不能跳过这步（S2 A2）。
2. **碰撞几何变化**：`CollisionObject` 的 `shape`/`transform` 变化（含增删对象、移动、缩放）→ 所有与变化 AABB 相交的边/段失效重验。S2 A2 已证。
3. **支撑几何变化**：默认 `SupportModel` 把每个对象 world AABB 的顶面当支撑面（S1 `SupportModel.java:53-63`）；`requiresGroundSupport=true` 时，新增/移除/移动顶面的对象会使对应落脚点支撑失效——沿受影响段重验 `unsupportedFraction`。
4. **MovementProfile 变化**：`shape`/`collisionShape`/`maxHorizontalStep`/`maxUpStep`/`maxDownStep`/`maxSlopeRadians`/`requiresGroundSupport`/`safetyClearance`/`groundSupportProbe` 任一不同 → 边的合法性前提变了，**全部边与路径拒绝复用**（profile 决定 chunk 切分、碰撞形状、支撑判定，S1 `ProfileMotionChecker.java:43-98`、`PathValidator.java:93-110`）。
5. **搜索参数变化**：`SearchAlgorithm`（ASTAR/THETA/LAZY…）、`GridSpec`（原点/分辨率）、`useOctile`/启发式、`ContactPolicy`、`SearchBudget` 任一不同 → 复用 g/父/OPEN/CLOSED 不安全，整条搜索过程拒绝复用；结果路径若几何仍合法可复用（S6 P7 支配/终止结论）。
6. **目标位置变化**：`goal` 改变 → 所有 `f=g+h(·,goal)` 与「到目标边」失效；OPEN/CLOSED/g 全部不能跨目标复用，只能重新搜索。
7. **网格分辨率变化**：`GridSpec.resolution` 改变 → 节点键（cell 坐标）语义改变，旧节点/边不对应新格点，拒绝复用搜索结构；且在非均匀/分辨率变化下 h=欧氏的一致性需重证最优停止（S6 P7 §2.3 未实现项）。
8. **worldBounds 变化**：`EnvironmentSnapshot.worldBounds` 改变 → 越界判定变化，受影响路径段失效重验。
9. **revision 的处理**：revision 只作为「可能有变」的提示（触发几何重验），**不作为复用/失效的判据本身**；`rev` 相等不能跳过几何重验（S2 A2），`rev` 不等但几何相同可以复用（S2 A3）。

> `VelocityProfile` 属轨迹层，不影响几何路径复用；但若要复用「轨迹时间」结论，则它必须相同（S1 `VelocityProfile.java`，S6 PHASE6）。

---

## 3. 路径改善方法

当前源码里真实存在的改善手段（S1）：

- `PathOptimizer.removeRedundantNodes`：删除三点近乎共线（`cos>0.9999`）且 `checker.check(a,c)` 合法的中点（S1 `:76-95`）。
- `PathOptimizer.mergeVisibleSegments`：对任意非相邻 `i<j`，若 `checker.check(wp[i],wp[j])` 合法，删除中间所有节点（即 Theta* 式直连 / shortcutting）（S1 `:98-118`）。
- `GridSearchPlanner` 的 Theta*/Lazy Theta* 分支：扩展时若 `parent→neighbor` 直连可见且更优则用直连替代（S1 `:120-122,255-273`）。
- `PathReplanner`：局部重规划（保留有效前缀 + 从 pivot 重规划 + 全量再验）（S1 `PathReplanner.java:60-95`）。
- `TrajectoryGenerator`：平滑/时间参数化后轨迹再验（S1 `TrajectoryGenerator.java:31-88`）。
- `optimize()` 不直接改 view 几何：`maybeApplyView` 对 REQUIRED/PREFERRED 都保持几何不变，view 只进 `cost()`（S1 `:120-128`）。

### 3.1 七条件改善实测（S4）

任务书要求每次改善满足 7 条件。用真实类构造一条绕路路径 `S(-8,0,0) → (-4,0,4) → (4,0,0) → G(8,0,0)`，经 `PathOptimizer.optimize` 改善：

| 条件 | 实测（S4 `improve.txt`，退出码 0） | 状态 |
|---|---|---|
| 1 几何合法（改善前） | `PathValidator.validate(before).valid=true` | `[已验证]` |
| 2 CCD 无碰撞 | 改善后首段 `sweep.supported=true, collides=false`（`PathValidator` 内部对所有段做 sweep） | `[已验证]` |
| 3 支撑 | `requiresGroundSupport=false` → 按契约无支撑需求，自动满足 | `[已验证]`（本例） |
| 4 改善后 PathValidator | `validate(after).valid=true, failures=[]`，`validationStatus=VALID` | `[已验证]` |
| 5 轨迹生成 | `TrajectoryGenerator.generate(after).validated=true`（before 也 true） | `[已验证]` |
| 6 轨迹再验 | `after.duration=3.8250` < `before.duration=4.3452`，无 fallback | `[已验证]` |
| 7 目标代价更低 | `cost 18.7724 → 16.0000`，`delta=-2.7724`（`J=wL·L+wT·Σθ`，balanced 权重） | `[已验证]` |

补充实测（S2 B 段）：一条 5 点共线折线经 `optimize` 后 `waypoints 5→2`、`length 16.0000`、`validationStatus=VALID`、独立复核 `valid=true failures=[]`。

**结论**：`[已验证]` 在当前实现下，`PathOptimizer.optimize` 满足「候选必经 PathValidator + 失败回退」，因此「改善后仍 VALID」有结构性保证；本次实测两例均 confirm 改善后 VALID 且代价下降。七条件中的 CCD/支撑/轨迹再验由 `PathValidator` 与 `TrajectoryGenerator` 内部护栏覆盖（S1），改善流程本身只显式检查「输入 VALID」与「输出 VALID」（S1 `PathOptimizer.java:45-53`）——**七条件不是代码里显式逐条断言的，而是由其调用的真实验证器隐式保证**；若要强制逐条留痕需新增检查（本阶段不改源码，`[未执行+原因]`）。

> 注意 `OptimizationWeights.clearance` 项在 `cost()` 中恒为 0（S1 `PathOptimizer.java:72`），故「更低代价」实际只反映长度与转角；若目标是 clearance，当前 cost 无法表达。

---

## 4. 重点：几何路径更短 ≠ 轨迹时间更短

**结论先行**：几何长度 `L` 是几何层量（m），轨迹时间 `T` 是轨迹层量（s），两者由 `TrajectoryGenerator` 的转向速率/加减速限制耦合，非单调。必须按明确目标函数决定是否接受改善，不能拿 `L` 当 `T` 的代理。

### 4.1 真实反例（S3，真实 `TrajectoryGenerator` + `VelocityProfile`）

同端点 `S(0,0,0) → G(12,0,0)`：

- **路径 A（几何更短）**：`S → (0,0,1) → (12,0,1) → G`，`L=14.0000`，含一次接近 90° 的急转。
- **路径 B（几何更长）**：12 段平缓正弦折线，`L=14.7970`。

扫描转向速率上限 `ω_max`（`VelocityProfile.maxTurnRate`，m/s 单位其余固定 `vmax=5, a=8, b=10`）：

| ω_max | A 的 T (s) | B 的 T (s) | A 几何更短 | B 时间更短 |
|---|---|---|---|---|
| 0.20 | 8.9206 | 7.1626 | 是 | **是**（反例成立） |
| 0.30 | 6.3027 | 6.2580 | 是 | **是**（反例成立） |
| 0.35 | 5.5547 | 5.9424 | 是 | 否 |
| 0.50 | 4.2083 | 4.8472 | 是 | 否 |

（全部 `validated=true`，退出码 0，见 `/tmp/gp8-reuse/counter.txt`）

- `[已验证]` 在 `ω_max ∈ {0.2, 0.3}` 时，**A 比 B 几何短 0.797 m，却比 B 慢 0.04~1.76 s**。根因：`TrajectoryGenerator` 的转向速率限制 `if (dTheta > ω_max·travel) v = max(vmax·0.3, len·ω_max/dTheta)`（S1 `TrajectoryGenerator.java:49-57`）使急转段被强制降速；低 ω_max 下这段惩罚压过几何长度差。
- 在 `ω_max ≥ 0.35` 时长度重新主导，A 又更快——**说明「选 A 还是 B」随平台能力参数翻转**，不存在「几何短就更好」的普适规则。

### 4.2 按明确目标函数决定

`[设计结论]`（与 S6 PHASE6 §2 一致）：

- 若目标是**最小轨迹时间**：以 `T = TrajectoryGenerator.generate(path).duration()` 为判据，接受改善当且仅当 `T_after < T_before`（且仍 VALID）——S4 中该路径恰好 `T` 也降了（3.8250<4.3452），但这是巧合，不是定理。
- 若目标是**最小加权代价**：用 `PathOptimizer.cost()`（当前 `J=wL·L+wT·Σθ`），并明确权重；权重跨越临界值会翻转赢家（S6 PHASE6 λ*≈1.0001）。
- 若两者都要：走多目标/Pareto，先过滤硬约束（VALID/CCD/支撑/revision），再在可行集内比较 `(L, T)`，不强行标量化。
- 反例（S3）证明：**用 `L` 作为接受判据会在 ω_max 低时错误选择更慢的路径**。任何改善的接受条件必须绑定被优化的那个目标函数，并在报告/日志里写明使用的是 `L`、`T` 还是 `J`。

---

## 5. 未执行 / 未验证项及原因

| 项目 | 状态 | 原因 |
|---|---|---|
| 跨查询搜索结构复用的端到端实现与实测 | `[未执行+原因]` | 当前 `GridSearchPlanner`/`SearchContext` 无持久搜索结构（S1），本阶段只写报告、不改源码；§1/§2 给的是判定规则与规格。 |
| 边验证结果缓存（带几何指纹键）实测 | `[未执行+原因]` | 当前无缓存 API；需先定义 profile/几何指纹与失效键，工程量超出「只写一份报告」。 |
| `PathReplanner` ALREADY_VALID 的 revision 同步修复 | `[未执行+原因]` | 已定位问题（S5），但本阶段禁止改源码；建议复用几何时同步 `path.environmentRevision` 或调用方显式 `validate(path, true)`。 |
| 七条件逐条显式断言与留痕 | `[未执行+原因]` | 当前由 `PathValidator`/`TrajectoryGenerator` 隐式保证（S4），非代码显式逐条检查；需改源码加断言，本阶段不做。 |
| 支撑几何变化（`requiresGroundSupport=true`）的专项实测 | `[部分验证]` | 规则基于源码语义（S1 `SupportModel.java:53-63`），本阶段实验用 `requiresGroundSupport=false` 的 profile（条件 3 自动满足），未构造带支撑变化的可执行场景；标设计结论。 |
| 非均匀格 / 分辨率变化下 h 一致性重证 | `[未执行+原因]` | 沿用 PHASE7 未实现项（S6），需重证最优停止，超出本阶段范围。 |
| 任务书原文逐字核对 | `[未执行+原因]` | 仓库内无任务书全文；5 条要求按父代理下发定义落点，若与原文有出入以原文为准。 |

> 所有结论均可由 S1 源码、S2–S5 `/tmp/gp8-reuse/*.txt` 与 S6 既有文档复核；未执行项已明确标注，未虚构任何实测结果。
