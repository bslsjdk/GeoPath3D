# 第六阶段：现有架构审计报告（调用链与数据流）

本报告只审计**当前源码的真实行为**，追踪完整调用链与数据流，回答任务书第二部分 6 个问题。
本阶段**只写本文件**，不改源码、不改其它文件、不推 git。

状态标记：`[已验证]`（源码逐行可核，或本报告内实测）/ `[部分验证]`（有证据但覆盖不全）/ `[未验证]`（无法从现有材料确认）/ `[已发现问题]`（存在明确缺陷）。

运行环境：JDK 21，手机 proot ≤3G 内存，禁止 Gradle daemon；主类编译产物 `/tmp/gp3-out` 存在（本阶段为静态审计，未触发重新编译，未运行新实验）。

## 0. 数据来源与范围

| 编号 | 来源 | 内容 |
|---|---|---|
| S1 | 指定源码（逐行阅读） | `planning/{GridSearchPlanner,GridSpec,PathResult,SearchContext,SearchStatistics,Heuristics}.java`、`movement/{MovementProfile,PlanningState,MotionPrimitive}.java`、`motion/{MotionBody,MotionState,MotionStateMachine}.java`、`path/{Path,PathSegment}.java`、`validation/PathValidator.java`、`optimization/PathOptimizer.java`、`replan/PathReplanner.java`、`environment/EnvironmentSnapshot.java`、`collision/{CollisionDetector,ContinuousCollisionDetector}.java`、`api/GeoPath3D.java` |
| S2 | 补充源码（调用链补全） | `api/{PlannerRequest,PlannerRequestBuilder}.java`、`validation/{ProfileMotionChecker,MotionChecker,MoveCheck,ValidationResult}.java`、`movement/SupportModel.java`、`planning/{GridNeighborGenerator,DirectPathPlanner,SearchAlgorithm}.java`、`environment/CollisionWorld.java`、`trajectory/{Trajectory,TrajectoryPoint,TrajectoryGenerator,VelocityProfile}.java`（**未跟踪新文件**） |
| S3 | 既有阶段文档 | `ARCHITECTURE.md`、`PHASE3-DATASSTRUCTURES.md`、`PHASE3-REPLAN.md`、`PHASE4-REPLAN-BOUNDARY.md`、`PHASE5-TRAJECTORY.md` |

范围声明：`trajectory` 包是 `git status` 中的未跟踪目录（`?? src/main/java/io/geopath3d/trajectory/`），属于并行协作者的新增层；本报告在 Q5 中如实标注其存在与状态，不把它当作已交付/已集成的既有架构。所有行号均指 S1/S2 所列文件的当前工作副本。

---

## 1. 完整调用链（文字版）与数据流

### 1.1 主规划入口 `GeoPath3D.plan(request)`

```
调用方
 └─ GeoPath3D.plan(PlannerRequest)            [api/GeoPath3D.java:35-39]
     ├─ request.newContext()                   [api/PlannerRequest.java:59-61]
     │   └─ new SearchContext(budget, cancellation, profile, snapshot,
     │                        new GridNeighborGenerator(grid), checker)
     │       · checker/validator 在 PlannerRequest 构造时创建 [PlannerRequest.java:42-44]
     │         checker = ProfileMotionChecker(world, CCD, profile, policy, 0)
     │         validator = PathValidator(world, CCD, policy)
     │         world = new CollisionWorld(snapshot)   ← 单一不可变快照
     └─ new GridSearchPlanner(algorithm, grid, useOctile).plan(ctx, start, goal, validator)
         [planning/GridSearchPlanner.java:75-323]
         ├─ ctx.checkStop() 预算/取消检查           [SearchContext.java:54-59]
         ├─ ctx.checkMove(start,start) / (goal,goal) 起终点合法性
         │   └─ SearchContext.checkMove             [SearchContext.java:92-97]
         │       └─ ProfileMotionChecker.check      [ProfileMotionChecker.java:43-87]
         │           ├─ profile.allowsTranslation   [MovementProfile.java:75-85]
         │           ├─ world.testCollision         [CollisionWorld.java:51-69]
         │           │   └─ CollisionDetector.test  [CollisionDetector.java:29-50]
         │           └─ world.queryAabb + ccd.sweep [ContinuousCollisionDetector.java:34-80]
         ├─ 直接路径快速通道 ctx.checkMove(start,goal) → validator.validate → SUCCESS
         │                                          [GridSearchPlanner.java:105-114]
         ├─ 虚拟起点→邻近格点建边                    [GridSearchPlanner.java:133-152]
         │   └─ GridNeighborGenerator.nearbyGridPoints [GridNeighborGenerator.java:52-60]
         ├─ OPEN 主循环（A*/Dijkstra/Theta*/Lazy Theta*）
         │   │                                      [GridSearchPlanner.java:169-291]
         │   ├─ 最优停止判据 fMin >= bestGoalCost     [:172-179]
         │   ├─ Lazy Theta* 父边延迟校验             [:185-208]
         │   ├─ 目标直连边检测 current→goal          [:214-229]
         │   ├─ 26 邻居展开 + ctx.checkMove          [:233-289]
         │   └─ h(n) = Heuristics.euclidean          [:337-345]
         ├─ 回溯 pts → 去重 → 端点重锚               [:298-312]
         ├─ Path.of(clean, profile, revision)        [:313]  [Path.java:44-49]
         ├─ validator.validate(raw)  **搜索后整体验证** [:314-319]
         │   └─ PathValidator.validate              [PathValidator.java:47-114]
         │       ├─ revision 比对                    [:61-63]
         │       ├─ 起点/终点/世界边界检查           [:69-80]
         │       ├─ 逐段 segmentAllowed/CCD/支撑      [:87-111]
         │       │   └─ SupportModel.unsupportedFraction [SupportModel.java:107-121]
         │       └─ ValidationResult.ok/fail         [ValidationResult.java:11-13]
         └─ PathResult.success(valid, stats, revision, diag) [:320-322]
                                                      [PathResult.java:29-31]
```

### 1.2 重规划链 `PathReplanner.replan(oldPath, newEnv)`

```
PathReplanner.replan                          [replan/PathReplanner.java:47-107]
 ├─ validator0.validate(oldPath, ignoreRevision=true) 几何级失效判定 [:53-58]
 │   → 仍安全则 ReplanResult.alreadyValid(oldPath, newRev)  [:58]
 ├─ 逐段验证找首个失效段，保留有效前缀 waypoint          [:60-72]
 ├─ plan(newEnv, pivot, goal, profile) → 局部完整规划     [:74-75]
 │   └─ 与 §1.1 同一 GeoPath3D.plan 调用链（新建 SearchContext/Node）
 ├─ 拼接 merged（显式保留精确 pivot），整体验证          [:77-95]
 │   → 通过则 ReplanResult.success(..., prefixCount, ...) [:94]
 └─ 失败回退 plan(newEnv, oldPath.start(), goal) 完整重规划 [:98-103]
     → 再失败则 ReplanResult.noPath                       [:104-106]
```

### 1.3 优化链 `PathOptimizer.optimize(path)`

```
PathOptimizer.optimize                        [optimization/PathOptimizer.java:44-54]
 ├─ 前置断言 validationStatus==VALID          [:45-47]
 ├─ removeRedundantNodes（checker.check 验证捷径）[:48,76-95]
 ├─ mergeVisibleSegments（checker.check 验证捷径）[:49,98-118]
 ├─ maybeApplyView（视角层不改几何）           [:50,120-128]
 └─ validator.validate(candidate) 失败即回退原路径 [:51-53]
```

### 1.4 数据流

```
输入：PlannerRequest(start, goal, profile, snapshot, grid, algorithm, budget, cancellation, policy)
       [PlannerRequest.java:20-45]
  ↓ 单一不可变 EnvironmentSnapshot（revision + objects + spatialIndex + worldBounds）
       [EnvironmentSnapshot.java:16-56]
  ↓ 每查询独立 SearchContext（budget/cancel/stats/checker/neighbors/profile/snapshot）
       [SearchContext.java:16-39]
  ↓ 搜索态：Node{pos,cell,g,parent,closed,virtual,seq} + OpenEntry{node,f,g,seq}
       [GridSearchPlanner.java:42-73]
  ↓ 边权：MoveCheck.cost() = delta.length()（欧氏）[MoveCheck.java:5, ProfileMotionChecker.java:86]
  ↓ 输出：Path{waypoints, segments, totalLength(几何), movementProfile, environmentRevision,
             validationStatus, failures} [Path.java:19-25]
  ↓ 结果封装：PathResult{status, path, partialPath, statistics, environmentRevision, diagnostics}
       [PathResult.java:12-17]
  ↓ 可选后处理：PathOptimizer（改几何，必重验）/ PathReplanner（前缀保留+局部重规划）
  ↓ 另一条支线（未跟踪）：TrajectoryGenerator.generate(Path, env) → Trajectory{points(time,vel,heading,state), duration}
       [trajectory/TrajectoryGenerator.java:31-88, Trajectory.java:8-35]

关键数据流性质：
 A. 搜索全程只读一个 snapshot（GridSearchPlanner.java:78-80），revision 固定为 env.revision()；
 B. 搜索态（nodes/open/inOpen/closed）是 plan() 的局部变量，方法结束即丢弃（:124-166）；
 C. 时间/速度/朝向/运动状态不在任何规划的 Node/Path 数据流中（详见 Q1/Q5）；
 D. 地面支撑数据流只在 Validator→SupportModel 的搜索后验证分支出现（PathValidator.java:105-110）。
```

---

## 2. 六个问题逐条回答

### Q1. 现有搜索节点（Node）实际保存哪些状态？

**答：只有位置（含格点坐标）、g 值、父子指针、标志位与堆序号，没有任何动力学/时间/朝向状态。**

`GridSearchPlanner.Node`（`GridSearchPlanner.java:42-56`）字段逐项：

| 字段 | 类型 | 含义 | 行号 |
|---|---|---|---|
| `pos` | `Vector3` | 参考点位置 | :43 |
| `cell` | `int[]` | 格点坐标，虚拟起终点为 `null` | :44 |
| `g` | `double` | 起点到该点的已知欧氏代价 | :45 |
| `parent` | `Node` | 回溯父节点（any-angle 下可被改写） | :46 |
| `closed` | `boolean` | 是否已扩展 | :47 |
| `virtual` | `boolean` | 是否虚拟起终点 | :48 |
| `seq` | `long` | 堆序/惰性删除序号 | :49 |

`OpenEntry`（`:63-73`）另存 `node/f/g/seq` 的**入队快照**，仅用于判定条目过期（`:72`），不是搜索状态本身。

抽象层的 `PlanningState` 更极端——只有一个 `position` 字段（`movement/PlanningState.java:6`）。`MotionPrimitive` 虽有 `trajectorySegments/metadata`，但第一版只有固定朝向直线平移、metadata 默认空（`MotionPrimitive.java:13-30`）。

**缺失**：速度、加速度、朝向/入射方向、时间、运动相位（GROUNDED/AIRBORNE）、地面支撑状态、进入方向 — 全部不在 Node 中。

状态：`[已验证]`（逐字段源码可读）。

### Q2. 哪些运动约束只在搜索结束后验证？

**答：地面支撑约束是唯一"完全不在搜索中执行、只在最终验证出现"的约束；此外还有若干"整段路径级"检查也只在搜索后进行。**

1. **地面支撑（`requiresGroundSupport`）**：`ProfileMotionChecker.check`（搜索期用的 checker，`:43-87`）**不含任何支撑判定**；支撑只在 `PathValidator.validate` 的 `:105-110` 调用 `SupportModel.unsupportedFraction` 检查。后果：搜索期接受的无支撑边，会在最终 `validator.validate(raw)`（`GridSearchPlanner.java:314`）才暴露，若失败直接返回 `INTERNAL_ERROR`（`:315-319`）——即"搜索成功但路径无效"的内部矛盾分支。状态 `[已验证]`（源码控制流）+ `[已发现问题]`（见 §3 根因 A）。

2. **整段路径级检查（仅搜索后）**：`PathValidator.validate` 中的 revision 比对（`:61-63`）、所有 waypoint 的世界边界（`:76-80`）、segment 数与 waypoint 数一致性（`:83-85`）、起点/终点整体 free（`:69-74`）、端点重锚后的整体可通行性（`GridSearchPlanner.java:307-314`）。这些是"路径作为整体"的检查，搜索期只逐边检查，无法替代。

3. **搜索期确实检查的**（作为对照）：碰撞（CCD 扫掠）、水平步长、上/下步、坡度、端点 free — 都在 `ProfileMotionChecker.check` 内逐 chunk 执行（`:52-85`），不是"搜索后才验证"。Lazy Theta* 的父边是"延迟到弹出该节点时"校验（`:185-208`），属于搜索内延迟而非搜索后。

4. **跳跃动力学根本未验证**：`jumpApproximationAllowed` 只是 `MovementProfile` 的布尔字段（`:26,72`），`MotionStateMachine` 的重力/起跳/落地（`MotionStateMachine.java:38-74`）是独立原型，**未接入规划或验证链**。状态 `[已验证]`（未接入事实）。

状态汇总：`[已验证]`（1/2/3/4 的源码事实）+ `[已发现问题]`（无支撑边搜索期不拦截，见根因 A）。

### Q3. 哪些信息会影响下一步可行性？

**答：在当前架构里，下一步可行性只取决于"当前参考点位置 + 静态 profile + 单一环境快照"；任何动力学历史都不进入决策。**

- 邻居由 `GridNeighborGenerator.generate` 仅从 `current.position()` 计算格点与候选（`GridNeighborGenerator.java:33-49`）；`PlanningState` 只有 position（`PlanningState.java:6`）。
- 边可行性由 `ProfileMotionChecker.check(from,to)` 决定，输入只有两点位置、profile 静态能力与 `world.snapshot()`（`ProfileMotionChecker.java:43-65`）。
- 支撑由 `SupportModel.isSupported(profile, position)` 按位置瞬时判定（`SupportModel.java:71-89`）。
- 环境由 `revision` 固定在 plan 起点（`GridSearchPlanner.java:78-80`），整次搜索不变。

**未被携带、但物理上会影响下一步可行性的信息**：进入速度/朝向（转弯半径、转弯速率）、当前运动相位（GROUNDED/AIRBORNE）、重力/跳跃状态、时间维与动态障碍时序。其中朝向与速度在**独立的轨迹层**被使用（`TrajectoryGenerator` 用 `prevHeading/prevVel` 限速，`trajectory/TrajectoryGenerator.java:39-70`；`TrajectoryPoint` 有 velocity/heading/time/motionState，`TrajectoryPoint.java:7-12`），但**不反馈进搜索**。`MotionBody/MotionStateMachine` 的位置/速度/相位（`MotionBody.java:7-10`、`MotionStateMachine.java:38-74`）也完全在规划链之外。

因此当前搜索是**位置马尔可夫**的：node 可扩展性 = f(位置, profile, 快照)。状态 `[已验证]`。

### Q4. 当前 A* 启发式是否仍满足可采纳性？

**答：当前代码实际使用的欧氏启发式满足可采纳性与一致性；但 `useOctile` 开关是"接受却忽略"的遗留缺陷，一旦启用会破坏最优停止判据。**

- 实际 `h()`（`GridSearchPlanner.java:337-345`）：Dijkstra 恒 0；其余算法直接 `return Heuristics.euclidean(n.pos, goal)`，**忽略 `useOctile` 参数**。欧氏对网格边由三角不等式可采纳且一致（`‖n−goal‖ ≤ ‖n−m‖+‖m−goal‖`，边权为欧氏 `ProfileMotionChecker.java:86`），且是目标直连边（直线欧氏长度）的**精确下界**，正好支撑最优停止判据（`:172-179`）。状态 `[已验证]`（源码 + `PHASE3-DATASSTRUCTURES.md` §2.2/§2.5）。
- **已发现问题**：`PlannerRequestBuilder` 默认 `useOctile = true`（`PlannerRequestBuilder.java:19`），公共 API 默认路径带此开关，但 `h()` 不用它；历史上 octile 版本曾因"octile ≥ 欧氏 ⇒ 高估目标直连边 ⇒ fMin 提前触发"在 300 组随机障碍场中 4/120 例返回比 Dijkstra 更长的路径（`PHASE3-DATASSTRUCTURES.md` §2.5，`ApiRepro` 例 A*=8.269 vs Dijkstra=8.214）。现有 `PlannerTest` 全部硬编码 `useOctile=false`，覆盖不到默认路径。
- 结论：**当前实现可采纳 `[已验证]`；开关语义不一致与历史次优是 `[已发现问题]`**。Theta*/Lazy Theta* 的 parent shortcut 也是直线欧氏边，不破坏可采纳性。

### Q5. 现有 `Path` 是否足以表达带时间信息的运动轨迹？

**答：不足以。`Path` 是纯几何对象，没有任何时间/速度/朝向/运动状态字段；带时间的轨迹由另一条未跟踪的 `trajectory` 层表达，与核心 `Path` 解耦。**

- `Path` 字段（`Path.java:19-25`）：`waypoints`、`segments`、`totalLength`（构造时对所有 `segment.length()` 求和，纯几何，`:38-40`）、`movementProfile`、`environmentRevision`、`validationStatus`、`failures` — 无时间/速度/加速度/朝向。
- `PathSegment`（`PathSegment.java:8`）= `(start, end, type, primitive, cost)`；`MotionPrimitive`（`MotionPrimitive.java:13-14`）= `(start, end, type, trajectorySegments, cost, metadata)`，仅固定朝向直线平移，metadata 默认空（`:22`）。
- `MovementProfile`（`:16-26`）只有静态能力，无速度/加速度/重力/时间。
- 带时间表达存在于**未跟踪**的 `trajectory` 包：`TrajectoryPoint(position, velocity, time, motionState, heading)`（`TrajectoryPoint.java:7-12`）、`Trajectory{duration, ...}`（`Trajectory.java:8-35`）、`TrajectoryGenerator`（`trajectory/TrajectoryGenerator.java:31-88`）、`VelocityProfile`（`VelocityProfile.java:8-24`）。但：① 它不在指定审计源码清单，属于并行新增；② 与本阶段审计的规划链无调用连接；③ 它把 motionState 恒置为 `GROUNDED`（`TrajectoryGenerator.java:64,84`），并不做真实重力/跳跃演化。
- 既有结论一致：`PHASE5-TRAJECTORY.md` §1.1/1.3/§6 明确"仓库无时间/速度/加速度模型""真实时间参数化轨迹未验证""运动状态机未接入 Path/PathValidator"。

状态：`[已验证]`（`Path` 字段与轨迹层解耦）+ `[部分验证]`（轨迹层因未跟踪、未集成，只能静态确认其存在与接口）。

### Q6. 动态环境变化时，原搜索结果哪些部分还能复用？

**答：搜索态（Node/OPEN/CLOSED/统计）基本不能复用——每次查询重建即丢弃；可复用的只有"已验证路径的有效前缀"和静态配置（profile/grid/算法/预算）。**

- **搜索态不可复用**：`nodes`/`open`/`inOpen`/`expanded`/`bestGoal` 等全是 `plan()` 局部变量（`GridSearchPlanner.java:124-166`），方法结束丢弃；`SearchContext` 每查询新建（`PlannerRequest.java:59-61`），`SearchStatistics` 每实例私有（`SearchStatistics.java:4-11`）。`GridSearchPlanner` 本身只持有 `algorithm/grid/useOctile` 三个不可变字段（`:31-39`），无持久图。`ARCHITECTURE.md` §2/§4 与 `PHASE3-REPLAN.md` §1 均确认"无持久搜索图"。
- **可复用部分**：`PathReplanner.replan` 用 `ignoreRevision=true` 做几何级判定（`PathReplanner.java:53-58`，`PathValidator.java:57,61-63`），几何仍安全则 `alreadyValid` 直接复用整条旧路径；否则保留首个失效段之前的 waypoint 前缀（`:60-72`），只对"pivot→goal"做一次完整规划并整体复验（`:74-95`）；失败再回退完整重规划（`:98-103`）。实测：20 次连续更新 10 SUCCESS/10 ALREADY_VALID、0 FULL_REPLAN（`PHASE4-REPLAN-BOUNDARY.md`）。
- **不可复用/未验证**：D* Lite/LPA* 式增量搜索收益未实现（因无持久图，明确暂缓，`PHASE3-REPLAN.md` §1、`PHASE4-REPLAN-BOUNDARY.md` §2）；多 agent 共享环境一致性、时变障碍不发布快照的连续路径为 `[未验证]`。
- 结论：当前架构下"复用"发生在**路径层（前缀）**而非**搜索层（图/OPEN）**。状态 `[已验证]`（源码 + 实测文档）+ `[未验证]`（增量算法收益）。

---

## 3. 架构问题：根因分析 + 修改建议

### 根因 A：地面支撑约束不在搜索期生效 → 搜索与验证语义不一致 `[已发现问题]`

- **根因**：`SearchContext.checkMove` 只委托 `ProfileMotionChecker.check`（`SearchContext.java:92-97`），而该类不含支撑判定（`ProfileMotionChecker.java:43-87`）；支撑只在 `PathValidator.validate`（`PathValidator.java:105-110`）中检查。搜索把"无支撑边"当成合法边扩展，最终整体验证才发现，触发 `INTERNAL_ERROR`（`GridSearchPlanner.java:315-319`）。
- **建议**：把 `SupportModel.unsupportedFraction` 以可选策略注入 `ProfileMotionChecker`（或在 `SearchContext.checkMove` 后追加支撑钩子），使搜索期与验证期约束一致；若出于性能刻意不在搜索期查支撑，则应把"搜索后支撑失败"从 `INTERNAL_ERROR` 降级为明确的 `NO_PATH` 原因，避免"搜索声称成功却返回内部错误"。两者取其一，须保持单一约束定义源。

### 根因 B：`useOctile` 接受却忽略 + 最优停止判据对 h 敏感 `[已发现问题]`

- **根因**：`h()` 硬编码欧氏（`GridSearchPlanner.java:337-345`），`useOctile` 仅存字段（`:33,39`）不参与；而最优停止判据 `fMin >= bestGoalCost`（`:172-179`）要求 h 是目标直连边成本的下界，octile 不满足。默认值 `true`（`PlannerRequestBuilder.java:19`）让 API 默认语义与实现脱节。
- **建议**：二选一——① 正式移除/废弃 `useOctile` 字段并在 builder 默认改 `false`（与 `h()` 一致），文档注明；② 若保留 octile 作为网格启发式，停止判据改用欧氏下界 `‖peek.pos−goal‖` 单独计算，使两处对 h 的要求解耦。补一条 `useOctile=true` 的公共 API 回归测试（现 `PlannerTest` 全 false，覆盖不到）。

### 根因 C：无持久搜索图，动态变化只能复用路径前缀 `[已发现问题 / 设计取舍]`

- **根因**：`nodes/open/closed` 是 `plan()` 局部变量（`:124-166`），`SearchContext` 每查询新建（`PlannerRequest.java:59-61`），架构刻意选择"每查询独立"（`ARCHITECTURE.md` §4）。这是为可重入/并发与低内存做的**有意取舍**，不是 bug；代价是动态场景下每次都要重跑搜索（浪费已展开节点的 g 值与 OPEN 排序信息）。
- **建议**：维持现状（当前负载下前缀方案 20 次更新稳定、收益足够，`PHASE4-REPLAN-BOUNDARY.md`）；只有在出现"每次更新都昂贵且搜索图高度重叠"的实测证据时，才考虑把搜索图提升为可跨查询复用的持久对象并评估 D* Lite/LPA*。不要为算法名强行重构。

### 根因 D：`Path` 与运动状态/时间模型分层但尚未打通 `[部分验证 / 设计取舍]`

- **根因**：核心 `Path`/`MovementProfile` 刻意只表达几何与静态能力（Q5），时间/速度/朝向/相位被放到独立层（`motion`/`trajectory`），且 `MotionStateMachine` 未接入规划/验证。这是 `PHASE5-TRAJECTORY.md` §3 论证的"几何搜索 + 轨迹生成两层"设计。未跟踪的 `trajectory` 包是朝该方向的实现，但把 motionState 恒置 GROUNDED，未表达真实重力/跳跃。
- **建议**：明确两层的契约与交付边界：若目标是"可执行时间轨迹"，需把 `TrajectoryPoint` 的 time/velocity/heading/motionState 定为正式输出类型并纳入版本控制与验证链；若只做几何规划，则在文档中明确"本引擎不输出时间轨迹"，避免调用方误用 `Path.totalLength()` 当时间指标。跳跃动力学若要进入规划，必须先把状态从 position 扩成 (position, motionState, velocity)，成本见 `PHASE5-TRAJECTORY.md` §3.2/§3.3。

### 根因 E：球体 CCD 在 `ALLOW_TOUCHING` 下漏检穿透（历史继承）`[已发现问题]`

- **根因**：`sweepSphereSphere` 在 `c<0` 直接 `initialOverlap`（`ContinuousCollisionDetector.java:195`），`sweepSphereBox` 对 TOUCHING 的切向判定返回 `noHit`（`:236-242`），默认 `ALLOW_TOUCHING` 下 `tPen=NaN` 的接触可能被判安全（`PHASE3-CONTINUOUS.md` §5.3、`PHASE5-TRAJECTORY.md` §2.4）。
- **建议**：任何球体 agent/障碍方案须显式排除该漏检（如球体场景强制 `TOUCHING_IS_COLLISION` 或补齐 tPen 的有限值判定）。本阶段仅审计架构，未修改碰撞代码。

---

## 4. 状态汇总

| 结论 | 状态 | 依据 |
|---|---|---|
| Node 仅存位置/g/父子/标志/seq，无动力学状态 | `[已验证]` | `GridSearchPlanner.java:42-56`、`PlanningState.java:6` |
| 地面支撑只在搜索后验证，可能导致搜索成功但路径 INTERNAL_ERROR | `[已验证]` + `[已发现问题]` | `ProfileMotionChecker.java:43-87`、`PathValidator.java:105-110`、`GridSearchPlanner.java:314-319` |
| 下一步可行性仅依赖位置+profile+单快照（位置马尔可夫） | `[已验证]` | `GridNeighborGenerator.java:33-49`、`ProfileMotionChecker.java:43-65` |
| 当前欧氏启发式可采纳且一致 | `[已验证]` | `GridSearchPlanner.java:337-345`、`PHASE3-DATASSTRUCTURES.md` §2.2 |
| `useOctile` 被忽略、默认 true 语义脱节，历史 4/120 次优 | `[已发现问题]` | `PlannerRequestBuilder.java:19`、`GridSearchPlanner.java:337-345`、`PHASE3-DATASSTRUCTURES.md` §2.5 |
| `Path` 不含时间/速度/朝向/运动状态，不足以表达时间轨迹 | `[已验证]` | `Path.java:19-25`、`PathSegment.java:8`、`MotionPrimitive.java:13-14` |
| 带时间轨迹在未跟踪的 trajectory 层，未接入规划链 | `[部分验证]` | `trajectory/TrajectoryPoint.java:7-12`、`TrajectoryGenerator.java:31-88`、`git status` |
| 动态变化下搜索态不可复用，仅路径前缀可复用 | `[已验证]` | `GridSearchPlanner.java:124-166`、`PathReplanner.java:53-103`、`PHASE4-REPLAN-BOUNDARY.md` |
| D* Lite/LPA* 增量收益未实现 | `[未验证]` | `PHASE3-REPLAN.md` §1、`PHASE4-REPLAN-BOUNDARY.md` §2 |
| 球体 CCD 默认接触策略漏检穿透 | `[已发现问题]` | `ContinuousCollisionDetector.java:195,236-242`、`PHASE3-CONTINUOUS.md` §5.3 |
