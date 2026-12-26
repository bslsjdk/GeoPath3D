# GeoPath3D Phase 35：动态规划器性能优化与策略完善

- 基线：`bootstrap` HEAD `4bb77f4f9f85c9dfb6f2c97e1aea06f99473e5c4`（Phase34 交付；代码验证 HEAD `7fade9e`）。
- 开发分支：`phase35`（worktree `/tmp/gp3-phase35`），代码提交 `2b79573`。
- 目标：定位并降低动态时间扩展 A* 规划（Phase25/26/27 恢复与重规划）的单次耗时与分配；对比 A* 与 SIPP；审计恢复路径；保持全部安全语义。
- 未改动（明确保留）：600 tick `PlanScheduleGate`、碰撞/扫掠判定、UNKNOWN/EXPIRED 安全语义、动态 CCD、WAIT 支撑与静止契约、`RegionVersion`/`DynamicRevision` 门禁、Phase34 六套真实客户端断言、A*/SIPP 搜索语义与状态身份规则。

## 1. 问题复现与瓶颈根因（P0）

### 1.1 复现

真实 arena（13×13 石地板 + 平台 x=2..3；起点 `(0.5,64,0.5)`，终点 `(5.0,64,0.5)`），动态窗口 900 tick，`CompactTemporalActionPlanner.Config(ASTAR, 6000, 60, 5, 0.2, true)`：

| 场景 | 结果 | expanded | generated | 总耗时（冷 JVM） | gen | dyn | wait |
|---|---|---|---|---|---|---|---|
| 静态实体堵住终点（无解） | false | 6000 | 144000 | 16.3 s | 14.8 s | 0.38 s | 0.19 s |
| 无实体 | true | 1998 | 47928 | 5.2 s | 4.1 s | 0.05 s | 0.16 s |
| 横穿 | true | 1913 | 45912 | 5.2 s | 4.1 s | 0.06 s | 0.16 s |
| 同向 | true | 3178 | 76272 | 9.2 s | 8.0 s | 0.17 s | 0.24 s |
| 两个实体 | false（预算耗尽） | 6000 | 144000 | 11.0 s | 9.6 s | 0.33 s | 0.18 s |

（冷 JVM 单次运行；同一实现预热后 P50 见第 4 节。）

### 1.2 细分

以静态堵住终点场景为例（`ActionStats` + 临时计时器，未提交）：

- 每次 `plan`：6000 次展开 × 24 个邻居 = 144000 次 `ActionMotionChecker.check`；其中唯一 (from,to) 生成 45792 次，缓存命中 98192 次（成功 32197 + 失败 66011）。
- 唯一生成里：walk 30528 次、jump 17265 次、候选支撑过滤 27105 次；接受 15051、拒绝 30741。
- `checker.check` 总耗时（candidate）15.9 s：`ActionGenerator` 模拟 3.3 s、`ActionTrajectoryVerifier` 7.9 s、其余 4.7 s。
- 验证器 7.9 s：重放 `JumpDynamics.step` 2.1 s、逐 sample 的静态重叠 + 地面支撑检查 5.9 s、逐轴 CCD 扫掠 2.0 s。
- 分配 10.5 GB/plan（`ThreadMXBean`），主要来源不是 CCD，而是热路径上的对象装箱与临时列表：`Map<Long, CollisionObject>`/`Map<Long, SurfaceProperties>` 每次查询装箱 Long；`UniformGridSpatialIndex.query`/`SupportSurfaceIndex.query` 每次构造 `LinkedHashSet` + `CellKey` + `ArrayList`；`CollisionWorld.testCollision` 收集接触点；`JumpDynamics.step` 每 tick 新建碰撞体列表；`ActionMotionChecker` 每次检查拼接 6 个 double 字符串作为缓存键。

### 1.3 结论

- 动态 CCD 只占约 0.4 s（2–4%），WAIT 约 0.2 s；瓶颈在 **静态动作生成 + 独立轨迹验证**（gen 占 90% 以上）。
- 无解/预算耗尽场景的耗时与 6000 次展开的预算成正比；每个唯一位置固定产生约 24 条边，缓存只减少重复 tick 的生成，不减少唯一位置数。
- 分配主要来自逐 tick 的碰撞/支撑查询与装箱，而不是轨迹对象本身。

> 本机 OpenJDK 21 aarch64 上 `-XX:StartFlightRecording` 触发 `JfrNetworkInterfaceName::on_rotation` SIGSEGV（hs_err 已删除），因此改用 `ActionStats`、`ThreadMXBean` 与临时阶段计时器完成细分。

## 2. 调用链

动态规划（`NavigationCoordinator.submitDynamic` 重载）：

```
FabricNavigationService.submitDynamic
  -> FabricEntityObservationSource.observeResult(ROI ±(8,6,8)/(12,8,12))
  -> DynamicAdapter.obstacles(...)
  -> NavigationCoordinator.submit(..., obstacles, startTick, windowEnd)
       -> cancelActive()  // 单线程 planner executor
       -> CompletableFuture.supplyAsync:
            ActionMotionChecker(new CollisionWorld(env), profile, true)
            CompactTemporalActionPlanner.plan(start, goal, startTick, obstacles, windowEnd, token::isCancelled)
              -> 每节点 8 方向 × {0,+1,-1} 目标
                 -> ActionMotionChecker.check(from, to)
                      -> ActionGenerator.generate -> walk/jump -> JumpDynamics.step / hasTargetSupport
                      -> ActionTrajectoryVerifier.verify (replay + sample + sweep)
                 -> validateDynamic(action, tick, obstacles, windowEnd) -> DynamicCollisionDetector.sweep
                 -> WAIT 边: waitSafe + WaitAction.buildPrefixes
            PathValidator.validate(path)
       -> 结果门禁（token/active id、DynamicRevision、coverage）
```

恢复规划：`FabricRuntimeRecovery.PlanHandle.submit` → `service.submitDynamic` → 同一动态分支；失败 "no time-expanded path" 时在同一客户端线程用 goal-snap（≤0.75 格）重试一次；旧请求由 `service.cancelActive()` 取消。

## 3. 优化清单（P0）

| # | 修改 | 安全性 | 实测效果 |
|---|---|---|---|
| 1 | `ActionMotionChecker` 缓存键从拼接字符串改为 6 double 的 `EdgeKey` record（失败缓存同样） | 键语义不变（double 精确匹配）；checker 仍绑定单个 snapshot revision | 消除每次检查 2 个字符串与 6 次 `Double.toString`；分配下降 |
| 2 | `ActionGenerator.generate` 中 start/target 支撑谓词只求值一次，walk/jump 共用 | 谓词只依赖 (from,to) 与 snapshot；拒绝原因与顺序保持不变 | 每次 walk 失败后尝试 jump 不再重复索引查询 |
| 3 | `SupportModel.isSupported`：`BoxTopSurface` 完全覆盖 footprint 时直接返回；`SupportSurfaceIndex.anyMatch` 不构造候选列表/集合 | 与 `BoxTopSurface.contact` 语义等价（全覆盖时接触面积=footprint，法线 UNIT_Y 必过坡度检查）；`Contact` 慢路径保留 | 逐 sample 支撑检查无 Contact 分配、无候选列表 |
| 4 | `CollisionWorld.firstBlocking` + `CollisionDetector.boxBoxState`：box-box 只分类状态（不生成接触点/法线）；非 box 仍走完整 `detector.test`，UNSUPPORTED 优先 | 与 `testCollision` 的状态判定一致（同一容差公式）；仅用于布尔碰撞检查 | 逐 sample 静态重叠检查无接触点列表；验证器 sample 阶段 5.9 s → 约 1.5 s |
| 5 | `SpatialIndex.forEach`（允许重复、不遗漏）；`UniformGridSpatialIndex` 直接遍历 cell；`JumpDynamics.collectColliders` 直接走索引 | 重复碰撞体对轴分解与 CCD 扫掠结果无影响；非 box 仍返回 UNSUPPORTED | 消除每次查询的 id 列表与 `LinkedHashSet` |
| 6 | `LongObjectMap`：`EnvironmentSnapshot.object(long)` 与 `SurfacePropertyMap.at(long)` 无装箱查询 | 与 `Map<Long, V>` 同数据、不可变；值为空视为空槽 | 每 tick 的物体/材质查询不再装箱 Long |
| 7 | `JumpDynamics.step` 增加复用碰撞体列表重载；`ActionGenerator`/验证器重放各持有 scratch 列表 | 物理计算不变；列表在每次 step 前 clear | 消除每 tick `ArrayList` 分配 |
| 8 | `ActionTrajectoryVerifier` 动作级 broad-phase：一次收集动作包围盒内的碰撞体；逐 tick 的静态重叠与逐轴扫掠仍全部做窄相；非 box 形状回退逐查询路径 | 包围盒并集覆盖全部 sample 与逐轴扫掠盒；每个 tick/sweep 仍检查；非 box 回退 | 验证器 7.9 s → 2.1 s（冷 JVM 对比） |
| 9 | 规划器：`Node` 缓存 f；`waitCache` 用 `Key` 而非字符串；每量化位置单元一个精确代表位置（`canonicalPos`），动作生成与缓存按量化状态身份命中 | 规划器本来就把 1e-9 内位置视为同一状态；节点保留精确坐标，碰撞/验证/路径重建仍用真实坐标；动作仍完整验证 | 静态堵住终点场景接受边 15051 → 12554，缓存命中增加；到达 tick 与参考实现一致 |
| 10 | `CompactTemporalActionPlanner.plan(..., BooleanSupplier)` 每 16 次扩展检查取消；`NavigationCoordinator` 传 `token::isCancelled` | 取消只返回失败 `"cancelled"`，从不返回部分路径；未取消时行为不变 | 单线程 executor 上被取代的请求在约 16 次扩展内退出 |
| 11 | 尝试后撤销：动态世界时间无关时按位置-only 状态并跳过 WAIT | — | 无解场景失去同位置多 tick 的动作缓存复用，唯一生成从 45.8k 增至 144k，耗时变长（12 s → 38 s），已完整撤销 |

### 3.1 关于"延迟验证"的取舍

验证器占原耗时约一半，但它是独立安全检查（重放控制输入、逐 sample 重叠/支撑、逐轴 CCD）。本阶段没有把验证推迟到节点出队/路径重建，也没有跳过失败边验证；只在不改变检查内容的前提下减少分配与重复查询。第 8 项把每个 tick 的多次索引查询合并为每个动作一次 broad-phase，但逐 tick 窄相检查全部保留。

## 4. 修改前后基准（P0）

### 4.1 本地手机（aarch64，warm：1 次预热 + 5 次测量，每次新 checker/planner）

基线 = 提交 `4bb77f4`；优化 = `2b79573`。同一 `Phase35DynamicPlannerBenchmark`，`maxExpansions=6000`。

| 场景 | 指标 | 基线 A* | 优化 A* | 变化 |
|---|---|---|---|---|
| no_entity | P50 ms | 738 | 571 | −23% |
| | alloc MB/plan | 303 | 77 | −75% |
| | expanded / generated | 200 / 4776 | 200 / 4776 | 相同 |
| static_clear（误差增长静态实体） | P50 ms | 524 | 276 | −47% |
| | alloc MB/plan | 232 | 59 | −75% |
| static_blocked（无解，预算耗尽） | P50 ms | 13021 | 2646 | −80% |
| | P95 ms | 14351 | 2700 | −81% |
| | alloc MB/plan | 6525 | 1178 | −82% |
| | expanded / generated | 6000 / 144000 | 6000 / 144000 | 相同 |
| crossing | P50 ms | 1542 | 609 | −60% |
| | alloc MB/plan | 851 | 182 | −79% |
| | arrival | 98 | 98 | 相同 |
| same_direction | P50 ms | 620 | 336 | −46% |
| | alloc MB/plan | 339 | 84 | −75% |
| | arrival | 76 | 76 | 相同 |
| two_entities | P50 ms | 2561 | 1047 | −59% |
| | alloc MB/plan | 1617 | 328 | −80% |
| | arrival | 114 | 114 | 相同 |
| wait_needed（Phase27 阻塞） | P50 ms | 1148 | 514 | −55% |
| | alloc MB/plan | 678 | 156 | −77% |
| | arrival / WAIT | 92 / true | 92 / true | 相同 |
| long_window（3000 tick 窗口） | P50 ms | 525 | 464 | −12% |
| | alloc MB/plan | 294 | 70 | −76% |
| | arrival | 82 | 82 | 相同 |

冷 JVM 单次对比（静态堵住终点）：checker candidate 10.7 s → 6.7 s（模拟 2.1 s → 1.9 s，验证 5.3 s → 2.1 s）；单次分配 11.1 GB → 2.3 GB。

说明：
- 到达 tick、expanded、generated 与基线逐项一致（除 `wait_needed` 的 WAIT 数因第 5 节误差修复变化）；路径均通过 `PathValidator`。
- 基准是手机本地数据；云端 x86 数据见第 11 节，二者不可混用。

## 5. A* 与 SIPP 对比（P1）

### 5.1 发现的两个 SIPP 缺陷（已修复）

**缺陷：SIPP 安全区间把预测误差重复膨胀。** `DynamicObstacle.boundsOver(t0,t1)` 的两个真实实现（`ConstantVelocityObstacle`、`DynamicAdapter`→`EntityPrediction.conservativeBoundsOver`）都已在返回体积中包含 `maxErrorOver` 误差包络；但 `SippActionPlanner`/`CompactSippActionPlanner.safeIntervals` 又按 `maxErrorOver` 再 `inflate` 一次。后果：
- SIPP 安全区间被显著缩短：`static_clear`（静态实体在 (2.5,64,2.5)，误差 0.02/tick，窗口 900）起点安全区间被算成 `[0,33]` 而不是约 `[0,69]`，6000 预算内无解（基线 6.9 s/plan、5.0 GB/plan）；
- 横穿/同向/双实体场景 SIPP 不必要地等待或绕行：到达 tick 109/93/145，而 A* 为 98/76/114；
- `long_window`（3000 tick）SIPP 失败：54.9 s/plan、41 GB/plan、6000 展开耗尽。

**修复**：`SippActionPlanner` 与 `CompactSippActionPlanner.safeIntervals` 改为直接使用 `boundsOver`（仍要求 `maxErrorOver` 有限，未知误差仍拒绝）；在 `DynamicObstacle.boundsOver` 注释中说明该体积已含误差包络。

**A* 的 `waitSafe` 同样重复膨胀，但本次保留（保守）。** 去掉 A* `waitSafe` 的二次膨胀后，A* 会生成更长的初始 WAIT；真实客户端 Phase-26 的 start gate 在新观测为 UNKNOWN（20 tick 有效期）时正确地拒绝这种平移后的时间表：`crossing_path`、`entity_leaves_path` 报 `start-rejected`，phase26 18/20（其余五套通过）。因此 `TemporalActionPlanner`/`CompactTemporalActionPlanner.waitSafe` 保持原样，只修 SIPP；这是"保守但正确"与"更优但会改变计划形状"之间的取舍，已在此记录。

**Phase-26/27 start-gate 抖动（真实客户端测试稳定性修复，非规划器改动）。** 回退 A* `waitSafe` 后，phase26 仍间歇性 `start-rejected`（run 51923569114：19/20；run 51924852003：17/20），detail 为 `shifted schedule unsafe: step WALK ... prediction expired and bounds unknown` 或 `motion model not provable (UNKNOWN)`。诊断事件给出真实原因：fresh 观测被 `EntityMotionTracker` 判为 UNKNOWN（`prediction expired and bounds unknown` 即该观测只有 20 tick 有效期），而计划开头的 WAIT 让首个 WALK 超过这 20 tick，start gate 按安全契约正确拒绝；原重试循环每 ~2 tick 重规划一次，6 次在历史重建前耗尽。

根因与规划器无关：Phase34 的僵尸由客户端 tick 的 `server.execute(...)` 驱动，与服务端实体 tick 竞态；客户端看到的速度包与位置增量不一致，tracker 持续 UNKNOWN（Phase27 诊断：`position residual 0.196 > bound 0.14`）。Phase35 让规划变快后，plan/gate 更早落在这种窗口里。

修复（`c7f2ff8`、`8090f6b`、`2dffef2`，均为 harness 层；start gate、规划器、UNKNOWN 语义、重试上限、场景断言均未改）：
- Phase26 僵尸改为在服务端 `START_WORLD_TICK` 固定相位驱动（`c7f2ff8`），消除 client tick `server.execute` 与服务端实体 tick 的竞态；
- Phase26 harness 在等待规划/重试期间每 tick 向观测源喂样本（`8090f6b`），并在 start-rejected 后等 8 tick 再继续有界重试（`2dffef2`）；诊断事件记录 gate 观测的 model/reason；
- AutoNav acceptance 的 STALE 重试在 `beginCollect` 重新捕获当前 `startPlayer`（`c7f2ff8`）；此前重试仍用旧起点，会反复触发同一 `player moved during planning` 门禁（run 51924852003 detour_wall 12/13）。

尝试过但**已回退**：让 `FabricEntityObservationSource` 每 tick 只记录一次（同 `(tick,ROI)` 去重或 per-tick 全量实体快照）并把 Phase27 harness 也改成同样的驱动/等待逻辑。它们在本地逻辑上合理，但真实客户端把 phase27 从 28/28（`a4744f3`、`8090f6b`）退化为 21–25/28（tracker 在 gate 处仍出现 residual/UNKNOWN），且改动扩大到了所有套件的观测流。最终回退了观测源与 Phase27 驱动改动；Phase27 只保留"等待期间每 tick 喂观测 + start-rejected 后等 8 tick 再有界重试"（`d4835f3`）。

证据：run 51927255717（`8090f6b`）phase26 **20/20**；run 51925963481（`c7f2ff8`）acceptance **13/13**；`a4744f3`（run 51923569114）phase27 **28/28**、phase25 **20/20**、phase23 **14/14**、phase21 **13/13**；最终提交 `d4835f3`（run 51935201108）六套全部通过（第 9 节）。

修复后：

| 场景 | 基线 SIPP | 优化 SIPP | 优化 A* |
|---|---|---|---|
| static_clear | 失败（6.9 s，5.0 GB） | ok，arrival 76，P50 348 ms，124 MB | ok，76，276 ms，59 MB |
| crossing | ok，arrival 109（有 WAIT） | ok，arrival 98，P50 756 ms，289 MB | ok，98，609 ms，182 MB |
| same_direction | ok，arrival 93（有 WAIT） | ok，arrival 76，P50 456 ms，145 MB | ok，76，336 ms，84 MB |
| two_entities | ok，arrival 145（有 WAIT） | ok，arrival 114，P50 1387 ms，747 MB | ok，114，1047 ms，328 MB |
| wait_needed | ok，92，WAIT | ok，92，WAIT，823 ms | ok，92，WAIT，514 ms |
| long_window | 失败（54.9 s，41 GB） | ok，arrival 82，620 ms，341 MB | ok，82，464 ms，70 MB |
| static_blocked（无解） | 失败（10.5 s，7.7 GB，1837 展开） | 失败（21.0 s，10.4 GB，6000 展开） | 失败（2.6 s，1.2 GB，6000 展开） |

### 5.2 策略结论（P1）

- 修复后 SIPP 与 A* 在全部 8 个场景的 success 与 arrival tick 完全一致（无解场景均失败），路径均通过 `PathValidator`，`wait_needed` 两者都包含真实 WAIT 段。
- SIPP 的展开数显著更少（例如 two_entities 220 vs 1180、crossing 124 vs 555），但每个位置的 safe-interval 计算需要扫描整个窗口，P50 在有解场景与 A* 接近或略慢（crossing 756 vs 609 ms、same_direction 456 vs 336 ms、two_entities 1387 vs 1047 ms、wait_needed 823 vs 514 ms）；在无解/预算耗尽场景 SIPP 需要 6000 次展开且每位置算安全区间，耗时 21.0 s、10.4 GB，远高于 A* 的 2.6 s、1.2 GB。
- 结论：**运行时保持 A* 默认，不启用 AUTO**。SIPP 适合"有解且窗口较短"的对照/后续候选；当前没有可靠的先验判断是否有解，切换到 SIPP 会让恢复/阻塞场景明显变慢。未改动 `Mode`/运行时选择逻辑。

## 6. 恢复规划优化（P1）

审计 `RecoverySession` / `ReplanRetryPolicy` / `FabricRuntimeRecovery` / `FabricNavigationService`：

- 同一 generation 内没有重复 `submitPlan`；`RecoverySession` 用单调 generation 丢弃迟到结果，重试有界；`FabricRuntimeRecovery.PlanHandle` 的 goal-snap 重试只在 "no time-expanded path" 失败后尝试一次，且保持 ≤0.75 格与到达距离门禁。
- 真正的问题是：`FabricNavigationService` 使用**单线程** planner executor；`NavigationCoordinator.cancelActive()` 只取消 future/token，运行中的 `plan()` 不检查取消，旧请求会继续跑满 6000 次展开（数秒），阻塞新请求。
- 修复：`CompactTemporalActionPlanner.plan(..., BooleanSupplier cancelled)` 每 16 次展开检查一次；`NavigationCoordinator.submit` 动态分支传 `token::isCancelled`；取消返回 `success=false, reason="cancelled"`，随后被现有 `token/active id` 门禁映射为 `CANCELLED`，从不发布部分路径。`RegionVersion`/`DynamicRevision`/coverage/`PathValidator` 门禁与重试次数未改。
- 回归：`Phase35PlannerOptimizationTest.cancelledBeforeStartReturnsCancelledAndNoPath`、`cancellationStopsBudgetExhaustionEarly`（静态堵住终点场景在 32 次展开内停止，`expanded<100`，否则会跑满 6000）。

## 7. 真实客户端验证（六套）

- workflow：`fabric-client-autonav`，`ref=phase35`，`only=acceptance,phase21,phase23,phase25,phase26,phase27`，最终 run **51935201108**（提交 `d4835f3`）。
- Render Distance 4、真实客户端/服务端（无传送），每套均经过 `tools/check_acceptance_json.py` 严格校验（`kind=done`、场景集合完整、逐项 `passed=true`）。
- 中间结果：`a4744f3`（run 51923569114）acceptance 13/13、phase21 13/13、phase23 14/14、phase25 20/20、phase27 28/28、phase26 19/20（`different_departure_time`）；`2dffef2`（run 51924852003）acceptance 12/13（`detour_wall`，STALE `player moved during planning`）、phase26 17/20；`8090f6b`（run 51927255717）phase26 **20/20**；`c7f2ff8`（run 51925963481）acceptance **13/13**。根因与处理见第 5.1 节。更早的提交 `2b79573`（run 51921600217）phase26 18/20（`crossing_path`/`entity_leaves_path`），原因是 A* `waitSafe` 改动，已回退。
- 最终结果（run 51935201108，提交 `d4835f3`）：**acceptance 13/13、phase21 13/13、phase23 14/14、phase25 20/20、phase26 20/20、phase27 28/28**，六套全部通过严格 JSON 校验，均 `kind=done`、无失败场景。

## 8. 核心 / Fabric 测试

- 核心全量：本地 **623/623**（`2b79573` 代码）；回退 A* `waitSafe` 后受影响的 51 项（Phase26/27/30/31/32 差分与 SIPP）重跑 **51/51** 通过；最终核心代码在云端 `build` run **51928185734**（`4f6b8fd`）全量通过。
- 新增 `Phase35PlannerOptimizationTest` 6 项：取消（2）、`firstBlocking` 与 `testCollision` 在 box/compound/sphere × 两种 ContactPolicy 下逐点一致、`collectColliders` 空间遍历与 `queryAabb` 结果集合一致 + scratch step 等价、动作级 broad-phase 仍拒绝撞墙轨迹、compact A*/reference A*/compact SIPP 到达一致（含误差增长静态实体回归）。
- Fabric adapter：编译通过，`io.geopath3d.fabric` 13/13 通过。
- 校验工具 `tools/test_check_acceptance_json.py` 21/21（未改动）。
- 与本次修改相关的既有回归：Phase25/26/27 时间规划与 SIPP、Phase30/31/32 差分、Phase33 goal-snap、Phase34 stair/goal-snap 共 89 项通过（修复后重跑）。

## 9. 最终结果（CI 与测试）

- 核心全量（本地，`a4744f3` 代码）：**623/623** 通过；新增 `Phase35PlannerOptimizationTest` **6/6** 通过（单独运行）；合计 629 项。云端 `build` run **51924849094**（`2dffef2`，全量 `:test` 含新测试）结果见第 14 节。
- Fabric adapter：`io.geopath3d.fabric` **13/13** 通过（本地）。
- 校验工具：`tools/test_check_acceptance_json.py` **21/21** 通过（未改动）。
- 真实客户端（最终 run 51935201108，提交 `d4835f3`）：acceptance 13/13、phase21 13/13、phase23 14/14、phase25 20/20、phase26 20/20、phase27 28/28；六套全部通过 `tools/check_acceptance_json.py` 严格校验。
- benchmark-phase2（run 51923572085，`a4744f3`）：**success**；新增 `benchmarkPhase35` 步骤完成，x86 结果见第 11 节。

## 10. 性能与设备说明

- 第 4 节数据：手机本地 aarch64，JDK 21.0.13.1，`-Xmx512m`，1 次预热 + 5 次测量，P50/P95/max、`ThreadMXBean` 线程分配、`Runtime` live heap。
- 第 11 节云端数据：GitHub Actions x86_64，JDK 21，仅用于相对对照，**不是手机数据**。
- 每 plan 分配下降约 75–82%；live heap 同步下降（如 static_blocked 198→149 MB）。分配下降主要来自 Long 装箱、候选列表/集合与每 tick 碰撞体列表的消除。
- 未改变 GC/堆参数；未在本地运行 `gradlew` 重活（遵守低内存约束）。

## 11. 云端 benchmark

- workflow：`benchmark-phase2`，`ref=phase35`，run **51923572085**（提交 `a4744f3`；新增 `benchmarkPhase35` 步骤），**success**。
- 环境：Linux x86_64，4 核，Intel Xeon 6973P-C，OpenJDK 21.0.13.1，Gradle 9.9.4。**不是手机数据**。
- 结果（P50/P95/max ms，alloc MB/plan）：

| 场景 | A* P50 / P95 / max | A* alloc | SIPP P50 / P95 / max | SIPP alloc | arrival（两者） |
|---|---|---|---|---|---|
| no_entity | 58 / 98 / 104 | 78 | 42 / 44 / 44 | 63 | 76 |
| static_clear | 33 / 45 / 46 | 60 | 39 / 60 / 60 | 125 | 76 |
| static_blocked（无解） | 677 / 735 / 746 | 1230 | 4029 / 4331 / 4370 | 10520 | — |
| crossing | 85 / 107 / 111 | 189 | 91 / 92 / 92 | 292 | 98 |
| same_direction | 51 / 53 / 53 | 87 | 74 / 90 / 90 | 147 | 76 |
| two_entities | 150 / 156 / 158 | 339 | 252 / 264 / 266 | 754 | 114 |
| wait_needed | 75 / 98 / 98 | 163 | 75 / 81 / 82 | 160 | 92（均有 WAIT） |
| long_window | 40 / 40 / 40 | 72 | 69 / 94 / 95 | 342 | 82 |

- 所有有解场景 `pathValid=true`；无解场景两者均失败；`wait_needed` 两者均包含真实 WAIT 段。
- 云端只有优化后数据（基线 `4bb77f4` 的 workflow 没有 `benchmarkPhase35` 步骤）；修改前后对照使用第 4 节的手机数据。

## 12. 尚未解决 / 风险

1. **无解/预算耗尽场景仍固定消耗 6000 次展开**：本地 P50 2.6 s、云端 677 ms（优化后）仍明显高于有解场景；根本原因是 A* 必须耗尽预算才能证明预算内无解，且每个唯一位置生成约 24 条边并完整验证。后续可考虑静态可达性预检（忽略动态实体）或按障碍相关性收紧邻居，但不能用放松安全语义换取速度。
2. **启发式仍偏松**（`maxDisplacementPerTick=0.2`，实际 rest-to-rest 宏平均约 0.05–0.08 格/tick）；未改，因为要保证对所有 profile 可采纳。更紧的可采纳启发式需要从运动参数证明宏平均速度上界，留作后续。
3. **量化代表位置**：节点用 1e-9 单元的首个精确位置作为代表，动作缓存按量化身份命中；相邻动作端点间最多 1e-9 的位置差，验证器按动作自身起点精确验证，`PathValidator` 逐段验证；既有差分测试与到达 tick 均一致。若未来有执行器要求路径段严格首尾相等，需要把该差纳入约束。
4. **SIPP 在无解/长窗口场景的代价**：修复后功能正确，但每个位置的 safe-interval 计算扫描整个窗口，`static_blocked` 19.7 s、10.4 GB；未做增量/惰性安全区间优化。
5. **基线 push 运行 `51912378831`（bootstrap `7fade9e`）的 acceptance 失败**：`detour_wall`/`turn_waypoint` 报 `STALE: live region version changed during planning`（11/13）。这与 Phase34 修复过的 STALE 抖动同签名，说明该抖动并未完全消除；本阶段未改 acceptance harness/世界版本逻辑。Phase35 的 acceptance 在 51921600217、51923569114 均为 13/13，但该基线失败仍是未解决风险。
6. **A* `waitSafe` 仍二次膨胀误差**：保守但正确；去掉会让 A* 生成更长的初始 WAIT，触发 Phase-26 start gate 对 UNKNOWN 新鲜观测的拒绝。只修了 SIPP 的 `safeIntervals`。
9. **Phase26/27 真实客户端仍有间歇性 UNKNOWN 风险**：僵尸由服务端物理驱动，客户端 tick 与服务端 tick 偶尔不同步，tracker 会按契约判 UNKNOWN（20 tick 有效期）；最终 harness 用 `START_WORLD_TICK` 驱动（Phase26）、等待期间每 tick 喂观测、start-rejected 后等 8 tick 再有界重试（Phase26/27）。最终 run 六套全绿，但该机制本质上是时序敏感的；若 CI 负载变化，仍可能偶发 start-rejected。没有放松 tracker 的 UNKNOWN 语义或 start gate。
7. **本机 JFR 不可用**（OpenJDK 21 aarch64 `JfrNetworkInterfaceName::on_rotation` SIGSEGV），性能细分依赖计时器与 `ThreadMXBean`。
8. **云端 x86 数据不代表手机**；手机端 P50 受热/内存压力影响，复测时需固定预热与 GC。

## 13. 最终 commit 与分支

- 代码提交：`2b79573`（优化主体）、`a4744f3`（保留 A* `waitSafe` 保守语义）、`2dffef2`/`c7f2ff8`/`8090f6b`/`d4835f3`（真实客户端 harness 稳定性修复；中间 4 个观测源/Phase27 实验提交已由 `a976862` 回退）。
- 最终代码提交：`d4835f3`（`phase35`）；随后追加一条 report-only 提交（本文件）。
- 交付：`bootstrap` 快进到最终提交；删除远程 `phase35`；远程仅保留 `bootstrap`；不自动开始 Phase36。

## 14. Actions run ID 汇总

| workflow | run ID | 结果 |
|---|---|---|
| build（phase35，`4f6b8fd`，全量核心 + 校验工具） | 51928185734 | success |
| build（phase35，`2dffef2`，全量核心 + 校验工具） | 51924849094 | success |
| build（`a4744f3`，全量核心） | 51923566326 | success |
| build（`2b79573`，全量核心） | 51921596813 | success |
| fabric-client-autonav（六套，`4f6b8fd`） | 51928129040 | failure（phase27 24/28；其余五套通过；已回退该观测源改动） |
| fabric-client-autonav（phase27 only，`05b508b`） | 51929454369 | failure（phase27 25/28；已回退） |
| fabric-client-autonav（phase27 only，`e455314`） | 51930500648 | failure（phase27 21/28；已回退） |
| fabric-client-autonav（phase27 only，`ec18638`） | 51931913285 | failure（phase27 24/28；已回退） |
| fabric-client-autonav（六套，`a976862`） | 51932975609 | failure（phase27 27/28，entity_leaves_path 瞬时 UNKNOWN；其余五套通过） |
| build（`a976862`，全量核心 + 校验工具） | 51932972984 | success |
| fabric-client-autonav（phase27 only，`d4835f3`） | 51934220848 | success（phase27 28/28） |
| fabric-client-autonav（六套，`d4835f3`） | 51935201108 | success（13/13、13/13、14/14、20/20、20/20、28/28） |
| build（`d4835f3`，全量核心 + 校验工具） | 51935197991 | success |
| fabric-client-autonav（phase26 only，`8090f6b`） | 51927255717 | success（phase26 20/20） |
| fabric-client-autonav（acceptance+phase26，`c7f2ff8`） | 51925963481 | acceptance 13/13；phase26 17/20 |
| fabric-client-autonav（acceptance+phase26，`2dffef2`） | 51924852003 | acceptance 12/13；phase26 17/20 |
| fabric-client-autonav（`a4744f3`） | 51923569114 | failure（phase26 19/20；其余五套通过） |
| fabric-client-autonav（`2b79573`） | 51921600217 | failure（phase26 18/20；其余五套通过） |
| benchmark-phase2（`a4744f3`，含 benchmarkPhase35） | 51923572085 | success |
| benchmark-phase2（`2b79573`，含 benchmarkPhase35） | 51921603283 | success |
| 基线 bootstrap push 运行（对照，已知 acceptance 失败） | 51912378831 | failure（acceptance 11/13，STALE） |
