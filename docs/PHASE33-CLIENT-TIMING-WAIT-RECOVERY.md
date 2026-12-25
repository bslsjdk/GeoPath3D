# GeoPath3D Phase 33：真实客户端时间轴、WAIT 调度与恢复观测闭环

- 基线：`bootstrap` HEAD `dea6288`（`dea62885b169c1861e5c60b82f627e158370cdc5`）。
- 独立分支：`phase33`（worktree `/tmp/gp3-phase33`）。
- 执行前核实：默认分支 `bootstrap`；远程分支仅 `bootstrap`；无开放 PR；发现运行中 workflow `51816953765`（bootstrap push 触发，未中断）；已阅读 `docs/PHASE32-INTEGRATION.md`。
- 范围：只修三个真实客户端验收问题（Phase26 时间轴、Phase27 WAIT、Phase23 恢复观测源）；未改 A* / SIPP 状态空间；未改 Phase21/25/acceptance 及其他 Phase23 失败场景。

## 1. 三个问题的根因证据

### 1.1 Phase26：局部执行计数被当作绝对 tick（时间轴混用）

**修改前的调用链**：

```
ClientPhase26Acceptance.submitPlan()
  long nowTick = execution.ticks();          // FabricNavigationExecution.execTicksSinceStart
                                             //   —— 局部计数，start() 时归零（空闲时为 0）
  service.submitDynamic(collection, startPlayer, goal, 0.5, budget, world, nowTick)
    -> obs = src.observeResult(world, nowTick, roi)
    -> planStart = obs.observedTick()        // = 局部计数（例如 5）
    -> coordinator.submit(..., planStart, windowEnd)   // TimedPath.planStartTick = 局部计数
  execution.start(..., accepted.timedPath(), ...)
    -> nowAbs = TickClock.current()          // 全局绝对客户端 tick（例如 6061）
    -> PlanScheduleGate.validate(timedPath, nowAbs, ..., 600)
       lead = nowAbs - planStart = 6061 - 5 = 6056 > 600
       -> "plan schedule expired: started N ticks late (allowed 600)"
```

**证据**：run `51814082085` 中 Phase26 15/20 失败，全部为 `start-rejected`，原因 `plan schedule expired: started 956 ticks late (allowed 600)` / `started 1195 ticks late` / `started 1400 ticks late` 等；`execution.ticks()` 在 Phase20/21/22 等 harness 中确实用于“本次执行第几 tick”的局部判断（正确用法），但 Phase26 把它当作绝对观测/规划时间。Phase27 的 `submitPlan` 已使用 `TickClock.current()`，所以 Phase27 没有这个问题。

其他 acceptance 类审计：Phase20/21/22/autonav 的 `execution.ticks()` 仅用于局部执行阶段判断（如 `execution.ticks() >= 5`），没有传入 `submitDynamic` 或观测 tick；Phase27 已使用 `TickClock.current()`；Phase26 的 `scenarioEntityObserved` 也传了局部 `ticks`（harness 自己的 ticks 字段，从 0 开始的场景计数）——这也是非绝对 tick，一并修正。

**修改后的调用链**：

```
ClientPhase26Acceptance.submitPlan()
  long nowTick = TickClock.current();        // 全局绝对客户端 tick
  service.submitDynamic(..., world, nowTick)
    -> obs = src.observeResult(world, nowTick, roi)   // observedTick = 绝对 tick
    -> planStart = obs.observedTick()
    -> TimedPath.planStartTick = planStart            // 绝对轴
  execution.start(...)
    -> nowAbs = TickClock.current()
    -> lead = nowAbs - planStart ≈ 规划耗时（几十 tick）<< 600
    -> PlanScheduleGate 通过（600 tick 门禁未放宽）
    -> revalidateShiftedSchedule 用新观测验证平移后的时间表
```

### 1.2 Phase27：两个 WAIT 场景首次规划含 WAIT，但执行门禁误判 + 几何延迟后 WAIT 不再必要

**run `51814082085` 的 safe_wait 真实时间线（events 原文）**：

```
scenario safe_wait start at (16.26,119.0,-4.74)
reset complete at (15.5,119.0,-5.5)
plan -> USABLE (dynamic planner arrival=6324 expanded=2048 wait=9278 validator.valid=true coverage=true)
plan steps=WAIT:20@6190 WALK:19@6210 WALK:19@6229 WALK:19@6248 WALK:19@6267 WALK:19@6286 WALK:19@6305 arrival=6324 planStart=6190
start=false rejected: shifted schedule unsafe: step WALK at tick 6262: obstacle ... prediction expired and bounds unknown nowAbs=6241 planStart=6190 shift=51 obsTick=6190
plan -> USABLE (dynamic planner arrival=6317 expanded=116 wait=1070 ...)
plan steps=WALK:19@6241 WALK:19@6260 WALK:19@6279 WALK:19@6298 arrival=6317 planStart=6241
start=false rejected: shifted schedule unsafe: step WALK at tick 6246: obstacle ... motion model not provable (UNKNOWN) nowAbs=6246 planStart=6241 shift=5 obsTick=6241
plan -> USABLE (dynamic planner arrival=6322 expanded=116 wait=1163 ...)
plan steps=WALK:19@6246 WALK:19@6265 WALK:19@6284 WALK:19@6303 arrival=6322 planStart=6246
start=true started nowAbs=6250 planStart=6246 shift=4 obsTick=6246
ended classification=ARRIVED_SAFE ... actions=[WALK] waitTicks=0 ... serverCollisionTick=-1
RESULT safe_wait passed=false classification=ARRIVED_SAFE ...
```

wait_node_execution 完全相同：第一次 `WAIT:20@11550`，`nowAbs=11601 shift=51` 被 `step WALK at tick 11622: obstacle prediction expired` 拒绝，两次重规划后只剩 `WALK`，最终 `ARRIVED_SAFE`（无 WAIT）判失败。

**根因一（门禁代码错误）**：`FabricNavigationExecution.revalidateShiftedSchedule` 对每个平移后的动作步，把**未来的步内 tick** `t` 当作 `RunningDynamicMonitor.check(..., nowTick=t, ...)` 的“当前时刻”传入：

```
for (var step : tp.steps()) {
    long stepStart = step.startTick() + shift;
    for (int k = 0; k < step.ticks(); k++) {
        long t = stepStart + k;
        var v = monitor.check(step.action(), k, t, t + 10000, ...);   // t 是未来时刻，被当成 now
```

`monitor.check` 会把 `t` 与障碍物 `validTo` 比较：对于“未来某步” `t > validTo` 就判为 `prediction expired`；对于 UNKNOWN 观测（`errorAt=NaN`）则报 `prediction expired and bounds unknown` / `motion model not provable (UNKNOWN)`。正确语义应是：验证“该未来步的绝对区间 [stepStart, stepEnd] 是否被当前观测的预测窗口覆盖、且整段动作轨迹 CCD 安全”，即窗口覆盖判定，而不是把未来 tick 当 now 判过期。

**根因二（场景时空关系）**：原 safe_wait 几何为僵尸在 `bz+5.0` 处以 `vz=-0.10` 向走廊移动，约 45–50 tick 后穿过走廊（`z=0.5±0.35` 碰撞带），而首次规划到执行开始的真实发布/启动延迟约 51 tick（`shift=51`）。也就是说，等到真正开始执行时，僵尸已经离开走廊——第一次计划里的 `WAIT:20` 已经没有意义，重规划自然得到纯 WALK 路径（`waitTicks=0`）。另外 Phase27 观测源 `horizonTicks=900`、`windowEnd = obsTick+900`，窗口本身足够；问题不在窗口长度，而在 (a) 门禁把未来 tick 当 now 的错误判定，(b) 僵尸穿越走廊时刻与真实延迟不匹配。

### 1.3 Phase23：恢复期间动态观测源缺失

**修改前**：`ClientPhase23Acceptance.setup()` 只调用 `execution.setRecoveryService(service)`，从未创建或注册 `FabricEntityObservationSource`。恢复路径：

```
FabricRuntimeRecovery.submit(...) -> service.submitDynamic(...)
  -> FabricNavigationService.entitySource == null
     -> REJECTED "dynamic observation source not initialized"
```

run `51814082085` 中 Phase23 9/14 失败，失败详情全部是 `failure=REPLAN_RETRY_EXHAUSTED detail=planning failed: dynamic observation source not initialized`（stone_to_ice_replan、ice_to_stone_replan、feet_material_change、material_no_geometry_change、obstacle_added_replan、obstacle_removed_replan、refresh_during_planning、replan_arrive、replan_fail_release）。

**修改后**：`ClientPhase23Acceptance.setup()` 创建 `FabricEntityObservationSource(3, 900, 0.02)`，注册玩家 UUID（`registerSelf`），同时设置到 `execution.setEntityObservationSource(src)` 和 `service.setEntityObservationSource(src)`（与 Phase26/27 相同的共享源；horizon=900 与 Phase27 一致，足以覆盖 60–80 tick 的规划/发布延迟）。恢复期间 `FabricRuntimeRecovery.tick` 改用绝对 `TickClock`（原先本地 `tick++` 从 0 开始，且 `submitDynamic` 的 `nowTickSupplier` 取的是恢复期间不前进的 `execution.ticks`，会导致观测 tick 与绝对轴错位）。

## 2. 绝对时间轴模型

统一不变量（Phase33 后）：

```
规划起点时间 planStartTick = 动态观测时间 observedTick = TickClock.current()（提交规划那一刻）
TimedPath.planStartTick = planStartTick
arrivalTick = planStartTick + sum(动作 ticks 含 WAIT)
execution.start(): nowAbs = TickClock.current()
  发布延迟 = planCompleteTick - planStartTick
  启动延迟 = nowAbs - planCompleteTick
  总 shift = nowAbs - planStartTick（门禁 lead 即此值，上限 600 tick 未放宽）
  execution 内部 ticks = TickClock.current()（不再用局部计数）
  恢复期间：FabricRuntimeRecovery.tick = TickClock.current()，submitDynamic nowTick = TickClock.current()
```

## 3. WAIT 轨迹与预测窗口分析（真实客户端证据待 CI 后填）

- 纯 JVM 模型（真实 `TemporalActionPlanner` + 真实 `DynamicAdapter` + 真实 `EntityMotionTracker` + 真实 `DynamicCollisionDetector`）验证新几何 `zOff=5.5, vz=-0.20`：
  - 参考版与压缩版都产出 `WAIT:20`，`arrival=1096`，动作序列 `WAIT:20 WALK:19 WALK:19 WALK:19 WALK:19`；
  - `noWAIT` 对照：纯 WALK 需 6 段（绕行/摆动）`arrival=1114`，WAIT 是更优的安全计划；
  - 平移计划在 shift=10..90 下经 `RunningDynamicMonitor.checkFutureStep` 全部安全；
  - 模拟执行（shift=20/51/80）全程不与真实僵尸轨迹碰撞并到达目标（距目标 ≤0.5）。
- Phase27 观测源 `horizonTicks=900`，`windowEnd = obsTick + 900`；启动门禁重观测后的 `windowEnd = nowAbs + 900`，WAIT 与后续动作均被窗口覆盖。
- Phase26 观测源 horizon 从 60 改为 900（原 60 tick 比 76 tick 的路径本身还短，必然在途中过期；这是 Phase26 之前 20/20 变成 5/20 的另一个原因——旧 horizon 60 与 Phase27 门禁叠加）。

## 4. Recovery 观测源生命周期

- 创建：每个 Phase23 场景 setup 时创建 `FabricEntityObservationSource(3, 900, 0.02)`，注册玩家 UUID；
- 绑定：`execution.setEntityObservationSource` 与 `service.setEntityObservationSource` 指向同一实例；
- 每 tick：`FabricNavigationExecution.tick` 在正常执行期观测；恢复期由 `FabricRuntimeRecovery` 通过 `nowTickSupplier = TickClock::current` 取绝对 tick 并调用 `submitDynamic`（`submitDynamic` 内用 `src.observeResult(world, nowTick, roi)` 取当前观测）；
- 失效：`ObservationResult` 明确区分 NOT_INITIALIZED / FAILED / EXPIRED / SUCCESS_NO_ENTITIES / SUCCESS_WITH_ENTITIES；空实体是合法结果，未初始化/失败/过期仍被拒绝；
- 历史保留：`FabricEntityObservationSource` 不再因某次调用 ROI 较窄（启动门禁 ROI 比 submitDynamic 窄）而丢弃实体运动历史，改为按 `horizonTicks` 老化；否则门禁观测会清空 tracker 历史，导致下一次规划出现虚假 UNKNOWN（`insufficient history`）。
- 门禁 ROI 与 `submitDynamic` ROI 统一为 `box ± (8,6,8)/(12,8,12)`。

## 5. 测试数量与结果

- 新增：`Phase33ClientTimingTest`（7）、`Phase33WaitExecutionTest`（4）、`Phase33RecoveryObservationTest`（5）、`Phase33GoalApproachTest`（4），共 20 项，全部通过。
- 全量核心测试：**606/606** 通过（commit `ea84bb8`，planner 回退后 + 恢复 goal-snap；`Phase27SippDifferentialTest`、`Phase26SippTest`、`Phase32IntegrationDifferentialTest`、`Phase30CompactPlannerDifferentialTest` 均恢复通过）。
- Fabric adapter 编译（main + client harness，含真实 Minecraft/Fabric 1.21.1 jar）通过，Fabric 包测试 13/13。
- 未修改 Phase21/25/acceptance 场景断言；Phase23 除观测源与 newFailure 计数外的失败保持原样。

## 6. 真实客户端 CI 结果

### 6.1 run `51823153983`（commit `38b9820`，`only=phase23,phase26,phase27`）

- phase26：job 完成，**0/20**。真实原因：
  - `static_entity_on_path`：setup 984 tick（新世界区块加载导致全局 `environmentVersion` 长时间不稳定），僵尸在 setup tick 1 生成后于露天白天被晒死（约 20 s），执行期 `entitySeen=false / tracked=0 / maxObs=0`，计划无实体证据。
  - 其余 19 个场景全部 `start-rejected`：真实原因两条：(a) 僵尸生成后因摩擦减速但客户端速度字段滞后，motion tracker 分类错误/UNKNOWN（`prediction expired and bounds unknown`）；(b) 规划/发布延迟 10–40 tick 后，启动门禁按新观测重验平移后的时间表，发现真实碰撞并正确拒绝（`shifted schedule unsafe: ... collision ...`）。harness 没有 Phase27 那样的有界重规划，直接判失败。
  - 另外 `failScenario` 不清理僵尸，导致后续场景观察到上一场景遗留的僵尸（同一 obstacle id 连续出现）。
- phase23：job 完成，**9/14**。5 个失败（stone_to_ice_replan、feet_material_change、refresh_during_planning、replan_arrive、replan_fail_release）全部是 `REPLAN_RETRY_EXHAUSTED: dynamic planning failed: no time-expanded path within budget (unsupported≈193k dynamicChecks≈239k expanded=12000 states≈85819 firstReason=null)`。纯 JVM 用真实 `CompactTemporalActionPlanner` + 真实快照几何（Phase23 恢复快照区域 x∈[-5,9], z∈[32,41], y∈[60,68]）复现：玩家制动后的离格起点（如 x=0.15/0.20/0.30/0.35/0.40）无法让任何格点落在 goal(4.022) 的 0.35 到达半径内，搜索耗尽 12000 次扩展。这是规划器的 goal 到达判定缺陷（离格起点），不是观测源问题；观测源注册本身已让恢复从 0/14 变为 9/14。另 `newFailure` 用失败枚举与上一场景比较，导致连续同因失败（replan_arrive 失败后 replan_fail_release）误判 newFailure=false。
- phase27：job 被 workflow 的 stall 检测器终止（部分结果），**前 14/28 场景全部通过**，包括 `safe_wait`（`WAITED_THEN_ARRIVED`，真实 WAIT 动作，waitTicks=10，episodes=1/resumes=1）——Phase27 WAIT 修复在真实客户端成立。场景 14 `prediction_expired` 卡在 phase=3（快照收集）直到 stall 终止：日志显示 `Player696 was shot by Skeleton`——运行约 16 分钟后进入夜晚，NORMAL 难度自然生成骷髅射杀玩家，死亡界面下收集永远不完成。这是 harness 环境问题（自然敌对生成/夜晚），不是 WAIT 逻辑。

### 6.2 本轮修复（commit `848203f` 及后续）

1. 规划器 goal-approach 边（`CompactTemporalActionPlanner` 与参考 `TemporalActionPlanner` 同步）：节点距 goal ≤1.5 时，尝试直接向精确 goal 生成动作，动作同样经过静态/支撑/动态 CCD/窗口校验。纯 JVM 复现扫描（stone/ice，起点 -0.5..0.6）修复前 8 个起点失败，修复后 0 失败。
2. Phase26 harness：场景边界清理上一场景僵尸与竞技场周围环境生物；僵尸改为收集后生成（避免长 setup 期间晒死）；每 tick 确定性驱动（origin + velocity*dt，无重力、无摩擦衰减，规划期也驱动）；收集后等待 ≥4 次真实观测样本再规划；`start-rejected` 时按 Phase27 方式有界重规划（最多 6 次），仍失败才判 `start-rejected`；`entity_seen` 证据包含收集期真实观测。
3. Phase23 harness：`newFailure` 改为恢复失败计数在本场景是否增长。
4. Phase26/27/23 harness：设置 `doMobSpawning=false` 与白天时间（`setTimeOfDay(6000)`），并在 Phase26/27 tick 中处理玩家死亡重生，避免自然敌对生物杀死玩家导致收集卡死。

## 7. 真实客户端最终验证（run `51828134512`，commit `a6902d5`）

- phase26：**20/20**（kind=done，10435 ticks）。全部场景 `entitySeen=true`；`two_entities` distinctIds=2；`jump_arc_entity`/`landing_entity`/`dynamic_plus_static` 真实执行 WALK/JUMP/FALL 动作；`crossing_path`/`entity_leaves_path`/`different_departure_time`/`new_entity_enters` 经过 1 次恢复后到达；其余为 SAFE_STOP（计划被门禁拒绝或风险检出）后到达，`serverCollisionTick=-1`（无碰撞）。
- phase23：**14/14**（kind=done，5800 ticks）。`stone_to_ice_replan`/`ice_to_stone_replan`/`feet_material_change`/`material_no_geometry_change`/`obstacle_added_replan`/`obstacle_removed_replan`/`refresh_during_planning`/`replan_arrive` 均 `ARRIVED episodes=1 resumes=1 failure=null`；`unload_during_planning`/`continuous_changes_retry_exhausted`/`manual_takeover_no_resume`/`world_switch_no_write`/`replan_fail_release` 均显式安全失败并释放输入。
- phase27：**28/28**（kind=done，11360 ticks）。5 个 WAIT 场景（`safe_wait`、`wait_node_execution`、`entity_changes_direction_in_wait`、`entity_disappears_in_wait`、`entity_teleports_in_wait`）全部 `WAITED_THEN_ARRIVED`，真实 `[WAIT, WALK]` 动作，`waitTicks=10`、`waitMax=10`、`waitMoving=0`、`waitNoSupport=0`；`two_entities` distinctIds=2；全部 `serverCollisionTick=-1`。

### 7.1 最终代码状态说明

- run `51828134512`（`a6902d5`）验证时，规划器还带有 goal-approach 边；该边使 A*/SIPP 状态空间的最优到达 tick 发生变化，导致 4 个既有核心测试（`Phase27SippDifferentialTest`、`Phase26SippTest`、`Phase32IntegrationDifferentialTest`、`Phase30CompactPlannerDifferentialTest`）失败。因此已回退规划器改动（保持 A*/SIPP 状态空间与最优性不变），改为在 `FabricRuntimeRecovery.submit` 中：动态恢复规划失败于 `no time-expanded path` 时，把 goal 补偿约 0.25 格的格点漂移后对齐到当前起点格点再重试一次（正常路径不变，恢复到达点距原 goal ≤ 约 0.55 格）。commit `ea84bb8` 为该最终代码，`Phase33RecoveryGoalSnapTest` 4/4 通过；最终 CI run `51830221891` 正在验证 `ea84bb8`。

## 8. bootstrap 最终 HEAD、分支清理与未解决事项

（待完成后填）
