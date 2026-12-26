# GeoPath3D Phase 34：真实客户端验收清零、动态实体观测修复与 CI 可信度建设

- 基线：`bootstrap` HEAD `c377bb205768027171c68b70a269b8a6bf3342e7`（Phase33 交付）。
- 开发分支：`phase34`（worktree `/tmp/gp3-phase34`），最终快进合并到 `bootstrap`。
- 目标：Minecraft 1.21.1 Fabric 真实客户端验收清零 + CI 不再把 `passed=false` 报告为 success。
- 未改动：600 tick `PlanScheduleGate`、碰撞判定、UNKNOWN/观测失败语义、A*/SIPP 状态空间、既有安全断言。

## 1. 初始失败场景与真实日志

基线 run `51846126813`（bootstrap `c377bb2` 的 push 全量），各 job 均 success，但 JSON 实际结果：

| 套件 | 结果 | 失败场景 | 真实 detail |
|---|---|---|---|
| acceptance | 10/13 | detour_wall | `state=ARRIVED moved=4.089 pathLen=4.089 straight=4.0 waypoints=2 wallPlaced=true` |
| | | turn_waypoint | `state=ARRIVED pathLen=4.089 waypoints=2 yawChange=0.0` |
| | | deviation | `state=FAILED note=action trajectory deviation=1.6` |
| phase21 | 11/13 | stairs_up | `state=ARRIVED kinds=[JUMP, STEP_UP, WALK] jumpPressTicks=2` |
| | | stairs_down | `state=ARRIVED kinds=[FALL] jumpPressTicks=0` |
| phase25 | 0/20 | 全部 | `state=ARRIVED episodes=0 resumes=0 obs=0 maxObs=0 entityRev=1 dynRev=1` |

事件证据（acceptance）：`plan -> STALE (live region version changed during planning)` 后紧跟 `plan -> USABLE ... path waypoints=2`、`goal=(centerX, centerY, centerZ+4)`——规划目标被换成了另一个候选点。phase21 stairs_up 同样 `plan -> STALE` 后 `planned kinds=[WALK] goal=(-0.5,96.0,-3.41)`。

## 2. 每项缺陷根因与调用链

### 2.1 CI 把失败场景报告为 success（P0）

旧 workflow 只检查：Gradle 进程退出、JSON 文件存在、`cat` 成功。`phase25`/`phase27`/`phase26` 的 stall 检测杀死客户端后仍继续 `cat` 并成功退出。JSON 里的 `passed:false` 与 `kind:"partial"` 从未被检查。

**修复**：
- 新增 `tools/check_acceptance_json.py`（仅标准库）：JSON 可解析、`kind=="done"`（`partial` 不算完成）、`completed==total==len(results)`（存在时）、`results` 非空且每项为对象、`scenario` 非空唯一、`passed` 必须是布尔 `true`、场景集合与预期完全一致（缺/多/重复均失败）、文件缺失/损坏/非对象均失败；退出码 0/1/2。
- 预期场景集合内置 `acceptance/phase21/phase23/phase25/phase26/phase27`，也可 `--expected a,b,c` 覆盖（可复用）。
- 接入 `fabric-client-autonav.yml` 的 `acceptance`、`phase21`、`phase23`、`phase25`、`phase26`、`phase27` job（新增 “Validate … scenario results (PHASE-34)” 步骤）；`build.yml` 的 plan job 运行 `tools/test_check_acceptance_json.py`。
- `phase25`/`phase26`/`phase27` 的 stall/超时终止改为 `exit 1`（artifact 仍 `if: always()` 上传，失败可见）。
- 证据：run `51900413276` phase21 12/13 时新步骤输出 `[acceptance-json] FAIL phase21: 12/13 passed`，job 被正确判 failure（旧 workflow 会 success）。

### 2.2 Phase25 动态实体观测完全失效（P0）

调用链：`ClientPhase25Acceptance.setup()` → `FabricEntityObservationSource(3,60,0.02)` → `execution.setEntityObservationSource(src)`；`buildScenario` 在 server 线程 `spawnZombie`；每 tick `execution.tick()` 调用 `entitySource.observeResult(world, ticks, roi)` 并驱动 `RunningDynamicMonitor`。

**根因**：`ClientPhase20Acceptance.buildArena` 设置 `server.setDifficulty(PEACEFUL)`，Phase25 从未改回 NORMAL。PEACEFUL 下服务端立即移除敌对生物，僵尸从未在客户端出现（`obs=0 maxObs=0`）。另有 5 个次生问题：
1. 观测源只注册到 `execution`，未注册到 `service`；恢复重规划走 `FabricNavigationService.submitDynamic()`，无源时直接 `REJECTED "dynamic observation source not initialized"`。
2. `maxObsSeen` 是实例字段且从不在场景间重置：任一场景见过实体后，后续场景 `entitySeen` 恒为 true（空洞通过）。
3. 僵尸在 setup tick 1 生成，可能被长 setup/白天/自然刷怪清除；驱动是 `setVelocity+move`（摩擦衰减、重力），客户端速度与位置不一致，tracker 易判 UNKNOWN。
4. 观测 horizon=60 偏短，恢复窗口不足。
5. 只有 `maxObs` 一个数字，无法判断观测源/跟踪器/恢复状态。

**修复**：
- `buildScenario` 设 `NORMAL`、关闭自然刷怪/随机 tick/火/天气/昼夜循环、固定夜晚（防日照燃烧）。
- 同一 `FabricEntityObservationSource(3,900,0.02)` 同时注册到 `execution` 与 `service`。
- 僵尸在快照收集完成后生成；每 tick 确定性驱动（位置=origin+velocity*dt，`noGravity`，规划期也驱动）；速度改变锚定当前位置与服务器 tick。
- 每场景重置 `maxObsSeen/p25Spawned/p25ObsSamples/p25MaxObserved/p25DistinctEntityIds`；清理上一场景僵尸与附近环境生物。
- 收集后等待 ≥4 次真实观测样本再规划；场景 14（unknown_capability）改为每 2 tick 侧移 1 格，真实产生 UNKNOWN。
- 新增 `diag` 事件（每 50 tick 与结束）：source 是否初始化、`observationCount`、`failureCount`、`lastFailure`、`trackedEntities`、`lastResult.status`、`lastObservationStatus`、观测数量、实体 id/type/坐标/observedTick/validTo/capability/velocity、ROI、`DynamicRevision`、`recoveryState`、`execState`；最终 detail 也带 `srcInit/obsCount/obsFail/lastStatus/tracked/recState/distinctIds/obsPlanMax`。
- 恢复动态搜索预算 `setDynamicMaxExpansions(6000)`（与 Phase27 一致）+ 执行预算 3500 tick（仅预算，安全分类不变）。

**结果**：run `51902828651` phase25 **20/20**（`kind=done`，13193 ticks）。所有场景 `srcInit=true`、`obsCount>0`、`obsFail=0`、`tracked=1`、`maxObs=1`；`same_direction`/`oncoming_pass`/`direction_change`/`sudden_acceleration`/`entity_teleport` 真实 `ARRIVED` 且带恢复 episodes/resumes；`static_entity_on_path`/`wait_then_arrive`/`entity_jump_arc`/`entity_near_landing` 等显式 `REPLAN_RETRY_EXHAUSTED` 安全失败并释放输入；`entity_plus_static` 16 次恢复、15 次 resume 后安全结束。

### 2.3 Phase21 楼梯动作（P0）

调用链：`ClientPhase21Acceptance` → `service.submit(...)` → `NavigationCoordinator` 静态分支 → `GridSearchPlanner`（`gCand = g + edge.cost()`）→ `ActionMotionChecker.check` → `ActionGenerator.generate`。

**根因 A（选择）**：`Action.cost()` 等于 ticks。实测 JUMP 约 1.2 格/16 tick，STEP_UP 1 格/19 tick；FALL 1.5 格下降 31 tick，三步 STEP_DOWN 约 73 tick。纯 tick 成本使 A* 在可走楼梯上选择 JUMP/FALL。真实客户端 stairs_up 规划出 `[JUMP, STEP_UP, WALK]`，`jumpPressTicks=2`；stairs_down 一步 FALL。
**根因 B（分类）**：`finish()` 用 `from.y()-end.y() <= stepHeight` 判 STEP_DOWN，三段 0.5 下降总 dy=1.5 > 0.6 被判成 FALL（轨迹实际逐级 0.5 下降）。
**根因 C（harness）**：首次规划 `STALE` 后回退到候选目标（`goal=(centerX, centerY, centerZ+4)`），绕开了楼梯；`expectNoPath` 把 STALE 当成 noPath 通过（基线 `pillar_too_high_unreachable` 就是 STALE 通过）。

**修复**：
- `ActionGenerator.finish`：静态选择成本 = ticks + 风险惩罚（JUMP +12；FALL +40 + 12×drop）。时间轴（ticks、轨迹、时序规划器 g）不变；只在可走路线存在时让静态规划器优先 STEP/WALK。
- `walk()` 记录轨迹中最大单次下降，`finish` 用 `maxSingleDrop <= stepHeight` 判 STEP_DOWN，否则 FALL；真正的 2 格以上单次下降仍是 FALL。
- Phase21 harness：STALE/版本竞争视为瞬态，同目标重试（≤4 次），不再回退候选；`expectNoPath` 只有真正 `REJECTED` 且无路径才计 `noPathSeen`。
- 新增 `Phase34StairSelectionTest`（5）：stairs_up 只含 STEP_UP 不含 JUMP；stairs_down 含 STEP_DOWN 不含 FALL；真实 2 格下降仍 FALL；1 格平台仍需 JUMP；JUMP 成本带惩罚、WALK/STEP 成本=ticks。

**结果**：run `51902828651` phase21 **13/13**：`stairs_up kinds=[STEP_UP, WALK] jumpPressTicks=0`；`stairs_down kinds=[STEP_DOWN] jumpPressTicks=0`。

### 2.4 acceptance detour_wall / turn_waypoint（P1）

**根因**：`ClientAutoNavAcceptance.submitPlan` 在 `!accepted.usable()` 时直接 `candidateIndex++` 换目标。首次规划因 `live region version changed during planning`（STALE）失败后，目标从 `centerX+4.5`（有墙/转角）换成 `candidates[1]=(centerX, centerY, centerZ+4)`（无障碍）→ 直线 4.0 格、2 个 waypoint、无转向。

**修复**：瞬态竞争（STALE / `live region version` / `newer request` / `player moved during planning`）先 `beginCollect` 重试同一目标（≤4 次）；场景 1/2（固定墙/转角）不再回退其他候选，持续不可用直接失败。

**结果**（run `51902828651`）：
- `detour_wall`：`ARRIVED moved=4.521 pathLen=7.258 straight=4.5 waypoints=7`（真实绕墙，长度 > 直线+0.5，≥3 waypoint）。
- `turn_waypoint`：`ARRIVED pathLen=7.513 waypoints=5 yawChange=66.648`（真实 L 型拐弯，yaw 改变 66.6°）。

### 2.5 acceptance deviation（P1）

**根因**：harness 用 `player.setPosition(x, y, z+1.6)` 直接传送玩家模拟偏离；控制器 `tickAction` 的 action 轨迹偏差检查对 `>0.9` 连续 12 tick 直接 `FAILED`，从不参考 `hardDeviation=2.0`，与状态机契约（`maxDeviation 1.0 < deviation <= hardDeviation 2.0` → PAUSED，`> hardDeviation` → FAILED）矛盾。

**修复**：
- harness 改为真实物理扰动：沿当前朝向的垂直方向 `player.setVelocity(... + 0.75)`（地面摩擦滑行约 1.65 格），无坐标传送。
- `NavigationExecutionController.tickAction`：`deviation > hardDeviation` → FAILED；`maxDeviation < deviation <= hardDeviation` 连续超限 → `pause()` + 释放输入，note 说明等待 revalidation。
- 新增 `Phase34ActionDeviationPauseTest`（3）：软偏离 PAUSE+释放；硬偏离 FAILED+释放；正常轨迹仍 ARRIVED。

**结果**（run `51902828651`）：`deviation state=PAUSED note=action trajectory deviation; paused for revalidation: deviation=1.648`。

### 2.6 Phase33 Recovery goal-snap 边界审计（P1）

Phase33 的恢复重试在 `FabricRuntimeRecovery.PlanHandle.done()`（客户端线程）中，仅当动态恢复规划失败于 `no time-expanded path` 时：补偿 0.25 格漂移 → 对齐起点格点 → 重试一次。本次审计与加固：
- 明确 snap 公式的真实上界（半格对齐 0.5/轴 + 0.25 补偿，水平 ≤ ~0.96，3D ≤ ~1.08）。
- 适配器新增硬边界：`MAX_SNAP_GOAL_DISTANCE=0.75`（snap 目标距请求目标超过则不重试，明确安全失败）；`MAX_SNAP_ARRIVAL_DISTANCE=0.75`（snapped 规划若实际到达点距请求目标 >0.75，结果被替换为显式 `REJECTED "snapped goal arrival … beyond 0.75"`，控制器永远不会把远点报成 ARRIVED）。
- 重试仍走完整 `submitDynamic`（静态/支撑/动态 CCD/预测窗口/RegionVersion 发布门禁），不绕过任何安全检查。
- 新增 `Phase34GoalSnapBoundaryTest`（9）：正/负/多轴偏移与格点边界（snap 公式上界、格点上目标不移动、超 0.75 拒绝）；多轴超界拒绝且未 snap 目标确实失败；墙阻挡不穿越；目标无支撑时不得报告不支持到达；封闭不可达仍失败；UNKNOWN 动态障碍在补偿路线上不得穿过；移动障碍仍需证明窗口；规划后区块版本变化被 `ReplanTransaction.verifyPublish` 拒绝。

## 3. 测试数量与结果

- 核心测试：**623/623** 通过（原 606 + `Phase34StairSelectionTest` 5 + `Phase34ActionDeviationPauseTest` 3 + `Phase34GoalSnapBoundaryTest` 9）。
- CI 校验工具测试：**21/21**（`python3 tools/test_check_acceptance_json.py`，build.yml 的 plan job 执行）。
- Fabric adapter 编译（真实 1.21.1 jar，main+client harness）通过；Fabric 包测试 **13/13**。
- 真实客户端：
  - run `51904938336`（commit `5dbea86`，`only=acceptance,phase21,phase25,phase23,phase26,phase27`）：
    - acceptance **13/13**（`detour_wall pathLen=7.258 straight=4.5 waypoints=7`；`turn_waypoint waypoints=5 yawChange=90.0`；`deviation state=PAUSED deviation=1.648`）
    - phase21 **13/13**（`stairs_up kinds=[STEP_UP, WALK] jumpPressTicks=0`；`stairs_down kinds=[STEP_DOWN] jumpPressTicks=0`）
    - phase25 **20/20**；phase26 **20/20**；phase27 **28/28**
    - phase23 **12/14**：`stone_to_ice_replan` `PLAYER_STATE_UNSTABLE player moved during planning`、`ice_to_stone_replan` `REPLAN_RETRY_EXHAUSTED ... firstReason=collides tick=3369 action=WALK expanded=2`。根因：Phase23 的恢复观测源会看到自然生成的被动生物/蝙蝠——路上的生物让动态恢复规划碰撞失败，碰到静止玩家的生物把玩家推开导致规划期 `player moved`。修复：Phase23 每个场景边界清除竞技场附近的环境生物（`MobEntity`/`PassiveEntity`，Phase23 自己不生成实体）。验证 run `51907244216`（commit `de49664`）。
  - run `51902828651`（commit `961f70e`，`only=acceptance,phase21,phase25`）：acceptance **13/13**、phase21 **13/13**、phase25 **20/20**。
  - Phase26/27 僵尸平滑驱动修复：见 commit `7887f97` 与下方验证 run。
  - phase23 环境生物修复后单跑：run `51907244216`（commit `de49664`）**14/14**（kind=done，5147 ticks）。
  - 统一回归 run `51908435037`（commit `04555ec`，`only=acceptance,phase21,phase23,phase25,phase26,phase27`）：
    - acceptance **13/13**、phase21 **13/13**、phase23 **14/14**、phase25 **20/20**、phase26 **20/20**；
    - phase27 **27/28**：`safe_wait` 首计划 `WAIT:10@3718` 启动时平移后某步超出当次门禁新观测的 validTo 窗口（窗口 [3734,3754] 不覆盖 [3744,3763]），被门禁正确拒绝；重规划时观测到 UNKNOWN（`motion model not provable (UNKNOWN)`）又拒绝一次，第 3 次已无 WAIT 计划并安全到达（`ARRIVED_SAFE`，严格 `WAITED_THEN_ARRIVED` 断言判失败）。
    - 根因：Phase26/27 的僵尸驱动每 tick 在服务端 `refreshPositionAndAngles(origin+v*dt)` 瞬移位置，客户端收到的包时序不一致导致单 tick 位置残差 0.2–0.4，motion tracker 正确判为 UNKNOWN（安全门禁工作正常，是测试实体运动不平滑）。
    - 修复（commit `7887f97`）：Phase26/27 改为平滑服务端物理驱动（每 tick `setVelocity` + `velocityModified`，`noGravity`，不再逐 tick 瞬移坐标），僵尸仍以恒速移动但运动连续。
  - 验证 run `51910494550`（commit `7887f97`，`only=phase26,phase27`）：phase26 **20/20**、phase27 **28/28**，两个 job 均 success，校验工具通过。
- 未修改 Phase21/25/acceptance 既有断言（stairs/绕障/转向/偏离/实体证据阈值保持原样）；新增断言仅更严格（如 noPath 必须 REJECTED）。

## 4. 性能变化

benchmark-phase2：run `51904941299`（phase34 `5dbea86`）对比基线 run `51846126852`（bootstrap `c377bb2`），同一 runner 类型。

| 基准 | 基线 | phase34 | 说明 |
|---|---|---|---|
| phase22 action plan `stairs` P50 | 87.68 ms | 72.34 ms | avgExpanded 77 → 73（改用 STEP_UP） |
| phase22 action plan `mixed` P50 | 45.33 ms | 49.35 ms | 同一量级（机器抖动） |
| phase22 action plan `flat`/`obstacle`/`jump` | 1.15/1.02/0.14 ms | 1.37/1.56/0.07 ms | 亚毫秒级，抖动 |
| phase25 dynamic planning P50 (entities 0/1/2) | 213.3 / 761.7 / 3384.9 ms | 170.5 / 684.3 / 3030.5 ms | 全部 ok=30/30，无退化 |
| phase23 recovery `rest_replan` P50 | 6.431 ms | 4.406 ms | 全部 recovered=35 failed=0 |
| phase23 recovery `moving_brake_replan` P50 | 4.865 ms | 5.212 ms | 同一量级 |
| phase26 dynamic A* P50 (entities 0/1/2/4/8) | 99.4/75.3/74.6/78.8/78.6 ms | 88.9/69.2/68.9/73.0/72.4 ms | 全部 100/100 ok |
| phase27 timed A* plan P50 (2 entities) | 103.3 ms | 90.1 ms | plan ok=100/100，sipp ok=100/100 |

结论：成本模型改动只改变静态规划器的边选择（JUMP/FALL 惩罚），不增加动作生成/验证/搜索开销；基准无退化，差异在云端 runner 抖动范围内。

## 5. 尚未解决/说明

- Phase25 恢复重规划在真实实体障碍下仍然较慢（每个 6000 扩展动态计划约 15–20 s），`entity_jump_arc`/`entity_near_landing` 以 `REPLAN_RETRY_EXHAUSTED` 安全结束；未做动态规划性能优化。
- Phase25 场景 13 `observation_expired` 目前验证的是静止实体在预测窗口内的风险检出（观测源每 tick 刷新，不会产生 EXPIRED 状态）；EXPIRED 状态本身由核心 `RunningDynamicMonitor`/`ObservationResult` 单测覆盖。
- Phase25 场景 14 通过真实侧移产生 UNKNOWN，但场景名 `unknown_capability` 的最终分类走的是安全失败而非专门的 UNKNOWN 拒绝分类。
- Phase21 楼梯几何保持原样（0.5 增量台阶 + 3 格平台）；修复的是规划器选择/分类，不是场景。
- 其他未接入校验工具的 job（autonav/phase20/phase22/phase22cal/phase24/execperf）保持原样；工具已可直接复用（`--suite` 或 `--expected`）。

## 6. 最终 commit、workflow run ID 与 bootstrap

- 最终代码 HEAD（合入 `bootstrap`）：`7fade9e2c7d8c773db538484b37d118e2e8e2cdd`（本报告该哈希之后的文档补写不改任何代码）。
- 覆盖全部六套真实客户端验收的最终代码验证（所有 job 均通过 `tools/check_acceptance_json.py` 严格校验）：
  - 在最终代码 `7887f97`（本报告最终 commit 的代码父提交，仅报告文档不同）上验证 phase26/27：run **`51910494550`** → phase26 **20/20**、phase27 **28/28**。
  - 在代码等价提交 `04555ec`（与 `7887f97` 仅差 Phase26/27 harness 两文件，而这四套 harness 未改动）上验证其余四套：run **`51908435037`** → acceptance **13/13**、phase21 **13/13**、phase23 **14/14**、phase25 **20/20**（同 run phase26 亦 20/20）。
  - 另：phase23 在 run **`51907244216`**（`de49664`）也单独 **14/14**。
- 核心测试 **623/623**，CI 校验工具单测 **21/21**，Fabric 包测试 **13/13**；benchmark-phase2 run **`51904941299`** success。
- 合并与清理：phase34 快进合并到 `bootstrap`，删除远程 `phase34`，远程只剩 `bootstrap`。
