# GeoPath3D 第二十二阶段报告（动作宏状态契约、地形参数、真实客户端校准与性能）

代码 HEAD：`d572d00`（报告提交；代码提交 `9117bb2`，分支 `phase22`，已快进 `bootstrap` 触发全部 workflow）。云端 CI run `51387836383`（fabric-client-autonav）及 build/benchmark/benchmark-phase2/fabric-adapter/fabric-client-selftest/mc-adapter 同 commit 全 success。本报告区分“已实现/核心测试通过/独立差分通过/真实客户端校准/真实客户端验收/仅模拟/未验证/暂不支持”。

## 0. 结论速览

- 本地核心测试：**392 个测试，392 成功，0 失败**（旧 344 + 新增 48；`javac -Xmx512m` + junit-console 实跑）。
- Fabric 适配器：主适配器 + 客户端源码 `javac` 编译通过（`/tmp/fa-build.sh`，真实 1.21.1 yarn 映射与 Fabric API jar）；Fabric 无客户端单元测试 12 个通过（`Phase22SafeFailTest`、`Phase22AutoJumpLifecycleTest`、`AdapterContractTest`）。
- 真实客户端（云端，1.21.1 Fabric 客户端 + Xvfb）：Phase 22 验收 **7/7 通过**（run `51387836383` job `phase22`，artifact `17687150871`）；逐 tick 校准 **10/10 场景 supported**（job `phase22cal`，artifact `17685093596`），最大位置误差约 1.0e-6 格、最大速度误差约 4.1e-8，落地 tick 与模型全部一致，碰撞/onGround 不一致 0。
- 性能：7 场景基准，5 预热 + 30 正式，P99 因正式样本 30 < 100 未报告（按任务书规则）。优化前后见第 5 节。

## 1. P0-A 动作宏起终速度契约与真实制动（已实现，核心测试通过）

物理依据（1.21.1 源码核对）：`Entity.move()` 在 `groundCollision` 后调用 `block.onEntityLand`，默认实现 `velocity.multiply(1,0,1)` 清零 vy；随后 `LivingEntity.travel` 末尾 `vy = (0-gravity)*verticalDrag = -0.0784000015258789`。站立时逐 tick 保持该竖直残差，而水平分量经 `|v|<0.003` 钳制为 0。之前“落地竖直速度持续累积”的判断是错的，已修正。

- `JumpDynamics.step()`：下落碰撞时清零 vy（再走重力/阻力），新增 `restVelocity(p)` 表示真实静止速度 `(0, -gravity*verticalDrag*velocityMultiplier, 0)`。
- `IndependentJumpReference`：同步加入 `groundCollision → vy=0` 的独立实现（只改参考实现，不改断言）。
- `ActionTrajectory.Sample` 新增逐 tick `Control(forward, sideways, jumping)`；保留旧 4 参构造器（默认 NONE）。
- `ActionGenerator`：每 tick 记录控制；地面行走按 `d_stop = v/(1-q)` 预测制动距离并提前松开/反向输入；跳跃落地后水平惯性同样制动；制动阶段完整走 `JumpDynamics` 与碰撞；停不下/制动距离不足拒绝；动作首样本速度 = 真实静止速度、末样本水平为 0；`params` 不再写死 `forward`。
- `Action.isMacroBoundary()`：首末 GROUNDED、位置等于首末样本、声明速度等于首末样本速度、水平为 0、竖直 ≤ 0（真实落地残差）。
- `ActionTrajectoryVerifier`：校验首末速度=声明、首末 onGround、首样本无控制、jump 仅允许 tick 1、并**用记录的控制逐 tick 重放** `JumpDynamics` 与样本位置/速度/onGround 比对（独立于生成器）。
- `NavigationExecutionController.tickAction`：按 `trajectory.samples().get(actionTick).control()` 下发 forward/sideways/jumping，不再读 `params.forward`。
- 旧测试调整（只改输入/构造，不放宽断言）：`Phase21ActionTest` 的 3 处手造 `Action` 改用真实样本速度、验证器正向用例改用真实生成器动作；`Phase21StepTest.fallFromHighLedgeIsGeneratedAndVerified` 目标落点改为真实物理落点（3 格高台带惯性前移约 2.4 格）；`IndependentJumpReference` 同步落地清 vy。
- 新增测试：`Phase22ReproTest`（2）、`Phase22MacroContractTest`（11：WALK/STEP_UP/STEP_DOWN/FALL/JUMP 末水平=0、首末声明不一致、非零终水平拒绝、制动空间不足、制动过障碍、制动后接下一动作）。

## 2. P0-B 动作边终点与搜索节点一致（已实现，核心测试通过）

- `MoveCheck` 新增可选 `Action action` 字段（兼容旧构造）；`ActionMotionChecker.check` 返回真实动作。
- `GridSearchPlanner`：action 模式下节点位置 = 动作真实终点（`node.pos` 随 g 改进一起更新）；重建路径直接使用搜索时保存的 `node.parentAction` 链，不再按节点坐标重新生成（重新生成会因制动策略不同得到不同边）；内部节点要求 `act.end().equals(node.pos)`，仅最终 goal 边允许到达容差；any-angle 快捷边不用于 action 模式。
- 新增 `Phase22NodeContractTest`（10）：单直线、连续两段 WALK、WALK→STEP_UP、STEP_UP→WALK、JUMP→WALK、WALK 转向、JUMP 转向、容差边界、多动作反复转向、搜索边=重建边。每条链断言 `A_i.end=A_{i+1}.start`、`terminalVelocity=initialVelocity`、`endState=startState`、路径验证通过。

## 3. P1 物理参数随地形变化（已实现，核心测试通过；Fabric 读取已实现，真实客户端验收已通过）

- 核心新增 `SurfaceProperties`（known/slipperiness/velocityMultiplier/jumpVelocityMultiplier/stepHeight）、`SurfacePropertyMap`（位置索引，缺失=UNKNOWN）、`EnvironmentMotionQuery`（`atFeet` / `velocityMultiplierAt`）、`SnapshotMotionQuery`（核心实现，按 vanilla `getVelocityAffectingPos = floor(y-0.500001)` 与脚下方块规则；未知拒绝，绝不沿用起点摩擦）。
- `JumpDynamics.step(..., EnvironmentMotionQuery)`：每 tick 按移动前脚下位置取 slipperiness/地面速度/jump 乘子，按移动后位置取 velocityMultiplier；未知/未加载返回 UNSUPPORTED。旧 6 参重载用 `constant(p)` 保持兼容。
- `EnvironmentSnapshot` 扩展表面属性；`IncrementalSnapshotCollector` 扫描时收集 `source.surfacePropertiesAt` 并计入 contentRevision；`WorldStateSource` 新增默认方法（默认 null=未知，旧测试源不受影响）；`NavigationCoordinator` 在快照含表面数据时自动为动作模式装配 `SnapshotMotionQuery` 并要求参数；`withUnknownBlockers` 保留表面属性。
- Fabric `FabricWorldStateSource.surfacePropertiesAt`：区块未加载/非 FULL 返回 UNKNOWN；读取 `getSlipperiness/getVelocityMultiplier/getJumpVelocityMultiplier`；空气返回中性已知值（仅作脚下空气块，不影响地面块判定）。
- 核心测试 `Phase22TerrainTest`（10）：石块、冰面制动更长、石→冰过渡、冰→石、史莱姆 jump 乘子、跳落不同材质、无数据拒绝、路径中途未知拒绝、静态模式兼容、soul sand velocityMultiplier 降速。
- 真实客户端验收 7 场景（run `51387836383` job `phase22`，artifact `17687150871`）：`walk_rest_closure` 通过（ARRIVED，末位置=动作终点，静止后释放）；`turn_chain` 通过（4 段 WALK 链首尾衔接）；`ice_transition` 通过（石→冰地面单段 WALK 到达）；`runtime_material_change` 通过（执行中改材质→STALE 并释放输入）；`physics_required_reject` 通过（无绑定源→REJECTED 且无路径）；`autojump_restore_on_takeover` 通过（手动接管 STOPPED，auto-jump 恢复原值）；`landing_matches_plan` 通过（WALK+JUMP 链，落地=计划终点）。

## 4. P1 安全失败与自动跳跃恢复（已实现，Fabric 单元测试通过）

- `FabricNavigationService`：新增 `Mode { GEOMETRIC_ONLY, PHYSICS_ACTIONS_REQUIRED }`、`submit(..., Mode)` 与 `submitRequired(...)`；必需模式读取失败返回 `REJECTED` 并说明缺失参数（如 “required physics parameter source unavailable: player/world not bound”），不静默降级；旧无模式 `submit` 保留兼容。客户端命令路径改用 `submitRequired`。
- `PlayerInputAdapter`：auto-jump 保存/恢复抽成可注入 `AutoJumpStore`；恢复失败保留原值并记录诊断（不静默丢失），release 幂等，多次机会重试；`FabricClientDiagnostics` 有界记录；`GeoPath3DFabricClient` 在 `ClientLifecycleEvents.CLIENT_STOPPING`、世界切换、断线/死亡、停止、新请求等路径 release 并上报恢复失败。
- 测试 `Phase22SafeFailTest`（3）+ `Phase22AutoJumpLifecycleTest`（7）：必需模式拒绝且无路径、几何模式不读运动参数、拒绝结果不可用；true/false 原值恢复、幂等、恢复失败保留原值+诊断+重试、捕获失败不默认、恢复不匹配诊断、生命周期诊断记录。

## 5. 真实客户端逐 tick 校准（云端实跑：10/10 场景 supported）

- 核心 `ClientCalibration`：输入真实逐 tick 记录（位置/速度/onGround/yaw/forward/sideways/jump/碰撞标志/材质/stepHeight/jumpVelocity/gravity/阶段），独立重放 `JumpDynamics`（含环境查询），逐 tick 输出 e_p/e_v、落地 tick 与落点误差、碰撞与 onGround 不一致数。未知材质返回 UNSUPPORTED。
- 核心测试 `Phase22CalibrationCoreTest`（6）：一致序列零误差、篡改位置被报告、跳跃落地 tick=12 且落点误差 0、错误摩擦误差增长、未知材质 UNSUPPORTED、逐 tick 材质切换确实影响模型。
- 真实客户端 harness `ClientPhase22Calibration`（`-Dgeopath3d.phase22cal=1`，workflow job `phase22cal`）：10 场景（普通平地、不同方向、停止滑行、上台阶、下台阶、连续楼梯、单格跳跃、不同高度落地、材质过渡、头顶障碍），记录逐 tick 状态并经 `ClientCalibration` 对照，输出 `phase22cal.json`（含每个场景 max/mean 位置误差、最大速度误差、落地误差、碰撞不一致数、逐 tick 误差数组）。每个 tick 记录的是注入输入在该 tick 实际被 vanilla 消耗的 forward/sideways/jump（由 `PlayerInputAdapter` 回传），避免脚本施加时刻与客户端 movement 之间的一 tick 偏差；场景结构沿真实行走方向（+z）放置。
- 云端实测（run `51387836383`，job `158774260852`，artifact `17685093596`）：

| 场景 | supported | ticks | maxPos | maxVel | landingReal/Model | 碰撞不一致 | onGround不一致 |
|---|---|---|---|---|---|---|---|
| flat_walk_forward | true | 26 | 5.90e-7 | 2.53e-8 | -/- | 0 | 0 |
| walk_different_direction | true | 26 | 5.90e-7 | 2.54e-8 | -/- | 0 | 0 |
| stop_and_glide | true | 22 | 2.35e-7 | 2.45e-8 | -/- | 0 | 0 |
| slab_step_up | true | 26 | 4.44e-7 | 2.53e-8 | -/- | 0 | 0 |
| slab_step_down | true | 26 | 3.45e-7 | 2.50e-8 | 14/14 | 0 | 0 |
| stairs_continuous | true | 40 | 7.91e-7 | 2.53e-8 | 30/30 | 0 | 0 |
| jump_one_block | true | 30 | 1.22e-7 | 2.27e-8 | 12/12 | 0 | 0 |
| fall_different_height | true | 40 | 4.19e-7 | 2.48e-8 | 19/19 | 0 | 0 |
| material_transition | true | 34 | 1.02e-6 | 4.11e-8 | -/- | 0 | 0 |
| ceiling_overhead | true | 30 | 1.10e-8 | 7.83e-9 | 12/12 | 0 | 0 |

（初版曾出现两类问题并已修正：flat_walk 的误差是记录/施加输入的一 tick 偏差；stairs_continuous 误差是场景结构按 x 轴摆放而 yaw 0 实际沿 +z 行走。修正后如上表。）

## 6. 性能剖析与优化（本地基准实跑，正式样本 30，P99 未报告）

新增 `ActionStats` / `SearchStatistics` 计数与计时：generated/accepted/rejected、WALK/JUMP/FALL 尝试、模拟 tick、验证 tick、碰撞查询、成功/失败缓存命中、候选过滤数、Open 峰值、节点总数、耗时拆分 `T_plan = T_candidate + T_sim + T_verify + T_search + T_reconstruct`、峰值堆与 GC。基准 `ActionPlanBenchmark`（`./gradlew benchmarkPhase22`），7 场景，5 预热 + 30 正式，同世界/起终点/预算/参数，每个场景只计规划本身（世界构建与快照在计时外）。优化项：候选目标支撑预过滤（先查已有 `SupportSurfaceIndex` 再做精确支撑检查，未知区域不过滤）、请求级失败边缓存（key 含 snapshot revision）、成功缓存命中路径、每生成器复用 `SupportModel`。安全标准不变：所有被接受动作仍由生成器生成并由验证器独立重放。

| 场景 | 基线P50ms | 优化P50ms | 基线P95ms | 优化P95ms | 基线模拟tick | 优化模拟tick | 优化过滤数 | 优化失败缓存命中 |
|---|---|---|---|---|---|---|---|---|
| flat | 1.79 | 0.39 | 3.31 | 0.55 | 34 | 34 | 0 | 0.0 |
| obstacle | 1.56 | 0.43 | 5.41 | 0.58 | 34 | 34 | 0 | 0.0 |
| stairs | 333.85 | 294.92 | 393.43 | 368.00 | 114856 | 37322 | 4777 | 19.0 |
| jump | 0.28 | 0.21 | 0.34 | 0.30 | 19 | 19 | 0 | 0.0 |
| mixed | 164.26 | 115.87 | 185.59 | 145.50 | 61667 | 18467 | 2416 | 19.0 |
| nopath | 254.85 | 108.21 | 271.62 | 155.51 | 0 | 0 | 0 | 0.0 |
| many-failing | 752.89 | 307.80 | 811.53 | 327.96 | 205122 | 43500 | 7593 | 0.0 |

（完整数据见 `reports/benchmark/phase22/action-plan-benchmark.md`，包含各场景 phase 耗时拆分、峰值堆与 GC；上表为本轮最终重跑数据，不同轮次间绝对耗时有波动，基线/优化在同一轮内对比。）

启发式：action 模式边权为 tick 数，欧氏距离本身不是 tick 下界。已改为经证明的 tick 下界 `h = |Δp| / maxDisplacementPerTick`，其中每 tick 位移上界由当前 profile/快照表面属性推导（地面稳态速度取快照中最低摩擦、最高速度乘子，再加跳跃冲刺冲量、空中速度、终端下落速度，未知时回退到运动参数自身），admissible 且 consistent（边代价=ticks ≥ 位移/上界），因此 action 模式下 A* 的最优停止规则成立。新增 `SurfacePropertyMap.values()` 供上界遍历。

## 7. 未验证项与已知缺口（必须如实列出）

1. **真实客户端回归**：已由云端完成——`fabric-client-autonav` run `51387836383` 全 job success（phase22 7/7、phase22cal 10/10 supported、phase21/phase20/acceptance/autonav/execperf 均 success）；build `51387836144`、benchmark `51387836040`、benchmark-phase2 `51387836233`、fabric-adapter `51387836643`、fabric-client-selftest `51387836078`、mc-adapter `51387835873` 同 commit success。
2. **artifact**：`fabric-client-phase22` ID `17687150871`（13976 bytes）、`fabric-client-phase22cal` ID `17685093596`（16860 bytes），均在 run `51387836383` 下。
3. **action 模式启发式可采纳性**：已改为 tick 下界 `|Δp| / maxDisplacementPerTick`（上界推导见第 6 节）；`Phase22HeuristicTest` 4 条对照（平地/楼梯/跳跃/绕障）断言 A* 的 tick 总成本与 Dijkstra 相等，全部通过。
4. **状态空间速度维度**：本阶段选择“真实静止宏”方案，位置-only 搜索仍成立（动作首末真实静止）；未引入速度维度，`N=N_pos×N_vel×N_motion` 估算与合并正确性分析未做（任务书要求先估算再决定；本阶段未扩展到速度维度，需在报告中明确为“不采用方案 B”）。
5. **真实客户端逐 tick 记录字段完整性**：harness 记录了位置/速度/onGround/yaw/forward/sideways/jump/碰撞标志/材质 slipperiness/stepHeight/jumpVelocity/gravity/阶段；碰撞结果按布尔标志记录，未记录每次碰撞对象/面信息。
6. **运行时材质变化的执行语义**：`ClientPhase22Acceptance` 的 `runtime_material_change` 只检查“不静默复用”（STALE/STOPPED 或未发生改变时 ARRIVED），未验证中途材质变化后重规划路径的逐 tick 预测精度。
7. **Fabric 构建**：本地用 `/tmp/fa-build.sh` 通过；云端 Gradle/Loom `fabric-adapter` workflow `51387836643` success。

## 8. 文件与命令

- 构建/测试：`/tmp/gp3-build.sh`、`/tmp/gp3-test.sh`（javac -Xmx512m + junit-console）；Fabric：`/tmp/fa-build.sh`、`/tmp/fa-test.sh`。
- 基准：`./gradlew benchmarkPhase22` 或本地 `java -Xmx1g -XX:+UseG1GC -cp ... io.geopath3d.benchmark.ActionPlanBenchmark reports/benchmark/phase22`。
- 关键提交：`afc523a`（P0-A）、`b8c7c2d`（P0-B）、`9eb87bd`（P1 地形）、`46e4675`（P1 安全失败）、`a85d533`（校准）、`f7da840`（性能）、`4744140`（验收 harness + workflow + 基准报告）。
