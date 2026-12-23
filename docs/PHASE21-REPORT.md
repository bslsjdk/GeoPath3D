# GeoPath3D 第二十一阶段报告：统一动作模型、台阶/跳跃/下落与真实执行闭环

日期：2026-12-23。基线 `1c22212`（bootstrap，Phase20 完成）。工作分支 `phase21`，完成后快进合并回 bootstrap。
代码验证 HEAD `549c94b`（bootstrap 远端，七个 workflow 全 success）；此后只提交本报告文字，不再改代码。

原则：真实客户端未跑通的不写成已验证；未测的数据不编；单元测试不冒充真实客户端测试；只在模拟环境验证的单独标注。

## 1. 功能（本阶段新增）

### 1.1 统一动作模型（核心，零 Minecraft 依赖）

- `io.geopath3d.action.ActionKind`：`WALK / STEP_UP / STEP_DOWN / JUMP / FALL`。
- `Action`：起点/终点、tick 数、初末速度（宏边界均为 `GROUNDED`、零速度）、逐 tick `ActionTrajectory`、动作参数（`yaw`、`forward`、`residualVy`、`kind`）、代价=tick 数。
- `ActionTrajectory`：tick 0 起的状态采样（位置、速度、onGround）。
- `MotionParameters`：逐 tick 物理参数 record（重力、竖直/水平阻尼、地面摩擦、地面/空中速度、跳跃初速、疾跑跳加成、台阶高度、速度乘子、零速度阈值、输入缩放、跳跃冷却）；`minecraftDefaults()` 是 1.21.1 观测值参考，核心不内置游戏常量，调用方传入。
- `JumpDynamics`：按真实 1.21.1 顺序的逐 tick 离散动力学：速度零钳制 → 起跳冲量（疾跑加水平加成）→ 地面/空中摩擦与输入速度（地面速度按 `slipperiness³`）→ 碰撞解算（Y→大水平轴→另一轴，自动上台阶按 `stepHeight` 尝试并修正 minY，落地/顶头判定用原始位移）→ 重力、阻尼、乘子。碰撞体用真实子盒（`BoxShape`/`CompoundShape` 的叶子盒），旋转/非盒 → `UNSUPPORTED`。
- `ActionTrajectoryVerifier`：逐 tick 检查起点/终点支撑与静态不重叠、宏边界、每 tick 按碰撞解算顺序 sweep、头顶空间；`UNSUPPORTED` 不算通过；`PathValidator` 对带动作的段走该验证器，`UNSUPPORTED` 判失败。
- `ActionGenerator`：从动作参数+真实碰撞世界生成 `WALK/STEP_UP/STEP_DOWN/JUMP/FALL` 宏动作（地面优先，失败且允许跳跃时尝试跳跃；跳跃/下落的落点用真实动力学落点），每个动作都经验证器，未通过不返回。
- `ActionMotionChecker`：`MotionChecker` 实现，为 profile 带 `motion` 的请求提供动作边检查与动作缓存。

### 1.2 路径与规划集成

- `PathSegment` 新增可选 `action`（保留 5 参构造与 `translate`，`ofAction` 由逐 tick 轨迹构造 `MotionPrimitive`）。
- `Path.ofWithSegments` 支持带动作段。
- `GridSearchPlanner`：`profile.motion != null` 时使用 `ActionMotionChecker`；记录每个节点的动作边；相邻候选扩展为水平半径 2、竖直 ±3；重建时从真实起点链式重新生成动作并把动作挂到路径段（旧 profile 路径完全不变）。直接路径也带动作。
- `PlannerRequest.checker()` 返回类型改为 `MotionChecker`；`MinecraftPlayerProfiles.fromState(state, motion)` 与 `standing(motion)` 支持可选动作参数；`NavigationCoordinator.submit(..., motion)` 新增重载。

### 1.3 执行闭环

- `NavigationExecutionController`：
  - `Input` 新增实测速度 `velocityX/Y/Z`（保留旧 12 参构造）；`Output` 新增 `jump`、`actionPhase`（`PREP/JUMP_WINDOW/ASCENDING/DESCENDING/LANDING`）、`actionKind`。
  - 带动作路径走动作执行：按段下发 yaw 与 forward；`JUMP` 只在起跳窗口首 tick 置 `jump=true`；观察真实 `onGround`/`velocityY` 确认离地、飞行、落地；到达容差内且真实支撑后切下一段；偏离轨迹超过阈值、起跳未离地超时、超出轨迹 tick 上限 → `FAILED` 并释放输入；空中动作期间允许 `onGround=false`（仅 JUMP/FALL 或该动作轨迹本身含离地样本），水/岩浆/飞行/游泳/载具仍拒绝。
  - 普通路径仍走原直线执行分支。
- Fabric 适配：
  - `PlayerInputAdapter` 支持受控单 tick 跳跃（`apply(forward, side, jump)`，注入输入消费一次后清掉，避免按住连跳）；控制期间自动关闭自动跳跃选项并在释放时恢复原值。
  - `MinecraftMotionParameters.fromPlayer`：从真实玩家/世界读取重力、台阶高度、跳跃初速（含跳跃提升效果）、移动速度、脚下方块摩擦系数；其余用观测常量。
  - `FabricNavigationExecution`：传入真实速度与 `jump`；`isFrontBlocked` 改用真实碰撞子形状（不再用整体包围盒）；`pathChunks` 纳入动作逐 tick 轨迹点，使飞行弧下的变化也会使执行失效。
  - `FabricNavigationService.submit` 读取真实动作参数传给协调器；读取失败退回旧直线行为。

## 2. 单元/集成测试（本机全量）

本地 javac + JUnit Console 全量：**344 个测试，344 成功，0 失败**（既有 311 + 新增 33）。

新增：
- `Phase21ActionTest`（10）：站立/行走稳态速度、跳跃离散曲线（12 tick 落地、顶点 1.2522、首 tick 位移）、天花板、半砖自动上台阶、整块不能自动上、跳上 1 格、3 格下落、验证器拒绝篡改轨迹与缺支撑落点。
- `Phase21StepTest`（9）：单级半砖上/下、3/5/10 级连续楼梯四方向上下、楼梯转角、半砖与整块组合、低顶拒绝、缺支撑拒绝、超限拒绝。
- `Phase21JumpDifferentialTest`（4）：与独立参考实现 `IndependentJumpReference` 逐 tick 对照。
- `Phase21ExecutionTest`（5）：动作段执行到 ARRIVED（不按跳）、跳跃只按一次跳并确认落地、未起跳安全失败、飞行偏离失败、普通路径仍走旧逻辑。
- `Phase21PlanningTest`（5）：平地全 WALK 动作且验证通过、楼梯规划出 STEP_UP、1 格平台规划出 JUMP、旧 profile 无动作仍可用、2 格空隙拒绝。

## 3. 独立参考差分统计

`IndependentJumpReference` 独立实现同一离散更新顺序（不复用 `JumpDynamics`），阈值 ≤1e-6 一致、>1e-3 不一致、中间记数值不确定。场景：平地 90、障碍 24、下落 4，共 **118**。

| 计数 | TP | FP | FN | UNSUPPORTED | NUMERIC_UNCERTAIN | REFERENCE_FAILED |
|---|---|---|---|---|---|---|
| 平地 | 90 | 0 | 0 | 0 | 0 | 0 |
| 障碍 | 24 | 0 | 0 | 0 | 0 | 0 |
| 下落 | 4 | 0 | 0 | 0 | 0 | 0 |

## 4. 真实客户端验收（GitHub Actions Xvfb + Mesa，MC 1.21.1 Fabric）

新增 `ClientPhase21Acceptance`（13 场景），真实区块/真实玩家/真实输入与物理，**13/13 通过**。
证据：代码验证 HEAD `549c94b`，run `51309559294`，artifact `17652217639`。

| 场景 | 结果 | 关键实测 |
|---|---|---|
| flat_walk | 通过 | 规划 `[WALK]`，ARRIVED |
| slab_step_up | 通过 | 规划 `[STEP_UP]`，ARRIVED，跳跃按键 0 次 |
| stairs_up | 通过 | 3 级半砖，规划 `[STEP_UP, WALK]`，ARRIVED，跳跃 0 次 |
| stairs_down | 通过 | 规划 `[STEP_DOWN, WALK]`，ARRIVED，跳跃 0 次 |
| jump_one_block | 通过 | 规划 `[JUMP, WALK]`，真实离地 1 次、落地确认、跳跃按键仅 1 tick、最大高度 +1.252 |
| jump_ceiling_blocked | 通过 | 目标被顶棚阻挡，规划 REJECTED（GOAL_BLOCKED），无动作声称通过 |
| pillar_too_high_unreachable | 通过 | 3 格柱不可达，规划拒绝（BUDGET_EXCEEDED/无路径），无动作声称通过 |
| manual_takeover_in_flight | 通过 | 执行中按真实跳跃键 → STOPPED，输入释放 |
| refresh_during_jump | 通过 | 飞行中真实区块刷新 → STALE，输入释放 |
| no_teleport_walk | 通过 | 每 tick 最大位移 0.216，与真实行走速度一致（无传送） |
| autojump_disabled_restored | 通过 | 控制前自动跳跃=true、控制中=false、结束后恢复 true |
| jump_single_press | 通过 | 自动跳跃开启时仍只注入 1 tick 跳跃，无自动连跳 |
| arrive_releases_input | 通过 | ARRIVED 后真实 W 键恢复移动 1.56 格 |

回归（同一 run `51309559294`）：
- `fabric-client-phase20` job success（Phase20 15 场景，artifact `17653102749`）。
- `fabric-client-acceptance` job success（Phase19 13 场景，artifact `17652883031`）。
- `fabric-client-autonav` job success：ARRIVED，位移 3.41 格，147 tick，规划 100ms（artifact `17653460170`）。
- 其余 workflow（build、benchmark、benchmark-phase2、mc-adapter、fabric-adapter、fabric-client-selftest）全 success。

## 5. 性能（真实客户端 Render Distance 4）

`fabric-client-execperf` job success，artifact `17653027123`，run `51309559294`。
本阶段 execperf 改为测动作模型（真实 3 级整块台阶 + 1 格平台，0.5 网格），**仅 1 次采样**（`actionPlanCount=1`，`actionRuns=1`）：

- 动作规划（含 5 段动作生成与验证）：4176ms（单样本，P50=P95）。
- 动作执行控制 tick：43 tick，P50 0.295ms，P95 0.783ms，P99 2.718ms。
- 动作段数 5，动作种类 `[FALL, JUMP, WALK]`。
- 堆峰值：约 1.16GB（JVM 最大 4.19GB）。

对照：Phase20 旧直线路径规划 P50 约 24.8ms、执行 tick P50 0.311ms。动作模型规划明显更慢（每个动作边都要逐 tick 模拟+验证，水平半径 2、竖直 ±3），这是本阶段已知代价；执行 tick 开销与旧路径同量级。

## 6. 已知限制

- 动作规划开销高（单次 4s 量级，网格 0.5、搜索半径更大）；尚未做动作边缓存/剪枝优化。
- 动作生成只支持轴对齐盒碰撞体（`BoxShape`/`CompoundShape` 叶子盒）；旋转碰撞、非盒形状返回 UNSUPPORTED。
- 不支持疾跑跳（sprint-jump 水平加成仅在 `MotionParameters` 与动力学中存在，规划与执行均从静止起跳）、游泳、飞行、攀爬、载具、水/岩浆/冰面特殊物理；冰/粘液块只读取摩擦系数，未做真实场景验收。
- 台阶/下落在相邻高度差 >0.6 时走 FALL 宏；连续大落差只在单元测试覆盖，真实客户端只测了 3 格下落（单元）与 3 级半砖下降（真实）。
- 路径终点可以落在请求目标容差内（地面 0.12、跳跃/下落 0.35），不保证精确等于请求坐标。
- 性能只有 1 个采样，无法给出有意义的 P95/P99 规划分布；仅测软件 GL。
- 真实客户端未覆盖：低顶台阶、楼梯转角、斜向多级楼梯、动态实体/流体、多人延迟、冰面。
- 自动跳跃在控制期间被临时关闭并恢复；如果游戏异常退出，选项可能保持关闭状态（当前实现无持久化恢复）。

## 7. 未验证项

- 疾跑跳、跳跃提升药水、粘液块/床弹跳、梯子/藤蔓/脚手架。
- 真实客户端中的楼梯转角与低顶场景（仅单元测试覆盖）。
- 真实客户端动作规划在更大区域/更高分辨率下的耗时与节点数。
- 旋转方块碰撞（门、活板门等）与实体碰撞。
- 执行中玩家被击退/爆炸/传送后的恢复（偏离会安全失败，但恢复策略未验证）。
- 多人服务器延迟下的执行时序。
- 自动跳跃关闭后异常退出的恢复。

## 8. 提交与 CI 记录

- 分支 `phase21`，验证 HEAD `549c94b` 已快进 `bootstrap`。
- 本地全量：344/344 通过。
- 验证 HEAD 的七个 workflow（run id）：
  - build `51309559255`
  - benchmark `51309559271`
  - benchmark-phase2 `51309559280`
  - mc-adapter `51309559367`
  - fabric-adapter `51309559223`
  - fabric-client-selftest `51309559230`
  - fabric-client-autonav `51309559294`（jobs：autonav `158504908316`、acceptance `158504907830`、phase20 `158504908355`、phase21 `158504908519`、execperf `158504908293`）
- 真实客户端证据 artifact：phase21 `17652217639`、autonav `17653460170`、execperf `17653027123`、acceptance `17652883031`、phase20 `17653102749`。
- 本报告提交只改文档，不再触发新的代码验证需求。
