# GeoPath3D × mc-ai 集成契约（草案 v1.0）

状态：**草案 rev3（已按 mc-ai 评审修订，待最终确认）**。低层契约 rev2 已确认；本轮补 §11–§18 高层接口。由 GeoPath3D（Agent A）起草。
双方任何字段或语义变更都必须同时更新 `protocolVersion` 并记录在本文档的变更表中。

## 1. 范围与依赖方向

- mc-ai 是控制平台：负责启动/认证/连接原版客户端、Bridge 状态采集、输入执行、任务与工具接口。
- GeoPath3D 是纯 Java 空间规划引擎：接收标准化游戏状态，输出标准化空间计划与执行结果。
- 依赖方向只有一条：**mc-ai 依赖固定版本的 GeoPath3D 制品**。GeoPath3D 不依赖 mc-ai、不依赖
  Minecraft 官方类/映射/客户端/任何模组加载器。
- 只有 mc-ai 的加载器无关适配模块（如 `mc-ai-geopath`）可以 `import io.geopath3d.*`；
  `mc-ai-api` / `mc-ai-core` / `mc-ai-runtime-api` 保持零依赖，规划集成不绑定 Fabric。
- 本契约与采集路线无关：无论 Bridge 最终是 Java Agent、Fabric 适配器还是其他方式，mc-ai 只需
  实现第 4～7 节的输入契约，并消费第 8 节的输出。

## 2. 制品与版本

- GeoPath3D 在 GitHub Releases 发布带版本号的制品：`geopath3d-<version>.jar`、
  `geopath3d-<version>-sources.jar`、`SHA256SUMS`。mc-ai 按固定版本号升级并校验 SHA-256，
  不跟随分支漂移。
- 制品版本节奏（双方已确认）：首个联调制品从 `0.1.0` 起步；接口定稿时协议版本锁定 `1.0`；
  mc-ai 适配模块实现完、第一轮端到端联调通过后再发布制品 `1.0.0`。
- jar 内携带协议版本常量 `io.geopath3d.api.ProtocolVersion`：
  - `MAJOR`：不兼容变更（字段语义、拒绝规则、坐标/单位、接口签名）。
  - `MINOR`：向后兼容的新增（新方法、新可选字段、新能力）。
  - `VERSION = "MAJOR.MINOR"`，同时写入 `META-INF/MANIFEST.MF`（`GeoPath3D-Protocol-Version`、
    `Implementation-Version`）与 `docs/INTEGRATION_CONTRACT.md`。
- mc-ai 启动集成模块时校验 `ProtocolVersion.MAJOR` 与自身期望一致；不一致时拒绝加载并给出明确错误，
  不得静默降级。
- 第一版只提供同 JVM 的 Java 接口，不提供 JSON/线协议；对外 Agent 的 JSON/MCP 属于 mc-ai 自己的层，
  mc-ai 不把 GeoPath3D 类型暴露给外部 Agent。

## 3. 坐标、单位与时间

- 世界坐标：右手系，单位 = 方块（double）。X 向东、Y 向上、Z 向南。
- 玩家位置：`PlayerState` 的 `(x, y, z)` 是**脚底中心**（与 Minecraft Entity 位置一致），
  AABB 为 `[x-width/2, y, z-width/2] .. [x+width/2, y+height, z+width/2]`。
- 方块坐标 `(bx, by, bz)` 表示占用 `[bx, bx+1) × [by, by+1) × [bz, bz+1)` 的方块单元。
- `collisionShapeAt(bx, by, bz)` 返回**世界坐标**下的碰撞形状（多盒保留，空碰撞返回 `null`）；
  不得返回相对坐标或合并后的单一包围盒（除非语义本来就是单盒）。
- 速度单位：方块/tick；角度：度（yaw，Minecraft 约定：0 = +Z，顺时针增加）；tick 为客户端 tick
  计数（long，单调递增，可从一个非零起点开始）。
- tick 基准（硬约定）：**不得使用世界时间**（`/time set` 会跳变）。mc-ai 自己维护会话内单调递增的
  tick 计数；`PlayerState`、`EntityObservation`、`TimedPath`、`NavigationExecutionController.Input`
  及 `EntityObservation.validToTick` 全部共用这一个 tick 基准。跨会话不保证连续。

## 4. `WorldStateSource`：世界状态读取契约

mc-ai 实现 `io.geopath3d.runtime.WorldStateSource`。所有方法**只在客户端主线程调用**，必须非阻塞、
有界耗时（不能等网络、不能扫全图）。

- `chunkState(blockX, blockZ)`：`LOADED` 仅当该列区块已完整可读（例如 ChunkStatus FULL）；
  未加载返回 `UNLOADED`。`UPDATING` 为可选中间态（真实客户端很少出现）；mc-ai 可按
  “区块存在且状态 FULL → LOADED，否则 UNLOADED”实现。**未加载绝不允许当作空气**。
- `collisionShapeAt(x, y, z)`：仅对 `LOADED` 区块调用。返回该方块碰撞形状（世界坐标，多盒，
  `BoxShape` 或 `CompoundShape`）。**空碰撞（空气、无碰撞方块、越界）返回 `null`**，不得返回零体积盒；
  多盒不得合并成外接盒。`IncrementalSnapshotCollector` 与 `LocalSupportQuery` 均以 `null` 表示无碰撞。
- `surfacePropertiesAt(x, y, z)`：移动相关表面属性（摩擦、速度/跳跃乘子）。未知（模组方块、流体、
  未实现映射等）返回 `null` 或 `SurfaceProperties.UNKNOWN`；核心在未知时拒绝依赖该属性的动作
  （UNSUPPORTED），不会假设默认值。mc-ai 不得为了“能跑”而伪造默认属性。
- 版本与身份：
  - `environmentVersion()`：单调非降，任何方块状态/碰撞形状变化都必须递增。
  - `chunkVersion(x, z)`：该区块内容变化时递增；跨区块边界影响形状的邻接变化（栅栏/墙/楼梯等）
    也必须反映到相关区块版本。
  - `chunkLifecycleVersion(x, z)`：区块加载/卸载/替换/整包刷新时递增（即使内容相同）。
  - `reliableChunkVersions()`：只有当 Bridge 的变更钩子覆盖了所有碰撞相关变化时才返回 `true`；
    否则返回 `false`，核心会退回保守失效（可能导致 STALE，这是正确行为）。
  - `worldIdentity()` / `worldDimension()`：当前世界会话的唯一 token（不同世界/会话不可复用）与
    维度 id（如 `minecraft:overworld`）。切换世界/维度时 token 必须改变。
  - `supportsChangeTracking()` / `changesSince(version)` / `changesBetween(version)`：
    `BlockChange` 必须给出受影响的方块区域（含邻接形状受影响的邻居或整列区块），`ChangeRange.complete`
    只有在能证明范围内所有碰撞变化都已记录时才为 `true`；历史被截断/版本跳变/钩子缺失时必须为
    `false`。核心只把完整范围用于“无关变化继续执行”的判定，不完整范围保守 STALE。
  - 钩子能力：Fabric 路线的方块更新 / chunk delta / 加载卸载 / 世界切换钩子可覆盖时返回
    `reliableChunkVersions()=true`；Java Agent 路线在实验证明能无 mixin 注入同等钩子前必须返回
    `false`（走保守失效，可能 STALE，这是正确行为）。
  - `minY()` / `maxY()`：世界可建筑高度范围（含端点）。

## 5. `PlayerState` 与输入

- mc-ai 每 tick 从真实客户端读取 `PlayerState`（脚底坐标、宽高、AABB、onGround、inWater、inLava、
  flying、swimming、passenger）与真实速度 `(vx, vy, vz)`。
- 当前地面移动 profile 只接受 `groundNavigationEligible()`（onGround 且不在水/熔岩/飞行/游泳/骑乘）；
  不满足时规划器/执行器必须拒绝或安全停止，不能假装可行。
- 每 tick `Input` 字段的**归属**（全部由 mc-ai 在客户端主线程计算后传入，controller 不自行读取世界）：
  - `frontBlocked`：mc-ai 用真实方块碰撞形状检查玩家前方是否被挡（碰撞盒与前方探测盒相交）；
  - `supported`：mc-ai 调 `LocalSupportQuery.isSupported(worldStateSource, playerState)`
    （内部用真实多盒子盒 + `SupportModel`；未知区块/不满足 ground 资格返回 false）；
  - `coverageValid`：mc-ai 调 `ChunkCoverage.covers(playerState.box())`（规划时用
    `IncrementalSnapshotCollector` 生成的覆盖信息；未加载区块使结果 false）；
  - `manualTakeover`：mc-ai 的输入适配层检测玩家在控制期间自行按键/转视角；
  - `regionVersion`：mc-ai 调 `RegionVersion.captureForChunks(worldStateSource, worldToken, dimension,
    pathChunkKeys)`，其中 `pathChunkKeys = RegionVersion.pathChunkKeys(path.waypoints(), margin)`，
    margin 建议 = 玩家半宽 + 安全余量（旧 Fabric 适配器用 0.6 + 0.3 一类取值，可按实现调整并在文档记录）；
  - `changeRange` / `changes`：mc-ai 调 `worldStateSource.changesBetween(baselineEnvironmentVersion)`；
    baseline 取 `controller.handle() == null ? 规划起始版本 : controller.handle().regionVersion().environmentVersion()`。
  - `nowNanos`：仅用于诊断/计时，不参与 tick 语义。
- 输入应用：`Output.state == RUNNING && !releaseInput` 时写 forward/sideways/yaw/jump；其他状态必须释放
  控制输入（`releaseInput=true` 表示立即恢复玩家原输入）。

## 6. 实体观测契约

- mc-ai 每 tick 提供真实实体的 `EntityObservation`（id、类型、形状、位置、速度、observedTick、
  worldToken、dimension、validToTick、误差界/模型），只包含客户端实际加载/可见的实体。
- 未知运动模型（跳跃、落地、传送、急加速、转向、历史不足、非有限值）必须显式标为 UNKNOWN，
  mc-ai 不得猜测速度或清零速度。
- 过期观测（`isExpiredAt(nowTick)`）核心按 UNKNOWN/保守处理，不假设安全。
- 实体消失/卸载时通过停止提供观测表达（不再出现），不得伪造“静止在最后位置”。

## 7. 线程与增量采集

- Bridge 的状态读取、事件钩子、输入写入都在客户端主线程。
- 快照采集使用 `IncrementalSnapshotCollector` 分片：每个客户端 tick 只采集有界数量方块
  （建议 ≤1024 块/tick），跨 tick 完成；采集期间世界版本/区块状态变化时按核心规则重启或拒绝。
- 规划、验证、动态重算在后台线程执行，只读不可变快照；不得把规划/网络等待放进客户端 tick。
- 每 tick 执行顺序（建议）：
  1. 采集快照分片（主线程，有界）；
  2. 构造 `NavigationExecutionController.Input`（真实玩家状态/版本/变化范围/覆盖/手动接管）；
  3. 调用 `controller.tick(input)` 得到 `Output`；
  4. 把 `Output` 的 forward/sideways/yaw/jump/releaseInput 写入客户端输入（主线程）；
  5. 失效时进入 `RecoverySession` 流程（制动/空中恢复/重规划），新路径通过版本门禁后再提交。
- `Output.state != RUNNING` 时必须释放控制输入；`releaseInput=true` 表示立即恢复原输入状态。

## 8. 规划与执行 API 流程

1. 采集：`IncrementalSnapshotCollector` 从 `WorldStateSource` 得到不可变 `EnvironmentSnapshot` 与
   `RegionVersion` / `ChunkCoverage`。
2. 规划：`GeoPath3D.plan(PlannerRequest)`（或 `TemporalActionPlanner` / `SippActionPlanner`）得到
   `PathResult` / `TimedPath` / `ActionTrajectory`；只有 `SUCCESS`/`VALIDATED` 才可执行。
3. 发布门禁：`NavigationCoordinator.acceptResult(...)` 校验 worldToken/dimension/player/RegionVersion
   （以及动态 revision）；不通过返回 REJECTED/STALE/INCOMPLETE。
4. 执行：`NavigationExecutionController.start(handle)` + 每 tick `tick(Input)`；状态
   `IDLE/READY/RUNNING/PAUSED/ARRIVED/STALE/FAILED/STOPPED` 原样反馈给 mc-ai 与外部 Agent。
5. 失效/恢复：`PathVersionGate`、`WorldChangeLog`、`RunningDynamicMonitor` 判定失效；
   `RecoverySession` 在客户端线程驱动制动/空中恢复/重规划，`Ports` 由 mc-ai 注入。
6. 结果：mc-ai 将状态、失败原因、重新规划次数、实际到达位置/偏差反馈给上层工具接口。

## 9. 拒绝语义（硬规则）

- 未知 ≠ 安全：任何未加载区块、未知表面属性、未知实体运动、不支持的移动类型（水/熔岩/飞行/游泳/
  骑乘/载具/旋转 OBB/Compound 动态等）都必须返回 `UNSUPPORTED` / `UNKNOWN` / `STALE` / `REJECTED`，
  不得用默认值或“先执行看看”代替。
- 版本不可靠或变更历史不完整 → 保守 STALE；世界切换/断线 → 立即取消活动请求并释放输入。
- 规划失败/预算耗尽/内部错误必须区分状态（`NO_PATH` / `BUDGET_EXCEEDED` / `INTERNAL_ERROR` 等），
  不得用 `NO_PATH` 掩盖程序错误。

## 10. 变更记录

| 协议版本 | 日期 | 变更 | 双方确认 |
|---|---|---|---|
| 1.0（草案） | 2026-12-27 | 初稿：坐标/单位、WorldStateSource、PlayerState、实体观测、线程模型、拒绝语义 | 待 mc-ai 评审 |
| 1.0（草案 rev2） | 2026-12-27 | 采纳 mc-ai 评审：制品 0.1.0 起步、tick 基准写死、空碰撞返回 null、helper 归属与调用方式、chunkState 语义、reliableChunkVersions 按路线能力、仅 Java 接口 | 已确认 |


---

## 11. 目标规格（GoalSpec，§7.2 精确空间定位）

`io.geopath3d.api.goal`（纯 Java，计划在阶段 6 实现；接口形状先在此定稿）定义 `GoalSpec` 与
`GoalResolver`，把几何目标解析为玩家可站立的脚底位置候选。解析必须考虑玩家碰撞箱
（`PlayerState` 的 width/height）、站立空间、脚下支撑、真实碰撞形状、区块 LOADED 与交互距离；
**不能把坐标抵达等同于动作成功**。

`GoalType` 与参数：

| 类型 | 参数 | 解析规则 |
|---|---|---|
| `WORLD_POSITION` | x,y,z（脚底）+ 可选 yaw/pitch、容差 | 直接目标；必须存在站立空间/支撑，否则 `GOAL_BLOCKED` |
| `BLOCK_CENTER` | 方块坐标 (bx,by,bz)、可选面 | 目标为方块顶面中心 `(bx+0.5, by+1, bz+0.5)` 的可站立点；方块不可站立时返回不可达/阻挡，不静默替换 |
| `BLOCK_CORNER` | 方块坐标 + 角索引 0..7（min/max x,y,z） | 角点水平位置附近、玩家碰撞箱不重叠且可站立的候选点；多个候选按距离排序 |
| `BLOCK_EDGE` | 方块坐标 + 边（两角/轴 + 端点） | 边上可站立候选点，规则同上 |
| `BLOCK_FACE` | 方块坐标 + 面（UP/DOWN/NORTH/SOUTH/EAST/WEST）+ 可选局部 u,v | 站位必须来自**真实可站立支撑面**（玩家 AABB 不与碰撞形状重叠、脚下有支撑、区块 LOADED）；yaw/pitch 从玩家眼睛位置指向该面上的目标点计算，不是简单面向法线 |
| `SURFACE_POINT` | 方块坐标 + 面 + 局部命中点 (u,v) 或局部坐标 | 同上：候选站位必须可站立且有支撑；yaw/pitch 从眼睛位置到表面命中点计算；必要时按交互距离退让 |
| `RELATIVE_POSITION` | 相对当前脚底/朝向的偏移（世界或局部坐标系） | 以请求时真实 `PlayerState` 解析，结果仍是绝对脚底位置 |
| `ENTITY_POSITION` | entityId + 安全距离 + 可选方位/角度 | 用 `EntityObservation` 的位置/形状解析保持安全距离的站位；实体未知/过期 → `UNKNOWN`/`STALE` |
| `REGION` | AABB 或方块盒 | 区域内所有可站立候选点；规划器选最近可达 |
| `CUSTOM_GEOMETRY` | 纯几何（点/线段/XZ 多边形/AABB） | 几何上最近的可站立候选点 |

`GoalResolution` 返回：`status`（`RESOLVED` / `UNREACHABLE` / `GOAL_BLOCKED` / `UNLOADED` /
`UNSUPPORTED` / `UNKNOWN_ENTITY`）、`candidates`（脚底位置 + 期望 yaw，按距离排序，最多 N 个）、
`requiredModes`、`tolerance`、`diagnostics`。只有 `RESOLVED` 的候选进入规划；目标坐标/容差/朝向
统一沿用第 3 节约定（yaw 0=+Z 顺时针，pitch 为俯仰）。

## 12. 移动模式与能力查询（§7.3）

`GeoPath3D.capabilities()` 返回不可变 `Capabilities`：
`protocolVersion`、`supportedGoalTypes`、`supportedMovementModes`、`supportedActions`、
`supportedPlanKinds`、`limits`（至少包含：最大扩展节点、最大等待 tick、网格/区域边界、每 tick 采集
上限、`maxScheduleLeadTicks`、`atRestVelocityThreshold`、`maxProgramDepth`、重试/迭代上限等）、
`motionModel`、`dynamicEntityModel`、`worldStateRequirements`。mc-ai 必须按能力查询结果决定可用动作，
不得使用未声明支持的能力；文档中的阈值/上限只作当前实现参考，以 `Capabilities.limits` 为准。

| 模式 | 当前状态 | 说明 / 排期 |
|---|---|---|
| `WALK` / `STEP_UP` / `STEP_DOWN` / `JUMP` / `FALL` / `LAND` / `WAIT` | 已支持（`ActionKind`） | 地面 profile，真实子盒碰撞与逐 tick 物理 |
| `STOP` | 执行层原语（已有零输入制动 `BrakePlanner`） | 不是路径步骤；由执行/恢复层保证停稳 |
| `LOOK_AT` | 执行层原语（期望 yaw/pitch） | 只改朝向不改位置；由 `Output.yawDegrees`/交互计划给出 |
| `SPRINT` | **已支持（0.5.0 起加入 `Capabilities.supportedMovementModes`）** | `MotionParameters.sprintGroundSpeedFactor`（vanilla 1.3）+ `ActionGenerator.generate(...,MovementMode.SPRINT)` + `ActionMotionChecker(...,mode)` + `Output.sprint()`；适配器按 mode 构造 profile/checker 并经 Bridge `set_input.sprint` 下发。真实客户端证据（PR #125 merge `cd96dda` / run `52340232591` job `161882076938`）：稳态 0.28062 b/t=1.3000×WALK、`sprinting=true`、sprint-jump boost=0.2000、逐 tick 重放 VALID 误差 ≤2e-8、WALK/SNEAK 对照通过；GeoPath3D 第二轮复核 `docs/0.5.0-REVIEW-R2-2026-12-28.md` 通过 |
| `SNEAK` | **已支持（0.5.0 起加入 `Capabilities.supportedMovementModes`）** | `sneakGroundSpeedFactor`（0.3）+ 边缘退让 `sneakEdgeBackOff`（0.05，vanilla maybeBackOffFromEdge 风格）+ 1.5 高碰撞箱 profile（`fromStateForMode`）+ `Output.sneak()`；Bridge `set_input.sneak` 与 `player_state.sneaking/eyeHeight`。真实客户端证据（同 run）：稳态 0.06476=0.3000×WALK、height=1.500/eye=1.270、sneak+sprint 按 sneak 且 sprinting=false、8 方向平台边缘不坠落/WALK+SPRINT 掉落/backOff=0 掉落、1.50 净空通过/1.375 阻挡（精确 1.49 由引擎单测覆盖）、逐 tick 重放 VALID 误差 ≤2e-8 |
| `SWIM` / `CLIMB` | 明确 `UNSUPPORTED` | 当前 `groundNavigationEligible()` 排除水/熔岩/飞行/游泳/骑乘；不得假装可行；0.6.0 起 `CapabilityMatrix` 给出 `movement.swim`/`movement.climb` UNSUPPORTED+reason |
| 载具 `boat`/`minecart`/`horse` | 明确 `UNSUPPORTED` | `MovementMode` 无载具类型、`PlayerState.passenger` 被拒绝；0.6.0 `CapabilityMatrix` 以 `vehicle.boat`/`vehicle.minecart`/`vehicle.horse` 显式列出+reason；无载具观察/控制契约 |
| `FLY` / `LAVA` | 明确 `UNSUPPORTED` | `flying`/`inLava` 被 `groundNavigationEligible()` 排除；0.6.0 `CapabilityMatrix` 以 `movement.fly`/`movement.lava` 显式列出+reason |

**0.6.0 能力发现（additive，协议 1.0）**：`GeoPath3D.capabilityMatrix()` 返回不可变
`CapabilityMatrix`（`CapabilityEntry{id,status,reason}`，`CapabilityStatus = SUPPORTED | UNVERIFIED |
UNSUPPORTED`）。`Capabilities.supportsMovementMode()` 继续表示“支持的动作/执行原语或请求模式”；
`Capabilities.supportsRequestMode()` / `CapabilityMatrix.requestModeSupported()` 仅对 `WALK/SPRINT/SNEAK`
为 true——只有这些值可传给 `PlannerRequestBuilder.mode(...)`；`STEP_UP/STEP_DOWN/JUMP/FALL/WAIT/STOP/
LOOK_AT` 是动作/执行原语，作为 `mode()` 传入会以 `IllegalArgumentException: unsupported request movement
mode` 明确拒绝，不能被适配器从 `supportedMovementModes` 误推为请求模式。未知 capability id 返回
`Optional.empty()`，绝不当作 supported。内置矩阵不声明任何 UNVERIFIED 能力；SWIM/CLIMB/FLY/LAVA/载具
全部 UNSUPPORTED 且 reason 非空。详见 `docs/CAPABILITY-MATRIX.md`。

规划结果必须写明预期运动状态与必要条件（支撑、站立空间、移动模式、交互距离、朝向等）；
条件不满足时返回对应失败状态，不返回“大概能走”的路径。

## 13. 统一计划输出（§7.5 / 适配器面）

`PlanOutput`（计划在阶段 5 实现，作为适配器唯一消费的计划信封）：
`planId`、`protocolVersion`、`requestId`、`status`（`SUCCESS`/`PARTIAL`/`NO_PATH`/`UNREACHABLE`/
`START_BLOCKED`/`GOAL_BLOCKED`/`UNSUPPORTED`/`STALE`/`BUDGET_EXCEEDED`/`CANCELLED`/
`INVALID_INPUT`/`INTERNAL_ERROR`）、`path`、`actions`、`timedPath`、`trajectory`、`resolvedGoal`
（实际解析出的脚底位置、期望朝向 yaw/pitch、容差；mc-ai 用它验证“到达的是目标点”而不只是路径
终点）、`preconditions`（逐段：支撑、净空、移动模式、玩家状态、区块覆盖）、`expectedMotionState`
（终点脚底位置、速度、onGround、yaw）、`environmentVersion`/`regionVersion`、
`validUntilTick`/有效期、`statistics`、`diagnostics`。其中 `environmentVersion` 是规划快照内容版本
（`path.environmentRevision()`），`regionVersion` 是独立的 live token（worldToken/dimension/每区块
state+version+lifecycle）；二者不是同一个时钟，不直接互相比较，live 一致性由 `RegionVersion.matches`
/ `PathVersionGate` 判断。只有 `SUCCESS` 且验证通过（`Path.validationStatus == VALID`、动作/时序验证通过）的
计划可执行；其余状态不得进入执行层。现有 `PathResult`/`TimedPath`/`ActionTrajectory` 字段保留并
映射到 `PlanOutput`。

## 14. 动态环境与恢复的端口细节（§7.4）

`RecoverySession` 的端口（纯 Java，全部由 mc-ai 在客户端主线程实现/注入）：

- `RealState(player, vx, vy, vz, yawDegrees, manualTakeover, worldToken, dimension)`：每 tick 真实状态；
  `atRest()` 要求 onGround 且 |vx|,|vz| 小于静止阈值（阈值不在文档写死，由 `Capabilities.limits`
  暴露，例如 `atRestVelocityThreshold`）。
- `SnapshotSession`：分片采集句柄，`collectSlice(blocks)` 仅客户端线程调用（建议 ≤1024 块/tick），
  `isComplete()`、`inconsistency()`、`snapshot()`、`coverage()`、`completedVersion()`、
  `contentRevision()`、`cancel()`、`chunkStatus()`（`CHUNK_READY`/`CHUNK_UNLOADED`/`CHUNK_RELOADING`/
  `CHUNK_DATA_INCOMPLETE`/`CHUNK_VERSION_UNRELIABLE`）。
- `PlanHandle`：异步规划句柄，`done()`/`usable()`/`path()`/`version()`/`revision()`/`timedPath()`/
  `dynamicRevision()`/`cancel()`；新计划必须带 `TimedPath` 与动态 revision，并在发布前经
  `PlanScheduleGate`（计划领先上限由 `Capabilities.limits.maxScheduleLeadTicks` 暴露，当前实现
  值 600，不写死在契约里）与动态重校验。
- `Ports`：`startSnapshot(...)`、`startLocalSnapshot(...)`（默认同前者，恢复使用有界分片）、
  `submitPlan(generation, snapshot, start, goal)`（后台线程执行，客户端线程提交）、
  `liveVersion(...)`/`liveVersionForChunks(...)`、`changesBetween(envVersion)`、
  `supportsChangeTracking()`、`currentDynamicRevision()`、`dynamicRiskInEnvelope(nowTick, remainingVolumes)`
  （必须使用误差膨胀；UNKNOWN 视为风险返回 true）、可选 `localSnapshot(player)`。
- `Output(state, forward, sideways, yawDegrees, jump, releaseInput, readyPath, generation, version,
  coverage, revision, requestId, failure, detail, timedPath, dynamicRevision)`：mc-ai 按
  `state/releaseInput` 执行或释放输入；`readyPath` 仅在版本门禁通过后由 mc-ai 发布为新执行路径。
- 失败交接：`isTerminalFailure()` 时 mc-ai 立即释放输入，把 `failure()`（`ReplanFailureReason`）
  与 `failureDetail()` 上报任务层；手动接管（`manualTakeover`）立即释放控制并终止恢复。
- 失败原因枚举必须区分：版本不可靠/区块卸载/重载/数据不完整、规划失败、重试耗尽、玩家状态不稳定、
  手动接管等；不得用笼统失败掩盖原因。

## 15. 复杂移动程序（§7.5）

归属（采纳 mc-ai 侧建议，待双方确认）：
- **GeoPath3D** 负责空间/移动层面的程序模型与纯函数编译/求值：AST 只包含**可执行结构**
  `SEQUENCE, LOOP, NESTED_LOOP, CONDITIONAL, WAIT, TASK, SUBTASK, RETRY, FALLBACK` 和动作原语；
  `TASK/SUBTASK` 是带参数的命名子程序引用，受递归深度上限限制（`Capabilities.limits.maxProgramDepth`）；
  `PAUSE/RESUME/CANCEL/MODIFY` 是程序控制操作，由 mc-ai 调度，不属于 AST 节点；`MODIFY` 生成新版本时，
  GeoPath3D 只负责重新校验或展开新版本，不维护长期任务状态。`ProgramCompiler` 在给定快照/版本/能力下
  把移动子程序编译/展开为有界可执行步骤（每步是移动计划/动作/等待或子程序调用），并做静态校验
  （节点数、迭代上限、递归深度、取消检查、依赖条件、版本）；`ConditionEvaluator` 对 mc-ai 提供的
  标准化状态求值（空间位置/区域、玩家状态、方块状态、实体观测、tick/迭代计数、AND/OR/NOT 组合），
  不直接访问游戏。
- **mc-ai** 负责任务生命周期与调度（`mc-ai-tasks`）：外部 Agent 协议、任务创建/运行/暂停/恢复/
  取消/修改、跨域步骤（交互/容器/插件）、权限、持久化；每个移动步骤调用 GeoPath3D 规划/程序求值，
  每 tick 把真实状态喂给 `NavigationExecutionController` 并执行 `Output`。mc-ai 不重复实现移动层
  循环/条件运行时；GeoPath3D 不实现长期任务调度、不访问游戏、不做外部协议。
- 程序状态（由 mc-ai 任务运行时维护）：`programId`、`programVersion`（每次 MODIFY 递增）、
  `stepIndex`、`iterationCounters`（有界）、`state`（CREATED/RUNNING/PAUSED/COMPLETED/FAILED/
  CANCELLED）、`errorCode`、`result`。
- 语义：无限循环必须是有界迭代 + 每步取消检查，不能无限递归；PAUSE/RESUME 保持当前步骤与计数器；
  CANCEL 释放控制并终止；MODIFY 生成新版本，旧版本按 generation 作废，GeoPath3D 重新校验/展开；
  RETRY 有次数上限，FALLBACK 在失败时切换分支；所有条件/动作失败都有明确错误码。
- 第一阶段只定义 AST/接口与校验规则；实现放在阶段 6，并以真实客户端验证。

## 16. 交互操作规划（§8）

GeoPath3D 提供纯 Java `InteractionPlanner`（不执行操作、不认 Minecraft 方块/物品语义）：
- `PlacePlan`：输入目标方块描述（mc-ai 提供的不透明 `BlockDescriptor`）、目标坐标/面/边缘/角落、
  放置规则/约束（由 mc-ai 提供）、交互距离与眼高；输出可站立候选点、期望 yaw/pitch、交互距离检查、
  视线/遮挡检查（基于真实碰撞形状）、目标位置可替换/碰撞检查、前置条件、结构化期望后置状态、
  有效性（环境版本/RegionVersion）。
- `BreakPlan`：输入目标坐标与方块描述；输出可操作站位候选、面向角度、有效交互距离、操作条件、
  期望消失状态；mc-ai 执行并确认方块消失/掉落物/物品栏变化。
- `ContainerPlan` / `EntityInteractPlan`：输入容器方块或实体 id/位置/形状；输出站位候选、对准
  yaw/pitch、交互距离、视线检查、期望交互目标；mc-ai 打开/关闭容器、读取内容或与实体交互并用
  实际游戏反馈验证。
- **结构化验证字段**（所有操作计划共用，不得只给不透明描述）：`verification` 包含
  `blockPos`（目标方块坐标，可为 null）、`expectedState`（期望状态描述，`BlockDescriptor` 语义仍由
  mc-ai 定义）、`timeoutTicks`（验证超时 tick）、`verifyMethod`（枚举：`BLOCK_CHANGED` /
  `ITEM_DELTA` / `SCREEN_OPENED` / `ENTITY_INTERACTED`）、可选 `expectedItemDelta`/`expectedScreen`；
  mc-ai 执行后按 `verifyMethod` 用真实游戏反馈验证，未验证通过不得报告成功。
- 统一沿用第 3 节坐标/单位、第 4 节版本/覆盖语义；未知/不支持返回 `UNSUPPORTED`/`UNKNOWN`；
  失败不得以“已发送操作”当作成功。当前状态：未实现，排期阶段 6；第一阶段先定接口与测试计划。

## 17. 第一轮范围与实现排期

- 第一轮（当前）：阶段 0 审计报告 + 阶段 1 接口契约（本文件 rev3）+ 能力/测试证据；**不做大规模
  重构**；完成 `ProtocolVersion` 常量、GitHub Release 打包（0.1.0 制品 + SHA-256）与契约互审。
- 阶段 5（集成）：`Capabilities`、`PlanOutput`、版本/能力校验、与 mc-ai 适配器联调；首轮端到端
  通过后发 1.0.0。**实现进度**：0.2.0 已实现 `Capabilities`、`GoalSpec`/`GoalResolver`（§11）与
  `PlanOutput`（§13 基础字段），详见 `docs/STAGE5-ENGINE-APIS.md`；0.3.0 补齐 `TimedPath`/
  `RegionVersion`/`validUntilTick` 在 `PlanOutput` 中的映射，并实现 §15 `ProgramCompiler`/
  `ConditionEvaluator` 与 §16 `InteractionPlanner`，详见 `docs/STAGE6-PROGRAM-INTERACTION.md`。
- 阶段 6（复杂动作/任务程序/交互）：`GoalSpec`/`GoalResolver`（已在 0.2.0 实现）、`SPRINT`/`SNEAK`
  （0.5.0 起已支持并加入 `Capabilities`；见 §12）、`ProgramCompiler`/`ConditionEvaluator` 与 `InteractionPlanner`（已在 0.3.0 实现
  纯 Java 规划/校验部分）；`SWIM`/`CLIMB` 保持 `UNSUPPORTED` 直到有真实能力与验证。
- 阶段 7：GeoPath3D 只提供可扩展的规划能力接口（插件/能力扩展点），不参与 mc-ai 插件运行时。
- 阶段 8：与 mc-ai 联合做内存/CPU/GC/长稳优化；GeoPath3D 侧继续保证有界缓存、有界搜索与可取消。

## 18. 变更记录（补充）

| 协议版本 | 日期 | 变更 | 双方确认 |
|---|---|---|---|
| 1.0（草案 rev3） | 2026-12-27 | 补 §11 GoalSpec、§12 移动模式与能力查询、§13 PlanOutput、§14 恢复 Ports、§15 复杂程序归属、§16 交互规划、§17 排期；§2 增加 sources.jar 与 manifest 属性 | 已评审 |
| 1.0（草案 rev3 修订） | 2026-12-27 | 采纳 mc-ai 评审：§15 AST 去掉控制操作、TASK/SUBTASK 带参+递归上限；§11 站位来自真实支撑面、yaw/pitch 由眼睛到目标点；§13 增加 resolvedGoal；§16 结构化 verification 字段；§14 阈值/上限由 Capabilities.limits 暴露 | 待 mc-ai 最终确认 |
| 1.0（实现 0.3.3） | 2026-12-27 | `PathVersionGate`：区块版本变化但变更记录为空时保守 STALE（不再放行）；新增变更门禁集成测试覆盖 3×3×3 受影响区域、ChangeRange 完整性、不可靠版本、区块生命周期与 controller 继续/失效 | 已确认：mc-ai 0.3.9 探针回归（`deaf6c0` / run `52134700785`，15 job 全绿） |
| 1.0（实现 0.3.4） | 2026-12-27 | `CompactTemporalActionPlanner` 失败诊断：`no time-expanded path within budget` 增加 `edgeRejected`/`horizonRejected`/`supportRejected`/`firstEdgeReject`；`predictionWindowEnd` 是到达时间上限（不是实体观测窗口），须覆盖预计到达 tick | 已确认：mc-ai 0.3.9 探针回归（`deaf6c0` / run `52134700785`，15 job 全绿） |
| 1.0（实现 0.3.5） | 2026-12-27 | `NavigationExecutionController.setJumpLaunchWindowTicks(int)`（默认 3，范围 1..40）：IPC 桥接抖动下允许 jump 输入晚几个 tick 生效；新增 JumpLaunchWindowTest | 已确认：mc-ai 0.3.9 探针回归（`deaf6c0` / run `52134700785`，15 job 全绿） |
| 1.0（实现 0.3.6） | 2026-12-27 | `RecoverySession` 移动中玩家容错：快照完成、规划中、恢复前玩家仍在滑动/离地时不再直接 FAILED，改为走有界重试回到 INVALIDATED（重新刹车/采集/规划），重试耗尽才报 PLAYER_STATE_UNSTABLE；状态机补 `SNAPSHOT_REFRESH→INVALIDATED`、`PLANNING→INVALIDATED`；新增 3 项移动玩家测试 | 已确认：mc-ai 0.3.9 探针回归（`deaf6c0` / run `52134700785`，15 job 全绿） |
| 1.0（实现 0.3.7） | 2026-12-27 | 时间扩展规划器（CompactTemporal/CompactSipp/Temporal/Sipp）状态锚定到起点整数格：动作终点误差不再随路径累积；近距离（≤1.5 格）直接尝试精确目标动作，离格目标无需吸附；无动态障碍时不生成 WAIT 转移（中等长度平地路径不再耗尽预算）。新增 9 格平地回归测试，更新 Phase33/Phase35 期望 | 已确认：mc-ai 0.3.9 探针回归（`deaf6c0` / run `52134700785`，15 job 全绿） |
| 1.0（实现 0.3.8） | 2026-12-27 | `InteractionPlanner.planPlace` 站位排除“玩家碰撞箱与目标格相交”的位置（原版服务端拒绝在玩家碰撞箱内放方块），在完整环形采样上先过滤再排序，不再被最近的 8 个候选截断；新增 `placeStandsNeverOverlapTheTargetCell` 测试 | 已确认：mc-ai 0.3.9 探针回归（`deaf6c0` / run `52134700785`，15 job 全绿） |
| 1.0（实现 0.3.9） | 2026-12-27 | 仅性能优化（阶段 8 step 3b）：动作生成/验证/动态规划热路径零分配改造，无协议/门禁/语义变化；新增向后兼容的 default/重载方法（`SpatialIndex.forEachBox`、`EnvironmentMotionQuery.atFeet/velocityMultiplierAt(double×3)`、`SupportModel.isSupported(profile,x,y,z)`、`SupportSurfaceIndex.anyMatch(double×6,…)`、`DynamicObstacle.boundsOverBox`、`CollisionDetector.tolerance()`、`WaitAction.validTicks/buildPrefix`）；697/697 测试通过，新旧构建输出逐位对拍一致，详见 `docs/STAGE8-PERFORMANCE-BASELINE.md` §7–§8 | 已确认：mc-ai pin 切 0.3.9，15 个 `geopath-*` 探针全绿（mc-ai `deaf6c0` / run `52134700785`，2026-12-28） |
| 1.0（实现 0.4.0） | 2026-12-28 | 阶段 7 引擎侧：新增 `io.geopath3d.api.extension.PlanningExtension` 可扩展规划能力接口（目标解析接管、能力表合并、校验），`GeoPath3D` 增加 `GeoPath3D(ContactPolicy, List<PlanningExtension>)`、`withExtensions(...)`、`extensions()`，`capabilities()` 合并扩展声明；无协议字段/门禁/语义变化，旧构造与默认能力表不变；704/704 测试通过，详见 `docs/STAGE7-EXTENSION-API.md` | 待 mc-ai 确认 |
| 1.0（实现 0.4.1） | 2026-12-28 | 阶段 7/8 引擎侧 SPRINT/SNEAK 支持（PHASE-40）：`MotionParameters` 新增 `sprintGroundSpeedFactor`/`sneakGroundSpeedFactor`/`sneakEdgeBackOff`（旧 15 参兼容构造保持旧行为）；`JumpDynamics.State` 新增 `sneaking`（5 参兼容构造）；`ActionGenerator.generate(...,mode)`/`ActionMotionChecker(...,mode)`/`ActionVerifier` 模式重放/`MinecraftPlayerProfiles.fromStateForMode`（SNEAK 1.5 高）/`NavigationExecutionController.Output.sprint()/sneak()`；`Capabilities` 暂不变（SPRINT/SNEAK 仍 UNSUPPORTED，等真实客户端探针通过）；709/709 测试，旧输出逐位一致；详见 `docs/SPRINT-SNEAK-ENGINE.md` | 待 mc-ai 真实客户端探针 |
| 1.0（实现 0.4.2） | 2026-12-28 | 阶段 7 扩展 API 外部可用性验证与补全：`PlanningExtension.plan(planKind, request)` 自定义计划钩子；`GeoPath3D.planOutput(planKind, request, ...)` 与 `planOutput(planKind, request, spec, ctx, ...)`（组合目标解析），facade 对扩展返回路径做独立重验/快照 revision 检查，伪造体积返回 INTERNAL_ERROR、未处理 kind 返回 UNSUPPORTED；`resolveGoal(null, ctx)` 改为先抛 IAE（不再把 null ctx 传给扩展）；新增外部消费者示例 `examples/extension-consumer/` 与 CI `external-consumer.yml`（只用发布 jar 编译运行，jdeps 检查无外部依赖）；协议字段/语义不变，714/714 测试；详见 `docs/EXTERNAL-CONSUMER-GUIDE.md` | 待 mc-ai 确认 |
| 1.0（实现 0.4.3） | 2026-12-28 | 阶段 7/8 引擎侧：`PlannerRequestBuilder.mode(MovementMode)`（默认 WALK，支持 SPRINT/SNEAK，其余/无 motion profile 抛 IAE）与 `PlannerRequest.mode()`，`withGoal` 保留模式；facade `plan`/`planOutput` 产出带 `params.mode` 的动作路径（WALK 输出逐位不变）；717/717 测试，详见 `docs/SPRINT-SNEAK-ENGINE.md` §8 | 待 mc-ai 真实客户端探针 |
| 1.0（实现 0.4.4） | 2026-12-28 | 阶段 8 step 7：`DynamicObstacle.isTimeInvariant(t0,t1)` 默认 false，`ConstantVelocityObstacle` 零速度+零误差+有效期内返回 true；两个时间规划器（Compact/参考）在全部障碍时间不变时跳过 WAIT 展开（移动/未知障碍不变）；无协议字段/门禁/语义变化；720/720 测试、旧构建动作与移动 WAIT 输出逐位一致；详见 `docs/STAGE8-PERFORMANCE-BASELINE.md` §14 | 待 mc-ai 确认 |
| 1.0（实现 0.4.5） | 2026-12-28 | 阶段 8 step 8：动作物化/支撑查询剩余分配优化（相同控制复用 Control 记录、params 用不可变 Map、SupportModel supplier 构造期缓存）；无 API 签名/语义变化，旧构建动作 1316 行 + WAIT 206 行逐位一致；720/720 测试；详见 `docs/STAGE8-PERFORMANCE-BASELINE.md` §15 | 待 mc-ai 确认 |
| 1.0（实现 0.4.5 后修订） | 2026-12-28 | PHASE-44 动态预测/恢复门禁修复（先红后修）：UNKNOWN 运动保守包络改为按 `(hi - observedTick)` 计算最坏位移（原按查询区间宽度会低估延迟窗口、可能漏掉实体风险）；`RecoverySession` 动态风险回调不再被 `currentDynamicRevision()==null` 跳过；新增 2 项回归测试；无公开 API 签名/协议变化；722/722 测试；新增 `api-compat` 公开 API 签名门禁（v0.4.1 基线）与 0.4.1→0.4.5 兼容性摘要 `docs/COMPATIBILITY-0.4.1-TO-0.4.5.md` | 待 mc-ai 确认 |
| 1.0（实现 0.4.6） | 2026-12-28 | 发布 0.4.6：包含 PHASE-44 两处运行时修复（UNKNOWN 运动保守包络按观测时刻锚定计算延迟窗口最坏位移；恢复动态风险回调不再因 revision 不支持被跳过）；公开 API 签名与 0.4.5 完全相同、协议 1.0 与门禁字段不变、`Capabilities` 仍不含 SPRINT/SNEAK；722/722 测试；详见 `docs/COMPATIBILITY-0.4.1-TO-0.4.5.md` §7 | 待 mc-ai 确认 |
| 1.0（实现 0.4.6 后修订/PHASE-45） | 2026-12-28 | 边界补测与修复（先红后修 `f6a5757`→`abb34d6`）：`EntityObservation` 拒绝负/无限 `errorRatePerTick`（NaN 仍是 UNKNOWN）；`PathVersionGate` 要求每个变化的 path chunk 被完整变更记录的 affected 区域覆盖，否则保守 STALE；`RecoverySession` 非计划 Output 携带当前 generation 与 requestId（原为 0）；725/725 测试；无公开 API 签名/协议/门禁字段变化；`Capabilities` 仍不含 SPRINT/SNEAK；详见 `docs/PHASE45-BOUNDARY-HARDENING.md` | 待 mc-ai 确认 |
| 1.0（实现 0.4.6 后修订/PHASE-46） | 2026-12-28 | SNEAK/SPRINT 引擎侧边界补测（先红后修）：`SprintSneakBoundaryTest` 8 项覆盖潜行四向/对角边缘保护、`sneakEdgeBackOff=0` 掉落下落、1.50/1.49/1.51 净空边界与 1.5 碰撞箱、1.3/0.3 速度因子与 profile/with* 一致性、潜行取消疾跑与疾跑跳 boost 隔离、`ActionTrajectoryVerifier` mode 篡改/错误 profile 拒绝；修复 `ActionMotionChecker` 构造拒绝非 WALK/SPRINT/SNEAK mode（IAE）、`fromStateForMode` 拒绝 null mode（IAE）；733/733 测试；无公开 API 签名/协议/门禁字段变化；`Capabilities` 仍不含 SPRINT/SNEAK；0.5.0 开表清单见 `docs/0.5.0-CAPABILITY-OPEN-CHECKLIST.md`，详见 `docs/SPRINT-SNEAK-ENGINE.md` §9 | 待 mc-ai 真实客户端探针 |
| 1.0（实现 0.4.7） | 2026-12-28 | 发布 0.4.7：收录 PHASE-45（`EntityObservation` 负/无限 errorRate 拒绝、`PathVersionGate` 逐 path chunk 要求解释性变更记录否则保守 STALE、`RecoverySession` 非计划 Output 带 generation/requestId）与 PHASE-46（`ActionMotionChecker`/`fromStateForMode` mode 校验、8 项 SNEAK/SPRINT 边界测试）；公开 API 签名与 0.4.6 完全相同、协议 1.0/门禁字段不变、`Capabilities` 仍不含 SPRINT/SNEAK（UNSUPPORTED）；733/733 测试；详见 `docs/COMPATIBILITY-0.4.1-TO-0.4.5.md` §8、`docs/PHASE45-BOUNDARY-HARDENING.md`、`docs/SPRINT-SNEAK-ENGINE.md` §9 | 待 mc-ai 确认 |
| 1.0（0.5.0 开表复核，2026-12-28） | 2026-12-28 | mc-ai 真实客户端 SPRINT/SNEAK 探针复核（PR #120 merge `4460a7e`/head `1491d0f`，mode run `52301160961` job `161748630564`；全量 run `52309919636`；pin 0.4.7 PR #123 merge `36faa8a`）：**2.1 通过**（既有 geopath-* + pin 0.4.7 全绿）；**2.2/2.4 不通过**（探针 `speed=distance/movingTicks` 口径错误、SPRINT 累计距离 5.550 > 净位移 3.924 被回退放大，WALK 0.0594 b/t 仅引擎/原版稳态 0.21535 的 ~28%，客户端日志 0.0535 b/t 需排查输入注入/节拍）；**2.5/2.6/2.8 部分通过**（SNEAK 边缘不坠落、1.5 净空通过/站立被挡、sprint/sneak 状态出现，但缺对照/1.49 失败/bbox+eye/清零恢复）；**2.3/2.7/2.9 未做**；**2.10 RSS 超 ~1GB 预算**（rendered 1.11–1.28GB、headless 1.09–1.16GB，无硬件 GPU）。结论：**不开表**，`Capabilities` 保持 SPRINT/SNEAK UNSUPPORTED，不发 0.5.0；详见 `docs/0.5.0-REVIEW-2026-12-28.md` | 未通过 |
| 1.0（0.5.0 开表复核 · 第二轮，2026-12-28） | 2026-12-28 | **复核通过（2.10 按管理员判定不阻塞）**。mc-ai PR #125 merge `cd96dda` / head `1064cb6` / 探针 `6ea173a` / run `52340232591`（job `161882076938` 全绿；PR run `52341661767` 全绿）；GeoPath3D 复核通过（`docs/0.5.0-REVIEW-R2-2026-12-28.md`，本地 733/733、API 与 v0.4.7 快照一致）。2.1–2.9 全部通过：稳态速度 WALK 0.21586 / SPRINT 0.28062(1.3000×) / SNEAK 0.06476(0.3000×)、sneak+sprint 0.3000×、height 1.500/eye 1.270；jump boost SPRINT 0.2 其余 0；边缘 8 方向站住/WALK-SPRINT 掉落/backOff=0 掉落；1.50 净空通过 + 1.375 净空阻挡（精确 1.49 不可用原版块表达，引擎单测覆盖）；逐 tick 重放 VALID 误差 ≤2e-8/容差 1e-6、tamper INVALID；OUTPUT NORMAL/PAUSE/FAIL 全部 cleared=true（`sprintInput/sneakInput=true` 为执行期累计 seen，非终态，`cleared` 单独校验 release 后回显清零）；能力门禁 adapter 拒绝 undeclared SPRINT/SNEAK、探针不再伪造 Caps；2.10 RSS 超 1GB/无硬件 GPU 由管理员判定不阻塞。**双方确认：同意进入 0.5.0 开表流程**；本轮未改 `Capabilities`、未发 0.5.0 | 通过 |
| 1.0（实现 0.5.0） | 2026-12-28 | **0.5.0 开表并发布**：`GeoPath3D.CAPABILITIES.supportedMovementModes` 加入 `SPRINT`、`SNEAK`（`SWIM`/`CLIMB` 保持缺席），`motionModel` 文案更新为 `ground_per_tick_discrete (WALK/STEP_UP/STEP_DOWN/JUMP/FALL/LAND/WAIT/SPRINT/SNEAK); SWIM/CLIMB unsupported`；协议仍 1.0、公开 API 签名与 v0.4.7 完全相同（`api-compat/public-api-v0.5.0.txt`）；依据：mc-ai PR #125 merge `cd96dda` / head `1064cb6` / run `52340232591` job `161882076938`（2.1–2.9 全过，2.10 按管理员判定不阻塞）与 GeoPath3D 第二轮复核 `docs/0.5.0-REVIEW-R2-2026-12-28.md`，双方确认记录见上；测试 733/733；tag `v0.5.0` → commit `ec8981c`，release run `52348247242` success；`geopath3d-0.5.0.jar` 793076 B / 392 classes / SHA-256 `0b790f7c6b64faa4f5c3ac825770111d0f3df243b4b3c87ddfff5d8ca7ce7b44`，sources 370727 B / SHA-256 `0645fddcc3c85323f92c8087dde4e8b7a9e2256fa3b99a7e4e74d67ec2224bb9`；CI build `52348238350`、api-compat `52348238413`、external-consumer `52348238361`、benchmark-stage8 `52348238454`、benchmark `52348238362`、benchmark-phase2 `52348238486` 全绿；待 mc-ai 升 pin 0.5.0 并验证开表后能力声明/facade mode | 双方确认通过 |
| 1.0（实现 0.6.0） | 2026-01-02 | **0.6.0 显式能力矩阵（additive API，协议仍 1.0）**：新增 `CapabilityStatus`/`CapabilityEntry`/`CapabilityMatrix` 与 `GeoPath3D.capabilityMatrix()`；`Capabilities` 新增 `supportsRequestMode(MovementMode)` / 静态 `requestModeSupported`。内置矩阵列出支持的地面动作/执行原语（`movement.walk/sprint/sneak/step_up/step_down/jump/fall/wait/stop/look_at`）并将 `movement.swim/climb/fly/lava` 与 `vehicle.boat/minecart/horse` 标为 UNSUPPORTED+reason；明确 request-mode 仅 WALK/SPRINT/SNEAK，`STEP_UP/JUMP/FALL/WAIT/STOP/LOOK_AT` 是 action/执行原语（传入 `mode()` 会 IAE，不静默降级）。无 Minecraft/Fabric 依赖、无行为门禁放宽；旧 733 测试保留 + 新增能力矩阵/请求模式/拒绝测试；详见 `docs/CAPABILITY-MATRIX.md`、`api-compat/public-api-v0.6.0.txt`；0.5.0 真机 SPRINT/SNEAK 证据不变 | 待 mc-ai 升 pin 0.6.0 并做三版本真实客户端验证；SWIM/CLIMB/载具契约建议见能力矩阵 §3 |
