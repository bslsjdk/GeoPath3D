# GeoPath3D × mc-ai 集成契约（草案 v1.0）

状态：**草案**，由 GeoPath3D（Agent A）起草，待 mc-ai（Agent B）逐条评审后定稿。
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

- GeoPath3D 在 GitHub Releases 发布带版本号的 jar（`geopath3d-<version>.jar`）并附
  `SHA-256`。mc-ai 按固定版本号升级，不跟随分支漂移。
- 制品版本节奏（双方已确认）：首个联调制品从 `0.1.0` 起步；接口定稿时协议版本锁定 `1.0`；
  mc-ai 适配模块实现完、第一轮端到端联调通过后再发布制品 `1.0.0`。
- jar 内携带协议版本常量 `io.geopath3d.api.ProtocolVersion`：
  - `MAJOR`：不兼容变更（字段语义、拒绝规则、坐标/单位、接口签名）。
  - `MINOR`：向后兼容的新增（新方法、新可选字段、新能力）。
  - `VERSION = "MAJOR.MINOR"`，同时写入 `META-INF/MANIFEST.MF` 与 `docs/INTEGRATION_CONTRACT.md`。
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
| 1.0（草案 rev2） | 2026-12-27 | 采纳 mc-ai 评审：制品 0.1.0 起步、tick 基准写死、空碰撞返回 null、helper 归属与调用方式、chunkState 语义、reliableChunkVersions 按路线能力、仅 Java 接口 | 待 mc-ai 确认 rev2 |
