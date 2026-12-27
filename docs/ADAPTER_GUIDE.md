# mc-ai 适配器接入指南（GeoPath3D 0.3.x，协议 1.0）

面向 mc-ai 侧 `mc-ai-geopath` 适配模块。GeoPath3D 只提供纯 Java 规划/校验/求值；所有真实游戏
读写、输入执行与结果验证由 mc-ai 完成。契约字段定义见 `docs/INTEGRATION_CONTRACT.md`。

## 1. 依赖与版本校验

- 依赖固定版本 `geopath3d-<version>.jar`（GitHub Release + `SHA256SUMS` 校验），只有
  `mc-ai-geopath` 可 `import io.geopath3d.*`。
- 启动时校验：`ProtocolVersion.isCompatible(ProtocolVersion.MAJOR)`；不一致拒绝加载。
- 能力查询：`new GeoPath3D().capabilities()` → 目标类型、移动模式、动作、限制（不要硬编码阈值）。

## 2. 坐标、单位与 tick 基准

- 世界坐标右手系，单位方块；玩家位置是脚底中心 `(x,y,z)`，AABB 由 `PlayerState` 给出。
- 方块坐标 `(bx,by,bz)` 代表 `[bx,bx+1)×[by,by+1)×[bz,bz+1)`。
- 速度 方块/tick；yaw 0=+Z 顺时针（90=-X），pitch 正=向下。
- tick 必须是 mc-ai 自己维护的会话内单调计数（不要用世界时间）；`PlayerState`/`EntityObservation`/
  `TimedPath`/`NavigationExecutionController.Input` 共用同一基准。

## 3. 实现 `WorldStateSource`（只在客户端主线程调用）

```java
final class BridgeWorldStateSource implements WorldStateSource {
    @Override public ChunkState chunkState(int bx, int bz) {
        // 区块存在且 FULL -> LOADED；否则 UNLOADED（不要等加载）
    }
    @Override public Shape3D collisionShapeAt(int bx, int by, int bz) {
        // 仅对 LOADED 区块调用；返回世界坐标多盒（BoxShape/CompoundShape）
        // 空气/无碰撞/越界 -> 返回 null（不要返回零体积盒，不要合并外接盒）
    }
    @Override public SurfaceProperties surfacePropertiesAt(int bx, int by, int bz) {
        // 读真实 BlockState 的摩擦/速度/跳跃乘子；模组方块/流体/读不到 -> null 或 SurfaceProperties.UNKNOWN
    }
    @Override public long environmentVersion() { /* 任何方块/形状变化递增 */ }
    @Override public long chunkVersion(int bx, int bz) { /* 区块内容变化递增 */ }
    @Override public boolean reliableChunkVersions() { /* 钩子覆盖所有变化才 true，否则 false */ }
    @Override public long chunkLifecycleVersion(int bx, int bz) { /* 加载/卸载/整包刷新递增 */ }
    @Override public Object worldIdentity() { /* 每个世界会话唯一 token */ }
    @Override public String worldDimension() { /* 如 minecraft:overworld */ }
    @Override public int minY() { /* 世界最低可建筑 Y */ }
    @Override public int maxY() { /* 世界最高可建筑 Y */ }
}
```

变更历史（可选但强烈建议）：`supportsChangeTracking()=true`、`changesSince(version)` 返回完整
`BlockChange` 列表（含邻接形状受影响的邻居/整列区块）；无法证明完整时返回 `null`（核心按不完整保守
STALE）。`reliableChunkVersions()=false` 时核心保守失效，不会把不可靠版本当一致。0.3.3 起：路径区块
版本变了但变更记录为空（`complete=true` 且列表空）也按保守 STALE 处理，因此版本号递增必须配一条
能解释它的 `BlockChange`；mc-ai 现有“版本递增 + 3×3×3 受影响区域记录”满足该要求。

## 4. 增量采集快照（客户端线程，有界分片）

```java
IncrementalSnapshotCollector collector = new IncrementalSnapshotCollector(
        source, worldToken, dimension,
        minX, minY, minZ, maxX, maxY, maxZ,
        1024); // 每 tick 最多采集块数，建议 <= 1024
// 每个客户端 tick 调一次：
collector.collectSlice(1024);
if (collector.isComplete() && collector.isConsistent()) {
    var built = collector.build();               // snapshot()/coverage()/revision()
    EnvironmentSnapshot snapshot = built.snapshot();
    ChunkCoverage coverage = built.coverage();
    RegionVersion version = collector.completedVersion(); // 发布/执行门禁用的 live token
}
```

`isComplete()` 在取消后为 false；`inconsistency()` 非空时不得规划（世界在采集期间变化）。
需要更大区域时按 `blocksPerSlice` 跨 tick 采集，不要在单 tick 内扫全图。

## 5. 目标解析 + 规划 + 统一输出

```java
GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);
PlayerState player = capturePlayer(); // 脚底中心、宽高、onGround/water/lava/flying/swimming/passenger
MovementProfile profile = MinecraftPlayerProfiles.fromState(player, motionParameters, snapshotQuery, true);
// 注意：profile 必须与 snapshot/玩家状态匹配；不支持的状态会抛异常或返回 UNSUPPORTED

GoalContext ctx = new GoalContext(snapshot, player, playerYawDegrees, sessionTick,
        entityObservations, profile, 4.5, 1.62);
GoalSpec spec = new GoalSpec.WorldPosition(new Vector3(x, y, z));
GoalResolution res = api.resolveGoal(spec, ctx);
if (!res.resolved()) { /* UNREACHABLE/GOAL_BLOCKED/UNLOADED/UNSUPPORTED/UNKNOWN_ENTITY */ }
ResolvedGoal goal = res.best(); // feetPosition + 期望朝向 + 容差（用于到达验证）

PlannerRequest request = api.request()
        .start(player.feet()).goal(goal.feetPosition())
        .profile(profile).environment(snapshot)
        .grid(GridSpec.uniform(Vector3.ZERO, 0.5, snapshot.worldBounds()))
        .algorithm(SearchAlgorithm.ASTAR)
        .budget(SearchBudget.unlimited())
        .build();

PlanOutput out = api.planOutput(request, spec, ctx, requestId,
        version,          // 真实 RegionVersion（采集完成时捕获）
        timedPath,        // 时序动作计划有则传，静态路径传 null
        validUntilTick);  // 显式有效期；传 -1 且带 timedPath 时默认 planStartTick + maxScheduleLeadTicks(600)
if (!out.executable()) { /* 按 out.status()/diagnostics() 处理；不要执行非 SUCCESS 或未验证路径 */ }
```

要点：

- `out.environmentVersion()` 是**规划快照内容版本**（`path.environmentRevision()`）；`out.regionVersion()`
  是独立的 live token（含 worldToken/dimension/每区块 state+version+lifecycle），两者不是同一个时钟，
  不要互相比较。
- 拒绝规则：`regionVersion.reliable()==false` → STALE；`timedPath` 的 revision 或 waypoints 与规划路径
  不一致 → STALE；带 `GoalSpec` 时 `ctx.snapshot().revision() != request.snapshot().revision()` → STALE；
  目标解析失败直接返回 `UNREACHABLE/GOAL_BLOCKED/UNLOADED/UNSUPPORTED`，不规划。
- `TimedPath` 来自 `TemporalActionPlanner`/`SippActionPlanner` 的结果；`PlanOutput.timedPath()` 会带上
  `planStartTick/arrivalTick/dynamicRevision`，`preconditions` 含 `timed_path` 与 `region_version`。
- `TemporalActionPlanner.Result` 可直接 `api.planOutput(result, requestId, regionVersion, validUntilTick)` 包装。

## 6. 执行循环（`NavigationExecutionController`）

```java
NavigationExecutionController controller = new NavigationExecutionController();
controller.start(new NavigationExecutionController.ExecutionHandle(
        out.planId(), out.path(), worldToken, dimension, out.regionVersion(), coverage));

// 每个客户端 tick（主线程）：
boolean frontBlocked = ...;                       // 真实方块碰撞形状检查玩家前方
boolean supported = LocalSupportQuery.isSupported(source, player);   // 真实多盒支撑
boolean coverageValid = coverage.covers(player.box());
boolean manualTakeover = inputAdapter.pollManualTakeover();
RegionVersion live = RegionVersion.captureForChunks(source, worldToken, dimension,
        RegionVersion.pathChunkKeys(out.path().waypoints(), margin));
WorldStateSource.ChangeRange range = source.changesBetween(baselineEnvVersion);
NavigationExecutionController.Output o = controller.tick(
        new NavigationExecutionController.Input(player, worldToken, dimension, live,
                frontBlocked, supported, coverageValid, manualTakeover, System.nanoTime(),
                range.changes(), range.complete(), range,
                playerVelocity.x, playerVelocity.y, playerVelocity.z));
if (o.state() == NavigationExecutionController.State.RUNNING && !o.releaseInput()) {
    inputAdapter.apply(o.forward(), o.sideways(), o.yawDegrees(), o.jump());
} else {
    inputAdapter.release(); // 非 RUNNING 或 releaseInput 必须释放控制
}
```

- `Input` 字段全部由 mc-ai 在客户端主线程算好传入（controller 不读世界）。
- `supported` 用 `LocalSupportQuery.isSupported(source, player)`；`coverageValid` 用
  `ChunkCoverage.covers(player.box())`；`regionVersion` 用 `RegionVersion.captureForChunks`。
- 路径失效（STALE）/到达（ARRIVED）/失败（FAILED）后按状态处理；手动接管立即释放输入并终止。
- 动作路径的 `Output` 还包含 `jump`、`actionPhase`、`actionKind`，按 `o.jump()` 处理单 tick 跳跃。
- **动作时序对齐**：每个真实客户端 tick 恰好调用一次 `controller.tick`（按 `player_state` 的 tick
  顺序，不跳过、不把积压消息一次性补调），并在下一客户端 tick 玩家物理之前应用 `forward/sideways/
  yaw/jump`；`jump=true` 只应生效一个 tick。桥接有 1~3 tick 抖动时，可在控制器上
  `setJumpLaunchWindowTicks(6)`（默认 3，范围 1..40）——超过窗口仍未离地会安全 FAILED 并释放输入；
  不要把窗口当成“没收到输入也能过”。

## 7. 恢复（`RecoverySession`）

- 构造：`new RecoverySession(maxAttempts, coalesceTicks, blocksPerSlice, maxTicks)`；注入 `Ports`：
  - `startSnapshot(...)`/`startLocalSnapshot(...)`：返回 `SnapshotSession`，每 tick 客户端线程
    `collectSlice(blocks)`（≤1024）；`chunkStatus()` 返回 CHUNK_* 诊断；
  - `submitPlan(generation, snapshot, start, goal)`：后台规划，返回 `PlanHandle`（必须带
    `timedPath()` 与 `dynamicRevision()`）；
  - `liveVersion(...)`/`liveVersionForChunks(...)`、`changesBetween(envVersion)`、`supportsChangeTracking()`；
  - `currentDynamicRevision()` 与 `dynamicRiskInEnvelope(nowTick, remainingVolumes)`：必须误差膨胀，
    UNKNOWN 视为风险返回 true；
- 每 tick 构造 `RealState(player, vx, vy, vz, yaw, manualTakeover, worldToken, dimension)` 调
  `session.tick(...)`；按 `Output.state/releaseInput` 执行或释放；`readyPath` 仅在版本门禁通过后
  由 mc-ai 发布为新执行路径；`isTerminalFailure()` 时释放输入并上报 `failure()/failureDetail()`。
- **移动中的玩家**：0.3.6 起，快照采集完成、PLANNING 期间或 READY_TO_RESUME 之前若玩家仍在滑动/
  离地，恢复不再直接 FAILED，而是取消当前采集/规划并回到 INVALIDATED 重新刹车/采集/规划（受
  `maxAttempts` 有界重试约束，耗尽才报 `PLAYER_STATE_UNSTABLE`）。适配器仍必须：进入恢复即释放
  输入（尤其当屏幕打开时 `set_input/release_input` 可能不被应用，需先关闭屏幕或确认命令生效）、
  每个真实 tick 都调用 `session.tick` 且不要跳过积压 tick、`setMotion` 传真实运动参数。

## 8. 复杂程序与交互规划

```java
// 程序编译/校验（mc-ai 负责任务调度与执行）
ProgramCompiler.CompileResult compiled = ProgramCompiler.compile(root, subroutines,
        api.capabilities(), api.capabilities().limits());
if (!compiled.ok()) { /* compiled.errors() 列出原因（不支持模式/深度/步数/未知子程序等） */ }
CompiledProgram program = compiled.requireProgram();
// 条件求值（纯函数，mc-ai 提供 ProgramState）
boolean done = ConditionEvaluator.evaluate(condition, programState);

// 交互规划
InteractionPlanner interactions = new InteractionPlanner(ContactPolicy.ALLOW_TOUCHING);
PlacePlan place = interactions.planPlace(new PlaceRequest(blockDescriptor, x, y, z,
        Direction.UP, 0.5, 0.5, 40), ctx);
if (place.executable()) {
    // 用 place.stands().get(0) 移动/转向；执行放置后用 place.verification() 的
    // blockPos/expectedState/timeoutTicks/verifyMethod 验证真实世界状态
}
```

- `ProgramCompiler` 只做静态校验/展开与有界步数计算，不执行程序；循环计数、暂停/恢复/取消/修改由
  mc-ai 任务运行时负责。`PAUSE/RESUME/CANCEL/MODIFY` 不是 AST 节点。
- `InteractionPlanner` 不执行操作、不认方块/物品语义；`Verification.verifyMethod` 决定 mc-ai 如何用
  真实游戏反馈验证（BLOCK_CHANGED/ITEM_DELTA/SCREEN_OPENED/ENTITY_INTERACTED）。

## 9. 常见坑

1. 未加载区块：`chunkState` 返回 UNLOADED，`collisionShapeAt` 不调用；不要把未知当空气。
2. 空碰撞返回 `null`，不是零体积盒；多盒不要合并外接盒。
3. 表面属性未知返回 `null`/`UNKNOWN`，不要伪造默认摩擦。
4. tick 不用世界时间；所有模块共享 mc-ai 会话 tick。
5. `environmentVersion`（快照内容版本）与 `regionVersion.environmentVersion()`（live 源版本）不是
   同一个时钟，不要比较；门禁只看 `RegionVersion.matches/PathVersionGate`。
6. `regionVersion.reliable()==false` 时不要执行；PlanOutput 会返回 STALE。
7. `PlanOutput.executable()` 为 false 时绝不能执行；目标解析失败不要“就近凑合”。
8. 玩家不满足 `groundNavigationEligible()`（水中/熔岩/飞行/游泳/骑乘）时规划/解析会拒绝或抛异常。
9. 规划/验证在后台线程只读不可变快照；主线程只做有界采集和输入应用。
10. 动态时间扩展规划：`predictionWindowEnd` 是整条计划允许到达的 tick 上限，必须覆盖预计到达
    时间（从 `startTick + Capabilities.limits().maxScheduleLeadTicks()`=600 起步），不是实体观测
    有效期；给 20 会在 4 格路径上把大量边判成超窗（0.3.4 的诊断显示 `horizonRejected>0`）。
    同时实体 `EntityObservation.validToTick` 要覆盖规划窗口（如 `tick + 600`），否则障碍
    `validTo` 短于轨迹区间会以 `obstacle window` 拒绝；观测按固定 cadence 刷新、缺席实体
    `retainOnly` 遗忘即可。有真实障碍时动态失败不得回退静态（空障碍列表才可回退）。
11. 动态规划器（0.3.7 起）状态在“起点锚定的整数格”上，动作终点误差被限制在动作容差内、不再随
    路径累积；目标离格也能在近距离通过精确目标动作到达，**不需要**再把目标吸附到格点。之前
    9 格以上平地路径“no time-expanded path within budget（expanded=12000, edgeRejected 占绝大多数）”
    是终点漂移累积导致目标永远落在 0.35 容差外，升级后同一路径约 3.8k 次扩展即可解出。

## 10. Bridge 数据 → GeoPath3D 字段清单（阶段 4 协议设计参考）

mc-ai Bridge IPC 至少需要提供以下字段，才能无损实现 `WorldStateSource` / `EntityObservation` /
`PlayerState`（字段名可不同，语义需一致）：

**会话/身份**：`worldToken`（每个世界会话唯一，切换世界/维度必须变化）、`dimension`（如
`minecraft:overworld`）、`sessionTick`（mc-ai 维护的会话内单调 tick，不随世界时间跳变）、
`minY`/`maxY`。

**区块**（每列）：`state` = LOADED（存在且 FULL）/ UNLOADED / UPDATING（可选）；
`chunkVersion`（区块内容变化递增）；`chunkLifecycleVersion`（加载/卸载/替换/整包刷新递增）；
`reliable`（钩子是否覆盖所有碰撞相关变化；覆盖不全时明确 `false`）。

**方块碰撞形状**（每个非空方块）：方块坐标 + 多盒列表（每盒相对方块坐标或世界坐标的 6 个界；
空碰撞不发送，接收方映射为 `null`；楼梯/半砖/栅栏/门/活板门等必须保留真实多盒，不能合并外接盒）。
建议按 `ShapeTable` 去重 + 每方块引用 shapeId，减少流量。

**表面属性**（每个移动相关方块）：`slipperiness`、`velocityMultiplier`、`jumpVelocityMultiplier`、
`stepHeight`；读不到/模组方块/流体 → UNKNOWN（不要发默认值）。

**变更事件**：方块更新（原坐标 + 受影响区域 min/max + 版本号 + kind；栅栏/墙/楼梯等邻接形状变化要把
邻居或整列纳入区域）、区块加载/卸载/刷新事件、世界/维度切换事件；带 `complete`/`incomplete` 标记
（历史截断、版本跳变、背压丢事件时必须标记不完整，触发保守 STALE 或全量重同步）；重同步后给出完整
快照 + 新版本号。

**玩家状态**（每 tick）：脚底中心 x,y,z；width/height；onGround/inWater/inLava/flying/swimming/passenger；
速度 vx,vy,vz（方块/tick）；yaw/pitch（度）；同一 `sessionTick`。

**实体观测**（每 tick，可见/已加载实体）：entityId、entityType、形状（以位置为中心的局部 AABB）、
position（观测 tick 的脚底中心）、velocity（方块/tick）、observedTick、worldToken、dimension、
validToTick（预测窗口上界，过期即不可用）；运动模型分类（CONSTANT_VELOCITY / BOUNDED_ACCELERATION /
UNKNOWN，附 baseError/velocityError/accelBound；可用 `EntityMotionTracker.record(...)` +
`EntityObservation.fromClassification(...)` 生成；无法证明模型时用 `EntityObservation.unknownMotion(...)`，
不要清零速度或伪造静止）。

**动态 revision**：实体集合/观测变化时递增（`DynamicRevision` 语义）；`RunningDynamicMonitor` 与
`PlanScheduleGate` 依赖动态 revision 与 `TimedPath.dynamicRevision` 一致。

**执行反馈**：`NavigationExecutionController.Output` 的 forward/sideways/yaw/jump 由 Bridge 写入客户端
输入；`releaseInput=true` 或非 RUNNING 立即释放并恢复原输入；输入应用结果/玩家实际状态在下一 tick
状态流中回传。

### 10.1 对 Bridge 方块快照协议的具体映射建议（给 mc-ai 阶段 4）

- `shape_entry.surface` 字段映射：`SurfaceProperties(known, slipperiness, velocityMultiplier,
  jumpVelocityMultiplier, stepHeight)`。Bridge 目前 `surface{friction, speedFactor, jumpFactor}`
  缺少 `stepHeight`（`Block.getMaxHorizontalStep`/台阶高度相关），且没有 known/unknown 标记：
  - 建议加 `surface.known`（或缺失 `surface` 字段表示 UNKNOWN），读不到/模组/流体 → 不发 surface 或
    `known=false`，适配器映射为 `null`/`SurfaceProperties.UNKNOWN`，不要发默认值；
  - `friction` 对应 `slipperiness`（Block.getSlipperiness），`speedFactor` 对应
    `velocityMultiplier`，`jumpFactor` 对应 `jumpVelocityMultiplier`，再补 `stepHeight`。
- `stateId`/`shape_entry` 去重很合适；适配器侧把 `boxes`（局部多盒）加上方块坐标转成世界坐标，
  `air=true` 映射为 `collisionShapeAt` 返回 `null`，多盒不要合并。
- `blocks_snapshot` 区域上限 8192 方块 + 分片：`IncrementalSnapshotCollector` 在客户端线程按
  `blocksPerSlice`（≤1024）扫描请求区域并调用 `WorldStateSource`。建议适配器在 Bridge 与
  `WorldStateSource` 之间加一层有界区块缓存（按 chunkKey + chunkVersion/chunkLifecycleVersion）：
  `collectSlice` 从缓存读；缓存未命中的区块 `chunkState` 返回 UNLOADED（不要当空气），由上层按需
  发 `request_blocks` 预取目标区域（含路径走廊余量）。缓存条目按版本失效，设置容量上限，不能无限增长。
- `chunkState`：只有收到并缓存了该列且区块 FULL → LOADED；加载中/请求中可报 UPDATING 或 UNLOADED
  （核心对非 LOADED 一律不读，不会把未知当安全）。
- `worldToken`/`dimension`/`minY`/`maxY` 建议尽早进会话握手或 `blocks_snapshot` 响应：`RegionVersion`
  与 `PlanOutput` 门禁需要它们；切换世界/维度必须换 `worldToken`。
- 版本：`chunkVersion` 任何碰撞相关方块/邻接变化递增；`chunkLifecycleVersion` 区块加载/卸载/整包
  刷新递增；`environmentVersion` 单调递增；`reliableChunkVersions=true` 仅当方块更新/chunk delta/
  加载卸载/世界切换钩子全覆盖；`BlockDelta`/`ChunkEvent` 带 `complete/incomplete`，历史截断/背压
  丢事件时必须标记不完整（适配器 `changesBetween` 返回 incomplete → 核心保守 STALE 或触发全量重同步）。
- 结果验证：交互命令（place/break/container/entity）的执行结果建议回传实际方块状态/物品栏 delta/
  打开的 screen/实体状态，供 mc-ai 按 `InteractionPlanner` 的 `Verification.verifyMethod` 判定；
  仅“命令已发送”不能算成功。

### 10.2 实体观测构造与动态 revision 建议（给 mc-ai 阶段 4）

- `EntityObservation` 语义：`position` 是观测 tick 的**脚底中心**（与玩家脚底坐标同约定）；
  `shape` 是以 `position` 为原点的局部轴对齐盒（例如僵尸 0.6×1.8：
  `new BoxShape(AABB.of(-0.3, 0, -0.3, 0.3, 1.8, 0.3))`）；`velocity` 单位方块/tick；
  `observedTick`/`worldToken`/`dimension` 与玩家状态同一会话时钟/token；`validToTick` 是预测窗口
  上界（过期即 UNKNOWN，不外推）。
- 运动分类：用 `EntityMotionTracker`（`Config(minHistory, positionTolerance, velocityTolerance,
  strictVelocityDelta, maxAccelerationBound, maxSpeed, teleportDistance)`；`maxAccelerationBound`
  必须是**被证明的**未来加速度硬上界，不能用历史最大值代替）：
  ```java
  Classification c = tracker.record(entityId, sessionTick, feetPos, velocity); // 绝对 tick
  EntityObservation obs = EntityObservation.fromClassification(entityId, type, shape, feetPos,
          velocity, sessionTick, worldToken, dimension, sessionTick + horizonTicks, c);
  ```
  `UNKNOWN` 时用 `EntityObservation.unknownMotion(...)`（保留观测速度，不清零、不伪造静止）；
  实体消失/卸载用 `tracker.forget(entityId)`（或 `retainOnly`）并停止提供观测，不要伪造“静止在最后位置”。
- 每 tick 对所有可见/已加载实体各记录一次（同一 tick 重复 record 会覆盖同 tick 样本，不要多源重复调用）。
- 动态 revision：实体集合/观测变化时 `DynamicRevision.bump()`；`TimedPath.dynamicRevision` 使用
  bump 后的值；`RunningDynamicMonitor`/`PlanScheduleGate` 依赖它与实时 `currentDynamicRevision()`
  一致，不一致按 STALE 处理。
- 只提供真实可见/已加载实体；不在视野/未加载的实体不要猜测位置。

### 10.3 Bridge `entities_snapshot` → `EntityObservation` 映射（给 mc-ai 阶段 4）

- `entities_snapshot.entities[]` 给的是 `entityId/type/x/y/z(脚底)/vx/vy/vz/width/height/alive/finite`：
  适配器用 `new BoxShape(AABB.of(-width/2, 0, -width/2, width/2, height, width/2))` 作为局部形状，
  `position = (x, y, z)`（脚底中心），`velocity = (vx, vy, vz)`（方块/tick），`type` 直接作
  `entityType`；`observedTick` 用该快照的 `tick`，`worldToken`/`dimension` 用快照字段。
- `alive=false` 或 `finite=false` 的实体：不要构造可用观测（`finite=false` 按 UNKNOWN 处理或跳过并
  `tracker.forget`）；实体从列表消失时 `tracker.forget(entityId)` / `retainOnly`，不要伪造静止。
- 列表未包含的实体（视野外/未加载）按未观测处理，不要用旧位置续命。
- `validToTick` 必须覆盖规划/执行窗口（动态规划 `predictionWindowEnd = startTick + 600` 时用
  `tick + 600`，不是只给 20 tick；20 只是刷新 cadence）。`validTo` 短于轨迹区间会以
  `obstacle window` 拒绝规划；过期后核心按 UNKNOWN 处理，不 extrapolate。
- 运动分类（`EntityMotionTracker`）在适配器侧做：`record(entityId, tick, feetPos, velocity)` →
  `EntityObservation.fromClassification(...)`；同一 tick 只 record 一次；`DynamicRevision.bump()`
  在实体集合/观测变化时调用，并让 `TimedPath.dynamicRevision` 使用新值。

### 10.4 增量事件与版本协议评审要点（针对 mc-ai `STAGE4-BRIDGE-INCREMENTS.md` 草案）

1. **快照必须带原子版本**：`blocks_snapshot` 除 worldToken/dimension/minY/maxY 外，应携带同一客户端
   线程时刻捕获的 `environmentVersion` 以及每个已加载区块的 `{chunkX, chunkZ, chunkVersion,
   chunkLifecycleVersion}`（可放在 `chunk_state` 列表里）。否则适配器在快照后再读 `chunkVersion`/
   `environmentVersion` 会出现竞态：`IncrementalSnapshotCollector` 采完发现版本变了只能重启/标不一致。
2. **区块加载/刷新后缓存失效**：收到 `chunk_event load/refresh` 时，适配器必须把该区块缓存置为
   未就绪（`chunkState` 返回 UPDATING 或 UNLOADED），直到重新拉取该区块完整方块数据；只有缓存内容
   对应最新 `chunkLifecycleVersion` 时才允许报 LOADED。否则会把旧内容配新版本报给核心。
3. **受影响区域保守取 3×3×3**：`BlockChange` 区域建议用被改方块 + 26 邻域（至少水平 8 邻域 + 上下
   各 1 层），因为 Minecraft 邻接形状更新可跨层（楼梯/栅栏/墙/门/活板门/雪层等）。区域过大只会让
   相关性判断更保守（可能 STALE），区域过小会漏掉碰撞变化（危险）。
4. **chunk_event 的 BlockChange 区域**：覆盖整列区块（minX..maxX、minZ..maxZ 用区块列边界，
   minY/maxY 用世界 minY/maxY），`kind` 标明 load/unload/refresh，version 用递增后的环境版本。
5. **resync/epoch**：`resync_begin` 后旧版本的 `changesBetween(from)` 必须 `complete=false`（历史清空/
   epoch 变化）；`resync_end` 递增 `environmentVersion` 且所有区块版本以新会话基线重新计数；
   `reliableChunkVersions` 在 resync 完成前保持 false。
6. **gap/背压**：任何跳号/丢事件/`gap=true` 后，在下次成功 resync 前 `reliableChunkVersions=false`、
   `changesBetween` 返回 `complete=false`（核心保守 STALE），不要只标一条事件而继续报可靠。
7. **实体刷新**：动态实体观测需要适配器周期性（建议每 tick 或至少规划/执行前）发 `request_entities`，
   半径覆盖路径走廊；`entities_snapshot.tick` 必须与同 tick 的 `player_state` 使用同一会话 tick，
   否则预测/时间轴错位。实体快照过期（超过 validToTick）按 UNKNOWN 处理。
8. **world_state 的 reliable 标志变化**：钩子安装失败、丢事件、resync 开始/结束时，`world_state` 应
   重新播报 `reliableChunkVersions`，适配器以最新值为准。

### 10.5 Bridge 操作/物品栏/容器消息（阶段 6，与 mc-ai `STAGE4-BRIDGE-IPC.md` 同步）

当前已实现的形状（字段名以 mc-ai 协议为准）：

- `request_inventory{requestId}` → `inventory_snapshot{requestId, selectedSlot, slots:[{slot, itemId,
  count}]}`：`slots` 只列非空槽位，`slot` 为 `inventory.items` 下标，`itemId` 形如 `minecraft:stone`；
  空背包时 `slots=[]`。适配器据此维护物品栏缓存并实现 `ITEM_DELTA` 验证（操作前后 diff）。
- `action_use{hand, x?, y?, z?, face?, u?, v?}`：带坐标时对指定方块面调用 `gameMode.useItemOn`，
  否则对空气 `gameMode.useItem`；`action_attack{entityId}` 调用 `gameMode.attack`。结果用
  `block_delta`（`BLOCK_CHANGED`）、`inventory_snapshot`（`ITEM_DELTA`）、`player_state.screen`
  （`SCREEN_OPENED`）、`entities_snapshot`（`ENTITY_INTERACTED`）验证。
- `shape_entry{stateId, air, blockId, boxes, surface}`：`blockId` 是方块注册名（如 `minecraft:stone`，
  由 `BlockState.getBlock()` 经 `BuiltInRegistries.BLOCK.getKey` 得到），适配器缓存 `stateId → blockId`
  并提供 `blockIdAt(x,y,z)`，供 `InteractionVerifier.blockChanged` 把目标格当前 stateId 换成描述符、
  与 `verification.expectedState()` 比较（mc-ai `96b7076` 已实现；真实客户端证据
  `GEO_NAV_PROBE_DELTA_VERIFY ... blockId=minecraft:stone`）。
- `action_use` 的 `face` 用 `up/down/north/south/east/west`，`u/v` 与 `GoalResolver.facePoint`
  约定一致（UP：`(bx+u, by+1, bz+v)`；EAST：`(bx+1, by+v, bz+u)`；NORTH：`(bx+u, by+v, bz)`），
  `hand` 默认 `main`、可传 `off`。
- `request_container{requestId, x?, y?, z?}` → `container_snapshot{requestId, x?, y?, z?, size,
  slots:[{slot, itemId, count}]}`：已实现（mc-ai `cef43df`）。反射读 `player.containerMenu` 的
  `slots` 与 `Slot.getItem()`；空槽位省略；未打开容器时返回玩家背包菜单（46 槽），此时 `x/y/z`
  可省略。注意 `slots` 是**整个菜单**的槽位：1.21.1 箱子菜单 `size=63`（27 箱 + 36 背包），
  不是只有箱子 27 格；适配器校验时按 `size` 区分菜单类型或取前 `size-36` 槽作为容器内容。GeoPath3D 的 `InteractionPlanner.planContainer` 只输出站位/视线/期望屏幕，不读容器内容；
  mc-ai 用它确认容器存在/可开，打开后按 `verification.expectedScreen` 与 `player_state.screen`
  验证，并可用 `container_snapshot` 做槽位 diff。
- 放置（`planPlace`）的站位保证玩家碰撞箱不与目标格相交（0.3.8 起）：原版服务端拒绝在玩家碰撞箱内放方块，适配器直接选 `stands` 中 `eyeDistance` 最小者导航过去即可，不需要再自行过滤或后撤。
- 交互执行流程（mc-ai）：`InteractionPlanner.planX(req, ctx)` → 选一个 `stand`
  （`eyeDistance <= 4.5`，优先离玩家最近）→ 用导航会话走到 `stand.feetPosition()`
  （`GoalSpec.WorldPosition(stand.feetPosition())` 已可解析，见 Stage6ProgramInteractionChainTest）→
  `set_look(stand.yawDegrees(), stand.pitchDegrees())` → 发 `action_use`/`action_attack` →
  按 `verification.verifyMethod` 用真实反馈验证，`timeoutTicks` 内未通过即失败，不得把“已发送操作”当成功。
  `InteractionStand` 字段：`feetPosition/yawDegrees/pitchDegrees/eyeDistance/horizontalTolerance/
  verticalTolerance`。
- 屏幕打开时 `set_input/release_input` 可能不被应用（Agent 侧现在会恢复原始输入并丢弃排队命令）；
  探针/执行器进入操作或恢复前先释放输入。
