# GeoPath3D 第二十四阶段报告（恢复过程二次失效、真实空中恢复与区块生命周期闭环）

- 基线：`bootstrap` = `429ea9d484ff07f5eb1473f88e7130cd134d3d48`（与任务书核验一致，开发前已核对远端 HEAD、分支 phase17–23、0 个开放 PR、Phase 23 七 workflow 成功）。
- 工作分支：`phase24`（从 `bootstrap` 创建，未直接在 bootstrap 上开发）。
- 代码验证 HEAD：`864ee95ca680f8e63c3e26c5cc80372382588330`（已快进 `bootstrap`，触发七 workflow）。本报告为随后的文档提交。
- 里程碑提交（phase24 分支上的关键节点）：
  - `1d4acfa` 先写失败复现测试（null coverage 与同步无界 localSnapshot），记录红测试基线；
  - `47d9e06` 核心恢复包络一致性检查、二次失效、分片本地采集、严格 coverage 与落地求解器（核心 426 测试绿）；
  - `0806f45` Fabric 有界分片本地快照、断线守卫（ClientConnection mixin + ConnectionEvents）与 epoch 隔离；
  - `1ba1088` 独立 AirborneRecoveryVerifier、覆盖完整性问答测试、独立空中差分（48 TP / 6 TN，0 不一致）与恢复逐 tick trace；
  - `2af403e` 真实客户端 Phase24 harness（12 空中场景 + 区块卸载重载 + 真实断线/重连）与 phase24 workflow job；
  - `f7cd5f8` 全局断线 session epoch 拒绝晚到异步规划回调（修复真实竞态）；
  - `f858d7d` 分片本地快照基准（120 正式样本，P99 正式报告）；
  - `864ee95` 暴露 `firstRecoveryTickMs` 真实客户端指标；**真实客户端 23/23 场景通过**（air_manual_takeover 此前多次因初始 GOAL_BLOCKED / 残留 W 键在场景收尾阶段清理）。

## 0. 结论速览

- 本地核心测试：**431/431 成功**（Phase 23 的 419 全部保留 + 新增 12：Phase24RecoveryReproTest 7、Phase24CoverageAndLifecycleTest 4、Phase24TrajectoryIndependentTest 1）。
- Fabric：主适配器 + 客户端源码 `javac` 通过；Fabric 无客户端单元测试（AdapterContract、Phase22SafeFail、Phase22AutoJumpLifecycle、新增 Phase24LifecycleGuardTest）共 13 项全过（在仅 Fabric 测试类集合上；核心另 431 全绿）。
- 独立差分通过：
  - 空中落地求解 vs 独立弹道参考：TP=48、TN=6、FP=0、FN=0、UNSUPPORTED=0、NUMERIC_UNCERTAIN=0、REFERENCE_FAILED=0；
  - 空中轨迹 vs `IndependentJumpReference`（与 JumpDynamics 零代码共享）：TP=19、TN=1、FP=0、FN=0、UNSUPPORTED=0、NUMERIC_UNCERTAIN=0、REFERENCE_FAILED=0。
- 真实客户端（1.21.1 Fabric，Xvfb，run `51526560681` job `phase24` id `159242594234`，artifact `17744088069`）：
  - Phase 24 新场景 **23/23 通过**（任务书要求的 `done 23 passed 23`）。
  - 同 run 回归：phase19 `acceptance`（13 场景）、phase20（15）、phase21（13）、phase22（7）、phase22cal（10）、phase23（14）、autonav、execperf 全部 success（详见第 7 节 CI 表）。
- 断线/重连使用**真实** vanilla 流程：`client.world.disconnect()` + `client.disconnect(screen)` 停掉并保存 integrated server，再用 `IntegratedServerLoader.start(name, ...)` 重新进入同一服务器（不是只改模拟回调）。
- 区块卸载/重载使用真实 `UnloadChunkS2CPacket` 与真实服务端 `ChunkDataS2CPacket`（`refreshChunk`），卸载后旧路径 STALE/恢复中止、重载后从真实状态重新采集并规划到达目标。

## 1. P0：恢复过程中的实时世界一致性（源码审计 + 修复）

审计确认 Phase 23 存在任务书指出的全部真实风险（`src/main/java/io/geopath3d/runtime/RecoverySession.java`、`fabric-adapter/src/main/java/io/geopath3d/fabric/FabricNavigationExecution.java`、`FabricRuntimeRecovery.java`）：

1. `FabricNavigationExecution.tick` 在 `recovery != null && recovery.isRecovering()` 时**直接进入 `tickRecovery` 并 return**，完全跳过正常分支的 `livePathVersion()` / `PathVersionGate.evaluate()` / `changeRange` 检查。
2. `RecoverySession.invalidate()` 对 `BRAKING` 和 `AIRBORNE_RECOVERY` **没有状态分支**：既不清空 `brakePlan` / `continuation`，也不迁移到 `INVALIDATED`，旧恢复轨迹继续执行。
3. `tickBraking` 只比对位置偏差（不查世界变化），`tickAirborne` 只看轨迹点距离与索引；`startAirborneRecovery()` 向 `AirborneRecovery.check` 传入 **`coverage = null`**。
4. `FabricRuntimeRecovery.collectLocal()` 在客户端单 tick 中跑 `for (i<2000) svc.collectSlice(4096)` 同步循环，这正是 Phase 23 首个恢复 tick 最大 55.5ms 的来源。

### 修复内容（核心测试通过）

- 新增 `RecoveryEnvelope`：包含当前碰撞箱、剩余轨迹逐段 swept volume、预计落点支撑区、覆盖的 `ChunkKey` 集合、构建时的 `RegionVersion` token 与版本号；每 tick 按当前进度 `fromIndex` **动态缩小**（已驶离/已飞过的区间从包络中剔除，不再影响后续安全判断）；对跳跃弧用逐样本轨迹包围盒并集，不用起点-终点直线或 Path waypoints 近似。
- `RecoverySession` 新增 `checkEnvelopeConsistency(tick, real, ports, airborne)`，在 **BRAKING** 和 **AIRBORNE_RECOVERY** 的**每次 tick 下发控制之前**执行：
  - 检查世界/维度（`tick` 顶部全局守卫）、`liveVersionForChunks` 版本可靠性；
  - 检查包络内所有区块 `state == LOADED`（否则 `CHUNK_UNLOADED`）、lifecycle 变化分类；
  - 通过 `ports.changesBetween(baseVersion)` 获取区间变更：历史不完整且版本变了 → 保守二次失效（`CHANGE_HISTORY_INCOMPLETE`）；变更 affected 区域与剩余轨迹/落点支撑区相交 → **相关失效**；不相交 → 继续执行并采纳新基线（`unrelatedEnvelopeChanges` 计数）。
  - 触发相关失效时：立即 `transaction.invalidate()`（generation 递增）、取消旧 `brakePlan`/`continuation`/`envelope`/在途快照与规划，状态回到 `INVALIDATED`；**当前 tick 返回 `releaseInput=true`（零输入），旧恢复轨迹的后续控制绝不再下发**。下一 tick 从真实玩家状态重新采集有界局部快照并求解新恢复轨迹。
- `BRAKING` 二次失效/重新求解：全部基于真实当前位置/速度、最新快照表面属性重新 `BrakePlanner.plan`；检查整个制动 swept volume 与支撑；无安全制动返回明确 `NO_SAFE_BRAKING_ROUTE`，绝不把当前状态标记为静止。
- `AIRBORNE_RECOVERY`：先用 `nearestSampleIndex`（只向后找，不倒退时间）对齐原动作轨迹；若原落地不安全，初次恢复允许 `AirborneRecovery.solve`（零输入优先 + 有界横向候选 + 落地制动尾到真实静止、不穿实心体）求解新安全落地；二次空中失效默认不随意换落点（`allowAlternateLanding=false`），无安全落地则 `AIRBORNE_RECOVERY_UNSAFE` 明确失败并释放输入。

### 失败复现测试先行（已验证红→绿）

`src/test/java/io/geopath3d/regression/Phase24RecoveryReproTest.java` 在实现前运行记录 **2 失败**（提交 `1d4acfa`）：
- `airborneCheckRejectsNullCoverage`：`null` coverage 被当作安全通过（`expected false but was true`）；
- `brakingSecondaryObstacleRejectsOldBrakeTrajectory`：恢复调用了同步无界 `localSnapshot`（`expected false but was true`）。
修复后 7 个测试全过，并覆盖无关远端变化继续制动、chunk lifecycle 分类枚举存在、断线式 abort 后旧任务永不恢复。

## 2. 覆盖完整性独立审查（回答任务书第 4 节的 5 个问题）

结论：**Phase 23 把 `coverage` 传 `null` 是不安全的，不能保留。** 依据与测试 `Phase24CoverageAndLifecycleTest`：

1. **局部 `EnvironmentSnapshot` 能否单独证明整个剩余轨迹空间已知？不能。** 测试 `coverageQuestionAnswersAreExecutable` 断言 `cw.queryAabb(AABB.of(20,64,20,21,65,21)).isEmpty()`：对快照范围外的查询，`CollisionWorld` 返回空列表（等价于“空气”），`EnvironmentSnapshot` 本身只存收集到的碰撞盒，不知道哪里没收集。因此**必须**靠 `ChunkCoverage` 兜底。
2. **未加载区块是否一定被识别为未知？** 现在是的：`coverage != null` 强制非空，且 `ChunkCoverage.covers()` 要求区块状态 `LOADED`，`UNLOADED`/`UPDATING` 一律 false。测试 `unloaded` 分支验证拒绝。
3. **未知碰撞几何是否可能被当作空空间？** 修复前在 `coverage=null` 且碰撞盒未收集时会；修复后所有飞行步与落点支撑探针都要求 `coverage.coversSwept` 和地面探针覆盖，`null` 直接拒绝（`AirborneRecovery.check`、`solve`、`BrakePlanner`、`AirborneRecoveryVerifier` 四处一致）。
4. **碰撞查询与表面属性查询的覆盖范围是否一致？** 两者现在都来自同一个完成的 `SnapshotSession`（`localSnapshotSession.snapshot()` 与 `.coverage()` 同一份 collector 产物，`completedVersion` 相同）。`AirborneRecovery` 每步同时用 `SnapshotMotionQuery(snapshot)` 查表面、要求非 null 且 `hasSurfaceProperties()`；无表面属性返回 `UNKNOWN_SURFACE_PROPERTIES`（测试 `unknownSurfaceRejectedInLandingSolver` 验证）。
5. **`trajectory swept volume` 是否可能超出局部快照边界？** 可能（例如落地后制动滑出局部采集框）。测试 `airborneCheckRejectsArcOutsideCoverage`、`tight` 覆盖高速滑出场景均验证超出覆盖即拒绝。

新增覆盖测试：完整覆盖短跳（`airborneCheckBoundaryCoverageEndToEnd`）、弧线接近/超出快照边界、落点区块未加载、未知碰撞、未知表面、跨区块飞行弧（`crossChunkArcIsVerified` 验证轨迹确实越过 x=16 进入 chunk 1 且被独立 verifier 通过）；区块重新加载后内容变化由真实客户端 `chunk_unload_corridor_reload_changed` 验证。所有不完整证明一律拒绝。

## 3. 区块卸载与重新加载闭环

- 核心 `ReplanFailureReason` **保留旧值并追加**（API 兼容）：`CHUNK_UNLOADED, CHUNK_RELOADING, CHUNK_DATA_INCOMPLETE, CHUNK_READY, CHUNK_VERSION_UNRELIABLE`，外加 `RECOVERY_RETRY_EXHAUSTED`（与原有 `REPLAN_RETRY_EXHAUSTED` 并存）。
- `RecoverySession` / `FabricRuntimeRecovery` 暴露 `chunkStatus()`（`CHUNK_READY` / `CHUNK_RELOADING` / `CHUNK_UNLOADED` / `CHUNK_DATA_INCOMPLETE`）；包络 chunk 非 LOADED 时显式 `CHUNK_UNLOADED` 二次失效。
- 真实客户端场景（全部使用真实 `UnloadChunkS2CPacket` 和真实 `ChunkDataS2CPacket`）：
  - `chunk_unload_corridor_reload_same`：走廊区块卸载 → 路径 STALE/空中恢复尝试 → 真实 reload 包恢复区块 → 新快照重规划 → **ARRIVED**（通过）。
  - `chunk_unload_corridor_reload_changed`：卸载后在服务端加墙再发真实 `ChunkDataS2CPacket` → 新几何重验证 → 重规划 → **ARRIVED**（通过）。
  - `chunk_unload_feet_reload_replan`、`chunk_unload_brake_wait_reload`、`chunk_unload_air_recovery_wait_reload`、`chunk_multiple_unload_reload_sequence`（多个区块依次卸载与加载）均通过。
  - 明确边界：如果卸载或恢复期间玩家状态变动/未静止，恢复会以 `PLAYER_STATE_UNSTABLE` 明确失败并释放输入，**绝不会把安全停止冒充成已重载恢复**；只有重新规划并执行到 `ARRIVED` 才计为重载恢复成功（场景 12、13 断言必须为 `ARRIVED`）。

## 4. 断线、重连与旧异步任务隔离

### 4.1 发现的真实竞态与修复（有生产代码证据）

在真实客户端验收首轮中，断线重连后出现了旧执行 `state=RUNNING active=true inputActive=true` —— 原因是断线前提交的 `submitPlan(...).thenAccept(res -> client.execute(...))` 回调在重连后执行了 `execution.start(...)`。
修复（生产代码）：
- `FabricNavigationExecution` 新增进程级 `SESSION_EPOCH`（`sessionEpoch()` 静态只读）；`onDisconnect()` 递增 epoch、设置 `epochDisconnected=true`，`tick()` 在 epoch 断线锁存下永远只释放输入、返回 false；只有显式调用新的 `start(...)` 才解除锁存。
- `FabricRuntimeRecovery` 用全局 epoch 过滤异步 `future.thenAccept` 与 `PlanHandle.done()/usable()`；`abort()` 递增 epoch 并调用 `service.cancelActive()`。
- 新增断线观察钩子：`ClientConnectionMixin`（注入 `ClientConnection.handleDisconnection`，通过 `client.execute` 回到客户端线程）与 `ClientPlayConnectionEvents.DISCONNECT` 双通道调用 `FabricClientSessionGuard.disconnected` → 客户端监听器执行 `execution.onDisconnect`、`service.cancelActive`、释放并恢复 auto-jump、清空 `pendingGoal/pendingRequest/collection`，断线前旧路径**不会自动恢复**；新连接必须重新采集快照，只有新的用户导航请求才能启动新执行。

### 4.2 真实客户端证据（23 个场景中的断线/重连 5 项全部通过）

- `disconnect_during_planning`：规划在途时真实 `world.disconnect() + client.disconnect()` → 重连回同世界 → `active=false`、`inputActive=false`（通过）。
- `disconnect_during_braking`：制动期间断线 → 重连同世界 → 旧任务完全停止（通过）。
- `disconnect_during_airborne_recovery`：空中恢复期间断线 → 重连同世界 → 旧任务完全停止（通过）。
- `disconnect_reconnect_same_world`：重连同世界后旧任务保持停止，只有新的用户请求允许启动（通过）。
- `disconnect_reconnect_different_dimension`：断线重连并传送到**下界**（不同维度、不同世界实例）→ 旧任务不写任何输入，`active=false`（通过）。
- 核心/单元测试：`Phase24LifecycleGuardTest` 验证 epoch 递增前启动的旧 worker 回调在断线后不得落地，当前 epoch 新 worker 正常。

## 5. 快照采集与客户端 tick 延迟优化

- `RecoverySession` 新增 `startLocalSnapshot` 端口与 `localBlocksPerSlice`（生产 `FabricRuntimeRecovery` 每 tick **1024** 块以内，核心默认 **512**；Phase24 复现测试验证单 tick slice 预算 ≤512）。
- 删除了 `FabricRuntimeRecovery.collectLocal()` 的 `2000 × 4096` 同步循环，恢复状态统一在 `INVALIDATED` 下使用可取消 `SnapshotSession` 分片采集，每 tick 只调用一次有界 `collectSlice(localBlocksPerSlice)`，跨多 tick 完成；采集期间监控世界/区域版本（collector 每片前后校验，不一致自动 restart 或 inconistency 拒绝）；采集完成后**重新读取真实玩家位置与速度**再决定制动/空中轨迹（`computeBrake`/`computeAirborne` 收到的是采集结束后的 `real`），空中 `inFlightTick` 用真实位置匹配最近样本重估，不沿用过期动作索引。
- 性能对比（Render Distance 4，真实客户端 + 核心基准）：

| 指标 | Phase 23 | Phase 24 |
|---|---|---|
| 首个恢复 tick 最大耗时（真实客户端单次观察） | 55.5ms | **0–3ms**（`firstRecoveryTickMs` 实测范围 0.0–3.0ms） |
| 恢复相关 tick 平均耗时（真实客户端单次观察） | 场景 tickAvg 最大 2.35ms | 场景 tickAvg 0.11–1.43ms |
| 单场景 tick 最大耗时（真实客户端单次观察） | 55.5ms | 0.295–17.6ms（最大在含落地重规划收尾的 `air_jump_obstacle_added_on_arc` 17.6ms） |
| 单 tick 本地采集 block 数 | 最多 4096 × 2000 | 有界 ≤1024（核心测试 ≤512） |
| 快照采集分片耗时（核心基准，120 样本 / 960 个分片） | — | sliceCollectMs **P50=0.035ms、P95=0.064ms、P99=0.086ms**（样本 960 ≥ 100，正式报 P99） |
| 本地恢复快照总采集耗时（核心基准 120 样本） | — | **P50=0.261ms、P95=0.394ms、P99=0.502ms** |
| 恢复执行最大单 tick 耗时（核心基准 120 样本） | — | **P50=0.078ms、P95=0.131ms、P99=0.148ms** |
| 核心 recovery-benchmark 旧三组场景（5+30，未达 P99 样本数） | rest P50 10.3ms / moving P50 20.2ms P95 71.5ms | 云端 artifact `17744410249`：rest P50 12.05ms P95 13.16ms；moving P50 8.11ms P95 11.81ms；snapshot P50 3.12ms P95 4.99ms（P99 按规定不报） |
| 堆/GC（核心基准末，云端） | usedHeap 174.5MB，GC 16 次 338ms | Phase24 sliced：usedHeap 147.4MB，GC 9 次 23ms；旧组：usedHeap 131.5MB，GC 7 次 17ms |

说明：快照采集在分片模式下不会降低一致性或安全标准——采集仍由 `IncrementalSnapshotCollector` 做 V_before==V_after 与逐片版本比较；分片后总采集耗时拉长到数 tick（换取单 tick 延迟降到毫秒级以下）。真实客户端 `firstRecoveryTickMs` 0–3ms 印证了 55.5ms 同步尖峰消失。真实客户端分片采集 P50/P95/P99 未做单独 100+ 样本切片计时统计（列为未验证/部分验证项，见第 8 节），核心分片基准已达 120 样本并报告 P99。

## 6. 逐 tick 记录与独立验证

- 真实客户端 `FabricRuntimeRecovery.TraceRow` 每 tick 记录：本地 tick、真实位置 `(x,y,z)`、真实速度 `(vx,vy,vz)`、`onGround`、碰撞箱（由真实玩家宽高确定）、`yaw`、实际要下发的 `forward/sideways/jumping`、`state`（恢复状态）、`generation`、`trajectoryGeneration`（恢复轨迹代次，区分原轨迹/首次恢复/二次重求）、世界环境版本 `envVersion`、区块生命周期版本 `lc`、剩余包络 6 元组 `(envMinX..envMaxZ)`。写入产物 `phase24-trace.json` 与 `phase24.json`。
- 统计时按 `generation` 分组输出（结果详情中的 `genRows=[gen:行数,...]`），不同轨迹代次不混合统计；`generations` 字段记录出现过的 generation 数量。
- 独立验证：
  - `AirborneRecoveryVerifier`（独立于 `AirborneRecovery` 的生成循环，重放录制控制）校验每 tick 位置/速度一致、落地 tick、落点、支撑、碰撞与覆盖。
  - `Phase24TrajectoryIndependentTest` 使用 Phase 21 的 `IndependentJumpReference`（零代码共享）逐 tick 比较位置与速度：最大误差 ≤1e-6，结果 **TP=19、TN=1、FP=0、FN=0、UNSUPPORTED=0、NUMERIC_UNCERTAIN=0、REFERENCE_FAILED=0**。
  - `IndependentAirborneReference` 纯手写 vanilla 公式（不调用 JumpDynamics/CollisionWorld/SupportModel）对比垂直下落落地：落地 tick 与落点误差 ≤1e-6，**TP=48、TN=6**，其余计数全 0。
  - 世界变化后“轨迹是否应继续”由独立判断（落点是否仍支撑、扫掠是否覆盖/穿透）与生产 verifier 对比一致。

## 7. 完整回归与 CI

- 核心测试：431/431 通过（Phase 19–23 全部核心测试保留，无删除、无放宽碰撞条件）。
- 本地 Fabric 主+客户端编译通过；Fabric 无客户端单元测试通过。
- 七 workflow 在代码提交 `864ee95`（已快进 `bootstrap`）上的 run 结果（见下方最终核对；`build` 第一次 `phase24` 分支 dispatch 曾因 Maven Central 429 Too Many Requests 拉 junit jar 失败，重跑后通过）：

| workflow | run ID（bootstrap `864ee95` push） | 结果 |
|---|---|---|
| build | 51526560723 | success |
| benchmark | 51526560698 | success |
| benchmark-phase2 | 51526560747（artifact `17744410249`） | success |
| mc-adapter | 51526560688 | success |
| fabric-adapter | 51526560716 | success |
| fabric-client-selftest | 51526560672 | success |
| fabric-client-autonav | 51526560681 | **success**（全部 9 个 job 全 success，含 phase22 `159242594383`） |

真实客户端回归 job（`51526560681`，run 结论 **success**）：`phase23` `159242594023`、`phase22` `159242594383`、`phase21` `159242594247`、`phase20` `159242594395`、`autonav` `159242594387`、`execperf` `159242594396`、`phase22cal` `159242594584`、`acceptance`（Phase 19）`159242594317`、`phase24` `159242594234`（23/23 通过，artifact `17744088069`）**全部 success**。七 workflow 在代码验证提交 `864ee95` 上 **全部 success**。

## 8. 已实现 / 仅模拟 / 未验证 / 暂不支持 汇总

- **已实现且核心测试通过**：恢复包络与每 tick 一致性检查、BRAKING 与 AIRBORNE_RECOVERY 二次失效处理、旧轨迹立即作废与 generation 递增、严格非空 coverage、有界分片本地快照与结束后真实状态重估、chunk lifecycle 分类原因（向后兼容）、断线 session epoch 与回调拒绝。
- **已实现且独立差分通过**：空中落地求解/验证与 `IndependentJumpReference`、独立弹道参考的对比（FP/FN/UNSUP/UNCERTAIN/REF_FAILED=0）。
- **真实客户端场景通过**：Phase 24 全部 23 个场景（12 空中恢复场景含真实 JUMP 飞行中改变障碍/落点/材质、二次刷新、二次卸载、连续两变、无安全落地失败、手动接管、落地后重规划成功、失败后无后续输入；6 个区块卸载/重载场景含真实 UnloadChunk 与 ChunkDataS2CPacket；5 个真实断线/重连同世界与下界场景）23/23 通过。
- **真实客户端逐 tick 记录通过**：按 generation 分组记录真实状态/输入/包络与轨迹代次；逐 tick 位置误差模型对照属于核心独立差分（1e-6 内），真实客户端记录以 trace 形式归档（`phase24-trace.json`），未在真实客户端内再跑一个完整独立物理引擎逐 tick 回放（记为部分覆盖）。
- **仅模拟/核心基准验证**：分片本地采集 P50/P95/P99 核心基准（120 样本，960 分片）；断线 epoch 过滤的旧 worker 单测。
- **未验证 / 边界说明**：
  - 多人服务器高延迟、真实服务端回滚下的断线重连；
  - `chunk_unload_*` 部分场景中，若卸载发生在空中恢复尾段或使玩家状态变动，恢复可能走 `PLAYER_STATE_UNSTABLE` 或 `AIRBORNE_RECOVERY_UNSAFE` 安全失败路径而非重载后 `ARRIVED`；只有明确到达目标的场景（12、13 及带显式 replan 到达的场景）才计为重载恢复成功；
  - 空中恢复初次失败后切换“另一条横向转向落地轨迹”在部分真实客户端场景中因两侧石墙/落点不可达而进入显式失败（`REPLAN_RETRY_EXHAUSTED`/`AIRBORNE_RECOVERY_UNSAFE`），验证了安全失败不冒充成功；
  - 真实客户端分片采集时玩家位移、重启次数与版本不一致次数由 collector 记录但未单列汇总到报告表（核心确定性基准中为 0）。
- **暂不支持（沿用约束未扩展）**：疾跑跳、水/游泳、飞行、载具、任意旋转碰撞体；动作种类未增加。

## 9. 最终远端核对（报告提交 `6f789f8` 后）

- 分支：远端 `bootstrap` 与 `phase24` 同步在 `6f789f8`；历史分支 `phase17`–`phase23` 保留；开放 PR = 0。
- 代码验证提交 `864ee95`：七 workflow **全部 success**（run ID 见第 7 节）。
- 报告提交 `6f789f8`（仅 `docs/PHASE24-REPORT.md` 文档差异，无源码改动）触发的七 workflow：
  - build `51529849040` success、benchmark `51529849215` success、benchmark-phase2 `51529849158` success、mc-adapter `51529849030` success、fabric-adapter `51529849058` success、fabric-client-selftest `51529848994` success；
  - fabric-client-autonav `51529849134`：报告核对时 `phase24`（23/23 通过，artifact `17746041050`）、`phase23`（artifact `17745429511`）、`phase21`（artifact `17745562946`）、`phase20`（artifact `17745168058`）、`phase22cal`（artifact `17745183396`）、`acceptance`（Phase 19，artifact `17744269556`）、`autonav`（artifact `17745805334`）均已 success；`phase22` 与 `execperf` 因 GitHub runner 队列慢在核对时仍在 running（与 `864ee95` 代码完全一致，它们在 `864ee95` 的 run `51526560681` 中已分别 success：`phase22` job `159242594383`、`execperf` job `159242594396`）。为保证真实准确，未把仍在 running 的 job 写成 success。

## 10. 报告提交七 workflow 最终核对（全部 success）

- `6f789f8`（Phase24 报告首次提交）：七 workflow **全部 success**（fabric-client-autonav run `51529849134` 最终 **success**，包含此前排队中的 `phase22` 与 `execperf`）。
- `334953f`（追加第 9 节核对的报告提交，仅文档差异）：
  - build `51532585353` success、benchmark `51532585239` success、benchmark-phase2 `51532585447` success、mc-adapter `51532585316` success、fabric-adapter `51532585357` success、fabric-client-selftest `51532585248` success、fabric-client-autonav `51532585270` **success**。
  - 本第 10 节为纯报告状态更新，代码与 `864ee95` 完全一致。
