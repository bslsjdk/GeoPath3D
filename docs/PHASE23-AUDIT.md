# GeoPath3D 第二十三阶段审计：现有失效处理链

基线：`bootstrap` = `9d42ee6`（Phase 22 报告提交），工作分支 `phase23`。审计对象为 Phase 22 末的真实源码，不假定任务书描述一定正确。

## 1. 变化如何传播到执行控制器

| 来源 | 入口 | 传播 |
|---|---|---|
| 单方块更新 / 多方块 delta | `FabricWorldEventHooks.onBlockChanged`（mixin 调用） | `FabricWorldStateSource.applyBlockChange` → `WorldChangeLog.recordBlockChange`（世界版本+1、受影响区块版本+1、记录 affected 区域：普通方块=自身，fence/wall/stairs/door/... 或邻近这些方块=3x3 邻域） |
| 区块整包刷新 / 卸载 / 加载 | `FabricWorldEventHooks.onChunkData/onChunkUnload/onChunkLoad` | `applyChunkChange` → 整列记录、chunkVersion 与 chunkLifecycleVersion 同时 +1 |
| 世界切换/重置 | `bumpWorld()` → `WorldChangeLog.reset()` | 世界版本+1，清空区块版本与历史；旧 `RegionVersion.matches` 因 worldToken/维度/区块记录不同而不匹配 |
| 采集期间变化 | `IncrementalSnapshotCollector.collectSlice` 每片前后比较 `RegionVersion` | 不一致则 `restart` 清空重扫；世界/维度变化或版本不可靠则 `inconsistency` |
| 执行期间变化 | `FabricNavigationExecution.tick` 每 tick 用 `RegionVersion.captureForChunks` 取路径区块版本，`changesBetween(since)` 取完整变更区间，交给 `NavigationExecutionController.tick` → `PathVersionGate.evaluate` | 世界/维度/区块状态或版本变化且变更记录覆盖路径走廊（waypoints 折线水平 margin 0.9、垂直 margin 2.5）→ `STALE`；走廊外变化采纳新基线继续 |

结论：方块更新、刷新、卸载、重载都通过版本+变更记录到达控制器；走廊外变化不触发失效（已有测试 `Phase19CorridorExecutionTest`）。

## 2. 表面物理属性变化是否一定导致版本变化

- `WorldChangeLog.recordBlockChange` 无论碰撞形状是否变化都递增世界版本和受影响区块版本；Fabric 的 `onBlockChanged` 在 `oldState != newState` 时记录（石↔冰、水、灵魂沙等都记录），不比较碰撞盒。因此“只改 slipperiness/velocityMultiplier/jumpVelocityMultiplier、几何不变”也会使路径区块版本变化。
- `IncrementalSnapshotCollector.contentRevision` 混入 `SurfacePropertyMap` 每个位置的 `SurfaceProperties.hashCode`；`EnvironmentSnapshot` 携带表面属性；`SnapshotMotionQuery` 逐 tick 按位置读取。新快照确实带新物理参数。
- 例外：若某方块状态变化发生在路径走廊外，按设计不失效；若它恰好位于路径下但水平距离 > corridorMargin 或超出垂直范围，不会失效。表面属性随脚下位置变化只在路径走廊内才相关。
- 潜在缺口：`PathVersionGate` 只按 waypoints 折线判断走廊，未展开 action 逐 tick 轨迹点（Phase 22 的 `FabricNavigationExecution.pathChunks` 已展开轨迹，但 gate 的垂直/水平判断仍只按 waypoints；跳跃弧顶点约高 1.2 格，在垂直 margin 2.5 内；水平偏移远小于 0.9，暂未发现实际漏判，记录为待验证项）。

## 3. STALE 后是否有残留自动输入

- 控制器 `STALE` 时 `fail()` 把 forward/sideways 清零，`Output.releaseInput=true`。
- `FabricNavigationExecution.tick` 在非 RUNNING 时调用 `input.release()`：恢复原始键盘 Input、清零注入字段、恢复 auto-jump 原值（Phase 22 已实现，失败会诊断并重试）。
- 但“释放输入”不等于“玩家已静止”：Minecraft 原生惯性/重力/碰撞继续生效，玩家仍会滑行/下落。这是 Phase 23 要补的核心缺口。

## 4. 控制器能否读取真实玩家状态

- `FabricNavigationExecution.tick` 每 tick 用 `FabricPlayerStateAdapter.capture(player)` 读取 feet、真实碰撞箱（宽高）、onGround、水/熔岩/飞行/游泳/载具，并把真实速度 (vx,vy,vz) 传入 `Input`。
- `NavigationExecutionController` 有真实位移反馈、偏离、卡住检测，动作模式有逐 tick 控制重放与落地检查。可以读取真实运动状态；缺的是基于真实运动状态的制动/恢复决策。

## 5. 重新规划是否可能继续使用旧快照或动作缓存

- 现有 `/geopath goto` 流程每次 `startPlan` 新建 `FabricWorldSnapshotService`/`IncrementalSnapshotCollector`，提交时用 collector 构建的新 `EnvironmentSnapshot`；`ActionMotionChecker` 的失败/成功缓存是每次规划新建的实例，key 含 snapshot revision；`NavigationCoordinator.submit` 用新快照构建 profile/envQuery。
- 缺：STALE 后没有自动重新采集/重新规划；没有 generation 让旧规划结果无法覆盖新规划（现有 requestId 只防“最新请求”，但无恢复事务）。

## 6. 规划期间世界再次变化时旧结果是否可能被发布

- `FabricNavigationService.acceptResult` 用 `RegionVersion`（按规划路径区块子集）与当前 live 版本比较；不匹配或不可靠则 `STALE`。`IncrementalSnapshotCollector` 完成时也做 V_before==V_after。
- 缺口：比较只在结果返回时进行，没有“开始版本 == 发布版本”的事务记录；没有 generation；没有规划期间再次失效触发重试/合并的机制；表面属性变化依赖区块版本变化（已满足）。

## 7. 同时到达多个失效事件是否可能启动多个相互冲突的控制器

- 当前只有一个 `FabricNavigationExecution` 实例和一个 `NavigationCoordinator`（单线程 executor），`submit` 会取消前一个请求；`acceptResult` 校验 requestId。
- 缺口：没有恢复状态机/重试上限/合并窗口；若实现自动重规划而不加 generation 与代次门禁，旧回调可能重新启动执行。Phase 23 必须用单调 generation + 客户端线程提交门禁防住。

## 8. 审计发现的 P0 缺陷（Phase 23 需修复，先写失败复现测试）

1. **P0-1 运动中玩家可被当作新路径起点**：`NavigationExecutionController.start()` 不要求真实静止；`tickAction` 在 `actionTick==0` 只检查位置（不检查速度），运动中玩家会先被等待最多 20 tick（期间位置继续移动），随后按偏移后的位置执行旧动作轨迹，起点契约被破坏。复现：`Phase23AuditReproTest.startWhileMovingMustNotRun`（当前失败：状态为 RUNNING）。
2. **P0-2 STALE 后没有安全恢复闭环**：失效后只释放输入，没有制动轨迹验证、没有空中落地轨迹检查、没有新快照一致性事务、没有自动重规划与 generation。对应任务书第 3-7 节全部缺失。
3. **P0-3 无明确失败原因与有界重试**：当前只有 `planning failed: NO_PATH`/`validator` 字符串，没有 `WORLD_VERSION_UNRELIABLE` 等分类，没有重试上限与合并窗口。
4. **P0-4 空中失效直接释放输入**：跳跃/下落中失效时控制器直接 STALE 释放，不检查原落地轨迹在变化后的世界是否仍安全，也不区分“安全恢复轨迹”和“虚假安全落点”。

## 9. 待实现设计（对应任务书）

- 核心新增：`RecoveryState`、`ReplanFailureReason`、`BrakePlanner`（零输入制动轨迹+支撑/未知检查）、`AirborneRecovery`（按新快照重放剩余落地轨迹）、`ReplanTransaction`（generation、开始/发布版本一致性、提交门禁）、`ReplanRetryPolicy`（上限+冷却+合并）、`ReplanStateMachine`（严格转换，非法转换拒绝）。
- Fabric 新增：`FabricRuntimeReplanner` 驱动 INVALIDATED→SNAPSHOT_REFRESH→BRAKING/AIRBORNE_RECOVERY→PLANNING→READY_TO_RESUME→RUNNING；客户端线程提交、工作线程只拿不可变快照；手动接管/世界切换/断线/停止递增 generation 并拒绝旧结果；失败按原因上报。
- 测试：核心、独立参考差分（制动/版本一致性）、Fabric 单测、真实客户端 Phase23 场景（14 个）+ Phase19-22 回归、重规划前后逐 tick 校准、性能测量。
