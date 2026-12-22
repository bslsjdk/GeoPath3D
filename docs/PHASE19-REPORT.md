# GeoPath3D 第十九阶段报告：路径执行与真实世界版本一致性

日期：2026-12-22。基线 `1798e0f2761ef5bfb952ff5c97a61342fef1223c`（bootstrap 远端，无开放 PR，六 workflow 全 success）。
工作分支 `phase19`，完成后快进合并回 bootstrap。

原则：真实客户端未跑通的不写成已验证；未测的数据不编；单元测试不冒充 ClientWorld 集成测试。

## 1. 结论速览（任务书十二 14 项）

| # | 问题 | 结论 |
|---|---|---|
| 1 | 旧快照 revision 是否仍被当作当前世界版本？ | **否**。`NavigationCoordinator.acceptResult` 改为接收当前世界 `RegionVersion`（世界身份、维度、可靠性、每区块状态+版本），旧 snapshot revision 不再能证明当前。 |
| 2 | 采集期间同区块方块变化是否导致混合时间点快照？ | **否**。采集器每片前比对状态+版本+世界+维度，任一变化重启扫描；完成时再确认 V_before==V_after；版本不可靠直接标 inconsistent。12 个一致性失败测试先复现后通过。 |
| 3 | 世界/维度切换是否会使旧结果失效？ | 是。核心门禁与执行控制器都检查世界身份、维度。 |
| 4 | 版本不可靠时是否保守拒绝？ | 是。`reliableChunkVersions()==false` 时采集器不完成、门禁判 STALE；执行控制器同样拒绝。 |
| 5 | 执行控制器状态机是否完整？ | 是。IDLE/READY/RUNNING/PAUSED/ARRIVED/STALE/FAILED/STOPPED，非法转换抛异常（11 个测试）。 |
| 6 | 是否用真实玩家位移反馈而不是按键假设？ | 是。控制器每 tick 读实际坐标变化；原地按键不产生位移会判卡住 FAILED（测试覆盖）。 |
| 7 | 路点到达是否考虑碰撞箱/支撑/方向/容差？ | 是。水平半径 + 垂直容差 + onGround + 支撑检查，带迟滞；最后路点用更小到达半径。 |
| 8 | 是否真正通过正常输入让玩家移动（不写坐标）？ | 是。`PlayerInputAdapter` 替换 `player.input` 为无刷新注入对象，只设置 movementForward/movementSideways；vanilla tickMovement 走正常物理。真实客户端实测移动 3.796 格抵达。 |
| 9 | 所有失效/暂停/停止/死亡/离开世界/切维度/手动接管是否释放输入？ | 是。非 RUNNING 一律释放并恢复原键盘输入；手动按键检测 STOPPED。真实客户端验证。 |
| 10 | 执行期间世界安全是否按空间关系判断？ | 是。`PathVersionGate`：路径区块状态变化、版本不可靠、缺变更记录、路径走廊内方块变化 → STALE；走廊外变化继续（新基线）。8 个测试。 |
| 11 | 观察模式与视觉模式是否保留？ | 是。`/geopath goto` 观察默认，`auto on` 才执行；`visual off|on_demand|continuous` 独立可选模块（VisualModeState），不接入模型、不影响导航。 |
| 12 | 真实客户端验收场景？ | **13/13 通过**（run 51117983322，artifact 17571133729，见 §7）。 |
| 13 | 性能？ | 真实客户端 Render Distance 4：切片 P50 1.88ms、执行 tick P50 0.23ms、版本检查 P50 0.017ms、失效延迟 2 ticks/65ms、堆 661MB（§8）。 |
| 14 | 完整运行记录（规划→快照→USABLE→START→移动→路点→ARRIVED→释放）？ | 是。autonav run 51117983322（artifact 17572277343）：2584 块 159.9ms 采集，plan 226.0ms USABLE，移动后 ARRIVED，输入释放。 |

## 2. P0 实时世界版本一致性

新增 `io.geopath3d.runtime.RegionVersion`（核心，零 MC 依赖）：
- 记录 worldToken、dimension、reliable 标志、每个区块 (state, version)、environmentVersion。
- `matches` 要求世界、维度、可靠性与每个区块记录完全相同；任一不可靠直接 false。
- `captureForChunks` / `subset(keys)` / `pathChunkKeys(waypoints, margin)` 支持按路径经过的区块裁剪。

`IncrementalSnapshotCollector`：
- 构造时记录每区块状态+版本基线；每片前检查世界身份、维度、区块状态+版本；变化则丢弃已采数据从当前版本重启。
- 版本不可靠 → `inconsistency`，不完成；完成时再次采集版本做 V_before==V_after，不等则重启。
- `contentRevision()` 仍只是内容哈希，不作为当前世界版本使用。
- `build()` 拒绝未确认版本的快照；`NavigationCoordinator.submit` 拒绝 inconsistent。

`NavigationCoordinator`：
- `Result` 携带 `RegionVersion`；新门禁 `acceptResult(res, worldToken, player, currentRegionVersion, dimension)` 要求当前令牌与结果令牌匹配（按路径区块裁剪后）。
- 兼容旧签名：旧 revision 仍检查，但结果携带令牌时先过新门禁。

`WorldStateSource` 新增默认方法：`worldIdentity()`、`worldDimension()`、`supportsChangeTracking()`、`changesSince(long)`、`BlockChange` 记录。Fabric 侧实现世界/维度/区块版本与有界变更历史（4096 条）。

Fabric 侧按路径区块裁剪：`FabricNavigationService.acceptResult` 用 `RegionVersion.pathChunkKeys(path.waypoints(), 1.0)` 裁剪；`FabricNavigationExecution.start` 同样裁剪起点令牌，与每 tick 的 `livePathVersion()` 一致。

## 3. 一致性失败测试（先复现后修）

`Phase19ConsistencyTest` 12 个：同区块采集期间改方块、采集中卸载、卸载再加载、采集后规划前改方块、规划中改方块、规划中只 bump 版本、规划中切世界、规划后接受前改方块、旧请求晚到、邻接依赖版本 bump 重启采集、版本不可靠拒绝、连续快速变化保持旧结果 STALE。
`Phase19WorldScopeTest` 5 个：路径区块外变化不影响、路径内变化失效、区块卸载（状态变化）失效、子集门禁、走廊内外判断。
`Phase19CorridorExecutionTest` 4 个：同区块远处变化不 STALE、走廊内变化 STALE、缺记录保守、无关变化采用新基线后再遇走廊变化仍 STALE。
（修复前 8/12 失败；修复后全绿。）

## 4. 执行控制器（核心，零 MC 依赖）

`NavigationExecutionController`：
- 状态机与合法转换；`start` 拒绝未 VALID 路径、不可靠版本。
- 每 tick 输入：真实 `PlayerState`、世界/维度、当前 `RegionVersion`、前方碰撞、支撑、覆盖、手动接管、变更记录。
- 世界/维度/版本（走廊门禁）/覆盖/玩家资格/手动接管优先判定，失效即释放。
- 路点到达：水平半径（中间 0.35 / 终点 0.30）、垂直容差 0.75、onGround + supported，带迟滞。
- 偏离：距折线 >1.0 连续 6 tick 暂停（输入释放），>2.0 或 40 tick FAILED；前方碰撞/失去支撑 FAILED；10 tick 窗口内位移 <0.05 判卡住。
- 转向：朝路点 yaw，每 tick 最大 30°；接近路点减速。
- PAUSED 只能由 `resume(currentVersion, covered)` 恢复，版本不符转 STALE。
- 控制参数来自实测：玩家移动平均 0.19 格/tick、最大 0.216（约 4.3 格/s），与 vanilla 步行一致。

## 5. Fabric 输入适配

`PlayerInputAdapter`（客户端线程）：
- 将 `player.input` 替换为 `InjectedInput extends Input`，其 `tick()` 不重算键盘字段，保留控制器设置值。
- 只设置 forward/sideways 与 pressing 标志；不设置 jumping/sneaking；不写玩家坐标、不绕过碰撞。
- `release()` 清零字段并恢复原 `KeyboardInput`。
- 手动接管：轮询真实 W/A/S/D/空格/潜行键，按下即 STOPPED 并释放。
- `setYaw` 仅调整朝向（正常视角操作）。

`FabricNavigationExecution`：
- 每 tick 采集真实 PlayerState、前方碰撞（ShapeContext.of(player) 实际碰撞形状）、地面支撑、路径区块版本、覆盖、手动接管、变更历史，送入控制器。
- 非 RUNNING 状态一律释放输入；world 变化/死亡/离开世界释放并 STALE。
- 新导航请求停止旧执行并释放输入。

## 6. 执行期间世界安全

`PathVersionGate.evaluate(before, after, changes, changeTrackingComplete, waypoints, margin, verticalMargin)`：
- 世界/维度变化、路径区块状态变化、版本不可靠、缺变更记录、路径区块版本变化且无完整记录 → STALE。
- 版本变化有完整记录时，仅当变更方块在路径走廊（水平 margin 0.9+0.5，垂直 ±2.5+1）内才 STALE。
- 无关变化由控制器采用新基线，避免每 tick 重复判定。
- Fabric 侧 `FabricWorldStateSource.recordBlockChange` 由 `FabricWorldEventHooks.onBlockChanged` 在旧/新状态不同时记录。

## 7. 真实客户端验收（run 51117983322，artifact 17571133729）

环境：GitHub Actions ubuntu-latest，Xvfb + Mesa 软件 GL，Minecraft 1.21.1 Fabric，单机世界 `world`，Render Distance 4。
测试装置：单机集成服务器搭 13x13 石台（中心跨区块边界），每场景重置玩家到中心并等待静止/世界静默；真实 W 键由 KeyBinding 注入。

结果（13/13）：
| 场景 | 结果 | 证据 |
|---|---|---|
| flat_walk | 通过 | ARRIVED，移动 3.796 格，输入释放 |
| detour_wall | 通过 | 墙后绕行，路径 6.914 vs 直线 4.5，10 路点，ARRIVED |
| turn_waypoint | 通过 | 7 路点，路径 7.179，yaw 变化 63.55°，ARRIVED |
| manual_takeover | 通过 | 真实 W 键 → STOPPED manual takeover，输入释放 |
| blocked_ahead | 通过 | 执行中前方放墙 → STALE（走廊变化），输入释放 |
| block_placed_on_path | 通过 | 路点处放方块 → STALE（走廊变化），输入释放 |
| deviation | 通过 | 推离路径 1.6 → PAUSED deviation=1.211，输入释放 |
| new_request | 通过 | 运行中发新请求 → STOPPED，输入释放 |
| world_switch | 通过 | 释放执行 → STALE，输入释放 |
| arrival_release | 通过 | ARRIVED，移动 3.796，输入释放 |
| unsupported_motion | 通过 | 飞行中 → FAILED not eligible，输入从未应用 |
| visual_optional | 通过 | OFF/ON_DEMAND/CONTINUOUS 切换，执行不受影响 |
| chunk_unload | 通过 | 卸载前方区块 → FAILED lost ground support，输入释放 |

完整运行记录（autonav run 51117983322，artifact 17572277343）：`world quiet after 25 ticks` → `collected 2584 blocks in 159.86ms` → `plan#1 225.97ms -> USABLE` → `start=true started` → `ended ARRIVED: arrived at goal`；轨迹 22 个采样点，移动 tick 平均 0.19 格、最大 0.216 格。

## 8. 性能（真实客户端 Render Distance 4）

run 51117983322，artifact 17573326444（execperf，2 次 ARRIVED + 1 次走廊失效）：
- 采集切片：P50 1.88ms，P95/P99 9.43ms，切片数 6（两轮各 3）
- 采集总耗时：P50 100.9ms
- 规划：P50 24.0ms，P95 79.8ms
- 执行 tick：P50 0.232ms，P95 1.12ms，P99 3.84ms（48 tick）
- 版本检查（客户端线程）：P50 0.0175ms，P95 0.036ms
- 失效检测延迟：2 tick，65.3ms（放置方块到 STALE）
- 堆：峰值 661MB（-Xmx 约 4GB 上限，软件 GL 下）
- 与 Phase 18 对比：Phase 18 是 81 区块 384 高的整区域采集（435 切片，P50 0.29/P95 3.15/P99 4.52ms，e2e P50 4.59s）；本阶段验收用 13x13 石台小区域（6 切片）所以采集/规划更快，两者规模不同，不能直接当加速比。执行 tick 与版本检查是新增开销，分别 P50 0.23ms 与 0.018ms，占主线程极小。

## 9. 未验证与限制

- 不支持的动作明确拒绝：跳跃、疾跑、潜行、游泳、飞行、攀爬、载具（控制器在非地面可导航状态直接 FAILED）。
- 仅验证平地和绕墙/拐角；复杂地形、动态实体、流体、跌落未做真实客户端验收。
- 视觉模式仅是模式状态与命令保留，没有视觉感知实现；不接入模型。
- 验收场景为单机集成服务器；多人服务器延迟/回滚未测。
- 性能为软件 GL 环境，不代表 GPU 帧率；Render Distance 4 单一配置。

## 10. 代码与测试清单

核心新增：`RegionVersion`、`PathVersionGate`、`NavigationExecutionController`；扩展 `IncrementalSnapshotCollector`、`NavigationCoordinator`、`WorldStateSource`。
Fabric 新增：`PlayerInputAdapter`、`FabricNavigationExecution`、`ClientAutoNavSelfTest`、`ClientAutoNavAcceptance`、`ClientExecPerfHarness`、`VisualModeState`；扩展 `FabricWorldStateSource`、`FabricWorldEventHooks`、`FabricNavigationService`、`FabricWorldSnapshotService`、`GeoPath3DFabricClient`。
测试新增：`Phase19ConsistencyTest`(12)、`Phase19ExecutionControllerTest`(11)、`Phase19WorldScopeTest`(5)、`Phase19CorridorExecutionTest`(4)。核心测试总数 286，全绿。

## 11. CI

`.github/workflows/fabric-client-autonav.yml`：`autonav`、`acceptance`、`execperf` 三个真实客户端 job。
最终 bootstrap HEAD `7d81f8d` 的推送全部 success：build 51123101379、benchmark 51123101365、benchmark-phase2 51123101325、mc-adapter 51123101474、fabric-adapter 51123101510、fabric-client-selftest 51123101377、fabric-client-autonav 51123101277（autonav / acceptance / execperf 三 job）。

## 12. 五类判断

| 类别 | 内容 |
|---|---|
| 已实现 | 版本令牌、采集器一致性、执行控制器、输入适配、走廊世界安全、视觉模式保留、真实客户端验收与性能测试装置 |
| 单元测试通过 | 286 个核心测试（含 Phase19 新增 32 个） |
| 集成测试通过 | Fabric adapter 编译；CI fabric-adapter、build、mc-adapter 等成功 |
| 真实客户端验证通过 | 13/13 验收场景、autonav ARRIVED、execperf 数据（见 §7、§8） |
| 尚未验证 | 复杂地形/多人延迟/视觉感知实现/非平地动作 |
