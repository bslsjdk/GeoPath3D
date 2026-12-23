# GeoPath3D 第二十阶段报告：世界变更追踪盲区、真实碰撞支撑与输入适配

日期：2026-12-23。基线 `fb502c8f9b46ec2ee7b486f8755a1541fd929b16`（bootstrap 远端，七 workflow 全 success）。
工作分支 `phase20`，完成后快进合并回 bootstrap；最终 bootstrap HEAD `4833bb3`（仅报告文字提交；代码与真实客户端验证提交 `5624d96`，代码 CI 验证 HEAD `dcbb107`）。

原则：真实客户端未跑通的不写成已验证；未测的数据不编；单元测试不冒充 ClientWorld 集成测试；只在模拟环境验证的单独标注。

## 1. 结论速览（任务书十二项）

| # | 问题 | 结论 |
|---|---|---|
| 1 | 完整区块数据刷新（内容不变）是否被感知？ | **是**。`ClientPlayNetworkHandlerMixin` 在 `onChunkData` TAIL 调 `FabricWorldEventHooks.onChunkData` → `applyChunkChange(cx,cz,"chunk-refresh")`，提升内容版本+生命周期版本并记录整列受影响区域。真实客户端场景 0：真实 `ChunkDataS2CPacket`（内容相同）→ 区块仍 LOADED，执行 STALE，输入释放。 |
| 2 | 区块卸载/重载是否被追踪？ | **是**。`onUnloadChunk` TAIL → `applyChunkChange("chunk-unload")`；重载经 `ClientChunkEvents.CHUNK_LOAD` → `"chunk-load"`。真实场景 2：真实 `UnloadChunkS2CPacket` → STALE；重载后 chunkState=LOADED 且记录 chunk-load/chunk-refresh。 |
| 3 | 刷新携带新障碍是否使执行失效？ | **是**。真实场景 1：刷新包内容带新墙 → STALE、输入释放。 |
| 4 | 采集中发生刷新是否导致混合时间点快照？ | **是**（会被重启）。采集器比对每区块内容+生命周期版本，变化即 `restart()` 从当前版本重扫；真实场景 3：采集中发送真实刷新包 → `restarts=1`、最终 `completedVersion.matches(当前基线)`、consistent=true。 |
| 5 | 邻接方块改变（如栅栏/墙形状）是否只按原始坐标判断？ | **否**。`ChunkInvalidationRules.affectedRegion` 返回受影响区域（邻接型→块±1 的 3×3×3，否则仅自身）；`PathVersionGate` 用采样点到区域距离判断走廊。真实场景 4：栅栏旁（走廊外）放石头 → kind=neighbor、STALE。 |
| 6 | 变更历史截断/版本间隙是否被当作完整？ | **否**。`WorldChangeLog.range(since)` 在截断、版本间隙、无记录、未来版本时返回 `complete=false`；控制器要求 `complete && fromVersion==基线 && toVersion==live`。真实场景 5：4200 次真实方块更新 → 历史截断 → STALE，note 指明 truncated/gap。 |
| 7 | 钩子不完整时是否还声称版本可靠？ | **否**。`HookCapabilities(networkHandlerMixin, chunkEvents, worldEvents)` 由真实安装状态置位；任一缺失 → `reliableChunkVersions()/supportsChangeTracking()/changesBetween().complete()` 全 false，执行 `start` 抛异常。真实场景 6 验证。 |
| 8 | 世界/维度切换是否使旧历史失效？ | **是**。真实场景 7：服务端传送到下界 → STALE（world gone or changed），输入释放。 |
| 9 | 连续无关变化是否导致误失效？ | **否**。无关变化（走廊外）继续运行并采用新基线；随后走廊内变化仍 STALE。真实场景 8。 |
| 10 | 地面支撑是否仍用方块整体包围盒？ | **否**。核心 `LocalSupportQuery` 用 `WorldStateSource.collisionShapeAt` 的真实碰撞子盒（`CompoundShape` 保留多盒）构造局部快照，走 `SupportModel`；未知区块直接 false。真实场景 9/10：楼梯只在上阶有支撑、下阶上方无支撑；半砖顶/空气、栅栏柱顶/柱旁空隙结果正确。 |
| 11 | 输入适配是否保留 pitch、SlowDown 是否重复衰减、玩家手动转视角是否接管？ | **是**。`PlayerInputAdapter.setYaw` 不再清零 pitch；`InjectedInput.tick` 每 tick 从基础值按 vanilla 语义重算（连续 SlowDown 不指数衰减）；`InputShaping.isManualViewChange` 检测手动转视角并触发接管。真实场景 12/13/11：base=1.0 → 连续 slow 仍 0.3 → 释放恢复 1.0；pitch 保持 25°；ARRIVED 后真实 W 键恢复移动 5.389 格。 |
| 12 | 新增真实客户端场景与性能复测？ | **是**。新增 `ClientPhase20Acceptance` 15 类场景 **15/15 通过**；Phase19 13 场景回归 **13/13 通过**；autonav ARRIVED 移动 3.796 格；execperf 新增 5 项测量（§8）。 |

## 2. 核心实现（Minecraft-free）

- `WorldStateSource`：新增 `chunkLifecycleVersion(x,z)`（默认 0）；`BlockChange` 扩为受影响区域 `(x,y,z,minX..maxZ,version,kind)`，保留旧 4 参构造；新增 `ChangeRange(fromVersion,toVersion,changes,complete,note)` 与 `changesBetween(since)`（默认从 `changesSince` 派生，null→incomplete）。
- `RegionVersion.ChunkRecord` 加 `lifecycle`；`matches` 同时比较 version+lifecycle。
- `ChunkInvalidationRules`：新增 `AffectedRegion` 与 `affectedRegion(x,y,z,neighborhood)`。
- `PathVersionGate`：版本变化判定含 lifecycle；走廊判定改用受影响区域距离。
- `NavigationExecutionController.Input` 新增 `ChangeRange changeRange`；tick 要求范围完整且版本与句柄基线/实时版本匹配，否则 STALE。
- 新 `WorldChangeLog`：拥有 worldVersion、每区块内容/生命周期版本、有界历史（4096）、`recordBlockChange`/`recordChunkChange`/`reset`/`range`（截断/间隙/未来版本→incomplete）。
- 新 `LocalSupportQuery`：真实碰撞子盒 → 局部 `EnvironmentSnapshot` → `CollisionWorld` → `SupportModel.isSupported`；未加载区块返回 false。
- 新 `InputShaping`：`shape(base,slowDown,factor)` 每 tick 从基础值重算、`yawDelta`、`isManualViewChange`。
- `IncrementalSnapshotCollector`：新增 `restartCount()`、`currentBaselineVersion()`（供验证/测试）。
- `ClientAutoNavSelfTest`：与验收一致的 13×13 石台夹具，避免随机出生点落在 GOAL_BLOCKED/NO_PATH 地形。

## 3. Fabric 适配器

- `FabricWorldStateSource` 委托 `WorldChangeLog`（MAX_CHANGE_HISTORY=4096），新增 `applyBlockChange`/`applyChunkChange`、`changeHistorySize/Truncated`、`hookCapabilities()`；`reliableChunkVersions`/`supportsChangeTracking` = `capabilities.complete()`。
- `FabricWorldEventHooks`：`HookCapabilities` + 静态安装标志（mixin 静态初始化、chunk 事件注册、world 事件注册）；`onBlockChanged`（old==new 跳过，邻接判定）、`onChunkData/Unload/Load`。
- `ClientPlayNetworkHandlerMixin`：`onBlockUpdate`/`onChunkDeltaUpdate`/`onChunkData`/`onUnloadChunk` 四个 TAIL 注入；静态初始化标记 mixin 已安装。
- `FabricNavigationExecution.hasGroundSupport` 改为 `LocalSupportQuery`（真实子形状，不再用整体 bbox）。
- `PlayerInputAdapter`：`InjectedInput` 保留基础值、`tick` 用 `InputShaping.shape` 重算；`setYaw` 只改 yaw 保留 pitch；`pollManualTakeover` 增加视角变化检测（容差 3°）。
- `FabricWorldSnapshotService` 暴露 `completedVersion/baselineVersion/restartCount`（测试用）。
- `GeoPath3DFabricClient` 注册事件时标记能力；世界切换检查 `capabilities.complete()`；所有 `new FabricWorldStateSource(world, true)` 改为真实构造。

## 4. 单元测试（本机全量通过）

本地 javac + JUnit Console 全量：**311 个测试，311 成功，0 失败**（含既有 286 + 新增 25）。

新增：
- `Phase20IntegrityTest`（11）：完整刷新 bump lifecycle→STALE、lifecycle 单独使 RegionVersion 不匹配、邻接影响区在走廊内→STALE、邻接远→RUNNING、affectedRegion 仅六邻、历史截断 incomplete、范围完整且每变化唯一版本、未来版本/空范围、reset 清历史、连续 20 变化全在范围、controller range 不匹配→STALE。
- `Phase20SupportTest`（10）：完整方块、空气、半砖顶/空气、楼梯上阶/下阶上方、栅栏整体 bbox 不误判、栅栏柱顶、边缘部分脚底、旁边有碰撞但脚底无支撑、未加载区块不是地面、离地玩家不合格。
- `Phase20InputTest`（4）：SlowDown 只乘一次不衰减、钳制与非法 factor、yawDelta 环绕、手动视角变化检测。

## 5. 集成测试（CI）

- 本地 `javac` 编译核心+Fabric 适配器通过（无输出）。
- CI 最终 HEAD `d494c87`（报告文字提交，bootstrap）全部七个 workflow success：
  - build `51253433180`
  - benchmark `51253432876`
  - benchmark-phase2 `51253432878`
  - mc-adapter `51253433020`
  - fabric-adapter `51253432904`
  - fabric-client-selftest `51253432960`
  - fabric-client-autonav `51253432889`（autonav `158318071442`、acceptance `158318071892`、phase20 `158318071840`、execperf `158318072448` 全部 success）
- 代码验证 HEAD `dcbb107` 的七个 workflow 也全部 success（build `51250462281`、benchmark `51250461985`、benchmark-phase2 `51250461916`、mc-adapter `51250461992`、fabric-adapter `51250461913`、fabric-client-selftest `51250462284`、fabric-client-autonav `51250461915`）。
  - build `51251445669`
  - benchmark `51251445980`
  - benchmark-phase2 `51251445716`
  - mc-adapter `51251445671`
  - fabric-adapter `51251445736`
  - fabric-client-selftest `51251445963`
  - fabric-client-autonav `51251445691`（autonav `158311571864`、acceptance `158311571452`、phase20 `158311571902`、execperf `158311571633` 全部 success）
- 代码验证 HEAD `dcbb107` 的七个 workflow 也全部 success：build `51250462281`、benchmark `51250461985`、benchmark-phase2 `51250461916`、mc-adapter `51250461992`、fabric-adapter `51250461913`、fabric-client-selftest `51250462284`、fabric-client-autonav `51250461915`。
- 真实客户端验收/性能证据来自代码提交 `5624d96` 的 run `51237101979`（artifact：phase20 `17623301736`、acceptance `17621179491`、autonav `17622756460`、execperf `17621439153`）。

## 6. 真实客户端验证（GitHub Actions Xvfb + Mesa，MC 1.21.1 Fabric）

**新增 15 类场景（`-Pphase20=1`，run 51237101979，artifact 17623301736）：15/15 通过**

| 场景 | 结果 | 证据 |
|---|---|---|
| refresh_same_stales | 通过 | 真实 `ChunkDataS2CPacket` 同内容 → 区块仍 LOADED，STALE，输入释放 |
| refresh_obstacle_stales | 通过 | 刷新包带新墙 → STALE，输入释放 |
| unload_reload_replan | 通过 | 真实 `UnloadChunkS2CPacket` → STALE；重载后 LOADED 且记录 chunk-load/chunk-refresh |
| refresh_during_collect | 通过 | 采集中刷新 → restarts=1、consistent=true、completed=true |
| adjacent_fence_change | 通过 | 栅栏旁走廊外放石头 → kind=neighbor、STALE |
| history_truncated | 通过 | 4200 次真实更新 → 历史截断 → STALE（note 指明 truncated） |
| hooks_incomplete | 通过 | 部分能力 → reliable/tracking/range/token 全 false，start 被拒 |
| world_switch_history | 通过 | 真实传送到下界 → STALE，输入释放 |
| continuous_changes | 通过 | 无关变化继续运行，走廊变化 → STALE |
| stairs_gap_support | 通过 | 真实楼梯 Compound：上阶有支撑、下阶上方无支撑（整体 bbox 会都算有） |
| slab_fence_support | 通过 | 半砖顶=true/上方=false，栅栏柱顶=true/柱旁空隙=false |
| input_release_keyboard | 通过 | ARRIVED 后真实 W 键移动 5.389 格 |
| slowdown_no_exponential | 通过 | base=1.0，连续 slow 仍 0.3，释放恢复 1.0 |
| yaw_keeps_pitch | 通过 | 转向全程 pitch 保持 25.0 |
| replan_after_refresh | 通过 | 刷新 → STALE → 重新规划 → ARRIVED |

**Phase19 13 场景回归（run 51237101979，artifact 17621179491）：13/13 通过**

**autonav 真实行走（run 51237101979，artifact 17622756460）**：ARRIVED，位移 3.796 格；采集 2584 块 107.4ms；plan#1 89.1ms USABLE；start=true；ended ARRIVED。注：本阶段给 autonav 自测加了与验收相同的 13×13 石台夹具，因随机出生点可能落在 GOAL_BLOCKED/NO_PATH 地形（run 51138791511 曾因随机地形 plan 全部 REJECTED），走位本身仍只经正常输入适配器。

## 7. 只在模拟环境验证

- 邻接影响区、历史截断、版本间隙、世界重置、控制器 range 校验等逻辑主要在核心单元测试中验证；真实客户端覆盖了其中的真实路径（场景 4/5/7/8）。
- `hooks_incomplete` 用构造的 `HookCapabilities` 注入部分能力验证拒绝逻辑；真实缺失 mixin 的启动场景未在真实客户端复现（无法在 CI 移除自身 mixin）。

## 8. 性能（真实客户端 Render Distance 4）

run 51237101979，artifact 17621439153（execperf，2 次 ARRIVED + 1 次走廊失效；后续 run 51244093932 重跑 artifact 17627820224 数值相近：exec tick P50 0.306ms、version check P50 0.0316ms、history query P50 0.020ms、supportCheck P50 0.043ms、失效 2 tick/142.8ms、堆 549MB、历史截断）：
- 采集切片：P50 1.23ms，P95/P99 6.00ms，切片数 6；采集总耗时 P50 100.6ms
- 规划：P50 24.8ms，P95 55.5ms
- 执行 tick：P50 0.311ms，P95 0.741ms，P99 4.89ms（48 tick）
- 版本检查（客户端线程）：P50 0.0188ms，P95 0.0417ms
- 新增 Phase20 开销：历史查询 P50 0.065ms / P95 0.086ms；区块版本读取（9 区块）P50 0.0042ms；受影响区域计算 P50 0.0023ms；支撑检查 P50 0.041ms / P95 0.087ms
- 变更历史：大小 966，未截断（本次运行）；历史容量上限 4096
- 失效检测延迟：2 tick，67.9ms
- 堆：峰值 539.9MB（-Xmx 约 4GB，软件 GL 环境）
- 与 Phase19 对比（同场景同装置）：exec tick P50 0.23→0.31ms、version check P50 0.017→0.019ms；新增支撑检查与历史查询合计 P50 约 0.11ms，占主线程极小。

## 9. 未验证与限制

- 不支持的动作明确拒绝：跳跃、疾跑、潜行、游泳、飞行、攀爬、载具。
- 真实客户端只覆盖单机集成服务器、平地/绕墙/楼梯半砖栅栏支撑；多人服务器延迟/回滚、复杂地形、动态实体、流体、跌落未验。
- 视觉模式仍只是状态与命令保留，无视觉感知实现。
- 性能为软件 GL 环境，不代表 GPU 帧率；Render Distance 4 单一配置。
- 真实缺失 hook 的启动拒绝路径未在真实客户端复现（用能力注入验证）。

## 10. 代码与测试清单

核心新增：`WorldChangeLog`、`LocalSupportQuery`、`InputShaping`；扩展 `WorldStateSource`、`RegionVersion`、`ChunkInvalidationRules`、`PathVersionGate`、`NavigationExecutionController`、`IncrementalSnapshotCollector`。
Fabric 新增/扩展：`FabricWorldStateSource`、`FabricWorldEventHooks`、`ClientPlayNetworkHandlerMixin`、`FabricNavigationExecution`、`PlayerInputAdapter`、`FabricWorldSnapshotService`、`GeoPath3DFabricClient`、`ClientPhase20Acceptance`、`ClientAutoNavSelfTest`、`ClientExecPerfHarness`。
测试新增：`Phase20IntegrityTest`(11)、`Phase20SupportTest`(10)、`Phase20InputTest`(4)；核心测试总数 311，全绿。

## 11. CI 与合并

最终 bootstrap HEAD `d494c87` 推送全部 success：build 51253433180、benchmark 51253432876、benchmark-phase2 51253432878、mc-adapter 51253433020、fabric-adapter 51253432904、fabric-client-selftest 51253432960、fabric-client-autonav 51253432889（autonav 158318071442 / acceptance 158318071892 / phase20 158318071840 / execperf 158318072448 全 success）；代码验证 HEAD `dcbb107` 同样七 workflow 全 success（build 51250462281、benchmark 51250461985、benchmark-phase2 51250461916、mc-adapter 51250461992、fabric-adapter 51250461913、fabric-client-selftest 51250462284、fabric-client-autonav 51250461915）。真实客户端验收/性能证据 run 51237101979（HEAD `5624d96`，artifact：phase20 17623301736、acceptance 17621179491、autonav 17622756460、execperf 17621439153）。此前 2242e9b 的 execperf 首次因环境抖动超时，重跑成功（artifact 17627820224）；本次仅更新本报告中的 run 号，不再改变代码。

## 12. 五类判断

| 类别 | 内容 |
|---|---|
| 已实现 | 完整区块刷新/卸载/生命周期版本、邻接受影响区域、完整变更区间、钩子能力判定、真实子形状地面支撑、输入 pitch/SlowDown/手动视角接管、15 类真实客户端验收与扩展性能测量 |
| 单元测试通过 | 311 个核心测试（含 Phase20 新增 25 个） |
| 集成测试通过 | 本地 Fabric 编译；CI build、mc-adapter、fabric-adapter、fabric-client-selftest 等全 success |
| 真实客户端验证通过 | Phase20 15/15、Phase19 13/13、autonav ARRIVED 3.796 格、execperf 数据（§6、§8） |
| 只在模拟环境验证 | 邻接/截断/间隙核心逻辑的部分分支、hooks_incomplete 的能力注入（真实缺失 hook 未复现） |
| 尚未验证 | 多人延迟、复杂地形、动态实体/流体/跌落、GPU 帧率、视觉感知实现、非平地动作 |
