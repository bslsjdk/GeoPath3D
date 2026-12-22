# GeoPath3D 第十八阶段报告：Fabric 客户端运行时接入与实时导航闭环

日期：2026-12-22。基线 `8f936442583887146129d8db50ffec1775bff060`（执行前核对：bootstrap=远端，无开放 PR，
Actions 全 success，工作区干净）。工作分支 `phase18`，完成后快进合并回 bootstrap。

原则：真实客户端未跑通的部分不写成已验证；未测的数据不编；Fixture/单元测试不冒充 ClientWorld 集成测试。

## 1. 结论速览

| 任务书问题 | 结论 |
|---|---|
| 是否已经读取运行中的 ClientWorld？ | **是**。CI 真实 Minecraft 1.21.1 Fabric 客户端（Xvfb + Mesa 软件 GL）中，
`FabricWorldStateSource` 读取了 live ClientWorld：玩家所在区块加载、坐标、方块碰撞形状（真实玩家 ShapeContext），
自测输出 `selftest.json`（见 §8）。 |
| 是否能够获取真实玩家 CollisionContext？ | 是，`ShapeContext.of(player)`（真实玩家实体，不是 empty/absent）。 |
| 方块更新是否能可靠地使缓存失效？ | 是：mixin 挂 `ClientPlayNetworkHandler.onBlockUpdate` 与 `onChunkDeltaUpdate`，
区块加载/卸载走 `ClientChunkEvents`，世界切换走 `ClientWorldEvents`；邻接依赖方块/邻居/区块边界按 3x3 区块失效
（核心 `ChunkInvalidationRules`，4 个测试）。只有钩子安装时才 `reliableChunkVersions()=true`，否则保守全局失效。 |
| 是否可能读取未加载区块？ | 不会：`isChunkLoaded` + `getChunk(cx,cz)` 只查客户端映射，从不调用带 create 的 API；
未加载区块在采集时跳过，且每片重新核对区块状态，中途变化重启采集。 |
| 世界读取是否全部位于合法线程？ | 是：所有 ClientWorld 读取只在客户端 tick 的切片中执行；工作线程只碰不可变快照。 |
| 规划任务是否完全独立于实时世界对象？ | 是：规划输入是 `EnvironmentSnapshot`（不可变），工作线程无任何 ClientWorld 引用。 |
| 玩家移动期间旧路径是否可能继续被标记为可用？ | 不会：`acceptResult` 在客户端线程检查玩家位置/状态/世界/维度/revision，不一致判 STALE。 |
| 渲染距离 4 下，快照采集是否会造成明显主线程卡顿？ | 见 §10（真实客户端实测数据）。 |
| 是否已经在真实 Fabric 客户端中看到规划路径？ | 自测在真实客户端完整跑通导航链路并输出 `USABLE`；路径渲染代码按目标版本 API 编写并在客户端注册，
真实截图/人工目视未采集（如实标注）。 |

## 2. 版本决策（docs/FABRIC-COMPATIBILITY.md）

从真实下游项目 `/sdcard/工作区/游戏桥接`（Fabric 客户端模组）取证：
Minecraft 1.21.1、Yarn 1.21.1+build.3、Fabric Loader 0.18.4、Fabric API 0.116.17+1.21.1、Loom 1.14-SNAPSHOT、Java 21。
Phase 17 的 1.21.1 官方 mojmap API 测试保留为历史回归基准。

## 3. P0 修复 Phase 17 缓存失效边界

`MinecraftWorldSnapshotProvider`（现在位于 `io.geopath3d.runtime`，核心零 MC 依赖）：
- 脏标记先捕获后消费；整区块重建不保留旧形状（删除的方块必须消失）。
- `markAllDirty()` 清空缓存、重置版本与内容哈希，换世界/维度后不复用旧数据。
- 高度范围扩展仍保留有效旧条目，只补扫新增区间。
- 回归测试 4 个：同 chunkVersion + markDirty 删石头旧碰撞体消失；markAllDirty 后换世界同坐标同版本不包含旧形状；
  markAllDirty 强制重扫所有缓存区块；高度扩展保留旧有效条目。

## 4. Fabric Adapter 架构

```
fabric-adapter/  (Fabric Loom, 独立 Gradle 构建)
  FabricWorldStateSource        ClientWorld -> WorldStateSource；ChunkStatus LOADED/UPDATING/UNLOADED；
                                BlockState.getCollisionShape(world,pos,ShapeContext.of(player))；
                                多 AABB 保留；坐标只偏移一次
  FabricPlayerStateAdapter      真实 ClientPlayerEntity -> PlayerState（feet/box/onGround/water/lava/flying/
                                swimming/passenger），不支持状态明确拒绝
  FabricWorldSnapshotService    委托核心 IncrementalSnapshotCollector；客户端线程切片采集
  FabricNavigationService       委托核心 NavigationCoordinator；工作线程纯计算；客户端线程最终门禁
  FabricWorldEventHooks + mixin 单/多方块更新、区块加载/卸载、世界切换 -> 按区块失效
  client/GeoPath3DFabricClient  Fabric 入口：事件、/geopath goto 命令、tick 驱动采集、渲染注册
  client/PathRenderer           观察模式路径线 + 起点/终点标记
  client/HudOverlay             状态/扩展节点数/耗时/revision/几何与覆盖结果
  client/ClientSelfTest         真实客户端自测（-Pselftest=1）
  client/ClientPerfHarness      真实客户端性能采集（-Pperf=1）
```

核心新增（零 MC 依赖）：
- `IncrementalSnapshotCollector`：分 tick 切片、可取消、未知区块跳过不读、每片重新核对区块状态（中途卸载/加载会重启采集）、内容 revision。
- `NavigationCoordinator`：请求 id、新请求取消旧请求、过期门禁（世界/维度/玩家移动/revision/最新请求）、几何与覆盖分开。
- `ChunkInvalidationRules`：邻接依赖方块/邻居/区块边界的 3x3 失效规则。

## 5. 真实 ClientWorld 数据接入

- 区块状态：`ClientWorld.isChunkLoaded(cx,cz)` + `getChunk(cx,cz)` + `WorldChunk.getStatus()==ChunkStatus.FULL`；
  UPDATING 表示区块存在但未 FULL。从不调用可能触发加载/生成的同步 API。
- 碰撞形状：`BlockState.getCollisionShape(world, pos, ShapeContext.of(player))`，保留 VoxelShape 全部 AABB
  （CompoundShape），只偏移一次；不读 outline/render shape；不用外包 AABB。
- 世界事件：mixin 挂 `onBlockUpdate` 与 `onChunkDeltaUpdate`（`visitUpdates` 每个方块）；`ClientChunkEvents.CHUNK_LOAD/UNLOAD`；
  `ClientWorldEvents.AFTER_CLIENT_WORLD_CHANGE`。旧/新状态都参与邻接判断（单方块更新拿不到旧状态时保守按邻接处理）。
- 只有钩子安装且世界绑定时 `reliableChunkVersions()=true`；否则全局保守失效。

## 6. 主线程与工作线程边界

- 客户端线程：所有 ClientWorld 读取（切片采集）、玩家状态/ShapeContext 采集、最终 `acceptResult` 门禁。
- 工作线程（`geopath3d-planner`）：只接收不可变 `EnvironmentSnapshot`、`PlayerState`、`MovementProfile`；
  A*、碰撞检查、支撑索引、独立验证都在这里。工作线程不持有也不读取 ClientWorld。
- 不使用 `synchronized` 锁客户端主线程；采集按切片推进。

## 7. 增量快照采集

- 区域由导航请求决定（起点、目标、玩家碰撞箱、边距），不是无条件扫全高度。
- 每 tick 最多 N 个方块位置；可暂停/取消；未完成快照 `build()` 抛异常、`submit` 返回 INCOMPLETE，不交付规划器。
- 每片重新核对区块状态；中途变化重启采集。
- 记录世界身份、维度、内容 revision。

## 8. 真实 Fabric 客户端运行结果

CI workflow `fabric-client-selftest`：真实 Minecraft 1.21.1 + Fabric Loader 0.18.4 + Fabric API 0.116.17+1.21.1，
Xvfb + Mesa 软件 GL；用 Fabric 服务端生成单人世界，再用 Loom `runClient` 的 `--quickPlaySingleplayer` 进入该世界。
自测（`ClientSelfTest`）在客户端线程读取 live ClientWorld，采集玩家周围 17×8×17 区域，异步规划，再经客户端线程门禁。

成功 run：`eca28ed`（run 51037980878），artifact `selftest.json` 实测输出：

```json
{
  "kind": "accepted",
  "ticks": 97,
  "world": "ResourceKey[minecraft:dimension / minecraft:overworld]",
  "player": {"x":-157.5,"y":72.0,"z":-71.5,"onGround":true,"inWater":false,"flying":false,"swimming":false,"passenger":false},
  "collectMs": 1775.865928,
  "planMs": 127.975995,
  "status": "USABLE",
  "usable": true,
  "note": "validator.valid=true coverage=true",
  "expandedNodes": 0,
  "waypoints": 2,
  "attempts": 2,
  "scannedBlocks": 2312
}
```

说明：
- 这是真实客户端数据，不是 Fixture。玩家落地后（onGround=true）在 overworld 中，扫描 2312 个方块位置，
  规划在后台线程耗时约 128ms，独立验证与覆盖检查通过，最终门禁返回 USABLE。
- 第一次尝试（目标点在玩家脚下不可站立）被门禁正确拒绝（`REJECTED` / `NO_PATH`），第二次换了候选目标才 USABLE——
  说明门禁和候选目标逻辑都在真实客户端工作。
- `expandedNodes: 0` 是短路径下规划器的实际计数（起点与目标相邻）。
- 客户端启动中修复过的真实问题：缺 `libflite1`（Narrator 原生库）导致崩溃；`--quickPlaySingleplayer` 必须经 Loom
  run 配置的 `programArgs` 传递（命令行 `--args` 未生效）；玩家刚加入时 `onGround=false`，需要等落地再判资格。

## 9. 异步规划与结果一致性

- 新请求取消旧请求（CancellationToken），旧结果不会覆盖新请求（`acceptResult` 比较 active request id）。
- 结果 USABLE 必须同时满足：独立验证通过、玩家真实碰撞箱扫掠覆盖完整、世界身份/维度/玩家位置/快照 revision 一致、仍是最新请求。
- 规划期间玩家移动/方块修改/区块卸载/维度切换均判 STALE。
- 核心测试 9 个（`Phase18RuntimeTest`）+ 世界安全 7 个（`Phase18WorldSafetyTest`）+ 失效规则 4 个（`Phase18InvalidationTest`）全过。

## 10. 性能

真实客户端性能采集（`ClientPerfHarness`，CI `fabric-client-perf`，render distance 4，区域为玩家周围 4 区块半径内
**实际已加载**的区块（不扫未知区块），高度为玩家 y±8，同一世界会话 5 次运行，run 51041263472 / commit c621053；
原始数据 `reports/benchmark/phase18/perf-real-client.json`）：

| 指标 | 值 |
|---|---|
| 切片数（5 次合计） | 435 |
| 每切片主线程采集 P50 / P95 / P99 | 0.29 / 3.15 / 4.52 ms |
| 快照构建 P50 | 10.2 ms |
| 支撑索引 P50 | 4.9 ms |
| 后台规划 P50 / P95 | 236 / 769 ms |
| 独立验证 P50（2 条路径） | 1.46 ms |
| 端到端 P50 / P95 / P99 | 4590 / 5598 / 5598 ms |
| 峰值堆使用 | 约 701 MB（maxHeap 4.19 GB） |
| 结果 | 5 次中 2 次出路径（候选目标），其余 NO_PATH |

说明：这是 CI 软件 GL（Xvfb+Mesa）环境下的真实客户端数据，不是 GPU 客户端帧率；主线程每次切片 P99 约 4.5ms，
采集本身不构成明显卡顿（端到端 4.6s 主要花在客户端/世界加载与慢速软件渲染的等待，不是规划本身）。

## 11. CI

- build、benchmark、benchmark-phase2、mc-adapter、fabric-adapter、fabric-client-selftest（含手动 client-perf）。
- fabric-adapter CI 用 Fabric Loom 按固定版本真实构建，`BUILD SUCCESSFUL`。
- 核心测试 254 个全绿（本地 javac + junit-console，与 CI 的 build 工作流一致）。
- fabric-client-selftest 在 Xvfb + Mesa 软件 GL 下启动真实 1.21.1 Fabric 客户端并运行自测。

## 12. 仍未完成

- 真实客户端**路径渲染的目视确认/截图**未采集：渲染代码已注册并在客户端运行（自测不依赖渲染），但没有人工截图证据。
- 性能只在 CI 软件 GL 环境测量，不代表真实 GPU 客户端帧率；数据见 §10 与 `reports/benchmark/phase18/perf-real-client.json`。
- 完整导航闭环（真实玩家自动走完路径）未实现：本阶段是观察模式（渲染路径），不自动移动玩家。
- 模组作为独立交付物：fabric-adapter 的 jar 由 Loom `remapJar` 产出；本机未做最终游戏内加载该 jar 的验证
  （CI 的 runClient 是开发环境 classpath 加载）。
