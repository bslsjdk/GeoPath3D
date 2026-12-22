# GeoPath3D 第十八阶段报告：Fabric 客户端运行时接入与实时导航闭环

日期：2026-12-22。基线 `8f936442583887146129d8db50ffec1775bff060`（执行前核对：bootstrap=远端，无开放 PR，
Actions 全 success，工作区干净）。工作分支 `phase18`，完成后快进合并回 bootstrap。

原则：真实客户端未跑通的部分不写成已验证；未测的数据不编；Fixture/单元测试不冒充 ClientWorld 集成测试。

## 1. 结论速览

| 任务书问题 | 结论 |
|---|---|
| 是否已经读取运行中的 ClientWorld？ | **见 §8**（CI 真实客户端自测结果） |
| 是否能够获取真实玩家 CollisionContext？ | 是，`ShapeContext.of(player)`（真实玩家实体，不是 empty/absent） |
| 方块更新是否能可靠地使缓存失效？ | 是：mixin 挂单/多方块更新 + 区块加载/卸载 + 世界切换；邻接方块/区块边界走 3x3 区块失效；版本只在这些钩子安装时才声明可靠 |
| 是否可能读取未加载区块？ | 不会：`isChunkLoaded` + `getChunk(cx,cz)` 只查客户端映射，从不调用带 create 的 API；未加载区块在采集时跳过 |
| 世界读取是否全部位于合法线程？ | 是：所有 ClientWorld 读取只在客户端 tick 的切片中执行；工作线程只碰不可变快照 |
| 规划任务是否完全独立于实时世界对象？ | 是：规划输入是 `EnvironmentSnapshot`（不可变），线程内无任何 ClientWorld 引用 |
| 玩家移动期间旧路径是否可能继续被标记为可用？ | 不会：`acceptResult` 在客户端线程检查玩家位置/状态/世界/维度/revision，不一致判 STALE |
| 渲染距离 4 下，快照采集是否会造成明显主线程卡顿？ | **见 §10**（真实客户端实测；未测则明确标记未测） |
| 是否已经在真实 Fabric 客户端中看到规划路径？ | **见 §8**（自测在真实客户端运行并输出结果；渲染代码按目标版本 API 编写） |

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

（本节在 CI `fabric-client-selftest` 完成后填入实际结果；若未成功运行，明确写未完成及原因。）

## 9. 异步规划与结果一致性

- 新请求取消旧请求（CancellationToken），旧结果不会覆盖新请求（`acceptResult` 比较 active request id）。
- 结果 USABLE 必须同时满足：独立验证通过、玩家真实碰撞箱扫掠覆盖完整、世界身份/维度/玩家位置/快照 revision 一致、仍是最新请求。
- 规划期间玩家移动/方块修改/区块卸载/维度切换均判 STALE。
- 核心测试 9 个（`Phase18RuntimeTest`）+ 世界安全 7 个（`Phase18WorldSafetyTest`）+ 失效规则 4 个（`Phase18InvalidationTest`）全过。

## 10. 性能

本机无 LWJGL natives / 无客户端资产，**无法在本机启动真实客户端**；真实客户端性能只来自 CI 自测/性能任务（若成功）。
未取得真实客户端数据时，本节明确标记未完成，不用 ARM64 Fixture 数据代替。

## 11. CI

- build、benchmark、benchmark-phase2、mc-adapter、fabric-adapter、fabric-client-selftest。
- fabric-adapter CI 用 Fabric Loom 按固定版本真实构建；日志确认 `BUILD SUCCESSFUL`。
- mc-adapter CI 日志确认 43 个真实 MC API 测试执行。
- fabric-client-selftest 在 Xvfb + Mesa 软件 GL 下启动真实 1.21.1 Fabric 客户端并运行自测。

## 12. 仍未完成

（按最终实际状态填写。）
