# Fabric 兼容性与目标版本决策（第十八阶段）

日期：2026-12-22。本文件记录 GeoPath3D 接入运行中 Minecraft Fabric 客户端的目标版本、证据来源和边界。

## 1. 结论

| 项目 | 选择 |
|---|---|
| Minecraft | **1.21.1** |
| mappings | **Yarn 1.21.1+build.3**（v2） |
| Fabric Loader | **0.18.4** |
| Fabric API | **0.116.17+1.21.1** |
| Fabric Loom | **1.14-SNAPSHOT**（与下游项目一致） |
| Java | **21** |
| 下游项目 | `/sdcard/工作区/游戏桥接`（MengBridge，`fabric.mod.json` 声明 `minecraft: 1.21.1`, `java >=21`, `fabricloader >=0.15.0`, `fabric-api: *`） |

## 2. 证据

任务书要求“不能根据 mc-adapter 的测试版本直接推断实际客户端版本”。因此我检查了本机真实下游使用项目的构建配置：

`/sdcard/工作区/游戏桥接/gradle.properties`：
```
minecraft_version=1.21.1
yarn_mappings=1.21.1+build.3
loader_version=0.18.4
```
`/sdcard/工作区/游戏桥接/build.gradle`：
```
id 'fabric-loom' version '1.14-SNAPSHOT'
minecraft "com.mojang:minecraft:1.21.1"
mappings "net.fabricmc:yarn:1.21.1+build.3:v2"
modImplementation "net.fabricmc:fabric-loader:0.18.4"
modImplementation "net.fabricmc.fabric-api:fabric-api:0.116.17+1.21.1"
```
`/sdcard/工作区/游戏桥接/src/main/resources/fabric.mod.json`：`"environment": "client"`，`"minecraft": "1.21.1"`，`"java": ">=21"`。
这是真实的 Fabric 客户端模组构建配置，且目标就是客户端环境。它目前没有依赖 GeoPath3D，因此不是“已集成”证据，但足以确定运行时版本。

同时 `/sdcard/FCL/.minecraft/versions/` 下存在 `1.21.1 es` 客户端目录，可作为本机客户端版本旁证；`1.20.1 Fabric` 版本不作为目标。

## 3. 与 Phase 17 的关系

Phase 17 的 1.21.1 官方 mojmap API 测试（`mc-adapter`）保留为历史回归基准，**不改**。版本相关的运行时代码全部集中在新的 `fabric-adapter/`，核心模块零 Minecraft 依赖。

## 4. 版本兼容边界

- 1.21.1 API 在 1.21.2+ 有变动风险：`ChunkSection`/`WorldChunk` 方法、`BlockState.getCollisionShape` 签名、`ClientWorld.getChunk`、`WorldRenderContext`/`WorldRenderEvents`、Fabric API 事件签名都可能变化。
- Yarn 映射与 Mojang 映射名称不同（例如 `ClientWorld`/`World`、`BlockPos`/`BlockState` 大多相同，但 `getCollisionShape` 参数类型、`VoxelShape` 访问方法有差异）。
- 未来升级需检查：MC 版本、Yarn build 号、Loader、Fabric API、Loom 插件版本、`fabric.mod.json` 依赖范围、`getCollisionShape` 的 CollisionContext 语义、渲染事件 API、区块加载/卸载事件、方块更新事件。

## 5. 未确定/阻塞项

- 本阶段未在真实 Fabric 客户端中执行（设备限制，详见 PHASE18-REPORT）。版本选择基于真实下游构建配置，不是猜测；但运行时集成测试若未能真正运行，报告会如实标记未完成。
- Loom `1.14-SNAPSHOT` 是下游项目使用的动态版本。本仓库 CI 中应尽量固定可用的 Loom 版本；若无法固定，需在报告中记录风险。
