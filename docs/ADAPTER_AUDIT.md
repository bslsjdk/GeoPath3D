# GeoPath3D 仓库 Minecraft/Fabric 残留审计（2026-12-27）

背景：mc-ai × GeoPath3D 联合任务规定 GeoPath3D 必须保持纯 Java、独立、可复用，禁止添加
Fabric/Forge/NeoForge/Quilt 等加载器依赖，禁止依赖 Minecraft 官方类、映射类或客户端实现。
本审计只读检查 `bootstrap`（`60aebf10fb`）仓库现状，给出处置建议；实际移除需在任务书确认后执行。

## 结论

1. **核心工程纯净**：根 `settings.gradle` 只包含根工程；`src/main/java` 无任何
   `net.minecraft` / `net.fabricmc` / `com.mojang` 引用（grep 0 命中）；根 `build.gradle` 无
   Minecraft/Fabric 依赖，仅 JUnit 6.1.3。
2. **两个独立子工程含游戏依赖**，不在根构建中，但源码和 CI workflow 仍在仓库内：
   - `mc-adapter/`（12 个文件）：`build.gradle` 需要 `-PmcJar`（官方 1.21.1 server 经 mojmap
     重映射）与 `-PmcLibs`（97 个官方库），`MinecraftVoxelShapeAdapter` /
     `RealMinecraftWorldFixture` 直接编译/调用 Minecraft 类。
   - `fabric-adapter/`（50 个文件）：Fabric Loom `1.14-SNAPSHOT`，依赖 Minecraft 1.21.1、
     Yarn `1.21.1+build.3`、Loader `0.18.4`、Fabric API `0.116.17+1.21.1`；包含
     `FabricWorldStateSource`、`FabricNavigationExecution`、mixin、HUD/命令等真实客户端适配代码。
3. **CI workflow 引用这两个子工程**：`fabric-adapter.yml`、`fabric-client-autonav.yml`、
   `fabric-client-phase29.yml`、`fabric-client-selftest.yml`、`mc-adapter.yml`。
4. **命名含 Minecraft 但纯 Java 的类**：`src/main/java/io/geopath3d/adapter/minecraft/`
   （`MinecraftPathAdapter`、`VoxelShapeAdapter`）只使用 `io.geopath3d.*` 与 `java.*`，
   不 import 游戏类，属于可保留的纯 Java 适配辅助；可后续改名去 Minecraft 字样，但非必须。
5. **文档**：`docs/PHASE16-*`、`docs/PHASE17-*`、`docs/PHASE18-*` 等历史报告记录了这些适配器的
   验收与性能数据，保留为历史记录，不随代码删除。

## 处置建议（待 mc-ai / 任务书确认）

1. 新建归档分支（如 `archive/mc-fabric-adapters-20261227`）保存当前 `bootstrap` 完整快照，
   确保历史可追溯。
2. 在 `bootstrap` 删除 `mc-adapter/`、`fabric-adapter/` 以及引用它们的 5 个 workflow；
   保留根构建、核心 `src/`、`docs/`、`tools/`、`reports/` 与纯 Java 基准。
3. 保留 `docs/INTEGRATION_CONTRACT.md` 作为对 mc-ai 的正式接口文档；后续 GeoPath3D 只维护
   纯 Java 规划引擎与接口，不再新增任何游戏/加载器代码。
4. mc-ai 侧不复制 GeoPath3D 的 `fabric-adapter` 代码（已与 dsh-2 确认）；mc-ai 自己的 Fabric
   模块与 Java Agent Bridge 由其自行审计决定。
5. 移除后校验：根 `./gradlew build` 通过；`grep -rE "net\.minecraft|net\.fabricmc|com\.mojang"`
   对全仓库（除历史文档外）0 命中；CI 只保留纯 Java 构建/测试/基准 workflow。
