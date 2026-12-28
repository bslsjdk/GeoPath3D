# 阶段 7 · 插件系统与 GeoPath3D 的边界

日期：2026-12-27 · 对应版本：GeoPath3D 0.3.9（协议 1.0）· Agent A（GeoPath3D）

## 1. 结论

**阶段 7（插件系统）的插件运行时全部归 mc-ai；GeoPath3D 提供可扩展的规划能力接口
（`PlanningExtension`，见 `docs/STAGE7-EXTENSION-API.md`，0.4.0 新增），但不参与插件运行时。**
插件运行时、安装/启用/禁用/卸载/更新、
依赖与权限、隔离与回滚全部归 mc-ai；GeoPath3D 继续作为纯 Java 规划/执行库，只被 `mc-ai-geopath`
适配模块依赖（`mc-ai` 的边界检查保证 `mc-ai-api`/`mc-ai-core`/`mc-ai-runtime-api` 不 import
`io.geopath3d.*`）。插件不直接调用 GeoPath3D API。

## 2. 现状与依据

- GeoPath3D 是无 Minecraft/Fabric 依赖的纯 Java 库（协议 1.0，0.4.0 发布，PlanningExtension 扩展点 +
  704/704 测试通过）；
  插件宿主进程（mc-ai 方案里的 `mc-ai-plugin-host`）若需要规划能力，只能通过 mc-ai 提供的
  工具/服务接口，不能绕过适配层直接依赖引擎内部类。
- mc-ai 侧插件系统方案（`docs/round1/PLUGIN_SYSTEM.md`）定义插件清单、权限、独立宿主进程与
  IPC 版本化；GeoPath3D 不参与这些机制，也不感知插件 id/权限/生命周期。
- 能力发现由 `GeoPath3D.capabilities()` 提供：插件能用的移动模式（WALK/STEP_UP/STEP_DOWN/
  JUMP/FALL/WAIT/STOP/LOOK_AT）、目标类型与限制都由它声明；SPRINT/SNEAK/SWIM/CLIMB 明确
  UNSUPPORTED，插件不能靠「装一个插件」把不支持的模式变成支持。

## 3. 什么情况下才需要 GeoPath3D 改动

只有当插件想引入**新的规划/执行能力**（而不是新工具或新玩法脚本）时才涉及引擎：

| 需求 | 归属 | 说明 |
|---|---|---|
| 新工具、新命令、新感知能力（视觉/音频/数据采集） | mc-ai 插件 | 不碰 GeoPath3D |
| 新 GoalType / 新交互类型 / 新移动模式 | 双方协商 + GeoPath3D 发版 | 需要 `GoalResolver`/`InteractionPlanner`/`Capabilities` 扩展、协议版本说明、单元测试与实机证据；属于 API 变更，不走「扩展点」机制 |
| 新碰撞形状/方块语义 | GeoPath3D（适配器映射）+ mc-ai Bridge | 由 `WorldStateSource` 的形状与表面数据表达；未知形状必须 UNSUPPORTED，不静默放行 |
| 性能/内存预算 | 双方 | 引擎侧基准见 `docs/STAGE8-PERFORMANCE-BASELINE.md`；插件宿主进程内存计入总预算（见 mc-ai 内存计划） |

## 4. 兼容性承诺（供插件生态使用）

- 协议版本 1.0；API 变更遵循语义化版本：0.x 的次版本可新增向后兼容方法（default/重载/新类型），
  不删除、不改变已有方法语义；破坏性变更需升 major 并提前与 mc-ai 确认。
- 所有新增能力必须由 `Capabilities` 显式声明，并在 `docs/INTEGRATION_CONTRACT.md` §18 记录。
- 0.4.0 起（阶段 7）：新增 `io.geopath3d.api.extension.PlanningExtension` 扩展点与 `GeoPath3D`
  的 `withExtensions`/`extensions()` 重载/方法、`capabilities()` 合并扩展声明。
- 0.3.9 起（阶段 8 step 3b）只加了向后兼容的 default/重载方法（`SpatialIndex.forEachBox`、
  `EnvironmentMotionQuery` 的 double 坐标重载、`SupportModel.isSupported(profile,x,y,z)`、
  `SupportSurfaceIndex.anyMatch(double×6,…)`、`DynamicObstacle.boundsOverBox`、
  `CollisionDetector.tolerance()`、`WaitAction.validTicks/buildPrefix`），语义与协议不变。

## 5. 验证

- mc-ai pin `geopath3d-0.3.9.jar`（SHA-256 `6a878cd2…d8bd`），15 个 `geopath-*`/CI job 全绿
  （含 state/nav/blockchange/delta/place/program/container/entity/task-probe），行为与 0.3.8 一致。
- GeoPath3D 697/697 测试通过；新旧构建输出 1317 行逐位对拍一致；200 轮长稳 retained heap
  10.7 MB 稳定（`docs/STAGE8-PERFORMANCE-BASELINE.md` §7–§9）。
- 若后续插件需要新能力，按上表走「双方协商 + 发版」，不在引擎里埋插件钩子。
