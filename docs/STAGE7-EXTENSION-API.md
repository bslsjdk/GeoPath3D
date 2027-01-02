# 阶段 7 · GeoPath3D 可扩展规划能力接口（PlanningExtension）

日期：2026-12-28 · 对应制品：GeoPath3D 0.4.0（协议 1.0，向后兼容新增）· Agent A（GeoPath3D）

任务书阶段 7 规定：Agent B 完成 Java 插件运行时、安装、更新、权限和生命周期，**Agent A 只负责
提供 GeoPath3D 可扩展的规划能力接口，不参与修改 mc-ai 插件实现**。本文档定义这个扩展接口。

## 1. 接口

`io.geopath3d.api.extension.PlanningExtension`（新增，纯 Java，无 Minecraft 依赖）：

```java
public interface PlanningExtension {
    String id();                                                 // 唯一 id（非空）
    default String version() { return "1"; }                     // 信息性版本
    default Set<GoalType> goalTypes() { return Set.of(); }       // 可接管的 GoalType
    default Set<MovementMode> movementModes() { return Set.of(); } // 合并进能力表
    default Set<ActionKind> actionKinds() { return Set.of(); }   // 合并进能力表
    default Set<String> planKinds() { return Set.of(); }         // 合并进能力表
    default GoalResolution resolveGoal(GoalSpec spec, GoalContext ctx) { return null; }
}
```

注册方式（`GeoPath3D` 新增重载/工厂，旧构造与行为不变）：

```java
GeoPath3D api = GeoPath3D.withExtensions(extension1, extension2);
// 或 new GeoPath3D(ContactPolicy.ALLOW_TOUCHING, List.of(extension1));
List<PlanningExtension> registered = api.extensions();
Capabilities caps = api.capabilities();     // 合并了扩展声明的模式/动作/plan kind
GoalResolution r = api.resolveGoal(spec, ctx); // 走扩展 -> 内置解析器
```

## 2. 语义与契约

- **目标解析接管**：`resolveGoal(spec, ctx)` 先按注册顺序调用「声明了该 `GoalType`」的扩展；若扩展返回
  `null` 继续下一个；都不处理时走内置 `GoalResolver`。若内置结果为 `UNSUPPORTED`，再按顺序尝试
  剩余（未声明该类型）的扩展作为兜底。扩展返回的 `GoalResolution.type()` 必须与 spec 一致，否则
  抛 `IllegalArgumentException`（不静默采用错误类型的结果）。
- **能力表合并**：`capabilities()` 返回内置能力 ∪ 所有扩展声明的 `goalTypes/movementModes/
  actionKinds/planKinds`；`motionModel` 追加 `; extension <id>:<version>`。没有扩展时结果与旧版
  完全一致；一个实例的扩展不影响其他实例或静态默认能力。
- **校验**：扩展为 null、id 为 null/空白、id 重复、任何声明集合为 null 或含 null 元素，构造时抛
  `IllegalArgumentException`。
- **插件边界**：扩展由 mc-ai 适配模块（`mc-ai-geopath`）代表插件注册；插件本身不直接 `import
  io.geopath3d.*`。扩展必须是针对不可变 `GoalContext` 快照的纯函数，不得持有跨快照的可变状态。
- **能力诚实**：扩展只能声明它真正实现的能力；声明了不支持的模式/动作会被 `ProgramCompiler`、
  适配器当作可用，因此由扩展作者负责。内置 `SPRINT/SNEAK` 自 0.5.0 起已支持；`SWIM/CLIMB/FLY/LAVA` 与载具
  `boat/minecart/horse` 仍为 `UNSUPPORTED`（见 `CapabilityMatrix`/`docs/CAPABILITY-MATRIX.md`）；
  扩展声明的模式/动作会合并进 `capabilities()`，但**不会**自动进入内置 `CapabilityMatrix`，适配器不得把
  扩展声明当作引擎已验证能力（扩展作者需自证并说明）。

## 3. 测试

`src/test/java/io/geopath3d/api/PlanningExtensionTest.java`（5 项）：

- 声明 `REGION` 的扩展在内置解析器之前接管：`resolveGoal` 与 `planOutput(request, spec, ctx, id)`
  都使用扩展解析出的脚底位置并规划成功（`resolvedGoal` 等于扩展选择的位置）；
- 扩展返回 `null` 时回退内置 `GoalResolver`，结果与无扩展实例相等；
- 扩展声明的 `MovementMode.SNEAK`、`planKinds` 合并进 `capabilities()`，`motionModel` 带
  `extension <id>:<version>`，默认实例 `capabilities()` 不受影响；
- 非法扩展（null、空白 id、重复 id、null 声明集合、null 元素）在构造时被拒绝；
- 扩展返回错误 `GoalType` 的解析结果时抛 `IllegalArgumentException`。

## 4. 与 mc-ai 阶段 7 的关系

- mc-ai 插件系统（`docs/round1/PLUGIN_SYSTEM.md`、`STAGE7-PLUGIN-SYSTEM.md`）负责插件清单/权限/
  安装/隔离/宿主进程/MCP 工具面；GeoPath3D 只提供本扩展接口，不感知插件 id、权限或生命周期。
- 目前 mc-ai 没有插件需要接管目标解析；接口先备好，mc-ai 适配模块可按需注册扩展。协议 1.0，
  仅新增类型与 facade 重载，现有方法语义不变。
- 0.3.9 及以前的版本仍按固定能力表工作；升级到 0.4.0 后 `capabilities()` 默认结果不变。

## 5. 制品与验证记录

- 发布 **v0.4.0**（tag `v0.4.0`，commit `db49fe6`，release run `52269841653` success；同 commit 的
  build/benchmark/benchmark-stage8/benchmark-phase2 全绿）：
  - `geopath3d-0.4.0.jar` 786380 字节、392 classes、SHA-256
    `74a53849d9f800d2d47699862fe499d6bae8b474c77fedcf903f8facb7390e3e`
  - `geopath3d-0.4.0-sources.jar` 365086 字节、SHA-256
    `9b5a6a2b49d8ba29b9ca85cad2f4511a048cd9957807173e37eeb21f59c015b7`
  - manifest：`Implementation-Version: 0.4.0`、`GeoPath3D-Protocol-Version: 1.0`；`sha256sum -c` 通过
- 测试 704/704（新增 `PlanningExtensionTest` 5 项）；云基准 run `52269836499`（CPU Xeon 6975P-C）
  与 step 5 持平：空障碍 80.32 MB/5 次（16.06/次）、1 障碍 358.68 MB/5 次（71.74/次）、长稳 12 轮
  206.61 MB、retained heap 10.5–10.9 MB 无泄漏——facade/扩展新增未引入性能回退。

## 6. 0.4.2 外部可用性补全

- 新增 `PlanningExtension.plan(String planKind, PlannerRequest request)` 自定义计划钩子与 facade
  入口 `GeoPath3D.planOutput(planKind, request, ...)`、`planOutput(planKind, request, spec, ctx, ...)`
  （组合扩展目标解析）；facade 对扩展返回路径做 `VALID` 标记检查、快照 revision 检查与
  `request.validator()` 独立重验，伪造/碰撞/过期路径返回 `INTERNAL_ERROR`；未处理 kind 返回
  `UNSUPPORTED`。
- 修复 `resolveGoal(null, ctx)`：先抛 `IllegalArgumentException`，不再把 null 传给扩展。
- 外部消费者工程 `examples/extension-consumer/` + CI `external-consumer.yml`（只用发布 jar 编译运行，
  `jdeps` 校验无外部依赖）；第三方开发者指南 `docs/EXTERNAL-CONSUMER-GUIDE.md`。
- 报告：714/714 测试；云基准 `benchmark-stage8` run `52280647140`（commit `b3bedff`，0.4.2）分配/
  长稳与基线持平（详见 `docs/STAGE8-PERFORMANCE-BASELINE.md` §13）。
- 制品 v0.4.2：tag `v0.4.2`（commit `37a87c0`），release run `52281279857` success；
  `geopath3d-0.4.2.jar` 790974 字节 / 392 classes / SHA-256
  `7025995434a867a067642f23b2d7de4919e7c31dd57e13de06637daac9ede1ec`；
  `geopath3d-0.4.2-sources.jar` SHA-256
  `09222b657d34bcd3886c2348d6f751e4347504fe45453064540012d67eb423e0`；
  manifest `Implementation-Version: 0.4.2` / 协议 1.0，`sha256sum -c` 通过；用发布 jar 单独跑
  `examples/extension-consumer` 26 项检查通过。
