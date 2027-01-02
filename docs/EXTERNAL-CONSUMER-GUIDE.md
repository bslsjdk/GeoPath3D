# 第三方开发者指南：使用 GeoPath3D PlanningExtension

日期：2027-01-02 · 当前发布：GeoPath3D **0.6.0**（协议 1.0；本文最初写于 0.4.2，已按 v0.6.0 更新）· 外部消费者示例：`examples/extension-consumer/`

本指南给 GeoPath3D 源码树之外的第三方项目使用：只依赖发布 jar，不依赖内部实现类或测试类路径。
可运行示例见 [ExternalConsumerMain.java](../examples/extension-consumer/src/com/example/geopath/consumer/ExternalConsumerMain.java)，
CI 由 `.github/workflows/external-consumer.yml` 用发布 jar 单独编译并运行（不加入 GeoPath3D 的
源码/测试 classpath）。

## 1. 依赖与导入范围

- Java 21 纯 Java 库，`geopath3d-<version>.jar` 无 Minecraft / Fabric / 模组加载器依赖
  （`jdeps -s` 只显示 JDK 模块；`run.sh` 会检查）。协议 1.0。
- 消费者只用公开 API 包：
  - 扩展接口：`io.geopath3d.api.extension.PlanningExtension`
  - facade 与能力/结果：`io.geopath3d.api.*`、`io.geopath3d.api.goal.*`
  - 世界/几何/移动模型：`io.geopath3d.environment.*`、`io.geopath3d.geometry.*`、
    `io.geopath3d.math.*`、`io.geopath3d.movement.*`、`io.geopath3d.runtime.{MinecraftPlayerProfiles,PlayerState}`
  - 动作与路径：`io.geopath3d.action.{Action,ActionKind,ActionGenerator,ActionTrajectory,MotionParameters,...}`、
    `io.geopath3d.path.{Path,PathSegment}`、`io.geopath3d.planning.{PathResult,PathStatus,GridSpec,SearchAlgorithm,SearchStatistics}`、
    `io.geopath3d.validation.{PathValidator,ValidationResult}`、`io.geopath3d.collision.ContactPolicy`
- 不需要也不允许访问 package-private 类；`run.sh` 另用导入白名单检查消费者源码。

## 2. 最小示例（目标解析 + 自定义 plan kind）

```java
public final class RegionPickExtension implements PlanningExtension {
    @Override public String id() { return "com.example.region-pick"; }
    @Override public String version() { return "1.0.0"; }
    @Override public Set<GoalType> goalTypes() { return Set.of(GoalType.REGION); }
    @Override public Set<MovementMode> movementModes() { return Set.of(MovementMode.SNEAK); }
    @Override public Set<ActionKind> actionKinds() { return Set.of(ActionKind.WALK); }
    @Override public Set<String> planKinds() { return Set.of("EXAMPLE_SNEAK_ROUTE"); }

    @Override public GoalResolution resolveGoal(GoalSpec spec, GoalContext ctx) {
        return new GoalResolution(GoalResolution.Status.RESOLVED, spec.type(),
                List.of(new ResolvedGoal(new Vector3(2.5, 0, 0.5), Float.NaN, Float.NaN, 0.1, 0.05)),
                Set.of(MovementMode.WALK), List.of("picked by extension"));
    }

    @Override public PathResult plan(String planKind, PlannerRequest request) {
        if (!"EXAMPLE_SNEAK_ROUTE".equals(planKind)) return null;
        // 用公开 API 生成 SNEAK 动作并验证路径，返回 PathResult.success(validatedPath, ...)
        // 完整实现见 examples/extension-consumer/.../ExternalConsumerMain.java
        return null;
    }
}

GeoPath3D api = GeoPath3D.withExtensions(new RegionPickExtension());
GoalResolution r = api.resolveGoal(new GoalSpec.RegionGoal(region), ctx);
PlanOutput out = api.planOutput("EXAMPLE_SNEAK_ROUTE", request, goalSpec, goalCtx, requestId, regionVersion, timedPath, validUntilTick);
```

## 3. 生命周期与注册语义

- 扩展开关即注册生命周期：构造 `GeoPath3D` 时给出不可变列表（`withExtensions(ext...)` 或
  `new GeoPath3D(policy, List<PlanningExtension>)`），实例生命周期属于调用方；`extensions()` 返回
  注册顺序列表。没有全局注册表，不会影响其他 `GeoPath3D` 实例或静态默认能力表。
- 卸载/替换 = 用新的扩展列表构造新的 `GeoPath3D`；实例不可变、可复用、可并发查询（扩展必须对
  不可变 `GoalContext`/`PlannerRequest` 快照保持纯函数/线程安全，不得保存跨请求可变状态）。
- 校验（构造时抛 `IllegalArgumentException`）：扩展为 null、`id()` 为 null/空白、id 重复、
  `goalTypes()/movementModes()/actionKinds()/planKinds()` 为 null 或含 null 元素。
- `GeoPath3D.withExtensions(null)` 抛 IAE；空数组等价于无扩展。

## 4. 行为契约

| 能力声明 | 行为 |
|---|---|
| `goalTypes()` + `resolveGoal(spec, ctx)` | 声明了 spec 类型的扩展按注册顺序先于内置 `GoalResolver` 调用；返回 null 继续下一个；都未处理时走内置；内置结果为 `UNSUPPORTED` 时再按顺序尝试剩余未声明该类型的扩展兜底。非 null 结果的 `type()` 必须与 spec 类型一致，否则 `IllegalArgumentException`。 |
| `planKinds()` + `plan(planKind, request)` | `GeoPath3D.planOutput(planKind, ...)` 按注册顺序调用声明该 kind 的扩展；返回 null 继续下一个；无人处理返回 `PlanStatus.UNSUPPORTED`（诊断说明是未知 kind 还是已声明但未处理）。成功结果必须带非 null 且 `ValidationStatus.VALID` 的路径、`environmentRevision` 等于请求快照 revision，并通过 facade 用 `request.validator()` 的独立重验；否则返回 `PlanStatus.INTERNAL_ERROR`（不返回可执行路径）。 |
| 能力矩阵（0.6.0+） | `GeoPath3D.capabilityMatrix()` 返回不可变 `CapabilityMatrix`（`CapabilityEntry{id,status,reason}`，`CapabilityStatus=SUPPORTED|UNVERIFIED|UNSUPPORTED`）；内置矩阵 17 条（10 SUPPORTED/0 UNVERIFIED/7 UNSUPPORTED），`movement.swim/climb/fly/lava`、`vehicle.boat/minecart/horse` 为 UNSUPPORTED+reason；未知 id 为 `Optional.empty()`。`STEP_UP/STEP_DOWN/JUMP/FALL/WAIT/STOP/LOOK_AT` 是 `capabilities().supportsMovementMode()` 的动作/执行原语，**不是** `PlannerRequestBuilder.mode` 的请求模式（request mode 仅 WALK/SPRINT/SNEAK，其余 build 抛 IAE）。扩展声明的 `movementModes()` 合并进 `capabilities()`，但不自动进入内置 `CapabilityMatrix`。 |
| `movementModes()` / `actionKinds()` | 合并进 `capabilities()`。`ActionKind`/`GoalType`/`MovementMode` 是引擎的闭合枚举，扩展只能声明已存在的枚举值（不能创造新枚举值）；声明即承诺扩展/适配器实际提供该能力（例如通过 `plan` 返回带 `mode` 的动作）。 |
| `capabilities()` | 内置能力 ∪ 扩展声明；`motionModel` 追加 `; extension <id>:<version>`；无扩展时与旧版逐字段相等。 |
| 错误 | 扩展抛出的运行时异常原样传播给调用方（不吞掉）；`resolveGoal(spec/ctx 为 null)` 直接 IAE，不调用扩展；计划结果校验失败按上表转 `INTERNAL_ERROR`。 |
| 组合 | `planOutput(planKind, request, spec, ctx, ...)` 先走扩展感知的目标解析，再用解析出的脚底位置替换请求目标并执行扩展 plan；ctx 与 request 快照 revision 不一致返回 `PlanStatus.STALE`，目标解析失败按既有状态映射返回。 |

## 5. 验证记录

- 外部消费者示例（`examples/extension-consumer/`）**38 项检查**通过（本地用发布 jar
  `geopath3d-0.6.0.jar` 实跑；CI `external-consumer` 对当前 build jar 运行同一脚本）：原 32 项覆盖注册/能力合并、
  REGION 接管、自定义 plan kind 走 SNEAK 动作并得到 `SUCCESS` + `resolvedGoal`、声明回退、未知 kind
  `UNSUPPORTED`、null/重复/错误类型 IAE、伪造路径被独立重验拒绝、生命周期隔离、内置行为不变、
  `PlannerRequestBuilder.mode` 拒绝 SWIM；新增 6 项覆盖 v0.6.0 能力矩阵（17 条/10+0+7、SWIM/CLIMB+载具
  UNSUPPORTED+reason、request-mode 仅 3 值、原语非请求模式、未知 id 空、自定义 UNVERIFIED 区分）。
- GeoPath3D 全量测试 **742/742** 通过（138 test classes，0 fail/error/skip；含 v0.6.0 `CapabilityMatrixTest` 4 项、
  P1 ineligible 安全回归 5 项）；Stage 9 审计记录见 `docs/STAGE9-AUDIT.md`。
- 核心无外部依赖：`jdeps -s` 只列出 `java.base`/`java.management`/`jdk.management`。
- 性能：云基准 `benchmark-stage8` 对比 step 5（分配/长稳/retained heap 与基线持平，详见
  `docs/STAGE8-PERFORMANCE-BASELINE.md` §13）。
- 发布（历史）：v0.4.2（tag `v0.4.2`，release run `52281279857` success）与 v0.4.3（tag `v0.4.3`，
  release run `52283388485` success）；当前 **v0.6.0**：tag `v0.6.0` → `bb6a740b`，release run
  `53202312412` success，jar `geopath3d-0.6.0.jar` 798932 B SHA-256
  `138f35fae5b0daaa52e5ff39a8f2aa417c567a3293caa9ca2ce181fcd5e9e805`；已用该发布 jar 独立跑通 38 项检查。
