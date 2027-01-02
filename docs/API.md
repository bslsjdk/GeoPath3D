# 公共 API

## 入口

```java
GeoPath3D api = new GeoPath3D(ContactPolicy.ALLOW_TOUCHING);

PlannerRequest req = api.request()
    .start(new Vector3(0, 0, 0))
    .goal(new Vector3(10, 0, 5))
    .profile(movementProfile)
    .environment(environmentSnapshot)
    .grid(GridSpec.uniform(Vector3.ZERO, 0.5, snapshot.worldBounds()))
    .algorithm(SearchAlgorithm.ASTAR)
    .budget(SearchBudget.unlimited())
    // optional PHASE-41: MovementMode.WALK (default) / SPRINT / SNEAK
    .mode(MovementMode.WALK)
    .build();

PathResult result = api.plan(req);
if (result.status() == PathStatus.SUCCESS) {
    Path path = result.path(); // validationStatus == VALID
}
```

`api.direct(req)` 只做直线快速检查；`api.validate(path, snapshot)` 独立重验（revision 不匹配直接 false）。

## 状态语义

| 状态 | 含义 |
|---|---|
| SUCCESS | 路径完整且通过 Validator |
| NO_PATH | 指定空间/预算下无路径 |
| START_BLOCKED | 起点 agent 已与障碍冲突 |
| GOAL_BLOCKED | 目标不可达或被占据 |
| INVALID_INPUT | 请求参数/组合非法 |
| CANCELLED | 任务被取消 |
| BUDGET_EXCEEDED | 资源预算耗尽 |
| INTERNAL_ERROR | 程序错误（不用 NO_PATH 掩盖）|

partialPath 只是搜索副产物，绝不默认当作已验证可执行路径。

## 能力矩阵与请求模式（0.6.0+）

```java
GeoPath3D api = new GeoPath3D();
CapabilityMatrix m = api.capabilityMatrix();       // 不可变，按 id 排序；内置矩阵 17 条
m.status("movement.swim");                         // Optional<CapabilityStatus> = UNSUPPORTED
m.unsupported();                                   // 带非空 reason 的 UNSUPPORTED 项（含 vehicle.boat/minecart/horse）
m.requestModeSupported(MovementMode.STEP_UP);      // false（action/执行原语，不是请求模式）
api.capabilities().supportsRequestMode(MovementMode.SNEAK); // true
api.capabilities().supportsMovementMode(MovementMode.STEP_UP); // true（原语）
```

- `CapabilityStatus = SUPPORTED | UNVERIFIED | UNSUPPORTED`；`CapabilityEntry{id,status,reason}`。
  内置矩阵不声明 `UNVERIFIED`；SWIM/CLIMB/FLY/LAVA、载具 boat/minecart/horse 均为 `UNSUPPORTED` 且 reason 非空；
  未知 capability id 返回 `Optional.empty()`，不能当作 supported。
- **请求模式只允许 `WALK/SPRINT/SNEAK`**（`PlannerRequestBuilder.mode` 只接受这三个；其他值 build 时抛
  `IllegalArgumentException: unsupported request movement mode`，不会静默降级为 WALK）。
- `Capabilities.supportsMovementMode` 仍包含动作/执行原语 `STEP_UP/STEP_DOWN/JUMP/FALL/WAIT/STOP/LOOK_AT`；
  这些不是请求模式。扩展声明的 `movementModes()` 会合并进 `capabilities()`，但**不会**自动进入内置
  `CapabilityMatrix.engine()`，扩展需自证并单独说明。完整矩阵/证据/限制见 `docs/CAPABILITY-MATRIX.md`。

## 线程安全

数学/几何对象不可变；EnvironmentSnapshot 不可变可并发读；SpatialIndex 快照级只读；
CollisionDetector 无共享可变状态；Planner 可重入；SearchContext 每查询独立；
CancellationToken 跨线程取消；DynamicWorld 原子发布快照。

## 包边界

只暴露稳定接口。内部搜索节点/数据结构不公开。不强制 JPMS module-info，用包可见性约束。

## 扩展接口（PlanningExtension，0.4.0+ / plan hook 0.4.2+）

第三方可以通过 `PlanningExtension` 扩展规划能力，无需修改引擎：

```java
GeoPath3D api = GeoPath3D.withExtensions(new MyExtension());
```

- `goalTypes()` + `resolveGoal(spec, ctx)`：接管声明的 `GoalType` 解析（先于内置 `GoalResolver`）。
- `planKinds()` + `plan(planKind, request)`：提供自定义计划类型，通过
  `api.planOutput(planKind, request, requestId, regionVersion, timedPath, validUntilTick)` 或
  组合目标解析的 `api.planOutput(planKind, request, spec, ctx, ...)` 调用；返回的 path 会被
  facade 独立重验，未验证/过期/碰撞路径返回 `INTERNAL_ERROR`，未处理的 kind 返回 `UNSUPPORTED`。
- `movementModes()/actionKinds()`：合并到 `capabilities()`（枚举是闭合集合，不能新增枚举值）。
- 构造时校验 null/空白/重复 id、null 声明/元素；`extensions()` 查看注册列表，无全局注册表。
- 完整第三方指南与可运行示例：`docs/EXTERNAL-CONSUMER-GUIDE.md`、`examples/extension-consumer/`。
