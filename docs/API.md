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

## 线程安全

数学/几何对象不可变；EnvironmentSnapshot 不可变可并发读；SpatialIndex 快照级只读；
CollisionDetector 无共享可变状态；Planner 可重入；SearchContext 每查询独立；
CancellationToken 跨线程取消；DynamicWorld 原子发布快照。

## 包边界

只暴露稳定接口。内部搜索节点/数据结构不公开。不强制 JPMS module-info，用包可见性约束。
