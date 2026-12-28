# GeoPath3D 外部消费者示例（PlanningExtension）

这是一个独立于 GeoPath3D 源码树和测试类路径的第三方示例：只把发布的
`geopath3d-<version>.jar` 放在 classpath 上，用公开 API 实现并注册 `PlanningExtension`。

```bash
# 构建 jar（在仓库根目录）
./gradlew --no-daemon jar
# 编译并运行消费者（只依赖该 jar）
bash examples/extension-consumer/run.sh build/libs/geopath3d-*.jar
```

示例演示：

- 用 `GeoPath3D.withExtensions(...)` 注册扩展，`extensions()` 查询注册列表；
- 扩展接管 `GoalType.REGION` 的解析（`resolveGoal`）；
- 扩展声明并实现自定义 plan kind `EXAMPLE_SNEAK_ROUTE`（`planKinds()` + `plan(...)`），
  在 `plan(...)` 里用公开 API 生成并验证一个 `MovementMode.SNEAK` 动作路径；
- 声明 `MovementMode.SNEAK` / `ActionKind.WALK` 并反映到 `capabilities()`；
- 注册顺序回退、重复 id/空声明/错误解析类型/伪造路径重新验证、未支持 plan kind 的
  `UNSUPPORTED`、扩展生命周期与内置行为不受影响；
- 0.4.3 起还验证内置 `PlannerRequestBuilder.mode(...)`：WALK/SPRINT/SNEAK 经公开 facade 规划
  （动作携带对应 `mode`，SNEAK 用 1.5 高 profile），SWIM 被拒绝。

来源文件：[ExternalConsumerMain.java](src/com/example/geopath/consumer/ExternalConsumerMain.java)。
完整 API 说明见仓库 `docs/EXTERNAL-CONSUMER-GUIDE.md`，扩展接口规范见
`docs/STAGE7-EXTENSION-API.md`。
