# GeoPath3D

独立 Java 21 三维连续几何寻路与运动规划引擎。核心不依赖 Minecraft 或任何游戏 API。

## 设计原则

数学建模 → 几何计算 → 路径搜索 → 连续碰撞验证 → 轨迹优化 → 实际测试。
网格是搜索工具，不是世界几何；障碍物由真实几何描述；移动物体有尺寸；
规划器只找路径，Validator 独立证明，Optimizer 不改坏路径。

## 构建

```bash
./gradlew test   # JUnit 6.1.3
./gradlew build
```

手机/Termux 低内存环境可用 javac + junit-console 直接跑（见 docs/BENCHMARK.md），
避免 Gradle daemon 占满内存。

## 当前状态（commit 0f8a160）

- 主类 85 个，测试 13 个，**49/49 测试通过**（javac + junit console 实测）。
- 已完成：math/geometry/collision(含 CCD)/configspace/spatial/environment/movement/
  validation/planning(DirectPath,A*,Dijkstra,Theta*,Lazy Theta*)/path/optimization/
  view/dynamic/api/debug 全部模块。
- 尚未跑正式性能基准；详见 docs/BENCHMARK.md。
- Minecraft 最小适配原型尚未实现（核心之外）。

## 文档

docs/ 下有 ARCHITECTURE / COORDINATE_SYSTEM / NUMERICAL_RULES / BEHAVIOR /
COLLISION_SEMANTICS / CONFIGURATION_SPACE / PLANNING_ALGORITHMS / MOVEMENT_MODEL /
VIEW_SYSTEM / API / BENCHMARK 及 debug schema。
