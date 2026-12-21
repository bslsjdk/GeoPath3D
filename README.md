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

## 当前状态（第十阶段）

- 主类 90+ 个，测试 17 个，**153/153 测试通过**（javac + junit console 实测，低内存）。
- 已完成：math/geometry/collision(含 CCD)/configspace/spatial/environment/movement/
  validation/planning(DirectPath,A*,Dijkstra,Theta*,Lazy Theta*)/path/optimization/
  view/dynamic/api/debug 全部模块 + 第三阶段 SupportModel/PathReplanner。
- 阶段二、三、四基准已跑（云端 x86 + 手机 aarch64），详见 docs/BENCHMARK.md、docs/PHASE2-*.md、docs/PHASE3-*.md。
- Minecraft 最小适配原型已实现（核心之外的 adapter 包）。

## 文档

docs/ 下有 ARCHITECTURE / COORDINATE_SYSTEM / NUMERICAL_RULES / BEHAVIOR /
COLLISION_SEMANTICS / CONFIGURATION_SPACE / PLANNING_ALGORITHMS / MOVEMENT_MODEL /
VIEW_SYSTEM / API / BENCHMARK 及 debug schema；阶段二 PHASE2-*（8 份）、阶段三 PHASE3-*
（SUPPORT/REPLAN/PERFORMANCE/CONTINUOUS/DATASSTRUCTURES/REPORT）专题报告；阶段四 PHASE4-*（OPEN-INVARIANT/REPLAN-BOUNDARY/PERFORMANCE/SLOPE/MOTION/ROTATION-CCD/REPORT）；阶段五 PHASE5-*（SLOPE/TRAJECTORY/ROTATION-CCD/MINECRAFT/REPORT）；阶段六 PHASE6-*（ARCHITECTURE-AUDIT/STATE-SPACE/COST-MODEL/TRAJECTORY/ALGORITHMS/STABILITY/CORRECTNESS-REVIEW/REPORT）；阶段七 PHASE7-*（REPORT/ARCHITECTURE-AUDIT/STATE-DOMINANCE/DISCRETIZATION/ALGORITHM-COMPARISON/CORRECTNESS/PERFORMANCE）；阶段八 PHASE8-*（REPORT/SEARCH-LIFECYCLE/ANYTIME-DESIGN/ALGORITHM-COMPARISON/CORRECTNESS/PERFORMANCE/REUSE-IMPROVEMENT）；阶段九 PHASE9-*（REPORT/ARCHITECTURE-AUDIT/DYNAMIC-MODEL/CCD/TEMPORAL-PLANNING/TRAJECTORY-VALIDATION/CORRECTNESS/PERFORMANCE）；阶段十 PHASE10-*（REPORT/ARCHITECTURE-AUDIT/DYNAMIC-MOTION/PREDICTION-ERROR/CONTACT-SEMANTICS/TRAJECTORY-MODEL/INTEGRATION/CORRECTNESS/PERFORMANCE）。
