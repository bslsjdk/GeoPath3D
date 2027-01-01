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

## 当前状态（联合集成）

- 核心为纯 Java 21，`src/main/java` 无任何 Minecraft / Fabric / Mojang 引用；根 `settings.gradle`
  只包含核心工程，`./gradlew build` 只编译/测试核心。
- 已完成：math/geometry/collision(含 CCD)/configspace/spatial/environment/movement/
  validation/planning(DirectPath,A*,Dijkstra,Theta*,Lazy Theta*)/path/optimization/
  view/dynamic/api/debug/runtime/action/replan/support 等模块；核心测试与基准记录见 docs/。
- **已移除**原仓库内的 `mc-adapter/` 与 `fabric-adapter/` 两个含 Minecraft/Fabric 依赖的独立
  子工程及对应 CI workflow；完整快照归档在分支 `archive/mc-fabric-adapters-20261227`。
  审计记录见 `docs/ADAPTER_AUDIT.md`。
- **v0.6.0 已发布**（tag `v0.6.0` → `bb6a740b`，release run `53202312412` success；jar 798932 B SHA-256 `138f35fa…e805`；详见 `docs/RELEASE-0.6.0.md`）。
- 0.6.0 新增显式能力矩阵 `CapabilityMatrix`/`CapabilityEntry`/`CapabilityStatus`（`GeoPath3D.capabilityMatrix()`）：
  区分 supported / unverified / unsupported，并列出 `movement.swim/climb/fly/lava` 与 `vehicle.boat/minecart/horse`
  的 UNSUPPORTED 原因；`Capabilities.supportsRequestMode()` 明确 WALK/SPRINT/SNEAK 才是 `PlannerRequestBuilder.mode`
  的请求模式，STEP_UP/JUMP/FALL/WAIT/STOP/LOOK_AT 等是 action/执行原语。详见 `docs/CAPABILITY-MATRIX.md`。
- 与 mc-ai 的标准化接口契约见 `docs/INTEGRATION_CONTRACT.md`（v1.0 rev3，已与 mc-ai 互审）。
  mc-ai 直接依赖 GeoPath3D 发布的固定版本 jar，GeoPath3D 不反向依赖 mc-ai 或游戏代码。
- 0.2.0 已实现契约 §11/§12/§13：`Capabilities`、`GoalSpec`/`GoalResolver`（10 种精确目标）、
  `PlanOutput`；0.3.0 补齐 `PlanOutput` 的 `timedPath`/`regionVersion`/`validUntilTick` 映射，并实现
  §15 `ProgramCompiler`/`ConditionEvaluator` 与 §16 `InteractionPlanner`；详见
  `docs/STAGE5-ENGINE-APIS.md` 与 `docs/STAGE6-PROGRAM-INTERACTION.md`；mc-ai 适配器接入步骤见
  `docs/ADAPTER_GUIDE.md`。
- Minecraft 相关的方块/碰撞/玩家/实体采集与输入执行全部由 mc-ai 侧适配层实现。

## 文档

docs/ 下有 ARCHITECTURE / COORDINATE_SYSTEM / NUMERICAL_RULES / BEHAVIOR /
COLLISION_SEMANTICS / CONFIGURATION_SPACE / PLANNING_ALGORITHMS / MOVEMENT_MODEL /
VIEW_SYSTEM / API / BENCHMARK 及 debug schema；阶段二 PHASE2-*（8 份）、阶段三 PHASE3-*
（SUPPORT/REPLAN/PERFORMANCE/CONTINUOUS/DATASSTRUCTURES/REPORT）专题报告；阶段四 PHASE4-*（OPEN-INVARIANT/REPLAN-BOUNDARY/PERFORMANCE/SLOPE/MOTION/ROTATION-CCD/REPORT）；阶段五 PHASE5-*（SLOPE/TRAJECTORY/ROTATION-CCD/MINECRAFT/REPORT）；阶段六 PHASE6-*（ARCHITECTURE-AUDIT/STATE-SPACE/COST-MODEL/TRAJECTORY/ALGORITHMS/STABILITY/CORRECTNESS-REVIEW/REPORT）；阶段七 PHASE7-*（REPORT/ARCHITECTURE-AUDIT/STATE-DOMINANCE/DISCRETIZATION/ALGORITHM-COMPARISON/CORRECTNESS/PERFORMANCE）；阶段八 PHASE8-*（REPORT/SEARCH-LIFECYCLE/ANYTIME-DESIGN/ALGORITHM-COMPARISON/CORRECTNESS/PERFORMANCE/REUSE-IMPROVEMENT）；阶段九 PHASE9-*（REPORT/ARCHITECTURE-AUDIT/DYNAMIC-MODEL/CCD/TEMPORAL-PLANNING/TRAJECTORY-VALIDATION/CORRECTNESS/PERFORMANCE）；阶段十 PHASE10-*（REPORT/ARCHITECTURE-AUDIT/DYNAMIC-MOTION/PREDICTION-ERROR/CONTACT-SEMANTICS/TRAJECTORY-MODEL/INTEGRATION/CORRECTNESS/PERFORMANCE）；阶段十一 PHASE11-*（REPORT/ARCHITECTURE-AUDIT/TRAJECTORY-MODEL/TRAJECTORY-GENERATION/KINEMATIC-CCD/TIME-WINDOW/CLEARANCE/INTEGRATION/CORRECTNESS/PERFORMANCE）；阶段十二 PHASE12-*（REPORT/ARCHITECTURE-AUDIT/DYNAMIC-BROADPHASE/STATIC-CURVE/CONTINUITY-CONTRACT/INDEPENDENT-REFERENCE/CORRECTNESS/PERFORMANCE）；阶段十三 PHASE13-*（REPORT/CALL-CHAIN/INDEPENDENT-REFERENCE/QUARTIC-AUDIT/CORRECTNESS/PERFORMANCE）；阶段十四 PHASE14-*（REPORT/START-CONTACT/NUMERIC-CONTRACT/INDEPENDENT-REFERENCE）；阶段十五 PHASE15-*（REPORT/NUMERIC-CONTRACT/INDEPENDENT-REFERENCE）；阶段十六 PHASE16-*（REPORT）；阶段十七 PHASE17-*（REPORT）。
