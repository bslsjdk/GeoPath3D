# GeoPath3D 架构

## 1. 定位

独立 Java 21 三维连续几何寻路与运动规划引擎。核心不依赖任何游戏 API，不写死方块规则。
网格只是搜索结构，不是世界几何；障碍物由真实几何形状描述；移动物体有自己的尺寸；
规划器找路径，Validator 独立证明路径满足已实现的约束，Optimizer 在不破坏正确性的前提下改善路径。

## 2. 依赖 DAG（以源码 import 为准）

```
math
 └─ geometry
     └─ collision
         ├─ spatial
         └─ environment
             └─ configspace
movement ──> validation
movement + validation + environment + configspace ──> planning
planning ──> path
path + validation ──> optimization
path + collision + environment ──> view
environment ──> dynamic
planning + environment + validation ──> api
planning ──> debug
```

实际包依赖（`grep -h '^import io.geopath3d' src/main/java/**/*.java` 可复核）：

| 包 | 允许依赖 |
|---|---|
| `math` | 无项目内依赖 |
| `geometry` | math |
| `spatial` | geometry |
| `collision` | geometry, math |
| `environment` | collision, spatial, geometry, math |
| `configspace` | collision, geometry, math |
| `movement` | geometry, math |
| `validation` | collision, environment, movement, path, math |
| `planning` | collision, environment, movement, validation, path, math |
| `path` | movement, validation, math |
| `optimization` | path, validation, view, math |
| `view` | collision, environment, geometry, math（**不依赖 planning/optimization**）|
| `dynamic` | environment |
| `api` | 所有上层门面所需 |
| `debug` | math |

禁止的循环：environment↔configspace、planner↔validator、optimizer↔planner、view→planner。
当前源码中没有这些反向 import。

## 3. 各模块职责

- **math**：不可变 Vector2/Vector3/Vector3i/Matrix3/Matrix4/Quaternion/Transform3D/Angles/NumericTolerance/Vector3f。
- **geometry**：Shape3D 接口及 AABB/OBB/Sphere/Capsule/BoxShape/CompoundShape/ConvexPolygon/Triangle3D/Plane3D/Line/Ray/TransformedShape。
- **collision**：静态 CollisionDetector（AABB/AABB、Sphere/Sphere、Sphere/Box、OBB/OBB SAT、Compound 递归 + UNSUPPORTED）与 ContinuousCollisionDetector（swept slab、sphere 解析、sphere-box conservative advancement、OBB swept SAT）。
- **configspace**：Minkowski 和配置空间。AABB 精确；Sphere 用保守外近似并显式标记；禁止假自由空间。
- **spatial**：SpatialIndex 接口；BruteForceSpatialIndex（正确性基线）与 UniformGridSpatialIndex（大对象溢出表 + ID 去重，查询只多不少）。
- **environment**：不可变 EnvironmentSnapshot（revision/objects/spatialIndex/worldBounds）、CollisionObject、CollisionWorld（broad→narrow phase）。
- **movement**：MovementProfile（不可变约束）、MotionPrimitive、MotionType、NeighborGenerator/NeighborConsumer 解耦接口。
- **validation**：PathValidator（独立，绝不依赖 planner/optimizer）、MotionChecker/ProfileMotionChecker、ValidationResult/MoveCheck。
- **planning**：DirectPathPlanner、GridSearchPlanner（A*/Dijkstra/Theta*/Lazy Theta*）、GridSpec、SearchBudget、CancellationToken、SearchContext（每查询独立）、PathResult/Status。
- **path**：Path/PathSegment，保留真实起终点，带 validationStatus。
- **optimization**：PathOptimizer（冗余节点移除、可视段合并、可选视角成本），失败回退，绝不返回未验证路径。
- **view**：ViewDirection/CameraPose/FieldOfView/ViewFrustum/LineOfSight/ViewConstraint/ViewPlanner。相机位置与碰撞箱分离。
- **dynamic**：DynamicWorld，AtomicReference 发布不可变快照，revision 递增。
- **api**：GeoPath3D 门面 + PlannerRequest/Builder，统一错误语义。
- **debug**：JSON Lines 事件，无第三方 JSON 依赖，关闭时零分配。

## 4. 线程模型

- 数学/几何对象不可变。
- EnvironmentSnapshot 不可变，可并发读；SpatialIndex 快照级只读。
- Planner 可重入；SearchContext 每查询独立；禁止全局可变搜索状态。
- DynamicWorld 用 AtomicReference 原子发布，规划任务固定读取一个快照。
- CancellationToken 跨线程取消。

## 5. 已知偏差（相对任务书的刻意修正）

1. **right 向量方向**：任务书给的方向向量公式 yaw=0→+Z、yaw 增大朝 -X，右手系下 forward×worldUp = -X。测试按此修正；任务书若期望 +X 属笔误（与右手系不符）。
2. **CollisionDetector OBB/OBB 与 Compound 部分组合**：contact point 是支撑点中点近似，非精确接触流形；signedDistance 在无法精确给出时留空而不是伪造。
3. **Theta*/Lazy Theta***：实现了 any-angle 的 parent shortcut，但不是任意三维障碍环境的全局最优；不宣称全局最短。
4. **跳跃**：MovementProfile 有 jumpApproximationAllowed 标记，第一版只做几何近似，无重力/抛物线动力学。
5. **JUnit 6.1.3**：按任务书固定；Gradle 9.9.4 Wrapper 带 SHA-256 校验。本地编译测试用 javac + junit-console 低内存跑（≤512MB），避免 Gradle daemon 占满手机内存。
