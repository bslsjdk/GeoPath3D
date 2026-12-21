# 第八阶段：正确性验证

## 1. 结果生命周期测试（已验证）

`SearchLifecycleTest` 6 个：
- 首解后预算耗尽 → PARTIAL（路径 VALID、solutionValidated=true、searchCompleted=false、
  optimalityProven=false、terminationReason 非空、统计保留）。
- 完整预算 → SUCCESS（searchCompleted+optimalityProven=true）。
- 无首解预算耗尽 → BUDGET_EXCEEDED、path=null。
- 开始前取消 → CANCELLED、path=null。
- PARTIAL 工厂拒绝未验证路径（IllegalArgumentException）。
- ALREADY_VALID 路径 revision 同步（bug 修复）。

## 2. 修复的两个真 bug

- **abort 丢 bestGoal**：基线 abort() 忽略 bestGoal 直接返回 failure；现重建+PathValidator
  验证，通过返回 PARTIAL。实测 colBudget=2880（首解 277 展开后预算耗尽）→ PARTIAL，
  2881 → SUCCESS。
- **goalNode 死代码**：`new Node(goal,null)` 从未入 OPEN/被邻居引用，`if(current==goalNode)break`
  不可达。已删除，保留 on-the-fly goal 边语义。
- **附带**：PathReplanner ALREADY_VALID 返回路径 revision 未同步（旧戳导致默认 validate 失败），
  已修 `withEnvironmentRevision`。

## 3. 路径不退化（已验证）

`AnytimePlannerTest` + `AnytimeDifferentialTest`：C_{i+1} < C_i - 1e-9；相同代价不重复发布
（测试：4 轮同预算只发布 1 次）；取消后不再改善；回调异常隔离。

## 4. 100 组固定种子差分（已验证）

`AnytimeDifferentialTest` 2 个测试×100 场景（seed 20261221/20261222）：
- Anytime 代价单调不退化、best 路径 VALID、代价与最后发布一致。
- 状态与字段一致：有 path 必 solutionValidated；PARTIAL 必不 completed/不 proven；
  SUCCESS 必 completed+proven；失败状态必无 path。
全绿。

## 5. A* 对照 Dijkstra（已验证）

第七阶段 100 组差分在本阶段仍绿（A*=Dijkstra 可达性/代价一致），普通 A* 正确性保持。

## 6. 未验证 / 暂缓

- PARTIAL 在扩展预算下窗口窄（首解与最优停止几乎同时），用碰撞预算构造可测窗口。
- ARA* 节点重开/多轮复用未实现（前提不成立）。
- 异步/并发取消/回调并发未实现（同步模型，任务书允许不引入）。
