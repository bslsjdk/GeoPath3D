# 第八阶段：Anytime 规划框架设计

## 1. 设计决策：包装而非重写

任务书建议 `start/advance/currentBest/isFinished/cancel` 接口。实现为**同步单线程包装器**，
复用现有 GridSearchPlanner（不复制第二套搜索），新增 `planning/anytime/` 两个类：
- `AnytimePlanner(facade, request, budgetSchedule, listener)`：递增预算多次调用 GridSearchPlanner。
- `SolutionUpdate(path, cost, first, improved, originalResult)`：不可变更新快照。

理由（任务书允许质疑）：当前 GridSearchPlanner 一旦找到 bestGoal 就最优停止，PARTIAL 路径
常已最优；ARA* 需要节点重开 + 持久搜索上下文，而 SearchContext 明确 per-query 不可复用
（PHASE8-ALGORITHM-COMPARISON 有证据）。包装方案简单、正确、不引入第二维护负担。

## 2. 生命周期

start（构造）→ advance()×N（每轮用递增预算跑一次 GridSearchPlanner）→ currentBest()
→ isFinished() / cancel()。

- 每轮结果若 `solutionValidated()` 且代价 `< bestCost - EPS`（EPS=1e-9），才发布更新。
- 不退化：C_{i+1} < C_i - EPS，避免浮点噪声与重复发布。
- 回调收到不可变 SolutionUpdate，无法触碰内部 Node/OPEN/Path。
- 回调抛异常被捕获记录到 callbackErrors，不影响搜索（实测隔离）。
- cancel 后 isFinished=true，advance 返回 false，不发布新解。

## 3. 结果发布

首解事件/改善事件由 SolutionUpdate 的 first/improved 标志表达，不需要独立事件类。
没有异步/线程池——任务书明确"如果同步单线程更适合，可以先实现同步版本"。

## 4. 与 PARTIAL 的关系

Anytime 每轮可能得到 PARTIAL（预算耗尽但有验证路径）或 SUCCESS（最优停止）。
两者都携带已验证路径，都可作为当前最佳候选。PARTIAL 明确标记 optimalityProven=false；
Anytime 只按代价单调选择，不宣称最优。

## 5. 状态

- **已实现**：AnytimePlanner + SolutionUpdate + 5 测试（单调/不重复发布/取消/回调隔离/空结果）。
- **已验证**：100 组固定种子差分不退化、不返无效路径。
- **部分验证**：基准中改善次数为 0（当前架构 PARTIAL 已近最优，改善空间小）。
- **暂缓**：ARA* 真复用（前提不成立）、异步/事件系统（不需要）。
