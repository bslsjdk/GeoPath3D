# 第六阶段：性能与正确性审查

## 1. 不变量与边界测试

| 审查点 | 结论 | 证据 |
|---|---|---|
| 状态合并丢失必要信息 | 现有几何A*按cell合并，在地面固定朝向平移下成立；速度/朝向变化时丢失(同位置不同速度反例) | PHASE6-STATE-SPACE.md S2 实跑 |
| 剪枝错误删除最优解 | 原A* closed惰性删除正确；TimeAwarePlanner用g改善+版本entry，最优停止有证明 | Phase4/6 测试 |
| 离散化丢失可行路径 | 窄通道 res=0.2 成功、0.25/0.5 失败（已知限制，PHASE3） | 已记录 |
| 启发式高估 | 几何A*欧氏可采纳；TimeAware h=dist/vmax 已证明可采纳 | PHASE6-ALGORITHMS.md §2 |
| 浮点破坏状态比较 | 45°斜面 1ULP bug 已修(加容差)；OPEN比较用不可变entry | Phase4/5 回归 |
| 搜索终止条件 | TimeAware 初版缺最优停止→exp撞20000，已修为exp=1 | reports/benchmark/phase6 |
| 轨迹绕过碰撞验证 | TrajectoryGenerator 生成后必复验PathValidator，失败回退 | TrajectoryTest 穿墙回退 |
| 动态快照一致性 | PathValidator/PathReplanner 按revision；MotionStateMachine.surfaces(null)绕过快照 | PHASE6-STABILITY.md T6 |

## 2. 发现并修复的问题

- **TimeAware 缺最优停止**：open 场景扩展 20000 次（预算上限），加 `peek.f >= bestGoalTime` 判据后 exp=1，路径不变。P0 效率 bug。
- blocked 场景返回"候选验证失败"而非干净 NO_PATH：原型明确拒绝失败，不静默放行，标记为实现限制（未虚构成功）。

## 3. 性能数据固定条件

场景见 reports/benchmark/phase6/comparison.txt：20×20，res=1.0，VelocityProfile.defaults()，
seed 20261221，堆 512MB，5 次取均值。几何A* vs 时间感知同场景对照，未跨场景比较。
未采集 P50/P95/内存全量（本阶段聚焦正确性，标未验证）。

## 4. 结论

新原型在简单场景不优于几何A*（结果一致），按任务书保留现有A*为默认。
原型的价值是建立可验证框架与启发式证明，不是替换成熟代码。
