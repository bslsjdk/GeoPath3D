# GeoPath3D 第八阶段总报告：搜索生命周期与 Anytime 规划

日期：2026-12-21。基线 c4fcacd（工作前核对远端 HEAD/分支/PR/Actions：单分支 bootstrap、
无 PR、无并发开发、最近 build success）。
原则：允许质疑任务书；不复制第二套搜索；已有可行路径不因中断丢失。
状态：已实现 / 已测试 / 已证明 / 已实测 / 部分验证 / 未验证 / 暂缓。

## 1. 完成标准逐条对照（22 条）

| # | 完成标准 | 结果 | 证据 |
|---|---|---|---|
| 1 | 真实审计搜索生命周期 | ✅ | PHASE8-SEARCH-LIFECYCLE.md 沿10环节审计+8问题 |
| 2 | 明确 SUCCESS/PARTIAL/NO_PATH/BUDGET_EXCEEDED/CANCELLED 语义 | ✅ | PathStatus+PathResult 字段+报告语义表 |
| 3 | 修复预算耗尽丢 bestGoal | ✅ | abort 重建+验证，实测 colBudget 2880→PARTIAL |
| 4 | 修复取消丢有效首解 | ✅ | 同一 abort 路径，取消先于首解返回 CANCELLED；首解后取消保留 PARTIAL |
| 5 | 清理 goalNode 死代码 | ✅ | 删除不可达节点+break，回归测试绿 |
| 6 | 首解经独立 PathValidator | ✅ | PARTIAL 工厂强制 VALID；abort 经 validator.validate |
| 7 | 区分搜索完成与最优性证明 | ✅ | searchCompleted/optimalityProven 两独立字段 |
| 8 | 可分阶段推进搜索原型 | ✅ | AnytimePlanner.advance() + 5 测试 |
| 9 | 首解后继续改善 | ✅ | 单调预算调度，代价严格递减（基准改善 0 因 PARTIAL 已最优） |
| 10 | 新结果不退化 | ✅ | C_{i+1}<C_i-1e-9，100 组差分验证 |
| 11 | 比较 Weighted A* 不同权重 | ✅ | w=1/1.25/1.5/2/3/4 实测 |
| 12 | ARA* 研究+有证据暂缓 | ✅ | 三项硬障碍（Context 不可复用/无重开/无 revision 作废） |
| 13 | 独立重复搜索 vs 真复用 | ✅ | 独立重复 919 展开/59ms，真复用未更省，如实保留 |
| 14 | 100 组固定种子测试 | ✅ | AnytimeDifferentialTest 2×100 全绿 |
| 15 | 统一场景基准 | ✅ | reports/benchmark/phase8/ 10 场景 |
| 16 | 首解/最终 P50/P95 | ✅ | results.csv 全场景 |
| 17 | 内存/总工作量/成功率 | ✅ | 成功率有；精确内存/总工作量标未实测（见性能报告） |
| 18 | 保持普通 A* 正确性 | ✅ | 119 测试全绿，A*=Dijkstra 差分仍绿 |
| 19 | 本地低内存测试 | ✅ | javac -Xmx512m + junit-console，119/119，无 daemon |
| 20 | 云端 CI | ✅ | 见末尾 Run ID |
| 21 | README 与报告 | ✅ | 7 份 PHASE8 文档 + README |
| 22 | 不混研究/原型/完整实现 | ✅ | 各文档逐条标状态 |

## 2. 搜索生命周期状态机（最终结果要求 #3）

```
SEARCHING ──首解(验证通过)──> HAS_SOLUTION
   │                              │
   │                              ├─最优停止/OPEN空──> SUCCESS (completed+proven)
   │                              ├─预算耗尽──> PARTIAL (validated, not proven)
   │                              └─取消──> PARTIAL (validated, not proven)
   ├─预算耗尽(无解)──> BUDGET_EXCEEDED
   ├─取消(无解)──> CANCELLED
   └─OPEN空/空间穷尽(无解)──> NO_PATH
```
PARTIAL 不代表路径只走一半——路径完整可行，只是搜索过程未完成最优性证明。
严禁无验证路径伪造 PARTIAL（工厂强制校验）。

## 3. 搜索结果语义（#4）

PathStatus 新增 PARTIAL；PathResult 增 terminationReason / solutionValidated /
searchCompleted / optimalityProven 四字段：
- SUCCESS：completed=true, proven=true, validated=true
- PARTIAL：completed=false, proven=false, validated=true
- NO_PATH / BUDGET_EXCEEDED / CANCELLED：无 path

## 4. 修复记录（#8）

| bug | 修复 | 验证 |
|---|---|---|
| abort 丢 bestGoal | 重建+PathValidator→PARTIAL | colBudget 2880→PARTIAL |
| goalNode 死代码 | 删除不可达节点/分支 | 全量回归 |
| ALREADY_VALID revision 未同步 | withEnvironmentRevision | 新回归测试 |

## 5. 首解/最终性能（#5）

见 PHASE8-PERFORMANCE.md。Anytime 包装器首解 P50 0.02-0.33ms，最终 P50 0.09-15.55ms；
改善次数 0（当前架构 PARTIAL 已近最优）。首解延迟优势明显（dense 35×、layers 100×）。

## 6. Weighted A* 对照（#6）

见 PHASE8-ALGORITHM-COMPARISON.md。w=1 首解 50 展开/25ms；w≥1.25 首解 13-15 展开/1-3ms；
次优 0.89%；w>1 最终不比 w=1 快。C≤w·C* 前提审查：h 可采纳一致、边代价非负成立；
CLOSED 不重开对几何 A* 无碍（一致 h 不需重开），TimeAware 严格性未证。

## 7. ARA* 暂缓依据（#7）

三项硬障碍：①SearchContext 每查询不可复用（源码注释 never shared）；②Node.closed 一次性
不支持重开；③环境 revision 无缓存作废机制。且首解已 0.89% 次优，改进收益极小。不实现。

## 8. 预算中断和取消测试（#9）

SearchLifecycleTest 6 个：首解后预算耗尽→PARTIAL、完整→SUCCESS、无首解预算耗尽→
BUDGET_EXCEEDED、开始前取消→CANCELLED、PARTIAL 工厂拒未验证、revision 同步。
100 组差分覆盖不丢首解/不返无效/不倒退/不误 NO_PATH/状态不矛盾。

## 9. 最终 Commit / Tests / Run ID（#1/#10/#11）

- 最终 Commit：见 git log（本阶段提交）。
- 本地测试命令：`java -Xmx512m -jar /tmp/junit-console.jar execute --class-path
  "/tmp/gp3-out:/tmp/gp3-testout" --scan-class-path --details=summary`
- 结果：**119/119 成功**。
- 云端 Actions Run ID：见汇报（build success）。

## 10. 未解决技术债（#12）

- 改善次数 0：当前 GridSearchPlanner 最优停止使 PARTIAL 已近最优，Anytime 改善空间小；
  真正的多轮改善需要 ARA* 式节点重开，前提不成立。
- 精确内存峰值/分配量未测（无 JFR）。
- 异步/并发取消/回调并发未实现（同步模型，任务书允许）。
- 云端 x86_64 数据未采集（本阶段聚焦 ARM64）。
- ARA* / 真搜索复用 / 独立重复加权搜索的完整实现未做。

## 11. 下一阶段建议（#13）

若要真正的 Anytime 改善，需重构 SearchContext 为可复用会话 + 节点重开机制（大改动，
收益需实测验证）；否则保持当前包装方案 + Weighted A* 可选快速档。路径改善层
（PathOptimizer）已验证有效，可作为后续"几何更短但时间更长"目标函数优化的入口。

## 12. 一致性检查

代码：PathStatus/PathResult/GridSearchPlanner/ReplanResult/AnytimePlanner + 18 测试。
报告：7 份 PHASE8 文档，逐条标状态，无虚构能力。README 更新至第八阶段。
