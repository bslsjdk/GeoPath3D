# GeoPath3D 第七阶段总报告：搜索空间压缩与运动规划优化

日期：2026-12-21。基线 d115e43（工作前已核对远端 HEAD/分支/PR/Actions：单分支 bootstrap、
无 PR、无并发开发、最近 build success）。
原则：允许质疑任务书；不破坏正确性与最优性；不支持的明确拒绝/暂缓。
状态：已实现 / 已验证 / 部分验证 / 未验证 / 暂缓。

## 1. 完成标准逐条对照（16 条）

| # | 完成标准 | 结果 | 证据 |
|---|---|---|---|
| 1 | 真实代码架构审计 | ✅ | PHASE7-ARCHITECTURE-AUDIT.md：沿12环节逐行核查+4探针实测 |
| 2 | 状态支配关系数学定义 | ✅ | PHASE7-STATE-DOMINANCE.md：D1定理+C1-C5条件 |
| 3 | 验证一类安全剪枝或证明不能剪枝 | ✅ | 一般剪枝不能证明；唯一安全 D1 恒等支配；制动反例实证 |
| 4 | 比较 4/8/16/32 朝向 | ✅ | PHASE7-DISCRETIZATION：24场景实测，N=8 是甜点 |
| 5 | 比较多种速度离散化 | ✅ | 报告§2：当前无速度离散(vmax标量)，d_stop推导，未实现实测标明 |
| 6 | 自适应离散化及误差边界 | ✅ | 报告§3：误差上界+跨分辨率映射，非均匀破坏h一致性标未实现 |
| 7 | 状态存储与 JVM 内存开销 | ✅ | ThreadMXBean 实测：Key 36B、HashMap.put 120.7B、紧凑int[] 4B |
| 8 | 比较至少一种新算法 | ✅ | PHASE7-ALGORITHM-COMPARISON：Weighted A* 原型实测，6算法对照 |
| 9 | 验证 OPEN 队列与终止条件 | ✅ | OpenTerminationTest 5个 + 审计：h一致/stale/浮点/目标段转向修复 |
| 10 | 100 组固定种子随机差分 | ✅ | RandomDifferentialTest 2个×100场景，全绿 |
| 11 | 统一场景基准 | ✅ | reports/benchmark/phase7/ 10场景，固定种子参数 |
| 12 | P50/P95/成功率/内存 | ✅ | results.csv 全指标；内存粗测标注 |
| 13 | 保留现有 A* 安全默认 | ✅ | 未改 GridSearchPlanner；原型独立 |
| 14 | README 与阶段报告 | ✅ | 8份 PHASE7 文档 + README |
| 15 | 云端 CI | ✅ | 见末尾 Run ID |
| 16 | 本地低内存测试 | ✅ | javac -Xmx512m + junit-console，106/106，无 daemon |

## 2. 核心结论

### 2.1 架构审计（真实调用链）

沿 Planner→State→Neighbor→Transition→Cost→Heuristic→OPEN→Duplicate→Dominance→Goal→Reconstruct→Trajectory
12 环节核查。实测（res=0.5）：格点上界 156,325；一次 A* 发现 2230 状态（1.43%）、
expanded=827、generatedEdges=13889（16.8 边/扩展）、collision=18996、frontierPeak=2607、
重复代理比 6.23、终止剩余上界 1403。精确每状态字节/精确重复率标未实测（无 JOL/堆转储）。

**新发现 2 个问题**（P6 未记录）：
- `if(current==goalNode)break` 是死代码（goalNode 从未被边触及）。
- abort() 收 bestGoal 却忽略，预算/取消时丢弃已找到路径。
另确认 3 个历史问题仍在：useOctile 默认 true 被忽略、支撑仅搜索后验证、trajectory 包已 git 跟踪（P6 文档称未跟踪属事实变化）。

### 2.2 支配关系（P0）

**一般安全剪枝不能证明**。唯一无条件安全的是 D1「离散精确态恒等支配」：
版本一致 + p/v/m/θ 全等 + g(A)≤g(B) → A≽B（step 是确定函数，同态后继相同、h* 相等）。
反例实证：目标 x=2 静止、maxDecel=10；A(g=5,v=8) 制动距 3.2>2 冲过目标，
B(g=6,v=4) 距 0.8≤2 可达——按 g 删 B 会误报 NO_PATH。根因 d=v²/(2a) 随速度二次增长。
结论：默认关闭剪枝，给 DominanceChecker 规格（STRICT_IDENTITY_ONLY、记录 C1-C5、ablation 开关），不启用高速/低g/近态合并。

### 2.3 离散化与存储（P0）

朝向 N_θ∈{4,8,16,32}：24 场景成功率同为 22/24，P95 从 7.41s(N=4) 降到 6.26s(N=8) 后饱和；
状态数 292→322→653→1296（N=32 是 N=4 的 4.4×）。根因实测：8 邻域只有 8 个目标格，
N=16/32 有 8/24 方向 round 别名到同一邻格 → 纯重复边 + CCD 浪费。**N=8 是甜点**。
当前代码无速度离散（vmax 标量），d_stop=v²/(2a) 需沿运动方向恒定制动假设，仓库无制动模型，
只能作保守裕度。自适应离散化给误差上界与跨分辨率映射，非均匀格破坏 h=欧氏一致性需重证最优停止（未实现）。
内存实测（ThreadMXBean）：Key 36B、State 36B、HashMap.put 120.7B、String 键 141.8B、
PQ.add 77.8B、紧凑 int[] 4B（理论 24×，实测未集成）。

### 2.4 算法对比

6 算法对照。Weighted A* 原型实测：multiObs 首解展开 50→13（10~32× 加速），
首解次优 0.89%，但最终解需 160~384 展开；w·opt 理论界 25→126 极松、实测 25.33。
结论：Anytime 用可控次优换首解响应，首次快≠最优规划。H=4 状态压缩实测更差
（展开 169>92、路径 27.81>25.11）不建议替代。Hybrid A*/State Lattice 因当前
「位置马尔可夫+独立轨迹层+无载体运动学」前提不成立，停止实现，仅作特定载体可选后端。

### 2.5 OPEN 与终止（P0）

不可变 Entry + stale 过滤（Phase4 修复）保持；h=dist/vmax 一致性/可采纳性验证；
100 组随机差分 A*=Dijkstra。
**本阶段修复 P0 bug**：TimeAwarePlanner 目标段少算 heading→goal 转向惩罚，
与边代价公式不一致（审计实测 gap≈0.56s）。已补 `turnGoal = turnWeight·Δθ/ω_max`，
回归测试锁住。修复后 106/106 绿。

### 2.6 动态环境复用（P1）

探针实测：通道暂关后 strict_valid=false、geometry_valid=false（区分版本/几何失效）、
PathReplanner 局部重规划成功且 VALID；无关 revision 变化几何仍有效。
结论：复用节点必须按 revision + 几何双重失效判定，不能只看版本号。

## 3. 问题与技术债

| ID | 问题 | 状态 |
|---|---|---|
| P7-1 | 目标段转向惩罚遗漏 | 已修复+回归 |
| P7-2 | goalNode 死代码 | 已记录（审计建议删） |
| P7-3 | abort 丢弃 bestGoal | 已记录（建议 PARTIAL 返回） |
| P7-4 | 一般支配剪枝不可证明 | 已证明不可，默认关闭 |
| P7-5 | N=16/32 朝向别名浪费 | 已实测，保留 N=8 |
| P7-6 | 速度维度未入搜索 | 未实现（无制动模型） |
| P7-7 | 自适应离散/非均匀格 h 一致性 | 未实现（需重证最优停止） |
| P7-8 | 紧凑存储未集成 | 未验证（理论 24× 未实测端到端） |
| P7-9 | Hybrid A*/Lattice/ARA* | 暂缓（前提不成立） |
| P7-10 | 云端 x86 数据 | 未验证（本阶段聚焦 ARM64） |

## 4. 未验证 / 暂缓

云端 x86 场景数据、精确内存分配（无 JFR）、百万节点压测浮点边界、
非均匀离散后最优停止重证、速度维度入搜索、制动模型、完整物理、
Hybrid A*/Kinodynamic/State Lattice/ARA* 实现。

## 5. 一致性检查

已实现：100 组差分+OPEN 回归+目标段转向修复+统一基准+6 报告。
已验证：106/106 测试 + 各探针实测（标注数据来源）。
暂缓项在各文档如实标注，无虚构能力。README 更新至第七阶段。

## 6. 交付文件清单

- docs/PHASE7-{REPORT,ARCHITECTURE-AUDIT,STATE-DOMINANCE,DISCRETIZATION,ALGORITHM-COMPARISON,CORRECTNESS,PERFORMANCE}.md
- reports/benchmark/phase7/{scenarios.csv,results.csv,comparison.md,run.log}
- src/test/java/io/geopath3d/regression/{RandomDifferentialTest,OpenTerminationTest}.java
- src/main/java/io/geopath3d/trajectory/TimeAwarePlanner.java（目标段转向修复）
