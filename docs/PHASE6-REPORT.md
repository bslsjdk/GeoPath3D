# GeoPath3D 第六阶段总报告：运动约束与时间感知三维路径规划

日期：2026-12-21。基线 d6df245（已核对远端一致、单分支、无PR、无并发开发）。
原则：不盲目重写现有A*；先分析再实现；明确拒绝/暂缓不支持能力。
状态：已实现 / 已验证 / 部分验证 / 未验证 / 暂缓。

## 1. 完成标准逐条对照

| 完成标准 | 结果 | 证据 |
|---|---|---|
| 1. 运动状态空间有明确数学定义 | ✅ | PHASE6-STATE-SPACE：S=(p,v,m,θ)，必要/可推导/离散/连续辨析 |
| 2. 解释为何同位置需不同状态 | ✅ 已验证 | S2 真实类仿真：同p同m不同v_y→一步落地vs仍升；反例可达性不同 |
| 3. 运动代价模型单位与物理含义明确 | ✅ | PHASE6-COST-MODEL：8类代价公式/单位，J=T+λ1Cturn+λ2Cenergy，反对盲目相加 |
| 4. 几何路径与轨迹有清晰接口 | ✅ 已实现 | trajectory包：Path→TrajectoryGenerator→Trajectory→复验回退 |
| 5. 至少一个运动约束原型通过测试 | ✅ | TimeAwarePlanner + 4测试；TrajectoryGenerator + 5测试 |
| 6. 与现有A*同场景对照 | ✅ | reports/benchmark/phase6/comparison.txt：6场景固定种子参数 |
| 7. 启发式与剪枝正确性有分析 | ✅ | h=dist/vmax 可采纳数学证明(PHASE6-ALGORITHMS §2) |
| 8. 支撑稳定性有明确结论 | ✅ | PHASE6-STABILITY：布尔不足，最小SupportResult建议，静态倾覆判据解析解验证 |
| 9. 动态环境重规划边界明确 | ✅ | PHASE6-STABILITY T6快照一致 + PHASE6-ARCHITECTURE-AUDIT Q6 + Phase3/4 replan |
| 10. 代码/测试/报告/README一致 | ✅ | 99/99测试；各文档标注状态；README更新 |

## 2. 核心交付（12项）

| 交付 | 文件 |
|---|---|
| 总报告 | 本文 |
| 架构审计 | docs/PHASE6-ARCHITECTURE-AUDIT.md |
| 状态空间数学模型 | docs/PHASE6-STATE-SPACE.md |
| 状态空间规模分析 | PHASE6-STATE-SPACE §3（1887万节点，144×） |
| 运动代价模型 | docs/PHASE6-COST-MODEL.md |
| 轨迹生成设计 | docs/PHASE6-TRAJECTORY.md |
| 时间感知算法对比 | docs/PHASE6-ALGORITHMS.md |
| 最小可验证原型 | trajectory/TimeAwarePlanner.java + TimeAwareTest |
| 支撑稳定性研究 | docs/PHASE6-STABILITY.md |
| 动态环境研究 | PHASE6-STABILITY + PHASE6-ARCHITECTURE-AUDIT |
| 测试与性能 | TrajectoryTest/TimeAwareTest + reports/benchmark/phase6/ |
| README | 已更新 |

## 3. 核心结论

### 3.1 架构审计（6问）

1. Node 只存位置/g/parent/closed/virtual/seq，无速度/时间/朝向/相位。
2. 地面支撑是唯一完全在搜索后验证的约束（搜索期 checker 无支撑判定）。
3. 当前是"位置马尔可夫"，下一步可行性仅依赖位置+静态profile+单一快照。
4. 实际 h=欧氏可采纳一致；useOctile 默认 true 但被忽略（历史 octile 4/120 次优）。
5. Path 不足以表达时间轨迹（无 time/velocity/heading/motionState）。
6. 搜索态每查询重建丢弃，不可复用；仅已验证路径的有效前缀可复用。

根因分析 A-E 见报告。

### 3.2 状态空间

精简状态 S=(p,v,m∈{GROUNDED,AIRBORNE},θ)，θ仅旋转时需要，Phase/JUMPING/FALLING/groundY可推导。
Markov反例实测：同p=(0,0,0)同AIRBORNE，v_y=0一步落地、v_y=5仍升；v_y=7顶点2.5可落y=2平台、v_y=5不可达。
规模：64×64×16m、δ=1、N_vel=24、N_ori=6、N_motion=2 → 18,874,368 节点（位置-only的144×）；分辨率减半→1.51亿。
支配关系形式化 + 自适应离散化/相近合并/分层搜索防爆炸策略已给。

### 3.3 代价模型

8类代价逐项公式/单位。反对盲目相加（量纲不同），给统一折算秒的 J=T+λ1Cturn+λ2Cenergy 与λ标定法，
给Pareto多目标定义。硬约束（碰撞/无支撑/revision）必须前置为可行性门，不进加权和。
运动参数放轨迹层/适配器，不硬编码core。实测：同端点"短急A(16.502)"vs"长缓B(17.309)"，
几何长度选A，但λ_turn>1.0001选B，时间K*=0.2717翻转——四种目标不同路径。

### 3.4 轨迹与原型

轨迹层已实现（见§3.4 PHASE6-TRAJECTORY）。TimeAwarePlanner 最小原型：
状态(cell,heading8)、边经CCD验证、h=dist/vmax可采纳（已证明）、最优停止修复（exp 20000→1）。
同场景对照6场景：简单场景两者结果一致（几何最短恰好时间最短），**未展示时间优势场景**——
诚实结论：原型价值在框架与证明，不宣称优于现有A*；按任务书保留几何A*为默认。

### 3.5 支撑稳定性

布尔 isSupported 不足：首命中返回、minContactArea=1e-9形同虚设、几何支撑≠稳定。
实测 T1：质心投影在接触区外仍 isSupported=true（倾覆）。最小必要结构=只读 SupportResult
（contacts+comProjectedInHull+revision+stable），isSupported 保留为廉价筛选。
静态倾覆判据（质心投影在接触区并集凸包内）解析验证：θ_tip=atan(0.3/0.4)=36.8699°，
30°/36.87°稳定、37°/45°倾覆完全吻合。参数归属：μ属接触副、质量质心属移动体、重力属环境。

## 4. 问题与技术债

| ID | 问题 | 状态 |
|---|---|---|
| P6-1 | TimeAware缺最优停止(exp撞预算) | 已修复 |
| P6-2 | 支撑约束搜索期缺失（仅搜索后验证） | 已记录根因，未改架构 |
| P6-3 | useOctile默认true但被忽略 | 已记录（第四阶段已修h统一欧氏） |
| P6-4 | Path无时间字段 | 已建独立trajectory层，未改Path |
| P6-5 | 布尔支撑不足 | 已给SupportResult建议，未实现 |
| P6-6 | 完整制动距离/空中落点闭环 | 未验证/暂缓 |
| P6-7 | 动态稳定性/摩擦动力学 | 暂缓 |
| P6-8 | Hybrid A*/Kinodynamic/State Lattice完整实现 | 暂缓 |
| P6-9 | 逐场景P50/P95/内存全量 | 未验证 |

## 5. 未验证 / 暂缓

Hybrid A*/Kinodynamic A*/State Lattice 完整实现、Pareto求解器、权重标定、真实轨迹执行、
完整制动距离、空中落点闭环、动态稳定性/摩擦、真实server.jar逐BlockState差分、逐场景性能全量。

## 6. 一致性检查

已实现：trajectory包(4类)+TimeAwarePlanner+SupportResult建议(仅文档)+5+4测试。
已验证：99/99测试+6场景对照+启发式证明+倾覆解析解+Markov反例。
暂缓项在各文档如实标注，无虚构能力。README更新至第六阶段。
