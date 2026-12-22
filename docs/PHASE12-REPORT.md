# GeoPath3D 第十二阶段总报告：轨迹安全契约与几何一致性修复

日期：2026-12-22。基线 cd53c7e（执行前重新核对：单分支 bootstrap、无 PR、build/benchmark 全 success、
工作区干净、HEAD=远端）。按任务书在独立工作分支 phase12 完成，最后合并回 bootstrap。
核心原则：VALIDATED 必须经真实运动模型/真实几何/统一策略的完整检查；不能证明则 INVALID/UNSUPPORTED。

## 1. 执行前审计

默认 bootstrap、单分支、无 PR、Actions build 50873233221 / benchmark 50873187294+50873187486 success。
HEAD=cd53c7e480b4b0ad85aee6542a18e615d1d5d6fb 与远端一致，阶段十一代码/测试一致，无阶段十一后新提交。

## 2. 六个缺陷处理（最终报告要求 #1）

| 缺陷 | 处理 | 性质 |
|---|---|---|
| 宽相忽略 Agent 形状/偏移/clearance/曲线极值 | EffectiveShape+sweptBoundsOf 内部极值 | 真正修复 |
| 静态只查端点连线 | StaticAsDynamic+真实曲线 CCD | 真正修复 |
| 段位置/速度不连续 | 时间/位置/速度连续检查 | 真正修复 |
| ContactPolicy 硬编码 | 构造器接收 policy 贯穿调用链 | 真正修复 |
| Resolver 状态丢失 | ofSegments(states) 持久化 | 真正修复 |
| 加减速阈值混用 | g(τ) 分类分别检查 | 真正修复 |

时间间隙缺陷未复现（duration 检查已覆盖）——如实标注，不冒充修复。

## 3. 真正修复 vs 只加接口（#2/#3）

全部为真正修复，有失败测试→修复测试的前后证据。EffectiveShape/StaticAsDynamic 是共享几何适配，
非"接口冒充功能"。动态 CCD 本阶段支持范围不变：球-球恒速/恒加速 agent、球-Box、Box-球、
Box 障碍；均限恒速障碍+固定姿态+已知误差。

## 4. 预测误差与统一几何（#4/#5/#6）

误差进窄相机制不变（maxErrorOver + 形状膨胀）。宽相现用同一 EffectiveShape 覆盖窄相实际几何，
不再出现过窄 AABB。静态与动态验证共享 agentShape+clearance+policy+CCD。
VALIDATED 条件：结构/运动约束/几何一致性/静态曲线/动态宽相/动态窄相/时间窗+误差全通过；
任一步 UNSUPPORTED 则整体 UNSUPPORTED，绝不返回 VALIDATED。

## 5. 宽相与曲线（#7/#8）

1000 组宽相差分零漏检；静态曲线内部碰撞测试 INVALID（端点连线会漏）。
有效几何：Sphere r+c；Box 保守外接球（覆盖偏移+尺寸+c）；未知形状 UNSUPPORTED。

## 6. 差分真实性（#9）

球球：解析参考，TP/TN/FP/FN 完整（阶段十一）。
Box-Sphere/Sphere-Box：独立点到 AABB 距离参考，见 PHASE12-INDEPENDENT-REFERENCE.md。
  独立参考发现 3 个真实 FN（sweepSphereBox 256 步上限），已修（迭代上限+Box agent 保守外接球），
  修复后 TP=25/TN=161/FP=14(保守误报)/FN=0。
恒加速：四次方程区间根隔离参考，200 组双向 FP/FN，FN=0、误差<0.05，保守 FP 如实记录。
不把"单向 no-miss"冒充完整差分。

## 7. 回归与 CI（#10/#11/#12）

本地 **182/182 全绿**（javac -Xmx512m + junit-console，实际运行）；GitHub Actions Run ID 见汇报。

## 8. 不支持模型（#15）

恒加速度障碍、旋转/角加速度 CCD、Compound 完整动态支持、WAIT/SIPP/Time-Expanded、
完整物理、Minecraft 专属逻辑。均明确 UNSUPPORTED，不静默判安全。

## 9. 任务书质疑（#12）

任务书 §2.1 要求"仅使用端点"的修复——已用真实曲线 CCD 解决，无异议。
任务书 §1.2 极值公式 τ*=-v0/a 对恒加速精确，采纳。
任务书 §7.C 明确"不要声称四次方程无解析解"——采纳，报告准确表述为"有根式解但浮点处理重根/区间根困难"。

## 10. 交付信息

- 工作分支 phase12；里程碑 commit 1645ce3 / c3fb9b1；最终 commit 见 git log。
- 测试：**182/182 全绿**（实际运行数字）。
- 云端 Actions Run ID：见汇报。
- 报告：PHASE12-* 系列 + reports/benchmark/phase12/。
