# GeoPath3D 第十三阶段总报告：Sphere-AABB CCD 精确化与独立参考验证

日期：2026-12-22。基线 add7eeda（执行前重新核对：单分支 bootstrap、无 PR、
build 50966692988 / benchmark 50966929549+50966929424 全 success、工作区干净、HEAD=远端）。
核心原则：碰撞检测可保守误报，但不能把无法证明安全的情况报告成没有碰撞。

## 1. 执行前审计

默认 bootstrap、单分支、无 PR、Actions 全 success、HEAD=add7eeda3851b504d81c6a29358d2235f4a1b129。

## 2. P0：解析 CCD（已完成）

`sweepSphereBox` 从保守推进迭代改为**时间分区 + 二次不等式解析算法**：
- 分区断点：球心穿过 AABB 各面的时刻（每轴最多 2 个，共 ≤6 内部点 + 首尾，≤7 区间）。
- 每区间外轴集合固定，d²-r² = At²+Bt+C，用稳定二次求根（q 形式避免消减）。
- 最早碰撞事件胜出；穿透→有限 tPenetration，纯相切→NaN（ContactPolicy 语义保留）。
- 不再依赖迭代上限、不再依赖固定最小推进步长。最坏复杂度 O(1) 有界。

## 3. 调用入口统一（已完成）

全部入口（sweep/Sphere-Box、角色互换、DynamicCollisionDetector、TrajectoryValidator、
GeoPath3D.validateTemporal 静态适配）统一到解析算法。唯一例外：Box agent vs Sphere obstacle
走保守外接球（Phase12 遗留）——已明确标注误报边界，不称精确 Box CCD。

## 4. 独立参考（已完成，子代理）

Minkowski 圆角盒 26 分区闭式求根（面 6 线性、棱 12 二次、角 8 二次），与生产算法独立，
无采样/网格。2500+2500 组 seed 20261222：TP=2334/TN=2601/FP=65/FN=0。
Sphere-Box 方向误差 4.88e-15（精确）；Box-Sphere 65 FP 全来自保守外接球分支（允许）。
15 个确定性几何事件参考 15/15。本地另做 500×2 区间分支定界差分 FN=0/FP=0。

## 5. 对抗性测试（已完成）

12 个确定性测试覆盖：面/棱/角、相切、极短穿透(1e-4)、起始穿透、终点相切、终点后不碰、
远起点长平移、超大坐标、负坐标、退化轴、零半径/零速度。全绿。

## 6. 恒加速度参考审计（P1，已分析）

固定 256 网格根隔离对偶重根/同区间多根/近重根无保证——探针证据已给。
Phase12 恒加速差分别标注为「随机回归用、非严格证明」。严格 Sturm/Cardano 参考列为后续，
不冒充已完成。恒加速 CCD 的保守子区间安全性有独立证明，不依赖四次求根。

## 7. Resolver 一致性（P1，已完成）

每个唯一节点只解析一次（有状态 resolver 计数测试通过）；states 数量不足抛异常，不静默回退 GROUNDED。

## 8. 验证数据

本地测试：**198/198 全绿**（实际运行数字，不沿用 182）。
云端 Build/Test Run ID、Benchmark Run ID：见汇报。
性能：解析 CCD P50 0.0015–0.0096ms，远起点长平移不随距离增长。

## 9. 仍不支持

恒加速度障碍、旋转 CCD、Compound 动态 CCD、WAIT/SIPP/Time-Expanded、完整物理、
严格四次参考（Sturm/Cardano，设计未实现）。

## 10. 任务书质疑

任务书 §1.1 的分区算法建议正确，采纳。§5 要求明确固定网格根隔离边界——采纳并审计，
未把固定网格当严格证明。§3 要求独立参考不得与生产共享接触判定——Minkowski 闭式参考满足。

## 11. 交付信息

- 报告：PHASE13-* 系列（INDEPENDENT-REFERENCE/CALL-CHAIN/QUARTIC-AUDIT/CORRECTNESS/PERFORMANCE/REPORT）
  + reports/benchmark/phase13/。
- 里程碑 commit 与最终 commit：见 git log。
- 全程低内存 javac -Xmx512m + junit-console，无 Gradle daemon。
