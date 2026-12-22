# GeoPath3D 第十五阶段总报告：CCD 数值稳健性与差分验收闭环

日期：2026-12-22。基线 e63a58a（执行前重新核对：单分支 bootstrap、无 PR、Actions 全 success、
HEAD=远端、工作区干净）。核心原则：不能证明接触不报接触，不能证明无碰撞不报安全，边界无法判定必须明确失败。

## 1. 执行前审计

默认 bootstrap、单分支、无 PR、build 50980591699 / benchmark 50980595920+50980600099 success、
HEAD=e63a58a919943d58d8ab2fcd0750aa971c8a5410、工作区干净。

## 2. P0 高动态范围起始相切（已完成）

旧实现平方和溢出/下溢导致 1e200 方向判断误判为纯相切（NaN tPenetration）。
新实现 stableNorm（缩放+Math.hypot）、方向余弦分类、角度容差 1e-12、歧义带→UNSUPPORTED。
案例 A 与 1e-200~1e200 全量级一致：接近→有限穿透。

## 3. P0 判别式与残差重构（已完成）

判别式误差界 `128·EPS·(|bN²|+|4aNcN|)`；只有符号可证才报确定无根/实根；
歧义带用 BigDecimal 50 位重算（近零不再当双根）；残差容差按 `|A|t²+|B||t|+|C|` 项量级。
案例 B（A=8e14 分离）正确 MISS，两策略都不碰撞。

## 4. P0 时间分区 ULP 去重（已完成）

去重改为仅精确相等才合并；区间跳过仅零宽；中点必须严格内点否则 UNSUPPORTED；
系数溢出检测。案例 C：tContact=1.25e-13，tPenetration 有限且落在穿透区间。

## 5. P1 独立参考三态与差分断言（已完成）

参考显式 CONTACT_PROVEN / NO_CONTACT_PROVEN / REFERENCE_UNCERTAIN；叶子宽度 1e-9；
栈溢出传播。5000+5000 组差分强制断言 FN=0/FP=0/UNS=0/栈溢出=0，全部通过。
角色交换走真实公开 Box-Agent vs Sphere-Obstacle 接口并比较接触时间/穿透/法线方向。
ContactPolicy 全矩阵（起始/中途/终点相切、穿透、远离、切向、初始穿透）确定性测试通过。

## 6. 调用链安全复核（已完成）

UNSUPPORTED 不转 NO_HIT；NaN tPenetration 不误当穿透；有限 tPen=0 与纯相切区分；
initialOverlap 不混入一般接触；角色翻转只反法线；误差膨胀不绕过数值检查。
`Phase15PolicyAndChainTest` 7 个测试覆盖。

## 7. 性能（已实测）

正常场景 P50 ≤0.012ms、P99 ≤0.104ms；数值边界场景 P50 ≤0.003ms、P99 ≤0.0095ms；
全部场景 UNSUPPORTED 0%。与 Phase-14 同量级，无退化（BigDecimal 只在歧义带触发）。

## 8. 验证数据

本地 **224/224 全绿**（javac -Xmx512m + junit-console，实际运行）。
注：全量跑时既有 PlannerTest.agentTooLargeForPassageFails 曾因 20 秒预算撞线偶发失败，
优化新差分测试参考实现（复用栈）后全量稳定通过；该测试单独跑 11/11 通过。
Build/Test、Benchmark、Benchmark Phase 2 Run ID：见汇报。

## 9. 仍不支持

SIPP、WAIT、Time-Expanded A*、恒加速度障碍、旋转 CCD、Compound 动态、完整物理、
Minecraft 专用逻辑、严格四次参考（Sturm/Cardano 设计未实现）。

## 10. 交付信息

报告：PHASE15-NUMERIC-CONTRACT / INDEPENDENT-REFERENCE / REPORT + reports/benchmark/phase15/。
里程碑 commit 3016dba；最终 commit 见 git log。全程低内存，无 Gradle daemon。
