# GeoPath3D 第十四阶段总报告：CCD 起始接触状态与数值安全契约

日期：2026-12-22。基线 a10b4b1（执行前重新核对：单分支 bootstrap、无 PR、
build/benchmark 全 success、工作区干净、HEAD=远端）。
核心原则：无法证明无碰撞，就不能报告安全。

## 1. 执行前审计

默认 bootstrap、单分支、无 PR、Actions build 50970969375 / benchmark 50971213283+50971218109 success、
HEAD=a10b4b10d964b0899ced7bdb337e43b17dac32d8、工作区干净。

## 2. P0 起始相切方向（已完成，任务书正确）

任务书指出 sweepSphereBox 的 v·n 判断反向——核实属实：
sphereBox 法线 n=(closest-center)/dist 指向盒，v·n>0 是接近。
修复为三分（接近→穿透/远离→noHit/切向→纯接触），三确定性测试先失败后通过。
未只改符号：审查了面/棱/角、球心在盒内、零速度、零半径、角色交换、Dynamic 与静态适配路径。

## 3. P0 起始接触分类（已完成）

初始穿透→initialOverlap；TOUCHING 按方向三分；未知→UNSUPPORTED。
初始接触 ≠ 初始穿透，initialOverlap 不滥用。两种 ContactPolicy 语义保持。

## 4. P0 数值不确定性（已完成）

solveInterval 三态：NO_ROOT/ROOT_FOUND/NUMERICALLY_UNCERTAIN；残差验证；
非有限/溢出/判别式近零/重根/根-区间不匹配均有明确处理。
不确定→UNSUPPORTED，绝不 NO_CONTACT。

## 5. P0 分区边界（已完成）

断点去重、1e-14 阈值、中点退化、边界接触、穿透衔接均审计；
极短穿透(1e-4)、大坐标(1e8)、极大平移(1e200)测试通过。

## 6. P1 独立参考 + 差分（已完成）

Lipschitz 参考审计出并修复了它自身的初始相切缺陷。
2000 组差分（1000+1000）：FN=0/FP=0/UNS=0/参考栈溢出=0。
起始相切三方向、ContactPolicy 边界、角色交换对称均单独确定性测试。

## 7. 性能

所有场景 P50 ≤0.0052ms、P99 ≤0.07ms；长距离平移不随距离增长。
安全优先，未通过扩大 epsilon 或跳过窄区间维持数字。

## 8. 验证数据

本地 **210/210 全绿**（javac -Xmx512m + junit-console，实际运行）。
Build/Test 与 Benchmark Run ID：见汇报。

## 9. 仍不支持

恒加速度障碍、旋转 CCD、Compound 动态、WAIT/SIPP/Time-Expanded、完整物理、
严格四次参考（Sturm/Cardano，Phase13 已标注设计未实现）、精确内存、云端 x86。

## 10. 交付信息

报告：PHASE14-START-CONTACT / NUMERIC-CONTRACT / INDEPENDENT-REFERENCE / REPORT
 + reports/benchmark/phase14/。
里程碑 commit db7e5eb / e045ac0；最终 commit 见 git log。
全程低内存，无 Gradle daemon。
