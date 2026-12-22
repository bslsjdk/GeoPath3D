# 第十二阶段：正确性与差分验证

## 1. 缺陷重现（Milestone A）

`Phase12DefectReproTest` 先写失败测试：Resolver 状态丢失、位置跳变、速度跳变、加减速混用
4 个修复前失败；时间间隙原本已通过（duration 检查），如实标注。修复后 6 个全绿。

## 2. 宽相差分（1000 组）

`Phase12BroadPhaseDifferentialTest` seed 20261222：对每组随机轨迹+障碍，检查"被宽相排除的
障碍中，窄相真实碰撞数 = 0"——结果 0 漏检。用宽松 vp 避免运动学 INVALID 干扰，
只认 reason 含 "dynamic collision" 的真碰撞。

## 3. 四次方程独立参考（200 组）

`Phase12QuarticReferenceTest`：f(t)=|r0+v_rel·t+½a·t²|²-R² 是四次方程，
f'(t)=2r·(v+a t) 是三次。独立参考用三次导数临界点隔离 + 二次二分求 f=0 根
（不依赖被测 CCD）。200 组双向统计：FN=0，接触时刻误差 <0.05，保守膨胀导致少量 FP（如实记录）。

## 4. Box-Sphere 独立参考

见 PHASE12-INDEPENDENT-REFERENCE.md。修复前 400 组 TP=13/TN=384/FP=0/FN=3（真实 FN，
根因 sweepSphereBox 256 步上限）；修复后 200 组 TP=25/TN=161/FP=14(保守误报)/FN=0。

## 5. 静态回归

原 169 测试 + 新增 13 = **182/182 全绿**（实际运行）。

## 6. 未验证

静态曲线/宽相/窄相分项计时、精确内存、云端 x86、异步并发、恒加速障碍/旋转 CCD（明确 UNSUPPORTED）。
