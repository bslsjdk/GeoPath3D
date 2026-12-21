# 第九阶段：独立正确性验证

## 1. 解析参考（不用被测 CCD 自证）

球-球恒速场景的独立解析解：二次方程 |(pa-pb)+(vA-vB)t|=rA+rB 的判别式，
纯 double+Math 实现，不调用任何 CCD。子代理 p9-ccd 另用区间细分参考交叉验证。

## 2. 100 组固定种子差分（已验证）

`DynamicDifferentialTest.hundredScenesMatchAnalytic`：seed 20261221，100 组随机
(位置/速度/半径/时间窗)，动态 CCD 与独立解析解逐项对照：
- 检测到的场景接触时刻误差 <1e-7。
- 零漏检（False Negative=0）、零误报（False Positive=0）。
- 测试强制要求同时有 hit 和 miss 场景，确保对照有意义。

`hundredScenesNoFalseNegativeAtHighSpeed`：100 组高速（50-1000 m/s）迎面，
全部检出且与解析解一致。

## 3. 边界反例（已验证）

`DynamicCcdTest` 8 个：
- 相向/同向(追不上)/交叉/高速穿越 → 与解析解一致。
- 双方静止 + 初始重叠 → 正确。
- 旋转 → 明确拒绝（supported=false）。
- 预测窗口边界 → 拒绝。
- **相切** → 本阶段真 bug：底层 sweepSphereSphere 给严格相切赋有限 tPenetration，
  导致 ALLOW_TOUCHING 误判碰撞。已修（disc≈0 → tPen=NaN），加回归测试锁住。

## 4. 子代理独立验证

p9-ccd 报告：9 场景 23 断言 PASS，固定种子 400+600 例零几何不一致（唯一 1 例为
t=1 接触/窗外穿透的 ContactPolicy 语义差异，已定性）；朴素忽略 vB 会真实漏检
（相向返回 noHit、同向追及偏早 0.1）——证明相对运动法的必要性。

## 5. 状态

已验证：100 组差分、8 边界反例、相切 bug 修复、子代理 1000 例对照。
部分验证：加减速/多形状(非球)动态 CCD（无加速度 API，未测）。
未验证：浮点极端边界（大坐标小速度/小坐标大速度未单独构造）、旋转 CCD（明确拒绝非实现）。
