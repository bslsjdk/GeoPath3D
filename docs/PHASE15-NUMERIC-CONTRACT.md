# 第十五阶段：CCD 数值安全契约

## 1. 高动态范围起始相切方向（P0）

旧实现 `translation.length()*n.length()` 会溢出/下溢，`vnTol=1e-12*max(1,scale)` 在 1e200
时 scale 溢出成 Infinity，`vn` 也成 Infinity/NaN，分类退化。
新实现：
- `stableNorm`：分量缩放 + `Math.hypot`，避免平方和溢出/下溢。
- 方向判断用**归一化方向余弦** `dir·unitN ∈ [-1,1]`，与平移长度无关。
- 角度容差 1e-12；落在歧义带（|cos|≤1e-12 但非精确 0）→ **UNSUPPORTED**，不默认切向。
- 速度非有限 → UNSUPPORTED。

案例 A（1e200）与 1e-200/1e-150/1/1e150/1e200 全量级：接近→有限 tPenetration，一致。

## 2. 判别式与残差重构（P0）

- 判别式误差界 `discErr = 128·EPS·(|bN²|+|4aNcN|)`；只有 `disc > discErr` 或 `disc < -discErr`
  才报告确定的实根/无根。
- 歧义带（|disc|≤discErr）用 `BigDecimal` 50 位重算判别式符号：负→无根；零→真双根；
  正→高精度 sqrt 求两根。**不再把"接近零"当双根**。
- 残差容差按实际项量级 `64·EPS·(|A|t²+|B||t|+|C|)`，不用最大系数——A 很大不再放宽验证。
- 案例 B（A=8e14, B=0, C=7.75，分离）：BigDecimal 判别式负 → 无根 → MISS，两策略都不碰撞。

## 3. 时间分区 ULP 去重（P0）

- 去重从 `|t-prev| > 1e-12*max(1,|t|)` 改为**仅精确相等**才合并：可分辨的 double 区间不吞。
- 区间跳过从 `tb-ta <= 1e-14` 改为仅 `tb > ta` 不成立（真正零宽）；中点必须严格内点，
  否则 UNSUPPORTED。
- 系数计算检测 `v²`、`(c0-q)²`、`2v(c0-q)` 溢出 → UNSUPPORTED。
- 案例 C（t∈(1.25e-13,8.75e-13)）：tContact=1.25e-13，tPenetration 有限（落在穿透区间内）。

## 4. 状态语义

- NO_ROOT：误差界证明 F>0；ROOT_FOUND：残差通过；NUMERICALLY_UNCERTAIN → UNSUPPORTED。
- 初始穿透（initialOverlap）与初始相切（hit + NaN tPen）严格区分。
- NaN tPenetration 不被当作真实穿透；有限 tPen=0 与纯相切不同。

## 5. 覆盖

确定性：案例 A/B/C + 量级一致性 + 面/棱/角 + 极短穿透 + 大坐标 + 退化 AABB。
随机：5000+5000 组差分，FP=0/FN=0/UNS=0/参考栈溢出=0。
未验证：旋转 CCD、Compound 动态、恒加速度障碍、精确内存、云端 x86。
