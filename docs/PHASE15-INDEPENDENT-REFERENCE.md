# 第十五阶段：独立参考三态审计与随机差分

## 1. 参考算法的三态（P1）

`Phase15ReferenceThreeStateTest` 的 Lipschitz 分支定界参考现在显式返回：
- **CONTACT_PROVEN**：找到实际满足 f≤0 的点（中点或端点），或初始 f≤0。
- **NO_CONTACT_PROVEN**：整区间被 Lipschitz 下界 `f(mid)-|v|h/2 > 0` 排除。
- **REFERENCE_UNCERTAIN**：达到最小区间宽度仍无法证明任一方（不是接触）。

旧实现把"尚未排除的区间"直接当接触——那只是"尚未证明无碰撞"，不是"已证明碰撞"。
新实现只有存在实际 f≤0 点才报 CONTACT_PROVEN；叶子宽度 1e-9，超过 200000 叶子记 UNCERTAIN。

## 2. 参考自身审计项

- 栈容量 4096（复用 flat 数组，不按场景分配 262k）；溢出标志 `overflow[]` 传播，记 UNCERTAIN。
- 最小区间宽度 1e-9；达到后不能证明 → UNCERTAIN，不误报接触。
- 初始相切方向：f0≤0 时用 h=1e-6 探针判断接近（penetration）还是纯相切（非穿透）。
- 相切与穿透用 penetrating 标志区分；极短穿透由中点/端点 f≤0 捕获。
- 参考与生产 CCD 不共享接触判定函数：参考用距离函数+Lipschitz，生产用时间分区+二次不等式。

## 3. 随机差分（5000+5000，seed 20261222）

| 方向 | TP | TN | FP | FN | UNS | refUnc | 栈溢出 |
|---|---|---|---|---|---|---|---|
| Sphere-Box（真实 `sweepSphereBox`） | 809 | 4191 | 0 | 0 | 0 | 0 | 0 |
| 角色交换（真实 Box-Agent vs Sphere-Obstacle 公开 `sweep` 接口） | 793 | 4207 | 0 | 0 | 0 | 0 | 0 |

强制断言：FN=0、FP=0、UNS=0、参考栈溢出=0。角色交换测试走公开 `sweep(BoxShape,...)` 接口，
不再用 Sphere 平移取反替代。

## 4. 确定性边界（不能用随机替代）

案例 A/B/C、量级一致性、起始相切三方向、面/棱/角、极短穿透、大坐标、退化 AABB。
ContactPolicy 全矩阵（起始/中途/终点相切、穿透、远离、切向、初始穿透）见 `Phase15PolicyAndChainTest`。

## 5. 独立性边界

两者都用"点到 AABB 距离"这一几何事实（问题定义），但判定机制不同。
随机差分不能证明数学正确性，只做回归交叉验证；生产安全性由解析分区+误差界推导支撑。
未覆盖：旋转、Compound、恒加速障碍、err>0 预测误差、非轴对齐盒。
