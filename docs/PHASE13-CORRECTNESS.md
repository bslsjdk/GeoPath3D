# 第十三阶段：正确性验证

## 1. 解析 CCD 确定性测试（12 个，全绿）

`Phase13AnalyticCcdTest`：面接近（接触时刻 0.25 精确）、沿面相切（NaN penetration）、
终点相切、棱接近、角接近、起始穿透、零半径/零速度、远起点长平移、极短穿透(1e-4)、
负坐标+退化轴、终点后不碰、超大坐标。全部通过。

## 2. 独立参考差分（本地，500×2）

`Phase13IndependentDifferentialTest`：区间分支定界（Lipschitz 下界，非采样），
seed 20261222，Sphere-Box 500 组 TP=88/TN=412/FP=0/FN=0 误差<5e-5；
Box-Sphere 500 组 TP=67/TN=433/FP=0/FN=0 误差<5e-5。

## 3. 独立参考差分（子代理，2500×2）

`PHASE13-INDEPENDENT-REFERENCE.md`：Minkowski 圆角盒 26 分区闭式求根（与生产分区算法独立），
seed 20261222，2500+2500 组：TP=2334/TN=2601/FP=65/FN=0。
Sphere-Box 方向误差 4.88e-15（精确）；Box-Sphere 误差 0.70 + 65 个 FP 全部来自
Phase12 保守外接球分支（允许，已标注）。15 个确定性几何事件参考 15/15。

## 4. Resolver 一致性（2 个，全绿）

`Phase13ResolverTest`：有状态 resolver 调用次数 == 节点数（无重复解析）；
states 数量不足时抛异常（不静默回退 GROUNDED）。

## 5. 静态回归

原 182 测试 + 新增 16 = **198/198 全绿**（以最终运行为准）。

## 6. 未验证

恒加速严格四次参考（Sturm/Cardano，见 PHASE13-QUARTIC-AUDIT.md，标注为设计未实现）、
TOUCHING_IS_COLLISION 随机差分全量、精确内存、云端 x86、异步并发。
