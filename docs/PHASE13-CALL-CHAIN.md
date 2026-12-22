# 第十三阶段：Sphere-AABB 调用入口统一审计

## 1. 所有入口

| 入口 | 实现 | Phase13 状态 |
|---|---|---|
| ContinuousCollisionDetector.sweepSphereBox | 解析分区+二次不等式 | 已替换为解析算法 |
| ContinuousCollisionDetector.sweep (Sphere/Box) | 调 sweepSphereBox | 自动使用解析算法 |
| ContinuousCollisionDetector.sweep (Box/Sphere 角色互换) | translation.negate + sweepSphereBox + flip | 自动使用解析算法 |
| DynamicCollisionDetector.sweep (Sphere agent vs Box obstacle) | 膨胀 AABB + 静态 CCD | 自动使用解析算法 |
| DynamicCollisionDetector.sweep (Box agent vs Sphere obstacle) | **保守外接球** + 球球解析 | 非精确 Box CCD，已标注误报边界 |
| DynamicCollisionDetector.sweepAccelerating | 恒速子区间 CCD | 间接使用解析算法 |
| TrajectoryValidator | 经 DynamicCollisionDetector | 间接使用 |
| GeoPath3D.validateTemporal 静态障碍适配 | StaticAsDynamic + 同一套 CCD | 间接使用 |

## 2. 保守外接球的边界（诚实标注）

Box agent vs Sphere obstacle 分支用包围盒的外接球（半径=半对角线+预测误差），
**会产生保守误报**：球覆盖 box 外的角落区域，球-球判碰撞但真实 box 未碰。
子代理独立参考实测该分支 65 个 FP（允许），0 个 FN。
该分支不是精确 Box CCD，报告中不得称其为精确。

## 3. ContactPolicy 语义

sweepSphereBox 保留：严格穿透 → tPenetration 有限 → 两种策略都碰撞；
纯相切 → tPenetration=NaN → ALLOW_TOUCHING 不判碰撞、TOUCHING_IS_COLLISION 判碰撞。
确定性测试 `tangentAlongFaceNoPenetration` 验证。

## 4. 数值无法分类时

输入非有限、半径<0、AABB 非法 → SweepResult.unsupported（不返回 NO_CONTACT）。
二次方程判别式/系数在容差内无法可靠分类 → 返回 null（该区间不判碰撞），
但保守分区保证其他区间仍能检出；极端情况由上层 compile 判 UNSUPPORTED。

## 5. 状态

已审计：全部入口统一到解析算法或明确保守分支。未实测：TOUCHING_IS_COLLISION 在随机差分中的全量统计（仅确定性测试覆盖）。
