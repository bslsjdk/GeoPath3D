# 第十阶段：动态运动能力契约

## 1. 修复的核心问题（P0）

第九阶段 `DynamicCollisionDetector` 用 `obstacle instanceof ConstantVelocityObstacle ? velocity() : ZERO`
把未知运动当静止——未来任何加速/旋转障碍物都会被静默误判。已彻底移除该模式。

新增 `MotionSegment` 能力契约（STATIC / CONSTANT_VELOCITY / UNKNOWN），
`DynamicObstacle.motionOver(t0,t1)` 返回明确运动段；默认返回 UNKNOWN。
CCD 只接受 `isConstantVelocity() && fixedOrientation()` 的段，否则返回 UNSUPPORTED。

## 2. 恒速一致性验证

`MotionSegment.consistentWithTransform(transformAt)` 验证 p(t1)-p(t0)=v·Δt。
`ConstantVelocityObstacle.motionOver` 内部调用该校验，不一致则返回 UNKNOWN。
NaN/Infinity 速度与位置在 CCD 入口拒绝。

## 3. 静态是显式特例

STATIC 用 `MotionSegment.statics()` 显式声明，不是"未知默认零速度"。
`ConstantVelocityObstacle.staticObstacle()` 工厂创建 v=0 的显式静态障碍。

## 4. 测试（DynamicSafetyTest）

- 未知运动障碍 → UNSUPPORTED（绝不返回安全）。
- 未知误差障碍 → UNSUPPORTED（绝不视为零误差）。
- 恒速一致性 → 通过。
- 非有限输入 → 拒绝。

## 5. 状态

已实现+已测试：能力契约、未知运动拒绝、恒速一致性、非有限拒绝。
未验证：恒加速度/分段线性/离散输入运动（本阶段明确不做，见任务书§12）。
