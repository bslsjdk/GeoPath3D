# 第十一阶段：轨迹生成与速度可行性

## 1. 生成器运动段化

`TrajectoryGenerator.generate(path, env, startTime)` 生成显式段序列：每个路径段用
梯形/三角速度曲线，输出 CONSTANT_ACCELERATION（加速）+ CONSTANT_VELOCITY（巡航）+
CONSTANT_ACCELERATION（减速）三段。

## 2. 速度可行性

三角峰值 v_p² = L / (1/(2a)+1/(2d))（v0=vEnd=0 保守情形）；超 vmax 则梯形加巡航。
短路段：若 dCru<0 返回 INVALID，不强行保留不可行末速。
拐角：每段独立从静止到静止，方向只在 v=0 时刻改变（不做瞬时转向，不做弧线）。

## 3. 共享路点/零时长

L≤1e-12 的段跳过，不产生重复时间戳；Trajectory.of 对 dt≤0 的退化段跳过。
`KinematicConsistencyTest.generatorMultiWaypointNoDuplicateTimestamps` 验证多路点拐角无重复时间戳。

## 4. maxSpeed/Accel/Decel 生效

速度曲线严格按 vp 三参数计算；验证器检查段 v0/v1 ≤ maxSpeed、a ≤ max(vp.maxAccel, vp.maxDecel)。
`KinematicConsistencyTest.unsupportedVelocityProfilePropagatesToValidator` 用自定义 vp 生成+验证通过。

## 5. 静态验证真实轨迹

生成器对真实轨迹采样点（每段 p0 + 最后 p1）构造 Path 做静态验证，不再只查 sourcePath。
Fallback 失败直接返回 INVALID，不生成"看似合理但 validated=true"的轨迹。

## 6. 状态

已实现+已测试：段化、可行性、拐角、非零时间、参数生效、真实几何验证。
未验证：真实转弯弧线（明确不做，任务书允许拐角减速到零）。
