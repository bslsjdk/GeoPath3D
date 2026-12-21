# 移动模型

MovementProfile 不可变：name、形状、参考点（局部原点）、最大水平跨度、最大上升/下降、
是否需要地面支撑、最大坡度、安全间隙、地面探测距离、jumpApproximationAllowed。

安全间隙 > 0 时，collisionShape 是基础形状按间隙膨胀（仅 Box/Compound-of-Box 支持；
其他形状抛异常）。Agent 实际碰撞用 collisionShape，不用肉眼尺寸。

NeighborGenerator 是唯一候选移动来源，Planner 不直接读 MovementProfile 字段：
```
void generate(PlanningState current, MovementProfile profile,
              EnvironmentSnapshot env, NeighborConsumer output);
```

MotionPrimitive 显式描述 start/end/type/trajectorySegments/cost/metadata。
第一版主要是固定姿态直线平移，多段可组合。

## 第一版能力

普通三维平移、有碰撞箱、最大上升/下降、水平跨度限制、可选地面支撑、移动途中 CCD。

## 跳跃边界

jumpApproximationAllowed 只做几何近似（跨度+高度+中段无碰撞），不代表真实抛物线跳跃，
不保证动力学可执行。真实跳跃留给后续 DynamicMovementModel（重力/速度/加速度/时间参数化）。
