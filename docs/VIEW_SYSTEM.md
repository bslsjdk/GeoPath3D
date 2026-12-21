# 视角系统

独立包，不反向依赖 planner/optimization。第一版规划器不接收视角参数。

- CameraPose：position + ViewDirection。相机位置与移动物体碰撞箱分离（Minecraft 眼睛位置≠脚底）。
- ViewDirection：yaw/pitch 及 forward/up/right。near-vertical 时 right 用固定水平参考，避免退化。
- FieldOfView：水平/垂直 FOV（弧度）、最大距离、长宽比。
- ViewFrustum：六平面（L/R/T/B/Near/Far），法线朝内；点/球/AABB/OBB 剔除，保守判定。
- LineOfSight：视锥内≠无遮挡。Frustum 管"在不在视野"，LOS 管"中间有没有遮挡"，分开处理。
  LOS 用小 Box 传感器做扫掠，不用零半径射线。
- ViewConstraint：optional，仅 optimizer 消费。requiredVisibility/allowedAngularRange/rotationCost/
  visibilityPolicy(PREFERRED|REQUIRED)。几何路径可行但视角不可满足时分别报告，不混成一个失败。
- ViewPlanner：faceTravelDirection / trackTarget / blended / angularCost，带每采样点最大转角限制。

视角优化不允许使实体碰撞箱穿过障碍；ViewPlanner 只产出相机轨迹，不改几何路径。
