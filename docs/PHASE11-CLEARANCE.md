# 第十一阶段：safetyClearance 真正生效

## 1. 修复的问题

第十阶段 TrajectoryValidator 保存 safetyClearance 却没用于窄相（审计探针：clearance=0/1/100
结果完全相同）。本阶段 `inflate(agentShape, clearance)` 生成有效碰撞形状用于窄相 CCD：
- Sphere：r+clearance。
- BoxShape：保守外接球（半径=半对角线+clearance，球心在原点+偏移补偿），证明包围真实 box。
- 其他几何：不能保守扩张 → UNSUPPORTED（不静默忽略）。

## 2. 静态与动态一致

GeoPath3D.validateTemporal 的静态验证用真实轨迹采样点 + 同一 policy；动态验证用同一 effective shape。
参数显式传给验证器（不再硬编码默认）。

## 3. 单调性

`c2≥c1` 时更大 clearance 不会使原本碰撞变安全。
`KinematicConsistencyTest.clearanceMonotonicity` 验证：c=0 碰撞时 c=2 仍碰撞。
测试覆盖 clearance=0（直接用原形状）、正值、极端大值、非法输入（构造器拒绝负值/NaN）。

## 4. 状态

已实现+已测试：球形/Box 保守膨胀、单调性、非法输入拒绝。
未验证：其他几何（Compound 等）的 clearance 扩张（显式 UNSUPPORTED）。
