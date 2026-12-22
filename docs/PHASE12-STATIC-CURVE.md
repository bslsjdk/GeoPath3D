# 第十二阶段：静态真实曲线验证

## 1. 修复内容

旧实现：每段只采端点位置构造 Path 交 PathValidator 做直线 CCD——只证明端点连线安全。
新实现：静态障碍通过 `StaticAsDynamic`（零速、零误差、STATIC 运动段）适配成 DynamicObstacle，
用与动态验证**同一个** TrajectoryValidator 的 CCD 验证真实曲线（恒加速段用保守子区间）。
静态和动态共享：同一 Agent 有效几何、同一 clearance、同一 ContactPolicy、同一 CCD。

## 2. 数学依据

静态物体 = 速度 0 的恒速障碍特例。恒加速轨迹 vs 零速障碍的相对运动仍是
r(τ)=r0+v0τ+½aτ²，用 δmax=|a|h²/8 保守子区间膨胀，可证明不漏检（见 PHASE11-KINEMATIC-CCD.md）。
弦线近似只证明连线安全，对弯曲轨迹不充分——本修复消除该缺口。

## 3. 曲线漏检测试

任务书给定曲线 p0=(-1,1,0), v0=(2,0,0), a=(0,-4,0), T=1，在内部曲线点 (0,0.5) 放小静态球：
端点连线在 t=0.5 处 y=-1，离障碍很远，直线 CCD 会漏；真实曲线 y=0.5 命中。
`Phase12BroadPhaseTest.staticCurveInteriorCollisionDetected` 断言 INVALID，通过。
另覆盖：内部相切、内部擦过、保守误报、窗口只覆盖中段、多段衔接（已有测试）。

## 4. 状态

已实现+已测试：静态真实曲线 CCD、统一几何/policy、曲线内部碰撞检出。
