# 第十一阶段：生成验证语义统一与 API

## 1. 四态语义

- GENERATED：轨迹生成成功（显式段+可行性+真实几何静态验证通过），但尚未完成完整时空验证。
- VALIDATED：静态与动态安全验证均通过（通过 generateAndValidateTemporal 或 validateTemporal）。
- INVALID：明确违反约束或发生碰撞。
- UNSUPPORTED：当前系统不能证明安全（时间模型/加速度/误差/窗口/形状/状态任一项不明）。

不再把"生成成功"等同于"时空安全通过"——这是第十阶段 VALIDATED 语义混淆的修复。

## 2. 统一 API

`GeoPath3D.generateAndValidateTemporal(path, env, agentShape, clearance, vp, startTime, resolver)`
一次调用完成生成 + 完整验证，调用方无需猜测调用顺序。
`GeoPath3D.validateTemporal(traj, env, agentShape, clearance, vp, t0, t1)` 用显式 vp（不再硬编码 defaults）。

## 3. 速度配置一致性

生成与验证使用同一 VelocityProfile ——vp 显式传参，自定义速度上限不会被默认配置替代。
`KinematicConsistencyTest.unsupportedVelocityProfilePropagatesToValidator` 用 vp=(20,30,30) 生成+验证通过。

## 4. 静态验证真实轨迹

validateTemporal 对真实轨迹段采样点构造 Path 做静态验证，不再只查 sourcePath。
revision 用 sourcePath 校验，轨迹几何与快照一致才继续。

## 5. 空间宽相

`TemporalEnvironmentSnapshot.candidatesOver(AABB sweptBounds, t0, t1)` 时间+空间双过滤：
boundsOver 不可靠/抛异常的对象一律保留（宽相可误报不可漏检）。
实测 500 障碍剔除 496 个，只 4 个进窄相（见 PERFORMANCE.md）。

## 6. 快照不可变性

防御性复制 + boundsOver 只在窄相前调用；MotionSegment 为不可变值对象。
无法冻结的自定义动态障碍模型可通过契约拒绝时空验证（不静默接受）。

## 7. 状态

已实现+已测试：四态语义、统一 API、vp 一致、真实轨迹静态验证、空间宽相。
未验证：异步/并发调用、自定义障碍深层冻结（契约层面，未强制）。
