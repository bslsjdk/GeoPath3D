# 第九阶段：时空轨迹验证器

## 1. 独立验证器

新增 `trajectory/TrajectoryValidator`（独立于 Planner，不让 Planner 自验自产）：
- `validate(Trajectory, List<DynamicObstacle>, t0, t1)` 返回 Validation(valid, reason)。
- 轨迹自身约束：时间严格递增、速度 ≤ vmax。
- 动态碰撞：逐段（不止采样点）用 DynamicCollisionDetector 扫掠，用 agent 包围球做保守检测。
- 预测窗口：段超出 obstacle.validFrom/validTo 则拒绝（不把窗外预测当事实）。
- 失败原因明确（time/speed/dynamic collision/prediction window/unsupported）。

## 2. 时间参数模型

Trajectory 的点含 (position, velocity, time, motionState, heading)。段间用**恒定速度插值**
（p(t)=p0+v·Δt），这是保守近似：真实轨迹若有加速度，段内可能偏离，但 CCD 用包围球 +
段扫掠覆盖线性段。加速度/加加速度曲线未逐点建模（标未验证）。

## 3. 关键发现（架构审计）

主链 `TrajectoryGenerator.generate(path, env)` 的 **env 参数是死参数**——全文未用，
内部 validate 用注入的静态 validator 且 `ignoreRevision=true`。审计探针实测：
用 snapshot s1 生成、配 s2 的 validator 仍返回 validated=true。这是真实能力缺口——
"轨迹被动态环境验证"在主链并未实现。TrajectoryValidator 填补了验证能力，但尚未接入主链
（无调用方），标"已实现未集成"。

## 4. motionState 一致性

审计发现 TrajectoryGenerator 把 motionState 恒置 GROUNDED（行64/84），
MotionStateMachine 的真实重力逻辑未接入轨迹层。时间参数与运动状态不一致，标未验证。

## 5. 测试（5 个，全绿）

- 直线无障碍通过。
- 时间不递增拒绝。
- 速度超 vmax 拒绝。
- 横穿动态障碍被逐段检测（不靠采样点）。
- 预测窗口边界拒绝。

## 6. 状态

已实现：TrajectoryValidator + 5 测试。
已验证：时间/速度/动态碰撞/窗口四类约束。
未验证：加速度曲线、motionState 一致性、主链集成（env 死参数待修）。
暂缓：TemporalEnvironmentSnapshot 不可变快照结构（当前用 DynamicObstacle 列表替代）。
