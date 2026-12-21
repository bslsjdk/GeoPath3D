# 第十一阶段：统一轨迹运动学模型

## 1. 核心改动：显式运动段

新增 `TrajectorySegment`（不可变值对象），四种类型：CONSTANT_VELOCITY / CONSTANT_ACCELERATION /
STATIONARY / UNSUPPORTED。数学定义：
- p(τ)=p0+v0τ+½aτ²，v(τ)=v0+aτ，0≤τ≤dt。
- 恒速段 a=0；静止段 v0=a=0。

`Trajectory` 现在携带 `segments()`（显式段序列）+ `startTime()` + `duration()=end-start`。
生成器、验证器、CCD 三者共用 TrajectorySegment，消除"生成器加速、验证器猜恒速"的不一致。

## 2. 时间轴统一

- 生成器接收 `startTime`（绝对时间基），默认 0 兼容旧调用。
- 非零起始时间测试：`Trajectory.ofSegments([seg@100])` → startTime=100、endTime=102。
- `TemporalEnvironmentSnapshot.validFrom/validTo` 与轨迹时间同基准。
- duration=last-first，不再用最后节点时间当 duration。

## 3. 节点/段速度语义

- 节点速度 = 该点瞬时速度（v0/v1），段用显式段模型解释。
- 验证器同时检查点速度（含 i=0）和段速度/加速度上限。
- 段首尾连续：split(tm) 保证 p/v 连续、时间无缝。

## 4. 不变量（已验证）

时间严格递增、位置/速度/加速度/朝向有限、段首尾连续、无瞬时位置跳跃、
加速度≤maxAccel、减速度≤maxDecel、速度≤maxSpeed、段时长与总时长一致。
`KinematicConsistencyTest` 9 个测试覆盖。

## 5. 状态

已实现+已测试：显式段、时间轴、速度语义、不变量。
未验证：段内加速度的真实连续 CCD（用保守子区间近似，见 KINEMATIC-CCD.md）。
