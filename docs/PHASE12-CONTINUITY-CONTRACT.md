# 第十二阶段：运动段连续性与状态契约

## 1. 段连续性（P0）

TrajectoryValidator 现在强制检查相邻段：
- 时间连续 |t_{i+1,0}-t_{i,1}|≤1e-9。
- 位置连续 |p_{i+1,0}-p_{i,1}|≤1e-6+1e-6·scale。
- 速度连续 |v_{i+1,0}-v_{i,1}|≤1e-6+1e-6·scale。
- 有限值：段的 p0/v0/a/p1/v1 全部有限。
容差用绝对+相对组合，有数值依据，不是随意放大。

当前系统无冲击/瞬时跃迁模型，速度跳变默认拒绝。未来引入需显式运动事件。

## 2. Resolver 状态持久化（P1）

`Trajectory.ofSegments(..., states)` 新增带状态列表的工厂。生成器把 resolver 对每个段起点+
终点的结果真正写入轨迹节点，不再无条件 GROUNDED。AIRBORNE 测试通过；null 仍 UNSUPPORTED。

## 3. 加减速正确区分（P1）

g(τ)=v0·a+|a|²τ（恒加速下线性）。g>0 加速用 maxAccel，g<0 减速用 maxDecel，
区间内变号（先减后增）用 min 保守。测试用不对称参数 amax=2/dmax=10，|a|=5 加速场景被正确拒绝。

## 4. ContactPolicy 统一（P1）

TrajectoryValidator 构造器接收 ContactPolicy，不再硬编码 TOUCHING_IS_COLLISION；
GeoPath3D 通过实例 policy 传入。三几何关系×两策略语义一致（另见 PHASE10-CONTACT-SEMANTICS.md）。

## 5. 测试

Phase12DefectReproTest 6 个（4 个修复前失败）、Phase12BroadPhaseTest、KinematicConsistencyTest 等。
