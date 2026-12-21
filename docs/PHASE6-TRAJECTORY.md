# 第六阶段：轨迹生成与运动可行性接口

## 1. 正式接口

新增 `io.geopath3d.trajectory` 包（独立于现有几何规划器）：
- `TrajectoryPoint(position, velocity, time, motionState, heading)`：带时间的运动状态点。
- `Trajectory`：点序列 + 总时长 + 来源 Path + 验证状态 + 回退原因。
- `VelocityProfile`：速度/加速度/减速度/最大转向角速度/转向权重（**放在轨迹层，不进 core**）。
- `TrajectoryGenerator.generate(Path, EnvironmentSnapshot)`：几何路径 → 时间参数化轨迹。
- `TimeAwarePlanner`：可选的时间感知搜索原型（见 PHASE6-ALGORITHMS.md）。

数据流：几何 A*/DirectPath → Path（已验证）→ TrajectoryGenerator → Trajectory（复验）→ 执行。
两层解耦，不重写 A*（理由见 PHASE5-TRAJECTORY.md、PHASE6-ALGORITHMS.md）。

## 2. 轨迹生成规则

- 梯形速度曲线：每段按 vmax 行驶，速度变化受 maxAccel/maxDecel 约束（近似按段处理）。
- 转向限速：拐角处 heading 变化 Δθ 需满足 Δθ ≤ ω_max × 该段行驶时间；否则降速。
- 时间单调递增（实测断言）。
- 速度不超过 vmax（实测断言）。

## 3. 安全护栏（任务书要求）

1. 不瞬间改变速度——加减速约束（近似段级）。
2. 不瞬间改变朝向——转向限速（maxTurnRate）。
3. 满足移动体几何约束——复用 Path 的 waypoints（源自已验证几何路径）。
4. 必须经过碰撞验证——生成后用 PathValidator 复验（ignoreRevision=true）。
5. 失败安全回退——复验失败时输出基于**原始已验证路径**的保守轨迹（30% 速度），
   并标记 `validated=false` + `fallbackReason`，绝不把失败轨迹当成功。

测试覆盖：直线、时间单调、急转降速、穿墙路径回退、几何长度≠轨迹时长。5/5 通过。

## 4. 几何路径合法但运动不可执行的反例

- 急转弯：几何上两段合法，但 maxTurnRate=0.5 rad/s 时 180° 转向需要时间，直线段太短无法完成 → 原型降速但仍输出；严格运动学下应拒绝（标部分验证）。
- 减速不足：短距离内从 vmax 减到 0 不满足 maxDecel → 原型按段近似，未做完整制动距离检查（标未验证，技术债）。
- 空中落点：MotionStateMachine 的 swept landing 保证落到支撑面，但"落到指定目标面"需轨迹层闭环控制，未实现（标暂缓）。

## 5. 状态

- **已实现**：TrajectoryPoint/Trajectory/VelocityProfile/TrajectoryGenerator + 5 测试。
- **已验证**：时间单调、速度上限、急转降速、穿墙回退、长度≠时长。
- **部分验证**：急转严格可行性。
- **未验证**：完整制动距离、空中落点闭环、真实机器人执行。
- **暂缓**：时间感知 A* 替换（保留两层）。
