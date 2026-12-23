# GeoPath3D 第二十一阶段架构审计（Phase 21 第一阶段）

审计对象：`1c22212`（Phase20 完成基线）。结论先行：现有链路存在任务书指出的三处断层，另外发现两处任务书未点名的隐患。

## A. 状态空间不一致（证实）

- `PlanningState` 只有 `position`；`GridNeighborGenerator` 每个邻居都是 `MotionPrimitive.translate`，规划器不做任何速度/运动状态判断。
- `MotionBody`/`MotionStateMachine` 独立存在（position+velocity+GROUNDED/AIRBORNE），只被 `trajectory` 层使用；规划器与 `PathValidator` 都不知道它。
- 因此同一位置在不同速度下后继不同（空中带水平速度与静止起跳落点不同），但现有搜索无法表达；只有把每个动作做成**确定起止状态的宏**（结束时速度为确定值）时 position-only 搜索才成立。
- 结论：Phase21 的动作模型必须为每个动作定义明确的起始/终止状态与速度；跳跃/下落宏的终止条件是「落地且速度归零/竖直速度归零且水平受控」，否则不能当普通邻居。

## B. 路径与轨迹验证不一致（证实）

- `PathValidator.validate`：逐段对 `profile.collisionShape()` 做直线 sweep（`sweepAgainstEnvironment`）+ 每段端点 checkFree + `SupportModel.unsupportedFraction(from,to)` 要求全程地面支撑。
- `TrajectoryValidator`：只检查 `DynamicObstacle`，不检查静态环境碰撞/支撑/起跳/落地。
- `TrajectoryGenerator.generate` 把折线每段用三角/梯形速度剖面参数化后，又用 `PathValidator` 验证折线，再 `stateResolver.resolve`；`MotionStateResolver` 可返回 null → UNSUPPORTED。
- 多重解释风险：`PathSegment.primitive()` 在 `Path.of` 里是 TRANSLATE 直线；`TrajectorySegment` 用 p0+v0t+0.5at²；`PathValidator` 只用起终点直线 sweep。对普通 WALK 三者一致（起点终点速度 0 的剖面仍在同一直线上），但对 JUMP/FALL 直线 sweep 是错的，必须走新的动作轨迹验证。
- 结论：建立验证契约——几何路径验证只负责 WALK/STEP_UP/STEP_DOWN（且 STEP_* 用宏轨迹验证）；JUMP/FALL/LAND 必须由时间轨迹验证器逐 tick（或分段解析）检查静态环境碰撞、头顶空间、落点支撑；无法验证的运动类型返回 UNSUPPORTED，绝不当作无碰撞。

## C. 输入执行缺失（证实）

- `PlayerInputAdapter.InjectedInput.tick()` 固定 `jumping = false`，`apply()` 也固定 `jumping=false`。
- `NavigationExecutionController.Output` 只有 forward/sideways/yaw/release，无动作类型、阶段、跳跃时机。
- 控制器只有 waypoint 到达/偏离/前碰撞/支撑检查，`isFrontBlocked()` 用碰撞形状整体 bbox（`shape.getBoundingBox()`），对 CompoundShape 有空隙时会误判。
- 结论：扩展控制器输出动作阶段与 jump 标志；输入适配器增加受控 jump；`isFrontBlocked` 改用真实碰撞子形状；飞行/跳跃期间的走廊、版本检查、手动接管、非 RUNNING 释放都必须覆盖。

## D. 额外发现

1. `MinecraftPlayerProfiles` 的 `maxUpStep(0.6)` 是假设值，注释写 vanilla step height；实际 1.21.1 `LivingEntity.getStepHeight()` 读 `EntityAttributes.GENERIC_STEP_HEIGHT` 属性（默认值需查源码），`Entity.move()` 的 `adjustMovementForCollisions` 用 `getStepHeight()` 对 stretch 后盒子找碰撞面高度（`collectStepHeights`），并且只有在水平位移被挡、或向下运动被挡（`groundCollision` 且 onGround）时才尝试；step-up 需要上方 `getStepHeight()` 空间无碰撞，落地后把 minY 修正到步高。需要按目标版本源码确认属性默认值（默认 0.6 可在 `EntityAttributes` 查到），核心不得硬编码。
2. 现有 `maxDownStep(3.0)` 允许任意 3 格高度差直线平移——这是几何连接，不是下落动力学；Phase21 必须改为 FALL 动作轨迹验证（下落耗时、落地速度、落点支撑）。

## E. 目标版本真实物理（Minecraft 1.21.1 Yarn，`javap` 反编译确认）

- `LivingEntity.getStepHeight()` = `getAttributeValue(GENERIC_STEP_HEIGHT)`；`getJumpVelocity()` = `getAttributeValue(GENERIC_JUMP_STRENGTH) * 1.0 * getJumpVelocityMultiplier() + getJumpBoostVelocityModifier()`。
- `LivingEntity.travel(Vec3d)` 非水/非飞分支：
  1. `applyMovementInput(input, friction)`：`updateVelocity(getMovementSpeed(friction), input)`（地面 `getMovementSpeed(friction)=getMovementSpeed()*0.21600002/f³`；空中 `getOffGroundSpeed()=0.02`，玩家骑乘 0.1*speed），`move(SELF, velocity)`；
  2. `vy' = (vy - gravity) * 0.9800000190734863`（无悬浮/无慢降），水平 `vx' = vx * 0.91`，`vz' = vz * 0.91`（地面乘方块 slipperiness，空中 0.91）；
  3. `move(SELF, velocity)`，并设置 onGround。
- `Entity.move`：`adjustMovementForCollisions` 按 Y→X/Z 顺序解算碰撞，落地时 `setOnGround(true)`；`jump()` 直接 `setVelocity(vx, jumpVelocity, vz)`（疾跑时额外加 0.2 水平）；自动跳跃在 `ClientPlayerEntity.tickMovement` 里当 `input.jumping` 且 `isOnGround` 时调 `jump()`。
- 结论：跳跃不是抛物线 `y = y0 + v t - 0.5 g t²` 的连续模型；正确模型是逐 tick 离散：先应用水平输入速度、再减重力乘 0.98、再乘水平阻力、再碰撞解算、落地检测。独立参考必须实现这套离散更新（不复用被测代码），并逐 tick 与真实客户端对照。

## F. 审计后的实施顺序

1. 核心统一动作模型：`ActionKind{WALK,STEP_UP,STEP_DOWN,JUMP,FALL,LAND}`、`Action`（起点/终点、时间、初末速度、运动状态、动作特定参数）、`ActionTrajectory`（逐 tick 离散轨迹）。
2. 核心 `MinecraftFree` 的台阶/楼梯动作生成与验证（真实碰撞子形状、头顶空间、落脚支撑、高度上限）。
3. 核心跳跃/下落动力学 `JumpDynamics`（参数由 profile 提供，核心不含 MC 常量）+ 独立参考 `IndependentJumpReference`（测试包，独立实现）+ 差分统计。
4. `PathValidator` 契约扩展：对动作类型分发；未知/无法验证→UNSUPPORTED。
5. `NavigationExecutionController` 动作阶段（PREP/JUMP_WINDOW/ASCENDING/DESCENDING/LANDING）、跳跃输入与落地确认；Fabric 输入适配 `jumping`、`isFrontBlocked` 子形状、走廊覆盖飞行弧。
6. 真实客户端验收 + Phase19/20 回归 + 性能。
