# 第九阶段：时空搜索算法研究

> 日期：2026-12-21。范围：**只写本文**，不改源码、不改其它文件、不推 git。
> 原则：严格区分「当前代码里真实存在的状态/转移」与「通用时空算法的建模推断」；每条结论标**状态**并给出**数学依据 / 实验数据**。所有实验程序与输出仅在 `/tmp`，驱动真实项目类。
> 状态标记：`[已验证]` / `[部分验证]` / `[未验证]` / `[已发现问题]` / `[设计结论]` / `[未执行+原因]`。
> 环境：JDK 21.0.13.1，手机 proot（≤3G 内存，无 Gradle daemon）；`javac -proc:none -Xlint:none -J-Xmx512m -cp /tmp/gp3-out` / `java -Xmx512m`。`/tmp/gp3-out` 中 `.class` 时间戳 `1797874634` 晚于全部指定源码（最新 `GridSearchPlanner.java` 为 `1797873338`），为当前版本。实验：`/tmp/gp9-temporal/TemporalExperiment.java` → `output.txt`（退出码 0），`/tmp/gp9-temporal/HeuristicProbe.java` → `heuristic-output.txt`（退出码 0）。

## 数据来源

| 缩写 | 含义 |
|---|---|
| S1 | 源码静态阅读：`planning/GridSearchPlanner.java`、`trajectory/TimeAwarePlanner.java`、`trajectory/Trajectory.java`、`trajectory/TrajectoryPoint.java`、`replan/PathReplanner.java`；旁证 `trajectory/VelocityProfile.java`、`planning/GridSpec.java`、`dynamic/{DynamicWorld,ConstantVelocityObstacle,DynamicObstacle}.java`、`collision/{ContinuousCollisionDetector,DynamicCollisionDetector,SweepResult}.java`、`movement/{MovementProfile,SupportModel}.java`、`motion/MotionStateMachine.java`、`path/Path.java`。 |
| S2 | `/tmp/gp9-temporal/TemporalExperiment.java` → `output.txt`：时间扩展 A* 研究原型（BFS 最短时间）+ 真实 `ContinuousCollisionDetector` 扫掠 + 真实 `TimeAwarePlanner`/`GridSearchPlanner` 对照。 |
| S3 | `/tmp/gp9-temporal/HeuristicProbe.java` → `heuristic-output.txt`：用 `VelocityProfile.defaults()` 的解析数值核对 `h_t=d/vmax` 在等待/转向/加速/制动/时间窗/限速下的可采纳性。 |
| S4 | 既有文档：`docs/PHASE6-ALGORITHMS.md`、`docs/PHASE7-STATE-DOMINANCE.md`、`docs/PHASE8-ANYTIME-DESIGN.md`、`docs/PHASE6-STATE-SPACE.md`、`docs/PHASE5-TRAJECTORY.md`。 |

**S1 关键事实（逐行核对）**：

- `GridSearchPlanner`（`GridSearchPlanner.java:42-55,124-128,233-241`）的节点键 `key()` **仅 cell 坐标** `(ix,iy,iz)`；虚拟起终点 pos 作为 key 前缀。无 `θ`、无 `t`、无 `v`、无 `m`。26 邻域 + 可选 any-angle 捷径，每条边由 `ctx.checkMove` / `ProfileMotionChecker` 做连续几何 CCD。启发式 `h=Euclidean`（`GridSearchPlanner.java:316-324`），最优停止 `fMin >= bestGoalCost - 1e-12`（`:172-176`），代价是**几何长度**而非时间。
- `TimeAwarePlanner`（`TimeAwarePlanner.java:28,55,67-128,144`）：状态键 `Key(ix,iy,iz,h)`，`h∈0..7` 离散朝向，固定 `iy` 平面 8 邻域；边权 `c = dist/vmax + turnWeight·|Δθ|/maxTurnRate`，其中 `dist` 用 `Vector3.distance`、`vmax=vp.maxSpeed()`；启发式 `h=dist/vmax`。**没有时间维 `t`、没有等待动作、没有速度维 `v`、没有 motionState、没有动态障碍**，只把时间当作路径代价标量。最优停止 `open.peek().f >= bestGoalTime - 1e-12`（`:90`）；最终路径经 `PathValidator.validate(raw, true)` 复验（`:138`）。
- `Trajectory`（`Trajectory.java:8-35`）只是 `List<TrajectoryPoint>` + `duration` + `sourcePath` + `validated/fallbackReason` 的不可变容器；`TrajectoryPoint`（`TrajectoryPoint.java:7-17`）是 `(position, velocity, time, motionState, heading)` record，仅校验非空与 `time` 有限。**两者都不参与搜索**，也没有等待/驻留段的显式表示。
- `PathReplanner`（`PathReplanner.java:47-107`）：逐段验证旧路径找第一个失效段 → 从 pivot 局部重规划 → 拼接后全量复验 → 失败则回退从原起点全量重规划。注释明确「This is NOT D* Lite / LPA*」，无持久搜索图、无时间维、无规划结果缓存；比较的是**环境快照 revision 下的几何有效性**（`PathValidator.validate(oldPath, true)`），而非时刻有效性。
- `DynamicWorld`（`DynamicWorld.java:17-57`）只发布离散不可变 `EnvironmentSnapshot(revision, objects, bounds)`；`ConstantVelocityObstacle`（本阶段并行新增、未编译进 `/tmp/gp3-out`）提供 `transformAt(t)` 与 `boundsOver(t0,t1)`，预测窗外 `errorAt(t)=NaN` 且须保守处理。`DynamicCollisionDetector` 用相对速度把双运动体折算为静态扫掠，但**目前没有任何 planner 调用它**。
- `VelocityProfile.defaults()` = `(maxSpeed=5, maxAccel=8, maxDecel=10, maxTurnRate=π, turnCostWeight=1)`（`VelocityProfile.java:24`），是全局能力参数，不在搜索状态内（S4 PHASE7 §S1）。

---

## 1. 状态空间规模与膨胀控制

### 1.1 理论规模

$$|S| = 64 \times 64 \times 16 \times 8 \times 20 \times 8 = 83\,886\,080 \approx 8.39\times 10^7$$

其中 `x,y` 各 64、`z` 16、朝向 `θ` 8、时间片 `t` 20、速度档 8。若含 `MotionState∈{GROUNDED,AIRBORNE}` 再 ×2 = `1.68×10^8`；若速度档取 8 且时间片按 20 计已在上式，若将时间片细化到 40、速度档 8 则 `1.68×10^8`。`[已验证：算术]` S3 `HeuristicProbe` 输出 `64*64*16*8*20=10485760`、`*8=83886080`；额外 8 速度档 → `671088640 ≈ 6.71×10^8`。

### 1.2 理论 ≠ 实际搜索规模

`[已验证：源码 + 实验]` 当前**没有任何算法枚举上述 8.39×10^7 节点**：

- `GridSearchPlanner` 实际状态数 ≤ `64×64×16 = 65 536`（位置-only，且仅限 `bounds` 内可达 cell）；固定场景实测 `expanded=5..9`（S2 `gate-as-static GridA*`）。
- `TimeAwarePlanner` 实际状态数 ≤ `65 536 × 8 = 524 288`（离散朝向但时间只作代价）；固定场景实测 `expanded=9..26`（S2 / S4 PHASE6）。
- 数学上，A* 在可采纳+一致启发式下只展开 `g(n) < C*` 且 `f(n) ≤ C*` 的节点子集；在起点到终点近似直线、无障碍/少障碍时展开数接近路径长度 O(L)，而非 `|S|`。S2 中 `start=(4,0,0)→goal=(9,0,0)` 距离 5、真实 `GridSearchPlanner` 仅 `expanded=5`，`TimeAwarePlanner` 仅 `expanded=9`，与 `|S|=8.39×10^7` 相差 7 个数量级。
- 但**最坏情况**（开放大空间 + 弱启发式 + 长时间预算 + 通过性频繁反转）AO 支路确实可逼近 `|S|`，这正是需要避免的膨胀。

### 1.3 避免膨胀的四条具体约束（研究建议，非已实现）

| 约束 | 数学依据 | 状态 |
|---|---|---|
| 时间片量化 `Δt` 与预测窗外禁止外推 | `DynamicObstacle.validTo` 之外 `errorAt=NaN`，窗外节点不可判安全；`T/Δt` 直接决定时间维乘数 | `[已验证：源码]` S1 `ConstantVelocityObstacle.java:35-43` |
| 只在「障碍可能影响」的局部时空窗口展开 `t` | 若 `(x,y,z)` 在任意未来时刻都不与任一动态障碍的 `boundsOver(t0,T)` 相交，则该位置无需复制时间片 | `[设计结论]`，未实现 |
| 保留精确态支配（同 `(p,v,m,θ,t)` 留最小 `g`） | S4 PHASE7 定理 D1：确定转移 + 精确态相等 ⇒ 可安全剪枝；binned 近似（D2）未验证不变性，禁止启用 | `[已验证]` S4 PHASE7 §1.4/§3 |
| 时间维不进入默认规划器 | 当前默认 `GridSearchPlanner` 已把时间/朝向/速度全部投影掉；升级须 opt-in 且带开关对照 | `[设计结论]` |

---

## 2. 算法比较（含 SIPP 与连续几何 CCD 的兼容性）

### 2.1 总览

| 算法 | 状态表达 | 时间处理 | 完备性 / 最优性 | 与当前架构兼容性 | 状态 |
|---|---|---|---|---|---|
| 现有 `GridSearchPlanner` + 独立 `Trajectory` | cell `(x,y,z)` | 无时间；几何长度最优，事后配速 | 网格内完备 / 几何最优 | 当前默认；边由 CCD 验证 | `[已验证]` S1 |
| `TimeAwarePlanner`（时间感知原型） | `(cell, θ∈0..7)` | 时间作累计代价，无 `t` 维、无等待 | 离散图内完备 / 代价最优 | 独立类，不替换 A*；CCD 边验证 | `[已验证]` S1/S4 PHASE6 |
| **Time-Expanded A*** | `(cell, k)`，`k=⌈t/Δt⌉` | 显式离散时间片 + WAIT 边 | 在 `(Δt, 动作集)` 离散化下完备 / 离散最优 | 需接入动态 CCD；S2 已做 `/tmp` 原型 | `[部分验证]` S2 |
| **SIPP**（Safe Interval Path Planning） | `(cell, safe interval [t_a,t_b])` | 每 cell 存「无障碍安全时间区间」压缩时间状态 | 连续时间内完备 / 时间最优（在离散位置+恒定速度假设下） | **需做区间↔连续几何映射**，见 §2.2 | `[设计结论]` + `[部分验证：映射分析]` |
| 时空 A*（连续时间 + 运动基元） | `(p,v,m,θ,t)` 连续 | 边为带时间参数的运动基元，CCD(相对速度) 验边 | 运动基元集完备 / 连续时间近似最优 | 与 `DynamicCollisionDetector` 相对速度扫掠天然契合，但状态爆炸 | `[未执行+原因]` 见 §6 |
| 轨迹采样 / State Lattice | 预生成时参数化 maneuver | 每条 maneuver 自带到达时间 | 概率完备 / 采样最优 | 需预生成库，项目无此设施 | `[未执行+原因]` 见 §6 |
| 事件驱动搜索 | `(cell, event index)` | 只在障碍开始/结束遮挡的事件时刻分支 | 事件划分完备 / 事件粒度最优 | 需动态障碍的遮挡事件表，项目尚无 | `[未执行+原因]` 见 §6 |
| 分层时空（几何层 + 时间层） | 上层几何路径 + 下层时窗配速 | 上层忽略时间，下层对给定几何路径求可行到达时间 | 上层最优 ≠ 全局最优（可能错失仅等待可达解） | 可用现有 `GridSearchPlanner` + 新调度层，工程代价低 | `[设计结论]` |

### 2.2 重点：SIPP 与当前连续几何 CCD 的兼容性

**SIPP 原生假设**（`[设计结论]`，基于算法定义）：位置是离散 cell/waypoint，agent 在每个 cell 内以已知速度或「驻留」通过；每个 cell 预先计算**安全时间区间** `I_c = [t_open, t_close]`，表示障碍在该 cell 上的占用补集。搜索节点 `(c, I_c)`，边 `(c,I)→(c',I')` 当且仅当存在 `t∈I, t'∈I'` 使 `t' = t + travelTime(c,c')`，且区间端点做最小等待推导。时间状态被压缩为「每 cell 若干区间」，而非 `T/Δt` 个副本。

**当前 CCD 的现实**（`[已验证]` S1）：
- `ContinuousCollisionDetector.sweep(moving, start, translation, obstacle, obstacleTransform, policy)` 的输入是**纯几何平移向量**，不含绝对时间；返回 `tContact∈[0,1]` 是扫掠比例而非绝对时刻。
- `ProfileMotionChecker` / `PathValidator` 走的是 `EnvironmentSnapshot` 静态几何；不存在「某 cell 在 `[t_a,t_b]` 安全」的查询接口。
- 并行新增的 `DynamicCollisionDetector.sweep(agent, agentStart, agentVelocity, obstacle, t0, t1, policy)` 才首次支持绝对时间区间，用相对速度 `v_rel = v_agent - v_obs` 把双运动体折算为一次静态扫掠，**但 rotation 显式 UNSUPPORTED，且窗外返回 `unsupported`**。

**映射方案（离散格 + 区间 → 连续几何）**，状态 `[部分验证：映射分析]` / `[未执行：未实现]`：

1. **几何占位区间**：对 cell `c` 与动态障碍 `o`，扫掠「agent 静止于 `c`」对 `o(t)` 的占用。对 `ConstantVelocityObstacle`，`o` 的变换是 `start + v_obs·(t-validFrom)`，在 cell 邻域内可求解析穿越时刻 `t∈[t_a,t_b]`；相邻时刻占位集合的补集即 `I_c^o`。对所有 `o` 取交得 `I_c = ⋂_o ([validFrom,validTo] \ Occ_c^o)`。
2. **边（转移）安全区间**：对相邻 cell `c→c'`，不能只看端点 cell；必须用 `DynamicCollisionDetector` 在相对运动下扫掠整条平移轨迹，得到「出发时刻 `t` 的禁止集合」`Forbidden_{c→c'}(t)`（即 `∃τ∈[t,t+T_edge]` 使相对扫掠命中）。安全出发区间 = `I_c ∩ (I_{c'} ⊖ T_edge) \ Forbidden_{c→c'}`。
3. **连续性差异**：SIPP 原型的 `T_edge` 由格距/速度唯一确定；本项目的 `ProfileMotionChecker` 还要检查 `maxHorizontalStep / maxUpStep / maxDownStep / maxSlopeRadians / requiresGroundSupport`（`MovementProfile.java:75-85`、`SupportModel.java:71-89`），且 `TrajectoryPoint` 带 `velocity/motionState/heading`。因此**同一个 cell 对在不同速度/运动状态下有不同 `T_edge` 与不同安全区间**，SIPP 的「每 cell 一组区间」必须扩展为「每 `(cell, motionState, heading)` 一组区间」，否则会把不可行边误判为安全。
4. **不兼容的硬边界**：`ContinuousCollisionDetector` 对非单位旋转返回 `unsupported`（`ContinuousCollisionDetector.java:46-55`）；`DynamicCollisionDetector` 同样拒绝旋转体且预测窗外不保真。SIPP 若遇到旋转障碍或窗外时间，区间必须截断为 `∅` 而不是线性外推。

**结论**：`[设计结论]` SIPP 的「安全区间压缩时间维」思想与本项目**可兼容，但不能直接套用**——必须把区间计算从「格点占位」升级为「相对速度连续扫掠 + 运动约束过滤」，且区间维度要带上朝向/运动状态。收益是把时间维从 `T/Δt` 个副本压到每状态 `O(#动态障碍)` 个区间；代价是需要新增「按时刻查询安全区间」的 CCD 包装层（本阶段不改源码，故 `[未执行+原因]`）。

---

## 3. 等待动作：合法性与安全条件

当前 `TimeAwarePlanner` 的 8 邻域循环（`TimeAwarePlanner.java:112-127`）**没有 `(dx=0,dz=0)` 自环**；`GridSearchPlanner`（`:233-241`）显式 `if (dx==0 && dy==0 && dz==0) continue`；`Trajectory`/`TrajectoryPoint` 允许相邻两点位置相同但速度/时间不同（无显式禁止），不过没有任何规划器生成这样的段。**因此「等待」在当前代码中不存在，不能默认任意位置可等待。**

若引入 WAIT 动作，必须逐项满足以下 6 个条件（全部 `[设计结论]`，其中 C1/C2/C3 有源码依据）：

| # | 条件 | 数学/源码依据 | 状态 |
|---|---|---|---|
| W1 | **当前位置在当前时刻几何无碰撞** | `PathValidator` 对零长度段调用 `checkMove(p,p)`（`GridSearchPlanner.java:88-92` 对起点同理）；动态障碍占位下须对 `[t,t+Δt]` 扫掠，不能只查瞬时 | `[已验证：源码]` |
| W2 | **等待期间保持支撑** | 若 `profile.requiresGroundSupport()`，`isSupported(profile,p)` 必须在整个 `[t,t+Δt]` 成立（`SupportModel.java:71-89`）；空中位置（AIRBORNE）不能原地悬停等待，除非有显式推进/悬停模型（项目无） | `[已验证：源码]` |
| W3 | **等待期间不受动态障碍影响** | 动态障碍 `o` 的 `boundsOver(t,t+Δt)` 或相对速度扫掠不得与 agent 相交；S2 中 gate 占用 `(5,0)@1` 时，WAIT 在 `(4,0)` 合法、在 `(5,0)` 必须拒绝 | `[已验证：实验]` S2 |
| W4 | **制动状态/速度归零合法** | 当前 `VelocityProfile` 有 `maxDecel=10`，但 `MotionStateMachine` 不积分水平制动（S4 PHASE7 §5）；若 agent 以 `v>0` 到达，WAIT 意味着先减速到 0，需停止距离 `d_stop=v²/(2·a_brake)`。高速态可能冲过等待点（S4 PHASE7 §3 反例：`v=8, a=10 → d_stop=3.2 m`） | `[已验证：源码 + 解析]` |
| W5 | **消耗时间预算** | WAIT 边代价 `Δt` 计入 `g(s)` 与总时间，且须满足 `t+Δt ≤ min(validTo, T_deadline)`；S2 实验 `TMAX=30` 即显式时间预算 | `[已验证：实验]` S2 |
| W6 | **等待后能安全启动** | `t+Δt` 时刻起，按目标速度 `v'` 的下一条边须通过 CCD；且 `v'` 从 0 加速需 `t_acc=v'/maxAccel`、距离 `d_acc=v'²/(2·maxAccel)`（defaults: `v'=5 → t_acc=0.625s, d_acc=1.5625m`），狭窄等待点可能不够加速距离 | `[部分验证：解析]` 项目无水平加速积分 |

**S2 实验对 W3 的直接证明**：gate 在 `k=1` 占据 `(5,0)`；从 `(4,0)@0` 出发，S1（无绕行、无后退）在禁用 WAIT 时 `NO_PATH`，启用 WAIT 时 `WAIT@1 → (5,0)@2 → ... → (9,0)@6`，共 6 步含 1 次等待。等待点在 `(4,0)` 合法，是因为 gate 不覆盖 `(4,0)`；若构造 gate 覆盖当前位置，WAIT 必须被拒绝（已由 `gateBlocksStand` 谓词实现）。

---

## 4. 时间启发式 `h_t = d / v_max` 的可采纳性重推

**不能直接复用 PHASE6 的结论。** PHASE6（`docs/PHASE6-ALGORITHMS.md` §2）的证明前提是：代价为 `c = ℓ/vmax + turnWeight·|Δθ|/ω_max`，无等待、无动态障碍、无时间窗、恒定 `vmax`、且 `h` 只对应「剩余直达边」。引入时间维后待证命题变为：

> 对当前状态 `s=(p,v,m,θ,t)` 与目标时间窗 `[T_lo,T_hi]`（若允许立刻到达则 `T_lo=0`），从 `s` 到目标的最小剩余耗时 $J^*(s)$ 是否满足 $h_t(s)=\|p-g\|/v_{\max} \le J^*(s)$？

### 4.1 重推（严格下界条件）

设剩余路径由 `N` 段组成，第 `i` 段欧氏位移 `‖Δp_i‖`、实际行驶长度 `ℓ_i ≥ ‖Δp_i‖`、速度上界 `v_i ≤ v_max`、耗时 `τ_i ≥ ℓ_i/v_max`（当 `v_i > 0`），并可能有等待 `w_i ≥ 0`、转向 `turn_i ≥ 0`、加减速额外耗时 `a_i ≥ 0`。则

$$J^*(s) = \sum_i (\tau_i + w_i + \mathrm{turn}_i + a_i) \;\ge\; \sum_i \frac{\ell_i}{v_{\max}} \;\ge\; \frac{\sum_i \|\Delta p_i\|}{v_{\max}} \;\ge\; \frac{\|p-g\|}{v_{\max}} = h_t(s)$$

最后一步是三角不等式。因此 **`h_t=d/vmax` 在「行驶速度处处 ≤ v_max、所有额外动作非负」的模型中始终可采纳**，等待/转向/加速/制动/动态障碍/目标时间窗只会**增大** `J*`、放宽 `h_t`，不会使其高估。

`[已验证：解析数值]` S3 `HeuristicProbe`（`vmax=5, ω_max=π, a=8, decel=10, d=5 → h_t=1.0`）：

| 情形 | 实际最优耗时 J | `h_t ≤ J`? | 松弛量 `J-h_t` |
|---|---|---|---|
| 1 纯匀速直行 | 1.0000 | true | 0.0000 |
| 2 强制等待 1 s | 2.0000 | true | 1.0000 |
| 3 转向 π 后直行 | 2.0000 | true | 1.0000 |
| 4 从静止加速（`a=8`, `t_acc=0.625s`, `d_acc=1.5625m`） | 1.3125 | true | 0.3125 |
| 5 到达时制动至静止（`dec=10`, `t_dec=0.5s`, `d_dec=1.25m`） | 1.2500 | true | 0.2500 |
| 6 目标最早到达 `T_lo=10 s` | 10.0000 | true | 9.0000 |
| 7 被迫低速 `v=1 m/s` | 5.0000 | true | 4.0000 |

### 4.2 但必须声明的失效边界（旧结论直接复用的真正风险）

1. **`[已发现问题：终止判据]`** PHASE6 的最优停止判据 `open.peek().f >= bestGoalTime - 1e-12`（`TimeAwarePlanner.java:90`）依赖 `h` 是**剩余直达边代价**的下界。若引入目标时间窗 `[T_lo,T_hi]`（例如必须不早于 `T_lo=10 s` 到达），`h_t=d/vmax` 仍是耗时的下界，却**不再对应任何合法直达边**——到达时间被下界 1.0 s 而非 10 s 约束，停止判据会过早触发或漏掉满足 `T_lo` 的解。S3 情形 6 显示 `h_t=1.0` 而 `J=10.0`，松弛量 9.0 s。修正：`h_t` 应改为 `max(d/vmax, T_lo - t)`（当 `T_lo` 为硬最早到达时刻且等待允许），并重新验证一致性。
2. **`[已发现问题：v_max 定义域]`** 若 `v_max` 取全局 `VelocityProfile.maxSpeed()` 而实际某些地形/模式允许更高速度（如坠落重力加速），`h_t` 仍可采纳但更松；反之若把 `v_max` 写成当前状态的瞬时速度或模式限速而实际可达更快，则 `h_t` 会高估、破坏最优性。S4 PHASE6 §2 已指出分模式 `vmax` 须按状态取上界。S3 情形 7 说明被动低速使下界极松（4.0 s 松弛）。
3. **`[已发现问题：动态障碍预测窗外]`** `DynamicObstacle.validTo` 之外 `errorAt(t)` 为 NaN，未来耗时无有限上界；此时 `J*` 可能为 `+∞`，`h_t ≤ +∞` 形式成立但 A* 的完备性不成立（无法判定可行），必须拒绝窗外节点而非依赖启发式。
4. **`[设计结论：一致性]`** `h_t=d/vmax` 对「移动一步 + 等待」满足一致性：移动 `Δ` 后 `h_t` 下降 `≤ dist/vmax ≤ 边耗时`；WAIT 边 `h_t` 不变而 `g` 增 `Δt ≥ 0`。故在**无时间窗**的纯耗时模型下，其可采纳且一致（h(n) ≤ c(n,n') + h(n')），A* 首次弹出目标即最优；但**加入 `T_lo` 后须按 §4.2-1 的新 h 重新证一致性**。

**重推结论**：`[已验证：数学 + 数值]` `h_t=d/vmax` 在「速度上界为全局 `vmax`、所有等待/转向/加减速非负、无硬最早到达时间窗」下**仍可采纳且一致**，且等待/转向/加速/制动/动态障碍/目标最晚期限都不会推翻它；**但目标最早到达时间窗 `T_lo` 会破坏 PHASE6 的最优停止判据**，必须改用 `max(d/vmax, T_lo - t)` 并重新验证（本阶段 `[未执行+原因]` 仅给修正式，未实现）。

---

## 5. `/tmp` 实验：等待 vs 绕行

**程序**：`/tmp/gp9-temporal/TemporalExperiment.java`，输出 `/tmp/gp9-temporal/output.txt`，退出码 0。所有墙体/门/agent 扫掠调用**真实** `ContinuousCollisionDetector.sweep(AGENT, ID.withTranslation(from), to-from, shape, ID, ALLOW_TOUCHING)`；对照调用**真实** `TimeAwarePlanner` 与 `GeoPath3D`/`GridSearchPlanner`。`Agent = BoxShape([-0.4,0,-0.4]..[0.4,1.8,0.4])`；动态门 `GATE = BoxShape([4.6,-0.5,-0.9]..[5.4,2.0,0.9])`，占据 cell `(5,0)` 仅当整数步 `k==1`；起点 `(4,0,0)`、终点 `(9,0,0)`，1 动作 = 1 s，`vmax=5`，几何下界 `h_t=5/5=1.0 s`。

### 5.1 场景 S1：只有等待能过（无绕行、无后退）

南北墙封死 `z=±1`，另在 `x=3,z=0` 放墙禁止后退到起点后方。到达 `(5,0)` 的自然时刻是 `k=1`，恰逢门闭合。

| 配置 | 结果 | 步数 | 等待次数 | 状态 |
|---|---|---|---|---|
| 禁用 WAIT | `NO_PATH (within TMAX=30)` | — | — | `[已验证]` S2 |
| 启用 WAIT | `(4,0)@0→WAIT@1→(5,0)@2→(6,0)@3→(7,0)@4→(8,0)@5→(9,0)@6` | 6 | 1 | `[已验证]` S2 |

**结论** `[已验证]`：等待是唯一可行解；无等待的时空图在此场景下完全不连通，禁用 WAIT 会误报不可达。

### 5.2 场景 S2：等待与绕行都可行

在 S1 基础上打开 `z=1` 的 `x=4..6` 绕行通道（南北边界外推到 `z=±2`，`z=1` 在 `x<4` 与 `x>6` 仍封闭）。

| 配置 | 路径 | 步数 | 等待 | z 向移动 | 状态 |
|---|---|---|---|---|---|
| 禁用 WAIT（必须绕行） | `(4,0)@0→(4,1)@1→(5,1)@2→(6,1)@3→(6,0)@4→(7,0)@5→(8,0)@6→(9,0)@7` | **7** | 0 | 3 | `[已验证]` S2 |
| 启用 WAIT（选等待） | `(4,0)@0→WAIT@1→(5,0)@2→(6,0)@3→(7,0)@4→(8,0)@5→(9,0)@6` | **6** | 1 | 0 | `[已验证]` S2 |

**数据解读**：等待 1 s 比绕行 3 次 z 向移动少 1 步（1 次等待 vs 3 次额外移动）。两者总时长均 ≥ `h_t=1.0 s`，与 §4.1 一致。这直接证明**等待动作不是绕行的冗余特例**：它既决定完备性（S1），也决定最优性（S2）。

### 5.3 关键对照：当前真实规划器看不到时间维

把门当作**静态障碍**放进 `EnvironmentSnapshot(rev=1, [GATE])`，起点 `(4,0,0)`→终点 `(9,0,0)`：

| 真实规划器 | 结果 | expanded | 路径长度 | 状态 |
|---|---|---|---|---|
| `TimeAwarePlanner` | `success=true` | 9 | — | `[已验证]` S2 |
| `GridSearchPlanner(ASTAR)` | `SUCCESS` | 5 | 7.4721 | `[已验证]` S2 |

**发现** `[已发现问题]`：两者都返回成功，因为静态快照下 spectral 门只挡某一瞬间的 cell，而它们**根本没有时刻概念**——既不会在 `k=1` 拒绝进入 `(5,0)`，也不会生成 WAIT。因此 S1/S2 的时空解**不能由当前任何规划器产出**；时间维与等待动作是真实能力缺口，不是参数调节问题。

---

## 6. 未执行 / 未验证项及原因

| 项目 | 状态 | 原因 |
|---|---|---|
| Time-Expanded A* 与真实 `DynamicCollisionDetector` 集成 | `[未执行+原因]` | 本阶段只写报告、不改源码；`DynamicCollisionDetector` 为并行新增且未编译进 `/tmp/gp3-out`，S2 原型只用真实 `ContinuousCollisionDetector` + 门占用谓词。 |
| SIPP 安全区间代码验证 | `[未执行+原因]` | 只做 §2.2 映射分析；项目无「按时刻查询安全区间」接口，且区间需携带 `(cell, motionState, heading)`，属实现级工作。 |
| 连续时间时空 A* / 轨迹采样 / 事件驱动 / 分层时空实测 | `[未执行+原因]` | 无运动基元库、无遮挡事件表、无持久搜索图（`PathReplanner` 注释明确非 D* Lite）；本阶段不改源码。 |
| 等待动作在真实 `MotionStateMachine` 上的仿真 | `[未执行+原因]` | S1 `MotionStateMachine` 不积分水平制动/加速，W4/W6 只有解析推导，无仿真积分。 |
| 目标时间窗 `T_lo` 下修正启发式的实现与一致性验证 | `[未执行+原因]` | 仅给出修正式 `max(d/vmax, T_lo-t)`，未实现、未测试。 |
| 动态障碍预测窗外保守策略的端到端测试 | `[未执行+原因]` | `ConstantVelocityObstacle` 未编译进当前 `/tmp/gp3-out`，且无 planner 调用它。 |

> 所有实测结果可由 `/tmp/gp9-temporal/output.txt` 与 `/tmp/gp9-temporal/heuristic-output.txt` 复核；未执行项已明确标注，未虚构任何实测结果。
