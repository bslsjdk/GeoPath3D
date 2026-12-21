# 第六阶段：运动代价模型设计报告

本报告建立**几何长度之外**的运动代价体系：运动时间、加减速、转向、垂直运动、跳跃下落、斜面运动、速度变化与约束违反惩罚。核心结论是：**不要把所有代价简单相加**——代价必须与一个明确的目标函数绑定，量纲一致、权重可标定；并保留多目标（Pareto）视角，而不是强行标量化。

本报告为**设计 + `/tmp` 实验**：**未改源码、未改其它文件、未推 git**。唯一写入仓库的文件是本报告。

状态标记：`[已验证]` / `[部分验证]` / `[未验证]` / `[已发现问题]` / `[设计结论]` / `[未执行+原因]`。每条结论标注**公式、单位、数据来源**。运行日期：2026-12-21；JDK 21.0.13.1；手机 proot（≤3G 内存，无 Gradle daemon，`javac -J-Xmx512m`）。

---

## 0. 环境与数据来源

复用 `/tmp/gp3-out` 已编译主类（class 时间戳 21:16 晚于当前源码，为当前版本；未启动 Gradle daemon）。实验程序写在 `/tmp/gp6/`，编译产物 `/tmp/gp6/out/`，输出 `/tmp/gp6/exp-output.txt`。**未写仓库任何其它文件**。

| 编号 | 来源 | 内容 |
|---|---|---|
| S1 | 源码静态阅读（本阶段指定 8 个文件） | `MovementProfile.java`、`MotionPrimitive.java`、`MotionBody.java`、`MotionStateMachine.java`、`OptimizationWeights.java`、`PathOptimizer.java`、`Path.java`、`PathSegment.java` |
| S2 | `/tmp/gp6/CostModelExperiment.java` → `/tmp/gp6/exp-output.txt` | 真实 `PathOptimizer.cost()` 权重扫描 + 多目标对照，全部输出可复现 |
| S3 | `docs/PHASE5-TRAJECTORY.md` | 第五阶段「几何长度 ≠ 运动时间」结论与两层方案、护栏 |
| S4 | 协作者并行的 `src/main/java/io/geopath3d/trajectory/`（只读查看，未纳入本阶段改动） | `TrajectoryPoint`、`Trajectory`、`VelocityProfile`——运动参数放轨迹层的既有事实 |

**关键事实（S1）**：

- `Path.totalLength()`：构造时对所有 `segments.length()` 求和，**纯几何，单位 m，无时间/速度/弧度**。
- `PathSegment` = `(start,end,type,primitive,cost)`，`translate()` 的 `cost = start.distance(end)`（仍是长度 m）。`MotionPrimitive` 的 `cost` 同样是长度，且要求 `cost >= 0`；`trajectorySegments` 缺省单条直线，`metadata` 缺省空 Map。
- `MovementProfile` 只描述**静态能力**：`maxHorizontalStep`(m)、`maxUpStep/maxDownStep`(m)、`maxSlopeRadians`(rad)、`requiresGroundSupport`、`safetyClearance`(m)、`groundSupportProbe`(m)、`jumpApproximationAllowed`。**没有速度、加速度、重力、时间字段**。
- `MotionStateMachine` 只有 `GROUNDED/AIRBORNE` 两态：重力 `g>0` 向下、无空气控制、无摩擦、无弹性；落地用足点扫掠防穿透；`phase()` 由 `vy` 符号派生 ASCENDING/DESCENDING/LANDING。跳跃是外部给 `vy>0` 的冲量。
- `OptimizationWeights` 记录 `(length, turns, clearance, view)` 四个**非负、无单位**权重；`PathOptimizer.cost()` 实现 `J = wL·L + wT·Σθ + wV·viewCost`（`clearance` 项恒为 0，未实现）。**Σθ 是原始转角弧度之和，不是平方**（与第五阶段假设 B 的 Σθ² 不同，见 §2.3）。
- `PathOptimizer.optimize()` 生成候选后**必过** `PathValidator.validate()`，失败回退原路径：这是代价模型必须遵守的安全护栏（S3 §4）。

---

## 1. 运动代价逐项建模

每项给出**公式 / 单位 / 物理含义 / 本仓库现状与状态**。约定：位置向量 `p`，段长 `d = ‖p_{i+1} − p_i‖`（m），内部转角 `θ_i = arccos((in·out)/(|in||out|))`（rad），重力 `g`（m/s²），质量 `m`（kg）。轨迹层参数（S4）取 `v`(m/s)、`a`(m/s²)、`b`(m/s² 制动)、`ω_max`(rad/s)。

### 1.1 运动时间 `T` `[部分验证]`（S1 + S2）

- **公式**：匀速段 `t = d / v`；带加减速的梯形速度曲线 `t = v/a + (d − v²/(2a) − v²/(2b))/v + v/b`（当 `d ≥ v²/(2a)+v²/(2b)`，否则三角形曲线 `t = 2√(d / (2·ab/(a+b)))`）。总时间 `T = Σ t_i + Σ t_turn,i`。
- **单位**：s。**物理含义**：走完路径的实际耗时，受速度上限与加减速能力约束。
- **现状**：`MovementProfile` 无速度字段，仓库无时间概念；`T` 必须由轨迹层显式假设（S1、S3 §2.2）。S2 用 `v=5 m/s, a=8, b=10`（与 S4 `VelocityProfile.defaults()` 一致）实算：`A` 的角点停车梯形时间 5.550484 s，`B` 5.149284 s。状态 `[部分验证]`：公式与数值可复现，绝对值依赖假设。

### 1.2 加速 / 减速代价 `C_accel` `[部分验证]`（S1 + S2）

- **公式**：从速度 `v0` 到 `v1` 的时间 `t_acc = |v1−v0| / a`（加速）/ `|v1−v0| / b`（制动）；由此带来的时间损失并入 `T`，机械功增量 `ΔE = ½m(v1²−v0²)`（m·v² 增大时为正）。
- **单位**：时间 s 或能量 J。**物理含义**：频繁启停比匀速巡航更慢、更耗能；制动能力 `b` 独立于加速 `a`（S4 中 `maxDecel=10 > maxAccel=8`）。
- **现状**：无速度/加速度字段；S2 用「角点全停再加速」近似，`Energy proxy = ½v²·(段数)`（m=1 kg）：A 50 J、B 37.5 J —— 段数更多的 A 因重复加速耗能更高。状态 `[部分验证]`。

### 1.3 转向代价 `C_turn` `[部分验证]`（S1 + S2）

- **公式**：仓库实现为 `C_turn = Σθ_i`（线性，rad，S1 `PathOptimizer.cost`）；第五阶段假设 B 采用 `C_turn = Σθ_i²`（rad²），理由是急弯需近停再加速，二次项对单个急罚远重于多个缓弯。若按最大转向速率 `ω_max` 执行，转向耗时下界 `t_turn,i = θ_i / ω_max`（s）。
- **单位**：rad（线性）/ rad²（二次）/ s（时间换算）。**物理含义**：折点方向突变需要减速—转向—再加速，急弯代价高于缓弯。
- **现状**：`PathOptimizer.cost` 用 **Σθ 线性**，不是平方（S1）；S2 同时算了两种：`A: Σθ=3.3376, Σθ²=3.7972`、`B: Σθ=2.5312, Σθ²=3.2036`。状态 `[部分验证]`：量纲定义清楚，哪种惩罚形式更合理需按载体标定（见 §2.3）。

### 1.4 垂直运动 `C_vert` `[部分验证]`（S1 + S3）

- **公式**：段垂直分量 `Δy = |p_{i+1}.y − p_i.y|`（m）；按独立垂直速度 `v_y` 计时 `t_vert = Δy / v_y`（s）。`MovementProfile.allowsTranslation` 用 `atan2(|Δy|, horizontal)` 与 `maxSlopeRadians` 比较，且 `±Δy` 不得超 `maxUpStep/maxDownStep`。
- **单位**：m（几何）/ s（时间）。**物理含义**：上升/下降消耗时间；垂直跨度能力是硬约束。
- **现状**：无 `v_y` 字段；S3 假设 A 用 `v_y=0.5 m/s`，构造出「陡升 6 m 比平路 10 m 几何短但时间更长」的反例。状态 `[部分验证]`：约束判定已验证，时间依赖假设。

### 1.5 跳跃 / 下落 `C_jump`, `C_fall` `[部分验证]`（S1 + S3）

- **公式**：给定起跳竖直速度 `v0>0`，空中时间 `t_air = 2 v0 / g`（s），最高点 `h = v0²/(2g)`（m）；自由落体 `h → t = √(2h/g)`（s）。`MotionStateMachine` 用梯形积分 `y1 = y0 + (vy + (vy − g·dt))·dt/2` 推进，扫掠足点检测落地（S1）。
- **单位**：s / m。**物理含义**：跳跃是外部冲量，不产生水平位移却耗时；下落时间由重力决定。
- **现状**：`MotionStateMachine` 原型含两态与重力积分，但**未接入** `Path`/`PathValidator`；`MotionPrimitive.JUMP_APPROX` 只是几何近似（S1、S3 §1.3）。状态 `[部分验证]`：状态机单步已实现，完整起跳—落地时间代价无真值来源。

### 1.6 斜面运动 `C_slope` `[部分验证]`（S1 + S3）

- **公式**：坡角 `α = atan2(|Δy|, horizontal)`（rad）；沿坡面位移 `d = √(horizontal² + Δy²)`（m）。若定义坡面速度衰减 `v_slope(α)`（m/s），则 `t_slope = d / v_slope(α)`；简化取 `v_slope = v·cosα` 或按摩擦 `μ` 修正 `v_slope = v·(1 − μ tanα)`。
- **单位**：rad（坡角）/ m（位移）/ s（时间）。**物理含义**：上坡更慢更耗能；坡度受 `maxSlopeRadians` 硬限。
- **现状**：`MovementProfile.allowsTranslation` 只做坡度**可行性判定**（S1、S3 §1.2），无速度衰减模型。S3 实验：`slope≤45°` 的 profile 拒绝 `(1,1,0)`（45° 但垂直 1>0.5），接受 `(1,0.4,0)`。状态 `[部分验证]`：几何判定已验证，速度衰减公式是假设。

### 1.7 速度变化 `C_velocity` `[部分验证]`（S1 + S2）

- **公式**：相邻段速度矢量 `v_i, v_{i+1}`，变化量 `‖Δv‖ = ‖v_{i+1} − v_i‖`（m/s）；加加速度（jerk）`j = ‖Δv‖ / Δt`（m/s³）。连续两段方向突变时 `‖Δv‖ = 2v·sin(θ/2)`。
- **单位**：m/s（速度变化）/ m/s³（jerk）。**物理含义**：速度矢量（含方向）的突变带来冲击与乘坐不适；`C_velocity` 与 §1.3 的转角代价相关但不等价（同样转角下速度越大冲击越大）。
- **现状**：`Path` 是位置折线，无速度矢量；`TrajectoryPoint.velocity` 是协作者并行的轨迹层字段（S4，只读）。S2 以「段数即加速次数」近似。状态 `[部分验证]`：公式清楚，仓库无速度矢量数据可代入。

### 1.8 约束违反惩罚 `C_penalty` `[已验证]`（S1 + S3）

- **公式**：硬约束违反直接判不可行（不是加惩罚）：`if !allowsTranslation(delta) || sweep.collides() || unsupportedFraction>0 ∨ envRevision≠snapshot` → 路径 `INVALID`。软惩罚可写 `C_penalty = Σ_i k_v·[g_i(p) > 0]`（k_v 为惩罚系数，单位依目标函数；`[·]` 为指示函数），仅用于软约束（如视野偏好）。
- **单位**：硬约束无量纲（布尔可行）；软惩罚单位与 k_v 绑定。**物理含义**：碰撞/穿墙/无支撑/过期 revision 不可接受，不能与其他代价权衡后仍被选中。
- **现状**：`PathValidator.validate` 实现硬拒绝（S3 §2.3/§2.4：穿墙 `t=0.37` 拒绝、抬升路径缺支撑拒绝、revision 不符拒绝）；`PathOptimizer.optimize` 候选失败即回退已验证原路径（S1）。状态 `[已验证]`：**硬约束必须前置为可行性门，不得进入加权和**。

---

## 2. 目标函数：不要盲目相加

### 2.1 为什么不能把所有代价直接相加 `[设计结论]`（S1 + S2）

§1 各项**量纲不同**：`L`(m)、`T`(s)、`Σθ`(rad 或 rad²)、`ΔE`(J)、`‖Δv‖`(m/s)、`C_penalty`(布尔/无单位)。直接把 `L + T + Σθ + ΔE` 相加在量纲上不成立，且权重无物理意义。仓库现有 `J = wL·L + wT·Σθ + wV·viewCost`（S1）是**部分正确**的尝试：`wL,wT,wV` 都是无量纲数，隐含把 m、rad、view 单位「视作可比」——这只在选定标尺后成立，不是普适真理。

### 2.2 明确的目标函数与量纲 `[设计结论]`（S1 + S2）

选定一个主目标（例如最小时间），其余以**有量纲换算系数**并入：

```
J = T + λ₁·C_turn_time + λ₂·C_energy_time + λ₃·C_stability_time
  = [ L/v + Σ_i t_acc,i + Σ_i t_turn,i ]            (单位 s)
    + λ₁·[ Σ_i θ_i² / ω_max ]                       (λ₁: 无量纲; 项单位 s)
    + λ₂·[ ΔE / P_budget ]                          (λ₂: 无量纲; P_budget 单位 W → 项单位 s)
    + λ₃·[ jerk_max / j_budget ]·T                  (λ₃: 无量纲; 项单位 s)
```

- **每项单位**：全部折算成 **s**（时间主目标）或全部折算成 **J**（能量主目标），保证量纲一致。
- **λ 的量纲**：上述 λ 均为**无量纲**（换算因子 `ω_max, P_budget, j_budget` 承担量纲）。若直接用 `J = L + λ_turn·Σθ`（仓库形式），则 `[λ_turn] = m/rad`（长度主目标）——S1 的 `OptimizationWeights` 把它当纯数，等于隐式选了「1 rad ≈ 1 m」的标尺。
- **标定方法（必须按载体定，不能虚构）**：
  1. 确定主目标与预算（如「5 s 内到达」「能量 ≤ 100 J」），从载体实测（S4 的 `VelocityProfile` 由调用方/适配层给出）。
  2. 用**成对比较标定**：固定其它项，调整 λ 直到决策者认为两条路径「无差异」，该 λ 即为交换率（1 单位 X 值多少秒）。
  3. 灵敏度分析：S2 显示 λ_turn 跨越 λ*≈1.0001 时赢家从 B 切到 A——权重微小变化可翻转选择，故必须报告 λ 的敏感区间，不能只给单点。
  4. 硬约束（§1.8）先过滤，再在可行集内优化。

### 2.3 与仓库实现 / 第五阶段假设的差异 `[已发现问题]`（S1 + S3）

- `PathOptimizer.cost` 用 **Σθ 线性**，第五阶段假设 B 用 **Σθ²**。同一对路径、同一物理直觉，惩罚形式不同会改变结论：S2 中线性 Σθ 的交叉点 λ*≈1.0001，而二次 Σθ² 的时间交叉点 K*≈0.2717 s/rad²。两者都是「可用模型」，**但必须写明用的是哪一个**，否则不可复现。
- `clearance` 权重在 `OptimizationWeights` 中存在但 `cost()` 中恒为 0（S1：`+ weights.clearance() * 0`），是未实现项，不应在报告中当作已生效。

### 2.4 多目标 / Pareto 视角 `[设计结论]`（S2）

强行标量化的风险：λ 的选择本身是主观的，且可能漏掉非支配解。更稳健的做法是**多目标优化**：目标向量 `f(p) = (T(p), E(p), C_turn(p), −Stability(p))`，求 Pareto 前沿（没有其它路径能在所有目标上同时不差）。

- **Pareto 支配**：`p` 支配 `q` 当且仅当 `∀k: f_k(p) ≤ f_k(q)` 且 `∃k: f_k(p) < f_k(q)`（对「越大越好」的目标取负号统一为最小化）。
- **用法**：先算 Pareto 前沿，再让决策者从前沿上按偏好选一个（等价找到该偏好对应的 λ）。这比先拍 λ 再优化更透明。
- **本阶段状态**：未实现 Pareto 求解器（`[未执行+原因]`：本阶段只做设计与实验，不改源码）；S2 的两条路径就是手工构造的「互相不支配」示例——A 长度更短，B 时间/能量/稳定性更优（见 §3.2 数据表）。

---

## 3. 四种目标不是同一条路径

用 S2 的**同一对同端点路径**（空世界、S=(0,0,0)、G=(10,0,10)、A 短而急、B 长而缓）对照：

### 3.1 定义差异 `[设计结论]`（S1 + S2）

| 目标 | 优化量 | 单位 | 本例选择 |
|---|---|---|---|
| 最短几何距离 | `min L` | m | **A**（16.5024 < 17.3089） |
| 最短运动时间 | `min T = L/v + K·Σθ²` | s | **B**（K=1 时 6.6653 < 7.0976；纯 L/v、K=0 时 A 胜） |
| 最低运动代价 | `min J`（依赖权重） | s 或 J | λ_turn<λ* 选 A，>λ* 选 B；能量代理 A=50 J、B=37.5 J → **B** |
| 最稳定路线 | `min Σθ²` / `max θ` / `max jerk` | rad² / rad / m/s³ | **B**（Σθ² 3.2036<3.7972；maxθ 1.2656<1.3490 rad） |

### 3.2 反例 / 实验证据 `[已验证]`（S2，固定输入）

- **几何 vs 时间**：`v=5 m/s, K=1 s/rad²` 下，A 几何更短（16.5024 m < 17.3089 m）但时间更长（7.0976 s > 6.6653 s）。K 敏感性：`K*=0.2717 s/rad²` 为交叉点，`K<0.27` 时 A 胜，`K>0.27` 时 B 胜——**结论依赖惩罚系数**，不是无条件真理（与 S3 的发现一致）。
- **几何 vs 代价（真实 `PathOptimizer.cost`）**：`J = L + λ_turn·Σθ` 扫描 λ_turn ∈ {0, 0.25, …, 5}，λ=0.75 时 A 胜（19.0057<19.2073），λ=1.25 时 B 胜（20.4730<20.6745），解析交叉 `λ*=1.0001`。**同一对路径，只改权重就翻转选择**——证明「最低代价」不是固有属性。
- **几何 vs 稳定**：A 更短但 `Σθ²` 更大（3.7972>3.2036）、最大转角更大（1.3490>1.2656 rad），按 `ω_max=π rad/s` 折算转向时间 A=0.4294 s > B=0.4029 s。最稳路线选 B。
- **全部四条路径的选择不一致**：长度→A，时间(K=1)→B，能量→B，稳定→B；且时间/代价结论随 K、λ 变化。这足以说明**四者不一定产生相同路径**。

数据来源：`/tmp/gp6/exp-output.txt` PART 1 / PART 2；固定种子与参数见 §5 复现命令。

---

## 4. 运动参数应放在哪一层

### 4.1 结论：放轨迹层 / 适配器层，不进通用核心 `[设计结论]`（S1 + S3 + S4）

- **通用核心（`movement/`, `motion/`, `optimization/`, `path/`）只保留**：几何能力约束（跨度、坡度、支撑、安全间隙）、几何长度、转角、可行性门、无单位权重骨架。理由：这些对所有载体通用，可被解析验证（S3 §3.1）。
- **运动参数（速度 v、加速度 a、制动 b、最大转向速率 ω_max、跳跃初速 v0、重力 g 的取值）放** `trajectory/` 层（S4 的 `VelocityProfile` 已有 `maxSpeed/maxAccel/maxDecel/maxTurnRate/turnCostWeight`）或**具体游戏适配器**（如 Minecraft adapter）。它们由调用方按载体注入。

### 4.2 为什么不能把特定游戏参数硬编码进通用核心 `[设计结论]`（S1 + S3 + S4）

1. **破坏通用性**：`MovementProfile` 的设计意图是「静态能力描述」，注释明确是 immutable、载体无关的（S1）。把「Minecraft 走速 4.317 m/s、跳跃初速 8.0 m/s」写进去，核心就不再能被其它载体复用。
2. **模型是假设驱动的**：时间/能量绝对值依赖速度模型（S3 §2.2、S2），硬编码等于把一个未验证假设固化为「真相」。核心应保持「不知道速度」的诚实状态（S1 无时间字段）。
3. **可测性**：几何量可解析核对（√45、勾股），时间量不可；把假设塞进 A* 边权会推翻第二阶段「欧氏一致启发式」的最优性证明（S3 §3.2/§3.3）。
4. **职责边界已存在**：`PathValidator` 独立于 planner/optimizer，`PathOptimizer` 必回退（S1、S3 §4）；再加一层参数化轨迹生成不破坏不变量。S4 的协作者已按此把 `VelocityProfile` 放轨迹层——**不应再把参数回灌核心**。
5. **契约方式**：轨迹层参数应通过构造参数/配置对象注入核心的**代价评估函数**（如 `cost(path, velocityProfile)`），而不是作为核心类的字段。这样核心保持无状态、可注入、可测试。

---

## 5. `/tmp` 可复现实验数据

### 5.1 实验设置 `[已验证]`（S2）

- **固定种子/参数**：空世界 `REV=1`；agent 盒体 `0.6×1.8×0.6 m`；`maxHorizontalStep=100`（无跨度限制）、无坡度限制；`S=(0,0,0)`、`G=(10,0,10)`。
- **A**（短而急）：5 个 waypoint `[(0,0,0), (1.672,0,3.328), (6.171,0,3.829), (6.672,0,8.328), (10,0,10)]`，`valid=true`。
- **B**（长而缓）：4 个 waypoint `[(0,0,0), (5.031,0,1.636), (4.969,0,8.364), (10,0,10)]`，`valid=true`。
- **参数来源**：`v=5 m/s, a=8 m/s², b=10 m/s², ω_max=π rad/s, K=1 s/rad²`（前四项对齐 S4 `VelocityProfile.defaults()`；K 为显式假设）。
- **调用真实实现**：`OptimizationWeights(1, λ, 0, 0)` + `PathOptimizer.cost()`；两条路径都先经 `PathValidator.validate` 确认为 `valid=true`。

### 5.2 实测输出（`exp-output.txt`，逐字）

```
A: length=16.502422 m  sumTheta=3.337647 rad  sumTheta2=3.797154 rad^2  turns=3
B: length=17.308920 m  sumTheta=2.531226 rad  sumTheta2=3.203553 rad^2  turns=2

PART 1  J = L + lambda_turn*sumTheta (REAL PathOptimizer.cost):
lambda_turn | cost(A)  | cost(B)  | chosen
      0.00 | 16.5024  | 17.3089  | A
      0.75 | 19.0057  | 19.2073  | A
      1.00 | 19.8401  | 19.8401  | tie(≈)
      1.25 | 20.6745  | 20.4730  | B
      5.00 | 33.1907  | 29.9651  | B
ANALYTIC lambda* = (LB-LA)/(sumThetaA-sumThetaB) = 1.000097

PART 2  同一对路径的多目标对照:
Min length:             A=16.502422 B=17.308920 -> A
Min time (v=5,K=1):     A=7.097639 s B=6.665337 s -> B ; K*=0.271731 s/rad^2
Trapezoid stop-corner:  A=5.550484 s B=5.149284 s -> B
Energy proxy (m=1 kg):  A=50.000000 J B=37.500000 J -> B
Max turn angle:         A=1.348994 rad B=1.265613 rad ; /omega_max -> A=0.429398 s B=0.402857 s -> B
Stability (min Σθ²):    A=3.797154 B=3.203553 -> B
```

- **结论**：同一对路径，几何长度选 A，`PathOptimizer.cost` 在 λ_turn>1.0001 时选 B，时间/能量/稳定性在所示参数下都选 B；且时间结论在 K<0.27 时翻转。**权重与惩罚形式决定选择**，不存在「唯一正确路径」。`[已验证]`（数值可复现，绝对值依赖声明的假设）。

### 5.3 复现命令

```bash
cd /root/workspace/GeoPath3D
# 若 /tmp/gp3-out 被清掉，重建主类（无 daemon，限内存）：
mkdir -p /tmp/gp3-out
find src/main/java -name '*.java' > /tmp/gp6-sources.txt
javac -proc:none -Xlint:none -J-Xmx512m -d /tmp/gp3-out @/tmp/gp6-sources.txt
# 编译并运行实验（只写 /tmp）：
mkdir -p /tmp/gp6/out
javac -proc:none -Xlint:none -J-Xmx512m -cp /tmp/gp3-out -d /tmp/gp6/out /tmp/gp6/CostModelExperiment.java
java -Xmx512m -cp /tmp/gp3-out:/tmp/gp6/out CostModelExperiment | tee /tmp/gp6/exp-output.txt
```

---

## 6. 未执行 / 未验证项及原因

| 项目 | 状态 | 原因 |
|---|---|---|
| 真实时间参数化轨迹执行（速度曲线、圆弧、跳跃） | `[未验证]` | 仓库无时间字段，只有固定朝向直线平移 primitive；轨迹层（S4）为协作者并行改动，未接入核心。 |
| Pareto 前沿求解器实现 | `[未执行+原因]` | 本阶段只做设计与实验，不改源码；报告 §2.4 给出定义与用法。 |
| 时间/能量绝对值的物理正确性 | `[未验证]` | 来自显式假设（§5.1），仓库无真值来源；仅用于证明「目标不同则路径不同」。 |
| 权重 λ 的载体标定 | `[未执行+原因]` | 需具体载体的实测数据与决策偏好，本阶段无载体数据；§2.2 给出标定方法。 |
| 斜面速度衰减 `v_slope(α)` / 摩擦 μ 的测定 | `[未验证]` | `MovementProfile` 只有坡度可行判定，无速度模型；公式为假设。 |
| 真实 `JUMP_APPROX` 抛物线时间代价 | `[未验证]` | `MotionStateMachine` 未接入 Path/Validator；`JUMP_APPROX` 仅几何近似（S1、S3）。 |

---

## 7. 范围声明

- 本阶段**只写 `docs/PHASE6-COST-MODEL.md` 一个文件**，**未改其它文件、未改源码、未推 git**。
- S4 的 `trajectory/` 目录为其它协作者并行新增（git status 显示为 untracked），本阶段仅只读查看以避免结论冲突，**未修改、未纳入本阶段改动**。
- 全部数值来自 `/tmp/gp6/CostModelExperiment.java` 的实际打印，输出存 `/tmp/gp6/exp-output.txt`；未估算、未编造。假设驱动的模型均显式标注假设与来源。
