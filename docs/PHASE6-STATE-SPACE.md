# 第六阶段：运动状态空间数学模型与规模分析

> 日期：2026-12-21。范围：**只写本文**，不改源码、不改其它文件、不推 git。
> 原则：把「当前代码里真实存在的状态」和「通用运动状态空间的建模推断」严格分开；每条结论标**状态**并给出**数学依据 / 数据来源**。实验只在 `/tmp`，驱动真实项目类。
> 状态标记：`[已验证]` / `[部分验证]` / `[未验证]` / `[已发现问题]` / `[设计结论]` / `[未执行+原因]`。
> 环境：JDK 21.0.13.1，手机 proot（≤3G 内存，无 Gradle daemon）；全程 `javac -proc:none -Xlint:none -J-Xmx512m` / `java -Xmx512m`，复用已编译主类 `/tmp/gp3-out`（`MotionStateMachine.class` 时间戳 21:37 晚于源码 21:22，为当前版本），实验程序与输出写在独立目录 `/tmp/gp6-ss/`（避免并发协作者覆盖）。

## 数据来源

| 缩写 | 含义与内容 |
|---|---|
| S1 | 源码静态阅读（本阶段指定 8 个文件）：`movement/{MovementProfile,PlanningState,MotionPrimitive,MotionType}.java`、`motion/{MotionBody,MotionState,MotionStateMachine}.java`、`planning/{GridSearchPlanner,GridSpec}.java`，另旁证 `support/{SurfaceProvider,SupportSurface,Contact}.java`、`math/NumericTolerance.java`。 |
| S2 | `/tmp/gp6-ss/StateSpaceCounterexample.java` → `/tmp/gp6-ss/output.txt`。驱动真实 `MotionStateMachine` / `MotionBody` / `SupportSurface`，含 CASE1/CASE2 两个反例 + CASE3 规模算术。 |
| S3 | 既有文档：`docs/PHASE5-TRAJECTORY.md`、`docs/PHASE5-SLOPE.md`、`docs/PHASE4-MOTION.md`、`docs/PHASE4-ROTATION-CCD.md`、`docs/PHASE5-ROTATION-CCD.md`。 |

**S1 关键事实（逐行核对）**：

- `PlanningState` = `record PlanningState(Vector3 position)`，**只有位置**一个字段（S1 `PlanningState.java:6-10`）。
- `MotionBody` = `position + velocity + MotionState + groundY`，可变，注明「Owned by one simulation」（S1 `MotionBody.java:5-25`）。
- `MotionState` 只有 `GROUNDED / AIRBORNE` 两态；`Phase{STANDING,ASCENDING,DESCENDING,LANDING}` 注释明确「derived motion phase for reporting; **not a state machine state**」（S1 `MotionState.java:3-13`）。`MotionBody.phase()` 由 `state` 与 `velocity.y` 符号派生（S1 `MotionBody.java:27-31`）。
- `MotionStateMachine.step`：GROUNDED 时若支撑带内无支撑 → `(p, (vx,0,vz), AIRBORNE)`，有支撑则 `y` 吸附到支撑面且 `vy=0`；AIRBORNE 时 `vy←vy−g·dt`，用梯形积分 `y+=（vy_old+vy_new)/2·dt`，仅在下降/水平时做扫掠落地（S1 `MotionStateMachine.java:38-74`）。
- `GridSearchPlanner.Node` = `(pos, cell, g, parent, closed, virtual, seq)`，节点键 `key()` **只用 cell 三维坐标**（或虚拟节点用 pos 字符串），**没有速度/朝向/运动状态维度**；边权 `g += mc.cost()`（欧氏长度），启发式 `h=欧氏距离`（S1 `GridSearchPlanner.java:42-56,124-131,251-285,337-345`）。
- `GridSpec` 是规则网格 `(origin, resolutionX/Y/Z, bounds)`；`PlannerRequestBuilder` 默认 `resolution=0.5`（S1 `GridSpec.java:7-46`；旁证 `PlannerRequestBuilder.java:36`）。
- `MovementProfile` 只描述静态能力（形状、单步水平/上下限、坡度、间隙、探针、`jumpApproximationAllowed`），**无速度、重力、时间、加速度字段**（S1 `MovementProfile.java:15-113`）。
- `MotionPrimitive` 是「固定朝向直线平移」，`trajectorySegments` 缺省单条 `LineSegment3D(start,end)`；`MotionType` 只有 `TRANSLATE, JUMP_APPROX`（S1 `MotionPrimitive.java:9-30`、`MotionType.java:3-4`）。
- 旋转姿态碰撞在第四/五阶段已确认默认显式拒绝、大多 UNSUPPORTED（S3 `PHASE4-ROTATION-CCD.md`、`PHASE5-ROTATION-CCD.md:38`）。

---

## 1. 候选状态 S = (position, velocity, orientation, motionState) 的辨析与精简定义

总判断：四元组的**每一项都不是无条件必要**。是否入状态，取决于「该项是否改变下一步的转移规则或可达集」。当前仓库只实现了其中的 `position`（规划态）与 `velocity + motionState`（独立仿真态），且二者尚未统一（S1、S3）。

### 1.1 逐变量辨析 `[已验证：源码事实]` + `[设计结论：建模判断]`

| 变量 | 是否入搜索状态 | 数学/物理依据 | 表达方式 | 数据来源 |
|---|---|---|---|---|
| `position` p | **必要** | 转移的起点；可达集、碰撞、支撑都定义在 p 上。不可从其它变量推导 | 规划时离散到格点 `p=o+δ·i`；执行时连续 `ℝ³` | S1 `PlanningState.java`、`GridSpec.java:32-41`；S2 CASE1/2 |
| `velocity` v | **空中必要；地面可降维** | `step` 用 `vy←vy−g·dt` 积分，下一步 `(y,vy)` 由 v 决定；同 p 同 state 不同 v 给出不同后继（见 §2） | 连续更好（重力积分是连续量）；离散只用在大尺度搜索近似 | S1 `MotionStateMachine.java:57-73`；S2 CASE1/2 |
| `orientation` θ | **当前不需要；支持旋转时必要** | `MotionPrimitive` 固定朝向平移，θ 不影响任一转移；一旦引入旋转扫掠，θ 改变碰撞形状姿态，必须入状态 | 当前退化 `N_orientation=1`；若支持则离散到 6/24 朝向或连续 SO(3) | S1 `MotionPrimitive.java:9-30`；S3 旋转 CCD 默认拒绝 |
| `motionState` m | **必要（最小 2 态）** | GROUNDED 与 AIRBORNE 的转移规则完全不同（吸附支撑 vs 重力积分）；`JUMPING/FALLING` 可由 `m + sign(vy)` 推导，不进最小集 | 离散 2 值枚举 | S1 `MotionState.java:3-13`、`MotionStateMachine.java:44-73`；S3 `PHASE4-MOTION.md` §2 |

**可推导项（不应入状态）**：`Phase`（= `GROUNDED→STANDING`；否则 `sign(vy)>0→ASCENDING`，`<0→DESCENDING`，`=0→LANDING`，S1 `MotionBody.java:27-31`）、`groundY`（构造时=`p.y()`，落地时更新为支撑面高，S1 `MotionBody.java:12-16,66-72`）、`JUMPING/FALLING`（= `AIRBORNE` 的成因/vy 符号，S3 `PHASE4-MOTION.md` §2.1）。把它们做成状态只会增加冗余转移边（S3 `PHASE4-MOTION.md` §2.2）。

**只需离散化项**：`orientation`（陀螺仪式连续 SO(3) 无法穷举，搜索时量化）、`motionState`（天然有限枚举）、大尺度规划时的 `position`（格点）。**适合连续表达项**：`velocity` 的重力积分 `y(t)=y₀+v₀t−½gt²` 与扫掠落地判定本质是连续量，强行离散会引入落地时刻误差（S1 `MotionStateMachine.java:58-65` 用梯形积分+扫掠正是为避免离散穿透）。

### 1.2 不同运动模式需要不同状态表示 `[设计结论]`

| 模式 | 精简状态 | 理由 | 状态 |
|---|---|---|---|
| 地面平移（当前规划器实际模式） | `S=(p, m=GROUNDED)` | vy 钉为 0、θ 固定、速度由路径参数化决定，都不改变转移规则 | `[已验证：源码]` S1 `GridSearchPlanner.Node` / `MotionPrimitive` |
| 空中/跳跃（当前独立状态机模式） | `S=(p, v, m)` | v 决定顶点与落点，必须显式携带；θ 仍固定 | `[已验证：源码]` S1 `MotionStateMachine.step`；S2 CASE2 |
| 支持旋转扫掠（未来模式，未实现） | `S=(p, v, θ, m)` | θ 改变扫掠体姿态，影响碰撞与支撑 | `[设计结论]` S1 `MotionPrimitive` + S3 旋转 CCD 默认拒绝 |

**精简后的统一状态定义**（建议，非当前实现）：

$$
S \;=\; (p\in\mathbb{R}^3,\; v\in\mathbb{R}^3,\; m\in\{\text{GROUNDED},\text{AIRBORNE}\},\; \theta)
$$

其中 θ 仅当系统支持旋转时出现，否则固定可约去；`Phase`、`groundY`、`JUMPING/FALLING` 均由上式派生，不独立存储。当前 `PlanningState` 只覆盖 p，是**不完备投影**（见 §2）。

---

## 2. Markov 性质判断与反例

### 2.1 判断 `[设计结论]` + `[已验证：反例]`

设转移算子为 `step: (p, v, m) → (p', v', m')`。**仅以位置 p 为状态的搜索不满足 Markov 性质**：给定 `p_t`，后继 `p_{t+1}` 不唯一，因为 `step` 还依赖 `v_t, m_t`。

数学表述：令投影 `π(S)=p`。若状态只取 p，则

$$
\mathbb{P}\big(S_{t+1}\mid p_t\big)=\sum_{v}\mathbb{P}\big(S_{t+1}\mid p_t,v,m_t\big)\,\mathbb{P}(v\mid p_t)
$$

当 `P(v|p_t)` 不是单点分布（同一位置可带不同速度，S2 已构造）时，上式右端不是确定转移，Markov 性破裂。反之，完整状态 `S=(p,v,m)`（θ 固定时）使 `step` 成为确定函数（S1 `MotionStateMachine.step` 无随机项、无历史依赖），**满足一阶 Markov**。

### 2.2 具体反例：同位置、同 motionState、不同速度 → 不同后续可行性 `[已验证]`（S2 CASE1/CASE2）

**反例 A（一步转移不同）**：`p=(0,0,0)`，`m=AIRBORNE`，地面 y=0，`g=9.8, dt=0.1`。

| 节点 | v | 一步后 | 后继 m |
|---|---|---|---|
| s₁ | `(0,0,0)` | `p'=(0,0,0), v'=(0,0,0)` | **GROUNDED**（落地） |
| s₂ | `(0,5,0)` | `p'=(0,0.451,0), v'=(0,4.02,0)` | **AIRBORNE**（仍在上升） |

两者 `π(s₁)=π(s₂)` 且 `m` 相同，但后继状态不同：`step(s₁)≠step(s₂)`。故位置+motionState 不足以决定下一步。

**反例 B（可达性不同，强反例）**：同 `p=(0,0,0)`、`m=AIRBORNE`，在同一 (x,z) 处有地面 y=0 与平台 y=2。解析顶点高

$$
h_{\max}=\frac{v_y^2}{2g}:\quad h_{v=7}=2.5000,\quad h_{v=5}=1.2755
$$

即 `v=7` 可越过 y=2，`v=5` 不可。200 步（`dt=0.05`）真实仿真实测：

| 节点 | v_y | 解析顶点 | 200 步后 `groundY` | 落在平台 y=2？ |
|---|---|---|---|---|
| s₁ | 7 | 2.5000 | **2.0** | **true** |
| s₂ | 5 | 1.2755 | **0.0** | **false** |

### 2.3 为何不能合并为同一搜索状态 `[设计结论]`（S1 + S2）

`GridSearchPlanner` 的节点键是 `cell` 三维坐标（S1 `GridSearchPlanner.java:53-55`）。若把 s₁、s₂ 合并成同一 p 节点，A* 只保留最小 `g`（`if (gCandidate < neighbor.g)`，S1 `:277-288`），两条不同速度的轨迹会被压成一个候选：

1. **可达性信息丢失**：若恰是 `v=5`（路径可能更短、g 更小）被保留，则唯一能到达 y=2 目标的 `v=7` 被丢弃，搜索错误地返回 NO_PATH；反之若保留 `v=7` 又可能牺牲代价最优。
2. **违反最优性前提**：A* 的最优性要求「同一状态的最优子结构成立」，即较优 g 的后继不会比较差 g 的后继更差。反例 B 表明在位置投影上此前提不成立（速度高的 g 未必小，但可达集严格更大）。
3. **与既有最优性保证冲突**：当前 `h=欧氏距离` 的一致性/最优停止证明建立在「节点=位置」的图（S1 `GridSearchPlanner.h`、S3 `PHASE5-TRAJECTORY.md` §3）；扩状态后该证明失效，需重证，否则会像 octile 那样早停返回劣路（S1 注释记录 4/120 案例）。

结论：**只要系统允许非零初速度/空中惯性，速度就必须进状态**；只有把运动严格限制为「地面、vy=0、朝向固定、到达即停」的平移模式，位置-only 状态才是充分统计量（这也正是当前 `GridSearchPlanner` 能成立的前提）。

---

## 3. 状态空间规模模型

### 3.1 通用模型 `[设计结论]`

对世界包围盒 `B=[L_x,L_y,L_z]`、格距 `(δ_x,δ_y,δ_z)`，各维离散节点数：

$$
N_{\text{position}}=\Big(\frac{L_x}{\delta_x}+1\Big)\Big(\frac{L_y}{\delta_y}+1\Big)\Big(\frac{L_z}{\delta_z}+1\Big)
$$

$$
N_{\text{velocity}} = n_{\text{speed}}\cdot n_{\text{heading}}\quad(\text{GROUNDED 时 }v_y=0\text{，降为 }n_{\text{speed}}\cdot n_{\text{heading}})
$$

$$
N_{\text{orientation}}=1\ (\text{固定朝向})\ \text{或}\ K\ (\text{离散朝向}),\qquad N_{\text{motion}}=2
$$

$$
\boxed{\,N_{\text{state}}\approx N_{\text{position}}\times N_{\text{velocity}}\times N_{\text{orientation}}\times N_{\text{motion}}\,}
$$

这是**乘性**增长；若把状态从位置-only 扩到四元组，放大倍数

$$
\frac{N_{\text{state}}}{N_{\text{position}}\cdot N_{\text{motion}}}=N_{\text{velocity}}\cdot N_{\text{orientation}}
$$

### 3.2 具体数字例子 `[已验证：算术]`（S2 CASE3）

取 `L=64×64×16 m`、`δ=1 m`（对应 `N_position=64·64·16=65,536`），`n_speed=3`、`n_heading=8` → `N_velocity=24`，`N_orientation=6`（体素六朝向），`N_motion=2`：

| 状态定义 | 节点数 |
|---|---:|
| 仅位置（当前 `PlanningState` + 假设 2 motion） | `65,536 × 2 = 131,072` |
| 完整四元组 | `65,536 × 24 × 6 × 2 = 18,874,368` |
| 放大倍数 | **144 ×** |
| 位置分辨率减半（格点 ×8）后完整四元组 | **150,994,944** |

真实代码默认值 `δ=0.5`（S1 `PlannerRequestBuilder.java:36`），在同样 64×64×16 m 世界上 `N_position≈129·129·33≈549,513`，比上表再大一个量级。这些是**纯算术估算**（位置维度公式来自 S1 `GridSpec`，速度/朝向 bin 数为示例假设，非仓库实测配置），故标 `[已验证：算术]` 而非 `[已验证：实测规模]`。

### 3.3 增长分析 `[设计结论]`

- **分辨率主导**：`δ→δ/2` 使 `N_position×8`（三维），这是最大杠杆；本机 ≤3G 内存下，1D 翻倍就足以把 1,887 万节点推到 1.5 亿（S2 CASE3）。
- **乘性耦合**：速度/朝向是乘性因子，且二者相互独立地放大；`N_velocity·N_orientation` 从 1（地面固定朝向）到 144（本例）意味着同一几何图要复制上百份。
- **连续量的离散化误差**：速度 bin 粗 → 顶点高误差 `Δh≈v·Δv/g`，直接影响 §2 的平台可达性判定；朝向 bin 粗 → 旋转扫掠漏检（S3 旋转 CCD）。故不能无脑粗化。
- **当前实现为何没爆**：`GridSearchPlanner` 把状态压到位置、把速度/朝向交给上层路径参数化，本质已是一种激进的「状态降维」（S1、S3 `PHASE5-TRAJECTORY.md` §3）。代价是 §2 的 Markov 破裂——这是规模与正确性的核心权衡。

---

## 4. 防爆炸策略

每条给**数学定义/机制**、**适用条件**、**风险**。均标 `[设计结论]`（本阶段不实现、不改源码）；支配关系的形式化为主要数学贡献。

### 4.1 自适应离散化 `[设计结论]`

- **机制**：按局部动力学梯度分配分辨率——`δ(x) ∝ 1/‖∇f‖`，在速度突变/障碍密集/坡度大处细化，平坦区粗化；时间步用误差控制 `dt ← dt·min(1, ε/|e_est|)`（`e_est` 为局部截断误差）。
- **适用**：连续量（v、θ、时间）占主导、空间分布不均的场景；空中段 v 变化快处加密。
- **风险**：非均匀网格破坏 A* 的启发式一致性与最优停止（S1 `h=欧氏` 证明依赖均匀格）；误差估计器本身需验证，否则细化不到位或过度细化。

### 4.2 状态支配与剪枝 `[设计结论]`

**支配关系定义**（保守充分条件）：状态 `s₁` 支配 `s₂`，记 `s₁ ≽ s₂`，当且仅当对任意后续动作序列 `a` 与任意目标 `G`：

$$
\operatorname{Reach}(s_1,a)\supseteq \operatorname{Reach}(s_2,a)\ \wedge\ g(s_1\!\cdot\! a)\le g(s_2\!\cdot\! a)
$$

其中 `Reach` 为可达集，`g` 为累计代价，`s·a` 为执行序列后的状态。若 `s₁ ≽ s₂`，则 `s₂` 可安全剪除。

**可判定的强支配特例**（同 p、同 m、速度同向）：

$$
p_1=p_2,\ m_1=m_2,\ \hat v_1=\hat v_2,\ \|v_1\|\ge\|v_2\|\ \Longrightarrow\ h_{\max}^{(1)}=\frac{\|v_1\|^2}{2g}\ge\frac{\|v_2\|^2}{2g}=h_{\max}^{(2)}
$$

即高能态可达集包含低能态（直接由 §2 顶点公式支持）。

- **适用**：单调可达目标（「更高就更好」）、同向速度比较，如 §2 CASE2 的 `v=7` 支配 `v=5`。
- **风险**：① 高速不一定代价低——转弯半径 `R=v²/a_lat` 随 v 增大，急弯区高速态可能不可行，此时强支配不成立；② 若代价含速度相关惩罚（转向罚 `K·Σθ²`，S3 `PHASE5-TRAJECTORY.md` §2.2），「g 不更高」前提失效；③ 一般情形 `Reach` 包含判定本身是 P 空间难题，只能用保守特例，误判会剪掉可行解。

### 4.3 相近状态合并 `[设计结论]`

- **机制**：定义状态距离 `d(s₁,s₂)=‖p₁−p₂‖+w_v‖v₁−v₂‖+w_m[m₁≠m₂]`，把 `d<ε` 的状态聚成簇，用簇代表元（如质心）代替；等价于 §1 的离散化，但基于实际采样分布而非固定网格。
- **适用**：状态云密集但精度要求有限；连续量（v、θ）的量化。
- **风险**：合并跨越可行性边界（如 §2 平台 y=2 恰在 `v=±√(2g·Δh)` 附近）会把可达与不可达态并成一簇，产生假阴性/假阳性；`ε` 与 `w_*` 需按物理尺度标定，不是任意超参。

### 4.4 分层搜索 `[设计结论]`

- **机制**：两层——上层在位置-only 图（当前 `GridSearchPlanner`）求几何路径，下层在轨迹层做 (p,v,m) 的时间参数化与可行性验证（S3 `PHASE5-TRAJECTORY.md` §3 的两层方案）。或按抽象层级：粗网格先定位通道，细网格局部细化。
- **适用**：几何约束与动力学约束可解耦；上层目标（长度）与下层目标（时间/可达）不同。
- **风险**：上层选中的几何路径在下层可能不可行（§2 反例），需回退重搜，最坏情况退化为全状态搜索；两层间必须有契约（速度/转向参数进入配置），否则下层无法独立决策（S3 `PHASE5-TRAJECTORY.md` §3.2）。

### 4.5 连续 + 离散结合 `[设计结论]`

- **机制**：离散层只枚举**模式**（`m∈{GROUNDED,AIRBORNE}`、支撑面 ID、接触事件），连续层用解析积分传播 `p(t),v(t)`（S1 `MotionStateMachine` 的梯形积分+扫掠落地已是雏形）；事件驱动而非固定 `dt` 采样，只在模式切换点（起跳/落地/接触）生成新节点。
- **适用**：动力学主导、事件稀疏的空中段；可显著减少时间维节点。
- **风险**：事件检测（扫掠落地）必须严格无漏检——S3 `PHASE5-SLOPE.md` 记录 45° 数值缺陷、`PHASE5-TRAJECTORY.md` 记录球体 `ALLOW_TOUCHING` 漏检，这类缺陷在事件驱动下会直接导致「穿过模式切换」；且连续层与离散层的状态同步（groundY、revision）需保证一致（S1 `MotionBody.set`、S3 revision 守卫）。

---

## 5. `/tmp` 反例验证：`同位置不同速度 → 不同可行性`

**状态：`[已验证]`**（S2，驱动真实项目类）。

- **程序**：`/tmp/gp6-ss/StateSpaceCounterexample.java`；编译 `javac -proc:none -Xlint:none -J-Xmx512m -cp /tmp/gp3-out -d /tmp/gp6-ss/out`；运行 `java -Xmx512m -cp /tmp/gp3-out:/tmp/gp6-ss/out StateSpaceCounterexample`，退出码 0，输出存 `/tmp/gp6-ss/output.txt`。
- **真实性**：直接 `new MotionStateMachine(g, provider)`、`new MotionBody(p,v,state)` 并调用真实 `step()`；`SupportSurface` 用自定义平面实现（接口方法 `bounds/normalAt/heightAt/contact` 全部按 S1 契约实现），未修改任何仓库类。
- **CASE1 输出**：`A.lands=true B.lands=false`（同 p、同 AIRBORNE、v_y=0 vs 5，一步后 A 落地 B 仍升）。
- **CASE2 输出**：解析顶点 `high=2.5000 low=1.2755 platform=2.0`；`high.reachesPlatform=true low.reachesPlatform=false`（200 步后 high `groundY=2.0`、low `groundY=0.0`）。
- **结论**：在真实 `MotionStateMachine` 语义下，位置与 motionState 相同但速度不同的两个节点，后继状态与可达集均不同 → §2 的 Markov 反例成立，速度必须进搜索状态；「合并同位置节点」会丢失可达性信息（§2.3）。
- **边界说明**：CASE2 的「顶点可达平台」是解析判据 `v²/2g ≥ Δh`，仿真用梯形积分+扫掠落地；两者一致（2.5≥2 可达、1.2755<2 不可达）。这是**运动学**可行性，不含摩擦/倾覆（S3 `PHASE5-SLOPE.md` 明确动态稳定性未实现）。

---

## 6. 未执行 / 未验证项及原因

| 项目 | 状态 | 原因 |
|---|---|---|
| 把速度/朝向维度真正接入 `GridSearchPlanner` 并跑基准 | `[未执行+原因]` | 本阶段只写报告、不改源码；`MovementProfile` 无速度字段，需先定义模型；本机 ≤3G、禁 daemon，不宜跑大规模搜索。 |
| 旋转状态 θ 的离散化与旋转扫掠可行性 | `[未验证]` | 当前旋转 CCD 默认拒绝/UNSUPPORTED（S1 `MotionPrimitive`、S3 旋转 CCD 文档），无真实旋转转移可驱动。 |
| §4 各策略的实现与效果量化 | `[未执行+原因]` | 设计分析阶段，策略均未实现；支配关系的一般判定复杂度未做实验。 |
| 规模模型的真实内存/时间基准 | `[未验证]` | §3.2 数字为算术估算（速度/朝向 bin 为示例假设），非仓库实测配置；未运行百万节点级搜索。 |
| 动态稳定性（摩擦/倾覆）对可达集的影响 | `[未验证]` | S3 `PHASE5-SLOPE.md` 明确该能力未实现；本报告只处理运动学可达性。 |

---

## 附：复现命令

```bash
cd /root/workspace/GeoPath3D
# 若 /tmp/gp3-out 被清掉：
find src/main/java -name '*.java' > /tmp/gp6-ss/s.txt && javac -proc:none -Xlint:none -d /tmp/gp3-out @/tmp/gp6-ss/s.txt
# 反例实验（程序在 /tmp，不写仓库；独立目录避免并发覆盖）
mkdir -p /tmp/gp6-ss/out
javac -proc:none -Xlint:none -J-Xmx512m -cp /tmp/gp3-out -d /tmp/gp6-ss/out /tmp/gp6-ss/StateSpaceCounterexample.java
java -Xmx512m -cp /tmp/gp3-out:/tmp/gp6-ss/out StateSpaceCounterexample | tee /tmp/gp6-ss/output.txt
```
