# 第七阶段：状态支配关系与安全剪枝

> 日期：2026-12-21。范围：**只写本文**，不改源码、不改其它文件、不推 git。
> 原则：把「当前代码里真实存在的状态/转移」与「通用支配关系的建模推断」严格分开；每条结论标**状态**并给出**数学依据 / 实验数据**。实验只在 `/tmp`，驱动真实项目类。
> 状态标记：`[已验证]` / `[部分验证]` / `[未验证]` / `[已发现问题]` / `[设计结论]` / `[未执行+原因]`。
> 环境：JDK 21.0.13.1，手机 proot（≤3G 内存，无 Gradle daemon）；全程 `javac -proc:none -Xlint:none -J-Xmx512m` / `java -Xmx512m`，复用主类 `/tmp/gp3-out`（`.class` 时间戳 21:50 晚于全部源码，为当前版本）；实验程序 `/tmp/gp7-dom/StateDominanceExperiment.java`，编译 `javac -proc:none -Xlint:none -J-Xmx512m -cp /tmp/gp3-out -d /tmp/gp7-dom/out`，运行 `java -Xmx512m -cp /tmp/gp3-out:/tmp/gp7-dom/out StateDominanceExperiment`，退出码 0，输出 `/tmp/gp7-dom/output.txt`。

## 数据来源

| 缩写 | 含义与内容 |
|---|---|
| S1 | 源码静态阅读（本阶段指定 6 个文件 + 必要旁证）：`trajectory/{TimeAwarePlanner,VelocityProfile}.java`、`movement/{MovementProfile,PlanningState}.java`、`motion/{MotionBody,MotionStateMachine,MotionState}.java`，旁证 `path/Path.java`、`validation/PathValidator.java`、`environment/EnvironmentSnapshot.java`、`support/{SurfaceProvider,SupportSurface,Contact}.java`、`replan/PathReplanner.java`、`math/NumericTolerance.java`。 |
| S2 | `/tmp/gp7-dom/StateDominanceExperiment.java` → `/tmp/gp7-dom/output.txt`。驱动**真实** `MotionStateMachine` / `MotionBody` / `VelocityProfile` / `Path` / `PathValidator` / `MovementProfile` / `EnvironmentSnapshot`；`SupportSurface` 按 S1 契约实现（方法 `bounds/normalAt/heightAt/contact` 全部实现），未改任何仓库类。 |
| S3 | 既有文档：`docs/PHASE6-STATE-SPACE.md`（§4.2 支配关系形式化）、`PHASE6-COST-MODEL.md`、`PHASE5-TRAJECTORY.md` §2.2、`PHASE5-SLOPE.md`、`PHASE4-ROTATION-CCD.md`。 |

**S1 关键事实（逐行核对）**：

- `MotionStateMachine.step` 无随机项、无历史依赖：GROUNDED 时做支撑带检测并吸附/转 AIRBORNE；AIRBORNE 时 `vy←vy−g·dt`、梯形积分、仅下降/水平时扫掠落地（S1 `MotionStateMachine.java:38-74`）。故**完整状态 `S=(p,v,m)` 的转移是确定函数**，满足一阶 Markov。
- `MotionState` 只有 `GROUNDED/AIRBORNE`；`Phase` 是派生报告量（S1 `MotionState.java:8-14`）。
- `VelocityProfile` 含 `maxSpeed/maxAccel/maxDecel/maxTurnRate/turnCostWeight`，是**全局能力参数，不在搜索状态里**（S1 `VelocityProfile.java:9-30`）；`defaults()` = (5,8,10,π,1)。
- `TimeAwarePlanner` 的状态键是 `(ix,iy,iz,h)`，h∈0..7 离散朝向；边权 `g=dist/vmax+turnWeight·|Δθ|/maxTurnRate`，启发式 `h=dist/vmax`（S1 `TimeAwarePlanner.java:28,55,105-119,137`）。**这是当前唯一带速度/朝向雏形的原型，但不含 `v`、`m` 维度，也不是默认规划器**。
- `GridSearchPlanner`（S3/PHASE6-STATE-SPACE §1）节点键**只有 cell**，无速度/朝向/motionState —— 当前默认规划器是「位置-only」的激进降维。
- `Path` 不可变，携带 `environmentRevision` 与 `validationStatus`；`PathValidator.validate(path, ignoreRevision)` 默认 `false` 时把 revision 不符当硬失败（S1 `PathValidator.java:57-63`）。
- `PathReplanner.replan` 显式区分「revision 变化但几何不变」与「几何失效」（S1 `PathReplanner.java:53-58`）。
- 旋转姿态碰撞默认显式拒绝/UNSUPPORTED（S1 `MotionPrimitive`、S3 `PHASE4-ROTATION-CCD.md`、`PHASE5-ROTATION-CCD.md:38`）。

---

## 1. 支配模型 A ≽ B 与「任务书 5 条件」

### 1.1 状态定义

采用 S3 `PHASE6-STATE-SPACE.md` §1.2 精简统一状态：

$$
s=(p\in\mathbb{R}^3,\; v\in\mathbb{R}^3,\; m\in\{\text{GROUNDED},\text{AIRBORNE}\},\; \theta)
$$

其中 θ 仅当系统支持旋转时出现，否则固定可约去；`Phase`、`groundY`、`JUMPING/FALLING` 均为派生量不独立存储（S1）。累计代价记为 `g(s)`，环境/能力上下文记为 `Ctx=(rev, profile, velocityProfile)`（S1：revision、MovementProfile、VelocityProfile 都不在状态内，但决定转移与可达）。

### 1.2 一般支配定义（继承 S3 §4.2，作为待证明目标）

$$
s_1 \succeq s_2 \iff \forall a,\forall G:\ \operatorname{Reach}(s_1,a)\supseteq \operatorname{Reach}(s_2,a)\ \wedge\ g(s_1\!\cdot\! a)\le g(s_2\!\cdot\! a)
$$

S3 已指出：一般情形 `Reach` 包含判定是 P-space 难，不可直接判定（S3 §4.2 风险③）。本阶段把「A ≽ B」拆解为任务书 5 个**可逐项核对**的必要条件 C1–C5，再给**可判定充分条件**。

### 1.3 任务书 5 条件在模型上的落点

记 `A=(p_A,v_A,m_A,θ_A)`、`B=(p_B,v_B,m_B,θ_B)`，上下文 `Ctx_A, Ctx_B`。定义 **A ≽ B 当且仅当 C1∧C2∧C3∧C4∧C5 同时成立**：

| 条件 | 形式 | 数学含义 | 状态 |
|---|---|---|---|
| **C1 版本一致** | `Ctx_A = Ctx_B`（`rev_A=rev_B`、同一 MovementProfile、同一 VelocityProfile） | 两次搜索面对同一世界/同一能力；不同 revision 的物理世界不构成可达集比较 | `[已验证：源码+实验]` S2 S7 |
| **C2 状态兼容** | 同一支撑/接触上下文，`m_A=m_B`，θ 相同或 θ 对转移无影响 | 转移规则由 m 决定；m 不同则规则不同，无法互相模拟 | `[已验证：源码+实验]` S2 S4 |
| **C3 代价不劣** | `g(A) ≤ g(B)` | 已花代价不更差 | `[已验证：实验]` S2 S6 |
| **C4 能模拟后继或替代** | ∃ 模拟关系 R：∀B 可执行的动作 `a_B`，∃A 的动作 `a_A` 使 `(A·a_A) R (B·a_B)`，且 R 蕴含 C1∧C2 | A 的后续路径可「覆盖」B 的后续路径（可达集包含） | `[设计结论]`（一般判定不可行） |
| **C5 未来目标代价不更差** | `∀G: h*(A,G) ≤ h*(B,G)`，`h*` 为剩余最优代价 | 从 A 出发到任意目标的最优剩余代价不超过 B；与 C3 合起来给出总代价不更差 | `[设计结论]` |

> 逻辑闭环：C4 给出 `Reach` 包含，C3+C5 给出对任意 `a` 的 `g` 不劣，合起来即 §1.2 的一般定义。C1/C2 是让 C4/C5 可比的前置门槛。

### 1.4 可判定充分条件（核心结果）

**定理 D1（离散精确态的恒等支配）—— `[已验证：数学证明 + 与源码一致]`**
若 C1、且 `p_A=p_B, v_A=v_B, m_A=m_B, θ_A=θ_B`（离散精确相等），且 `g(A)≤g(B)`，则 A ≽ B。
*证明*：S1 `step` 是确定函数，同状态 ⇒ 对任意动作序列 a 有 `A·a = B·a`，故 C4 取恒等模拟关系成立；`h*(A,G)=h*(B,G)` ⇒ C5 取等号成立；C3 已设。五条件全满足。∎
*适用*：这是**唯一在完整四维状态上无条件安全**的删除规则；它正是当前 `GridSearchPlanner` 「同格点只留最小 g」成立的前提（S3 §2.3）。

**定理 D2（binned 恒等支配，需不变性守卫）—— `[部分验证]` + `[未执行：未实现不变性检查]`**
若 C1、且 A、B 在所有维度落入**同一 bin**，且该 bin 满足「转移不变性」（bin 内任意状态执行同一动作后仍落入同一后继 bin 且代价差在容差内），且 `g(A)≤g(B)`，则 A ≽ B。
*依据*：同 bin 近似恒等；但转移不变性需按 `NumericTolerance` 标定并逐 bin 验证（S1 `NumericTolerance.java:33-49`）。**当前未实现该验证，故不得启用**。

**反定理 D3（高速不支配低速，当目标含停止）—— `[已验证：反例]` S2 S6/COUNTEREXAMPLE**
「同 p、同 m、同向、`‖v_A‖≥‖v_B‖` ⇒ A ≽ B」**不成立**：当目标要求「在目标附近停下」时，制动距离 `d=v²/(2·a_brake)` 随 v 增大，高速态可能冲过目标无法停止。见 §3。S3 §4.2 的「强支配特例」（`h_max=v²/2g` 更高 ⇒ 可达集包含）**只在「向上够到更高顶点」这一单调可达语义下成立**，一旦要求落点/停止即失效。

**窄特例 D4（单调可达、同向、且代价同序）—— `[设计结论]` + `[未执行：项目无对应可执行转移]`**
若目标是「到达且不限制到达速度」的单调可达目标（越高/越远越好），同 p、同 m、同向、`‖v_A‖≥‖v_B‖`，**且** `g(A)≤g(B)`，则 A ≽ B（由 `h_max=v²/2g` 单调支持，S3 §4.2 式）。
*限制*：① 项目当前无旋转/无空中操控转移，θ 维度不可执行（S1）；② 速度相关代价（转向罚 `K·Σθ²`，S3 `PHASE5-TRAJECTORY.md` §2.2）常使 `g(A)>g(B)`，前提 fragile；③ 只在「不要求停止」的目标下成立。故**仅作规格记录，不启用**。

### 1.5 离散精确态 vs 连续近似态

| 维度 | 离散精确态 | 连续近似态（binned） |
|---|---|---|
| 判定 | 相等可精确比较，定理 D1 直接可用 | 相等变成区间包含，需容差与不变性守卫（D2） |
| 风险 | 仅计算开销，无正确性风险 | 边界抖动：S2 S5 显示 `|Δv|=0.01` 即可翻转平台可达性；S3 §3.3 顶点误差 `Δh≈v·Δv/g` |
| 结论 | 可安全剪枝（限 D1） | 未验证不变性前**不可剪枝** |

---

## 2. `/tmp` 实验验证 8 类场景（任务书 3.2）

程序 `/tmp/gp7-dom/StateDominanceExperiment.java`，输出 `/tmp/gp7-dom/output.txt`（退出码 0）。每条给状态 + 数学依据 / 实验数据。

| # | 场景 | 状态 | 实验数据 / 数学依据 | 对支配的含义 |
|---|---|---|---|---|
| 1 | 同位置同朝向不同速度 | `[已验证]` | S2 S1：`v_y=0` 一步后落地 GROUNDED；`v_y=5` 一步后 y=0.23775、仍 AIRBORNE。后继不同 | 速度入状态；仅同速可恒等支配（D1） |
| 2 | 不同朝向 θ | `[部分验证]`（设计结论） | S2 S2：`maxTurnRate=π`，θ=0 转向代价 0 s、θ=π/2 转向 0.5 s（`Δθ/ω_max`） | θ 改变未来 g；项目无旋转转移 → 不可实测，仅规格 |
| 3 | 不同垂直速度 | `[已验证]` | S2 S3：解析顶点 `v=7→2.5000`、`v=5→1.2755`（平台 y=2）；200 步实测 high 落 y=2、low 落 y=0 | 可达集不同；「更高速度可达集更大」只在单调顶点语义成立 |
| 4 | 不同运动状态 | `[已验证]` | S2 S4：`p=(0,1,0),v_y=0`；GROUNDED 一步后转 AIRBORNE 停在 y=1，AIRBORNE 一步后落到 y=0.98775、DESCENDING。后继不同 | `m` 不同则转移规则不同 → C2 不满足，不可支配 |
| 5 | 相近位置相近速度 | `[已验证]` | S2 S5：阈值 `v*=√(2g·2)=6.2610`；`v=6.26`(顶点1.9994) 不可达、`v=6.27`(顶点2.0058) 可达 | `Δv=0.01` 翻转可行性 → 近似支配需容差/守卫，不能直接合并 |
| 6 | 不同累计代价不同未来可达 | `[已验证：反例]` | S2 S6：`g_A=1.0,v=5` 不可达平台；`g_B=2.0,v=7` 可达 | `g(A)<g(B)` 但 `Reach(A)⊉Reach(B)` → 删 B 不安全（见 §3） |
| 7 | 同状态不同 revision | `[已验证]` | S2 S7：`Path` rev=1 对 env rev=2，`validate(false).valid=false`、`failures=[path environmentRevision 1 != snapshot 2]`；`validate(true).valid=true` | revision 是硬门槛：跨 revision 一律不支配（C1） |
| 8 | 同位置不同制动能力 | `[部分验证]`（解析） | S2 S8：`v=6`，`maxDecel=10` 制动距离 1.8（可在 x=2.2 停），`maxDecel=2` 制动距离 9.0（停不下） | 制动能力是 profile 参数、不在状态 → `Ctx` 不等则 C1 不成立（见 §5 限制） |

> 说明：场景 2、8 为 `[部分验证]`——场景 2 项目无真实旋转转移；场景 8 的制动距离是按真实 `VelocityProfile.maxDecel` 的解析计算（前向制动 `d=v²/(2a)`），非仿真积分。其余 6 类均为真实类驱动实测。

---

## 3. 重点反例：g(A) < g(B) 就删 B 不安全

### 3.1 构造

目标 `G` = 在 `x=2.0` 处**静止**（前向制动，能力 `VelocityProfile.defaults()`，`maxDecel=10 m/s²`）。两状态同 p、同 m、无旋转：

- `A`：`g_A=5.0`，速度 `v_A=8.0 m/s` → 制动距离 `d_A=v_A²/(2a)=64/20=3.2 m > 2.0 m` ⇒ **冲过目标，无法完成 G**。
- `B`：`g_B=6.0`，速度 `v_B=4.0 m/s` → 制动距离 `d_B=16/20=0.8 m ≤ 2.0 m` ⇒ **可在 x=2.0 前完成制动，能完成 G**。

### 3.2 实验数据（S2 COUNTEREXAMPLE，退出码 0）

```
goal G = at rest at x=2.0000 (forward-only, maxDecel=10.0000)
A: g=5.0000 v=8.0000 stoppingDist=3.2000 achievesG=false
B: g=6.0000 v=4.0000 stoppingDist=0.8000 achievesG=true
g(A)<g(B) TRUE; A achieves G FALSE; B achieves G TRUE
```

### 3.3 证明

C3（`g_A<g_B`）成立，但 C5 失败：`h*(A,G)=+∞`（A 不可完成 G），`h*(B,G)<+∞`。故 `h*(A,G) ≤ h*(B,G)` 不成立 ⇒ A ≽ B 不成立 ⇒ **不能删 B**。若按「g 小就支配」剪掉 B，搜索将错误返回 NO_PATH，丢失唯一可行解。

数学根因：制动距离 `d=v²/(2a)` 随速度**二次增长**，低速态的可停止集合并不被高速态包含；而累计代价 g 与速度无单调关系（速度可能来自 downhill 或加速段，g 更低）。这与 S3 §4.2 风险①一致。类比 S3 §2.2 反例 B：`v=7` 可达 y=2 而 `v=5` 不可，若恰是低 g 的 `v=5` 被保留，会剪掉唯一能达目标的高能态。

结论：`[已验证]` **「g(A)<g(B) ⇒ 删 B」不安全**，且这是由物理制动/二次制动距离决定的一般性反例，不是数值巧合。

---

## 4. 结论：能否证明当前条件下安全剪枝？

### 4.1 判定

**不能证明一般的、跨速度/朝向/运动状态的安全剪枝。** 能证明的只有离散精确态下的恒等支配（定理 D1，§1.4）。理由：

1. `[已验证]` 反例 §3 直接否定「低 g 支配」；S3 §4.2 的强支配特例只在单调顶点语义成立，目标含停止时失效。
2. `[设计结论]` 一般 `Reach` 包含是 P-space 难（S3 §4.2 风险③），当前无模拟器可判定 C4/C5。
3. `[已验证]` 场景 5 显示连续量近似会跨可行性边界翻转；场景 8 显示制动能力不在状态里，`Ctx` 不等即 C1 失败。
4. `[已验证]` 项目默认规划器 `GridSearchPlanner` 是位置-only，本身已把速度/朝向/motionState 压掉（S3 §2.3）——在完整四维状态上做支配剪枝的前提（状态完备）当前并不成立。

### 4.2 建议规格：`DominanceChecker`（**不实现、不启用**）

> 全部 `[设计结论]`。本阶段不改源码；以下仅为未来实现的规格，且**默认关闭**。

```
DominanceChecker (spec, not implemented)
  enabled            : boolean = false        // 默认关闭；开启需显式 opt-in
  mode               : STRICT_IDENTITY_ONLY   // 仅定理 D1；禁止 D3/D4 作为剪枝规则
  logDecisions       : boolean = true         // 每次判定记录 (stateA,stateB,gA,gB,rule,verdict)
  logRejectReasons   : boolean = true         // 记录不满足的 C1..C5 编号
  ablationSwitch     : boolean = false        // 对照：开 vs 关跑同一基准，比对成功率/最优性
  requiredContext   : rev_A==rev_B && profile equal && velocityProfile equal   // C1 硬门
  requiredStateEq   : p_A==p_B && v_A==v_B && m_A==m_B && θ_A==θ_B             // D1 硬门
  pruneRule          : if (C1 && D1 && g(A)<=g(B)) prune B; else KEEP B
  forbid             : [higher-speed-dominates, lower-g-dominates,
                         near-state-merge]   // 见 D3/§2-5
```

**验收契约**：
- `[设计结论]` 任何剪枝必须可追溯到 D1；D2/D4 只有在补齐「转移不变性验证」和「真实旋转/停止语义转移」后才可评估。
- `[设计结论]` 必须提供 `ablationSwitch` 对照：在 S2 的 6/§3 反例上，开启剪枝若把 B 删掉导致 NO_PATH，则实现不合格。
- `[设计结论]` revision 不等（C1 失败）一律记录 `reject=REVISION_MISMATCH` 并保留 B；对应 S2 S7 的硬失败语义。

### 4.3 建议结论措辞

**当前条件下不允许启用状态支配剪枝。** 唯一安全规则是与当前 `GridSearchPlanner` 等价的「同完全状态、低 g 保留」；任何基于速度/朝向/相近状态的支配都缺可执行的可达集包含证明，且已有反例（§3）表明会剪掉可行解。若未来启用，必须默认关闭、逐次记录原因、并提供开关对照。

---

## 5. 未执行 / 未验证项及原因

| 项目 | 状态 | 原因 |
|---|---|---|
| D2 的 bin 转移不变性验证 | `[未执行+原因]` | 本阶段只写报告、不改源码；需逐 bin 标定 `NumericTolerance` 并验证后继 bin 映射，工程量大且无当前 API 支持。 |
| 旋转 θ 支配的可执行验证（场景 2） | `[部分验证]` | 项目旋转 CCD 默认拒绝/UNSUPPORTED，无真实旋转转移；只用 `TimeAwarePlanner` 的转向代价公式做解析，标 `[设计结论]`。 |
| 制动能力场景 8 的仿真积分 | `[部分验证]` | 用真实 `VelocityProfile.maxDecel` 做前向制动解析 `d=v²/(2a)`，非状态机仿真；项目 `MotionStateMachine` 不积分水平制动（S1 注释）。 |
| 一般 `Reach` 包含判定复杂度实验 | `[未执行+原因]` | P-space 难（S3 §4.2），无模拟器；本阶段不做实现。 |
| `DominanceChecker` 实现与 ablation 实测 | `[未执行+原因]` | 本阶段只给规格，不改源码；按任务书要求默认关闭。 |
| 任务书原文 5 条件/8 场景的逐字核对 | `[未执行+原因]` | 仓库内无任务书全文；`session_search` 连续 3 次超时（工具故障），无法回溯。C1–C5 与场景编号按父代理下发的定义落点，若与原文有出入以原文为准。 |

> 所有结论均可由 `/tmp/gp7-dom/output.txt` 与 S1 源码复核；未执行项已明确标注，未虚构任何实测结果。
