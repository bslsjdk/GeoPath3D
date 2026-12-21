# 第十阶段：轨迹时间模型与接触语义报告

> 日期：2026-12-21。范围：**只写本文**；不改源码、不改其它文件、不推 git。工作区中其它 `?? / M` 文件（`collision/DynamicSweepResult.java`、`collision/DynamicCollisionDetector.java`、`dynamic/DynamicObstacle.java`、`dynamic/ConstantVelocityObstacle.java`、`dynamic/MotionSegment.java`）为并行任务产物，非本阶段产物；本阶段不修改、不担保其后续改动。
> 原则：每条结论标**状态**，并给出**数学推导 / 源码行号 / 实验数据**；不编造。跑不了的项明确标「未执行+原因」。
> 状态标记：`[已验证]`（源码+实测）/ `[部分验证]` / `[已发现问题]` / `[设计结论]` / `[未执行+原因]`。

## 0. 环境、固定快照与独立性声明

**环境**（`/tmp`，未写仓库）：手机 proot Ubuntu 24.04，OpenJDK `21.0.13.1`；`javac -proc:none -Xlint:none -J-Xmx512m`、`java -Xmx512m`；内存上限 3G；**未启动 Gradle daemon**。

**固定快照（并行改源码风险规避）**：任务开始时工作区正被并行 agent 修改（首次抓取 `/tmp/p10-sem-src` 于 22:56:47 抓到 `DynamicSweepResult` 新 API 与 `DynamicCollisionDetector` 旧调用的中间态，编译 4 错）。等待并行编辑稳定（lead 确认 134/134 测试绿）后，于 **2026-12-21 22:58:16 +0500** 重新抓取 `src/main/java` → `/tmp/p10-sem-src`（104 个 `.java`），编译到 `/tmp/p10-sem-out`（124 个 `.class`，`javac` 退出码 0）。本文**所有源码行号均指此固定快照**；快照关键文件 md5：

| 文件（快照） | mtime | md5 |
|---|---|---|
| `trajectory/TrajectoryGenerator.java` | 21:37:25 | `294d9f82bf27aa92c616555ff5683ebc` |
| `trajectory/TrajectoryValidator.java` | 22:36:54 | `69fbef1b5735de6a8ca1e4f14fc61f66` |
| `collision/DynamicCollisionDetector.java` | 22:57:10 | `fe7104c7a04b1cd9c9598100aaef39ac` |
| `collision/DynamicSweepResult.java` | 22:56:47 | `7c72a4b49a6be6ce702edde6445bf5d1` |
| `dynamic/DynamicObstacle.java` | 22:56:26 | `05808df2501d6a07b6da7fe9836419cb` |
| `dynamic/MotionSegment.java` | 22:56:26 | `c9f3ac9f819be8fe0ba999ce75f302db`（并行新增） |

**实验**：`/tmp/p10-sem/GenTimeProbe.java` → `/tmp/p10-sem/gen-time-output.txt`（退出码 0）；`/tmp/p10-sem/ContactProbe.java` → `/tmp/p10-sem/contact-output.txt`（退出码 0）。均驱动**真实项目类**（编译自 `/tmp/p10-sem-out`），数学对照使用独立 `double` 计算（梯形公式、判别式），不调用被测方法自证。

**数据来源**：S1 任务指定 9 文件源码静态阅读；S2 旁证 `VelocityProfile/Path/PathValidator/EnvironmentSnapshot/CollisionWorld/MotionStateMachine/SupportModel/MotionState/MotionSegment/ConstantVelocityObstacle/CollisionDetector/NumericTolerance`；S3 参考 `docs/PHASE9-CCD.md`、`docs/PHASE9-TEMPORAL-PLANNING.md`、`docs/PHASE9-TRAJECTORY-VALIDATION.md`、`docs/COLLISION_SEMANTICS.md`；S4 `/tmp` 两实验。

---

## 1. 轨迹点速度与段位移速度语义

### 1.1 字段含义与现状 `[已验证]`（S1）

`TrajectoryPoint` 是 `(position, velocity, time, motionState, heading)` 的 record（`TrajectoryPoint.java:7-17`），只校验非空与 `time` 有限（`:14-17`），**不校验 `velocity` 与 `position/time` 的一致性**。`Trajectory` 只是点列 + `duration`（末点时间）+ `sourcePath` + `validated/fallbackReason` 的不可变容器（`Trajectory.java:8-35`）。

源码中 `velocity` 的实际赋值（`TrajectoryGenerator.java:41-69`）：
- 中间点 `i` 的 `vel` = **该点出发段**的单位方向 × 选定速率 `v`（`:44-61`），即 `p[i].velocity` 表示「从 `p[i]` 离开、驶向 `p[i+1]` 的段速度」；
- 末点恒为 `Vector3.ZERO`（`:41`，末点不进入 `if (i < size-1)` 分支）；
- fallback（校验失败）中所有点 `velocity=ZERO`（`:84`）。

### 1.2 点间插值 / 段是否恒速 `[已验证]`（S1 + S4）

**全仓库没有任何插值函数**：`TrajectoryPoint` 没有 `at(t)`，`Trajectory` 没有采样方法（S1 全文）。唯一把「段」当运动模型使用的是 `TrajectoryValidator.validate`（`TrajectoryValidator.java:43-60`）：

```
segT   = b.time() - a.time()
segVel = (b.position() - a.position()) / segT          // :47  段位移速度
sweep(agent, T(a.position()), segVel, obs, s0, s1, ...) // :56-57 恒速扫掠
```

即验证器把每段当成**恒速直线** `p(t)=a.pos + segVel·(t-a.time)`。而生成器内部给点赋的 `velocity` 是**段速度**，G4 实验（§2）显示 `segVel == p[i].velocity`（除末点外），两者在数值上一致：

| 场景 | seg | segVel | `p[from].speed` | 一致? |
|---|---|---|---|---|
| C1 单段 | 0→1 | 5.000000 | 5.000000 | 是 |
| C2 多段 | 0→1 / 1→2 | 5.000000 / 5.000000 | 5 / 5 | 是 |
| C3 含转向 | 0→1 / 1→2 | 5.000000 / 2.000000 | 5 / 2 | 是 |
| C4 短段 | 0→1 / 1→2 | 5.000000 / 5.000000 | 5 / 5 | 是 |

结论 `[已验证]`：**在当前实现里，「点速度」=「出段恒速」，段内隐含恒速直线插值，且 `p[i].velocity == segVel(i→i+1)`**。末点速度 0 是约定的边界哨兵（不参与任何段），不是「到达时真实速度」。

### 1.3 加速度 / 转向是否支持 `[已验证]`（S1）

- **加速度**：`TrajectoryGenerator` 只在 `:59-60` 用 `dv = v - prevVel.length()` 做**段间瞬时速度跳变的时间补偿**（加 `min(|dv|/maxAccel, len/v)` 到时间戳），但**没有生成任何段内加速曲线**，也没有状态量表示加速度。`VelocityProfile.maxDecel` 字段存在（`VelocityProfile.java:11,21,28`）但生成器**从未引用**（grep 确认）。`MotionStateMachine` 只积分竖直速度（`MotionStateMachine.java:15,57-73`），水平加速未实现。
- **转向**：`heading` 在 `:47` 按段方向算，`heading` 变化用 `maxTurnRate` 限制段速率（`:49-57`），但转向被**折进段速下降**，没有角速度状态、没有转弯弧线，段仍是直线。
- **矛盾根源**：`TrajectoryValidator` 假设段恒速直线（`collision` 当恒速），而 `TrajectoryGenerator` 的时间戳又隐含「段间有加速/减速时间」（`constraint` 检查把加速度当未定义）——两套假设存在于不同层，互不校验，故表现为「碰撞当恒速直线、约束检查当未定义加速」。

### 1.4 统一的分段运动模型 `[设计结论]`

为消除矛盾，正式定义（与源码现状对齐的最小模型）：

```
轨迹 = 点序列 P0..Pn，每点 Pi=(pi, vi, ti, mi, hi)
第 i 段 (i=0..n-1)：时间 τ∈[0, Δti=ti+1-ti]
  位置 p(τ) = pi + v̄i·τ,    v̄i = (pi+1 - pi)/Δti   （恒速直线；CCD 用此）
  速度 v(τ) = v̄i 恒定向，   |v̄i| = |vi| = |vi+1| 除端点外
  段间 (ti) 允许瞬时速度跳变 vi→vi+1，其耗时通过时间戳偏移体现
  加速度 ai = (vi+1 - vi)/(ti+1 - ti) 显式定义为「段间等效」，段内 ai=0
  末点 vn=0 约定为「到达即停」哨兵，不代表进入末段前的速度
```

数学一致性条件（供验证器检查）：`∀i<n: (pi+1-pi)/(ti+1-ti) == vi == vi+1`（端点例外），即段位移速度必须等于点速度。**当前源码未显式检查此条件**；G4 实验显示正常情况下成立，但它是隐含约定而非强制不变量。`[已发现问题]` 该不变量未被 `TrajectoryValidator` 检查（其 `:40` 只查 `speed ≤ vmax`、`:39` 只查时间递增），结构不一致（如人为篡改 `velocity`）不会被发现。

> 注：若将来要引入真段内加减速，必须把 `p(τ)` 改为分段二次式，并把 CCD 的 `segVel` 换成保守包络（如取段首/末/峰值速度的上界扫掠），否则「恒速 CCD」与「加速运动」矛盾会重新出现。本阶段不改源码，标 `[设计结论]`。

---

## 2. `TrajectoryGenerator` 时间模型独立数学验证

### 2.1 理论梯形速度曲线 `[已验证]`（独立 double 计算）

给定直线段长 `L`、初速 `v0`、末速 `vf`、上限 `vmax`、加速度 `a`、减速度 `d`，可行最快曲线：加速到 `vpeak`、巡航、减速到 `vf`。若 `dAcc+dDec ≤ L`：

```
vpeak = min(vmax, sqrt((L + v0²/(2a) + vf²/(2d)) / (1/(2a)+1/(2d))))
T = (vpeak-v0)/a + (L - (vpeak²-v0²)/(2a) - (vpeak²-vf²)/(2d))/vpeak + (vpeak-vf)/d
```

`GenTimeProbe.trapezoidTime` 用纯 `double`/`Math` 实现，**不调用任何项目类**。

### 2.2 与生成器输出逐项对照 `[已验证]`（S4，全部实际打印值）

`VelocityProfile.defaults()` = `vmax=5, a=8, dec=10, turnRate=π`（`VelocityProfile.java:24`）。

| 场景 | L | 理论 T（rest→rest） | 生成器 T | 差 | 首点时间 | 生成器是否用 decel |
|---|---|---|---|---|---|---|
| C1 单段 0→100 | 100 | 20.562500 | 20.625000 | +0.0625 | 0.625000 | 否（用 a=8） |
| C2 两段 0→10→20 | 20 | 4.562500 | 4.625000 | +0.0625 | 0.625000 | 否 |
| C3 0→10→(10,0,1) 含 90° 转 | 11 | 2.762500 | 3.125000 | +0.3625 | 0.625000 | 否 |
| C4 短首段 0.05→10.05 | 10.05 | 2.572500 | 2.020000 | **−0.5525** | 0.010000 | 否 |

**逐项分析**：

1. **加速时间被错误放在第一个路点之前 `[已发现问题]`**。C1 中 `p[0].time = 0.625000 = 5/8 = vmax/maxAccel`，即生成器把「从静止加速到段速」的时间加在**起点之前**（`:59-60` 在 `i=0` 时 `prevVel=0`，`dv=5`，`t += 5/8`），但 `p[0]` 的 `position=起点`、`velocity=5`，意味着「t=0.625 时才在起点且已有速度 5」——**没有 t=0 的出发点**，也没有真实加速轨迹。C2/C3 同样首点 0.625。这违反「轨迹从 t=0 开始」的直觉，且首点速度非零却在起点，与 §1.4 的「段内恒速、段间跳变」模型自相矛盾（加速发生在哪一段？没有）。
2. **末端减速是否真实 `[已发现问题]`**。末点 `velocity=0`（`:41`），但**没有减速段**：C1 最后一段 `segVel=5.0`（`dt=20, d=100`），末点速度却标 0，意味着「到达 t=20.625 瞬间速度从 5 跳到 0」，没有减速距离/时间。生成器**从未调用 `vp.maxDecel()`**，末点 0 只是哨兵，不是真实制动。C2/C3/C4 同样（最后一段 segVel 保持 5/2/5，末点突变为 0）。理论 T 用 `dec=10` 算出的减速时间与生成器的「瞬时跳变」不同，正是 C1/C2 +0.0625、C3 +0.3625 差异的一部分来源。
3. **段位移与时间是否一致 `[部分验证]`**。生成器的段时间由 `:67` 决定：`t += len / max(vel.length(), vmax*0.3)`。因 `vel.length()` 通常等于选定段速 `v`，故 `segT = len/v`，`segVel = len/segT = v = p[i].velocity`（§1.2 表四例全一致）。**但 C4 暴露不一致**：短首段 `len=0.05`，`:60` 的加速时间 `min(|dv|/a, len/v)=min(0.625, 0.01)=0.01` 被加在首点前，而段本身 `dt=0.01`，于是首点 t=0.01、次点 t=0.02——「0.01 秒走 0.05 米 = 5 m/s」成立，但那段 0.01 秒同时被当成「加速时间」，**同一时间被既算加速又算恒速位移**。C4 生成器总时 2.02 < 理论 2.5725（差 −0.5525），因为它既没有真实起步加速（首点就 5 m/s）也没有真实末端减速，只是「按 vmax 匀速走完全程 + 两段被截断的伪加速时间」。
4. **转向限速 `[已验证]`** C3：第二段 90°，`dTheta=π/2`，`travel=len/v=1/5=0.2`，`maxTurnRate·travel=π·0.2≈0.628 < π/2`，触发 `:55` 降速 `v=max(5·0.3, 1·π/(π/2))=max(1.5,2)=2`，与实测 `p[1].speed=2.0` 一致。转向以降速实现，符合源码，无弧线。
5. **C3 理论差 +0.3625 的构成**：生成器用转向降速（2 m/s 走 1 m 用 0.5 s）而非理论按直线 11 m 的梯形曲线；两者模型不同，差异非 bug，但说明「理论 T」只适合作直线段参照，含转向段需另建模型。

**结论**：生成器时间模型 `[已发现问题]`：首点加速时间前移、末端减速虚假、短段时间双重计入；段位移/时间一致性仅在「首点非零速 + 末点哨兵」的约定下成立，不构成真实梯形速度剖面。`vp.maxDecel` 未被使用是明确实现缺口。

---

## 3. 接触语义统一

### 3.1 动态球-球解析分支的四类输出 `[已验证]`（S1 + S4）

快照 `DynamicCollisionDetector.analyticSphereSphere`（`DynamicCollisionDetector.java:122-148`）返回 `DynamicSweepResult.ContactKind` 四值（`DynamicSweepResult.java:5,15-26`）：

- `d = pa-pb`，`R = ra+rb+err`（`err` 预测误差保守膨胀，`:125-126`），`c = |d|²−R²`，`bq = 2 d·vRel`，`aq = |vRel|²`，`disc = bq²−4aq·c`（`:127-137`）。
- **判别式 > 0（真穿越）**：首根 `tau=(-bq−√disc)/(2aq)` 在 `[0, Δt]` 内 → `PENETRATING`（`:144-147`）。
- **判别式 = 0（相切）**：`|disc| ≤ 1e-12·max(1,bq²)`，`tau=-bq/(2aq)` 在窗内 → `TOUCHING`（`:139-142`）。
- **判别式 < 0（分离）** → `NO_CONTACT`（`:138`）。
- **起始重叠** `c<0`（严格在膨胀球内）→ `PENETRATING(t0)`（`:129`）；**起点恰在边界** `|c|≤1e-12`：相向 `d·vRel<0` → `TOUCHING(t0)`，相离 → `NO_CONTACT`（`:130-133`）。
- **末端相切**：`tau==Δt` 仍判 `TOUCHING`（`:141`，`tau ≤ t1-t0`），与静态 CCD `tContact=1` 一致。
- **窗口内穿透**：`tau∈[0,Δt]` 才命中；窗外（如 `tau=1.9, Δt=1`）→ `NO_CONTACT`（`:146`）。
- **UNSUPPORTED**：预测窗外、运动模型未知、旋转、误差未知、几何不支持 → `DynamicSweepResult.unsupported(reason)`（`:45-66,85-87`），`collides()` 抛 `IllegalStateException`（`DynamicSweepResult.java:35-40`）。

### 3.2 实验数据（S4 `/tmp/p10-sem/contact-output.txt`，实际打印）

| 场景 | 判别式/条件 | kind | hit | t | collides(ALLOW) | collides(TOUCH) |
|---|---|---|---|---|---|---|
| disc>0 穿越 | `disc=400>0` | PENETRATING | true | 0.400000 | true | true |
| disc=0 相切 | `disc=0` | TOUCHING | true | 0.500000 | false | true |
| disc<0 分离 | `disc<0` | NO_CONTACT | false | NaN | false | false |
| 起始重叠 | `c<0` | PENETRATING | true | 0.000000 | true | true |
| 起点相切相向 | `c=0, d·v<0` | TOUCHING | true | 0.000000 | false | true |
| 起点相切相离 | `c=0, d·v>0` | NO_CONTACT | false | NaN | false | false |
| 末端相切 | `tau=1` | TOUCHING | true | 1.000000 | false | true |
| 窗外穿透 | `tau=1.9>1` | NO_CONTACT | false | NaN | false | false |
| 预测窗外 | t1=2>validTo=1 | UNSUPPORTED | false | NaN | 抛 IllegalStateException（同静态） |

### 3.3 与静态 CCD 语义对照 `[已验证]`（S4 静态对照 + S1）

静态 `SweepResult.collides(policy)`（`SweepResult.java:45-51`）：`initialOverlap→true`；`ALLOW_TOUCHING` 需有限 `tPenetration`；`TOUCHING_IS_COLLISION` 任意 hit 即 true。`ContactPolicy.isCollision(CollisionState)`（`ContactPolicy.java:10-14`）：`ALLOW_TOUCHING↔PENETRATING`，`TOUCHING_IS_COLLISION↔{TOUCHING,PENETRATING}`。

| 语义维度 | 静态 CCD（SweepResult） | 动态 CCD（ContactKind） | 一致? |
|---|---|---|---|
| 严格穿越 | `hit, tPen 有限 → PENETRATING` | `disc>0 → PENETRATING` | 一致 |
| 相切 | `tPen=NaN → TOUCHING`，ALLOW=false | `disc=0 → TOUCHING`，ALLOW=false | 一致 |
| 分离 | `noHit → NO_CONTACT` | `disc<0 → NO_CONTACT` | 一致 |
| 初始重叠 | `initialOverlap → PENETRATING` | `c<0 → PENETRATING(t0)` | 一致 |
| 末端相切 t=1 | `tC=1,tPen=NaN → TOUCHING` | `tau=1 → TOUCHING` | 一致 |
| 窗外事件 | `tEnter>1 → noHit` | `tau>Δt → NO_CONTACT` | 一致 |
| 不支持 | `supported=false → collides() 抛异常` | `UNSUPPORTED → collides() 抛异常` | 一致 |
| 策略映射 | `ALLOW↔仅 PENETRATING` | `collides(ALLOW)=kind==PENETRATING`（`:37-39`） | 一致 |

**关键结论 `[已验证]`**：动态四值语义与静态 `ContactPolicy` **无冲突**——`PENETRATING` 对应静态 `CollisionState.PENETRATING`（两种策略都算碰撞），`TOUCHING` 对应静态 `TOUCHING`（仅 `TOUCHING_IS_COLLISION` 算碰撞），`NO_CONTACT` 对应 `SEPARATED`，`UNSUPPORTED` 对应 `supported=false`。未自造不一致规则。

**与 PHASE9 的历史差异说明 `[已发现问题→已修复]`**：`docs/PHASE9-CCD.md` §5.2 曾记录底层 `sweepSphereSphere` 把严格相切算成有限 `tPenetration`（`tContact+ε/speed`），导致 `ALLOW_TOUCHING` 误报。快照 `ContinuousCollisionDetector.java:202-212` 已改为「`sq≤1e-12 → tPen=NaN`（相切仅接触）」，S4 静态对照中 `disc=0 tangency` 的 `tPen=NaN, collides(ALLOW)=false` 确认该缺陷已修复。动态分支的相切语义与修复后的静态语义一致。

> 注：本阶段只验证球-球解析分支（任务指定）。Box 障碍的 `fromStatic` 映射（`DynamicCollisionDetector.java:102-116`）逻辑同构，但本阶段未构造 Box 用例，标 `[未验证]`（非任务硬性要求，见 §6）。

---

## 4. MotionState 来源

### 4.1 硬编码现状与根因 `[已验证]`（S1）

`TrajectoryGenerator.generate` 在两处把 `motionState` 恒置 `MotionState.GROUNDED`：主路径 `:64`、fallback `:84`。**根因**：生成器只有一个 `Path`（几何路点）和 `EnvironmentSnapshot`（静态碰撞世界），没有支撑面查询（`SupportModel`/`SurfaceProvider`）、没有重力/竖直速度状态（`MotionStateMachine`/`MotionBody`）。`MotionState` 只有 `GROUNDED/AIRBORNE` 两态（`MotionState.java:8-10`），相位由竖直速度符号派生（`:13`），而轨迹层根本没有竖直动力学信息——`TrajectoryPoint.velocity` 是段速度（§1），`heading` 是水平朝向，没有 `vy` 语义。因此生成器**无从判断** GROUNDED 是否成立，只能硬编码。与 `docs/PHASE9-TRAJECTORY-VALIDATION.md` §4 的审计结论一致。

### 4.2 最小正确修法 `[设计结论]`

`TrajectoryPoint` 带 `motionState` 字段，正确与否取决于它是否反映真实支撑状态。要标 `GROUNDED`，**至少**同时满足：

1. **支撑接触**：`SupportModel.isSupported(profile, p)` 在该点成立，即足迹内有支撑面接触、面积 ≥ 阈值、法线朝上（`SupportModel.java:71-89`）；若 `profile.requiresGroundSupport()==false`，`isSupported` 直接返回 true（`:72`），此时 GROUNDED 仅表示「无支撑要求」，语义需注明。
2. **竖直速度为零**：`vy≈0`（`MotionStateMachine` 中 GROUNDED 分支把 `vy` 置 0，`:48,53`），即该点不在上升/下降。
3. **位置贴合支撑面**：`p.y` 落在支撑面 `supportY - footOffset` 的接触带内（`MotionStateMachine.java:41-54`，eps 带防抖动）。
4. **整段一致**：若段内任一点失去支撑（如越过悬崖），该段起点不能标 GROUNDED；应用 `SupportModel.supportAlong(profile, from, to)`（`:123-126`）或 `unsupportedFraction`（`:107-121`）检查整段。

**最小改法**（不改现有类签名）：在 `TrajectoryGenerator` 构造时注入一个 `(MovementProfile, Vector3) → MotionState` 的解析器（或 `SupportModel` + `MotionStateMachine` 引用），在点生成处（`:64`/`:84`）用该解析器按上述条件判定；**无支撑模型/无竖直速度信息时，不得默认 GROUNDED，应拒绝生成或返回 `AIRBORNE` + 明确 reason**（例如 `Trajectory.fallbackReason` 写明 `motionState unresolved`）。当前 `TrajectoryValidator` 不检查 `motionState`（`TrajectoryValidator.java:33-63` 只查时间/速度/碰撞/窗口），建议补一条「若 profile 要求支撑则点必须 GROUNDED 且支撑成立」的一致性检查。本阶段不改源码，标 `[设计结论]`。

### 4.3 无模型时明确拒绝 `[设计结论]`

当前生成器**没有**支撑面/重力/竖直速度输入，因此任何 GROUNDED 标注都是无依据的。正确行为是：无支撑模型 → 不标 GROUNDED（返回 `AIRBORNE` 或拒绝），并在 `Trajectory.fallbackReason` 记录原因；不应像现在这样静默硬编码。

---

## 5. 状态汇总与未执行项

| # | 条目 | 状态 | 数据来源 |
|---|---|---|---|
| 1 | `TrajectoryPoint.velocity` = 出段恒速；段恒速直线；点速度==段位移速度 | `[已验证]` | S1 `:41-69` + S4 表四例 |
| 2 | 加速度/转向仅段间补偿与降速，无段内曲线；`maxDecel` 未用 | `[已验证]` | S1 `VelocityProfile.java:11,24` + grep |
| 3 | 统一分段运动模型（段内恒速、段间等效加速度、末点哨兵） | `[设计结论]` | §1.4 推导 |
| 4 | 段位移/时间不变量未被 Validator 检查 | `[已发现问题]` | S1 `TrajectoryValidator.java:39-40` |
| 5 | 生成器时间模型：理论梯形 vs 实测（C1-C4） | `[已验证]` | S4 gen-time-output.txt |
| 6 | 首点加速时间前移（起点 t=0.625, v=5） | `[已发现问题]` | S4 C1/C2/C3 |
| 7 | 末端减速虚假（末段仍 5 m/s，末点突降 0） | `[已发现问题]` | S4 C1/C2/C4 |
| 8 | 短段时间双重计入（C4 总时 2.02 < 理论 2.5725） | `[已发现问题]` | S4 C4 |
| 9 | 转向限速以降速实现 | `[已验证]` | S4 C3（2 m/s） |
| 10 | 动态球-球四值语义（判别式/重叠/相切/末端/窗外） | `[已验证]` | S1 + S4 contact-output.txt |
| 11 | 动态与静态 ContactPolicy 语义一致，无自造规则 | `[已验证]` | S4 对照表 + S1 |
| 12 | PHASE9 相切误报缺陷已修复 | `[已验证]` | S4 静态 tPen=NaN + S1 `CCD.java:202-212` |
| 13 | MotionState 硬编码根因与最小修法 | `[已验证]`+`[设计结论]` | S1 + §4 |
| 14 | Box 障碍动态分支接触语义 | `[未验证]` | 非任务硬性要求；未构造 Box 用例，见下 |
| 15 | 段内真加速度模型的 CCD 包络 | `[未执行+原因]` | 需改源码/新增二次扫掠 API，本阶段不改源码 |

**未执行项原因**：第 14 项任务书指定的球-球解析分支已全覆盖，Box 分支属扩展验证，本阶段未构造用例（可后续补）；第 15 项属实现级工作，且现有 CCD 仅线性扫掠（与 PHASE9 §4.1.8 一致），本阶段不改源码，故不编造实测。

---

## 6. 结论

1. `[已验证]` 当前实现中 `TrajectoryPoint.velocity` 就是「出段恒速」，段恒速直线插值，`p[i].velocity == 段位移速度`（四例全一致）；但这是隐含约定，`TrajectoryValidator` 未强制检查该不变量。`[设计结论]` 统一模型应把段内恒速、段间等效加速度、末点 0 哨兵写清，消除「碰撞当恒速、约束当未定义加速」的层间矛盾。
2. `[已发现问题]` 生成器时间模型有三处真实缺陷：**加速时间加在首点之前**（首点 `t=vmax/a=0.625, v=5`，无 t=0 出发点）、**末端减速是假**（末段仍 5 m/s，末点突标 0，`maxDecel` 从未使用）、**短段时间双重计入**（C4 总时 2.02 < 理论 2.5725）。段位移/时间在「首点非零速+末点哨兵」约定下数值一致，但不构成真实梯形剖面。
3. `[已验证]` 动态球-球解析分支严格区分 `NO_CONTACT/TOUCHING/PENETRATING/UNSUPPORTED`，判别式 >0/＝0/<0、起始重叠、相切相向/相离、末端相切、窗口内穿透九类场景实测与静态 `ContactPolicy` 语义逐项一致（ALLOW↔仅 PENETRATING、TOUCH↔两者、UNSUPPORTED→抛异常），未自造规则；PHASE9 记录的相切误报在快照中已修复。
4. `[已验证]`+`[设计结论]` `MotionState` 恒 GROUNDED 的根因是生成器无支撑面/重力/竖直速度输入；最小修法是注入 `(profile,pos)→MotionState` 解析器，按支撑接触、`vy≈0`、贴合支撑面、整段一致四条件判定，无模型时明确拒绝而非静默硬编码。
5. 全部实验在 `/tmp`（快照 `/tmp/p10-sem-src` → `/tmp/p10-sem-out`，22:58:16 固定，javac 退出码 0），两实验退出码 0；未执行项已按原因标注，未虚构任何实测结果。本阶段只写本文件，未改源码、未推 git。
