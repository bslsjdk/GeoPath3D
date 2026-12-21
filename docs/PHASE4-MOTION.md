# 第四阶段：运动状态模型设计报告

日期：2026-12-21。范围：只写本文，不改源码、不改其他文档、不推 git。
原则沿用第三阶段：任务书和现有代码都可能错；先看清职责与反例，再界定最小模型，不引入完整物理引擎。
状态标注：已验证 / 部分验证 / 未验证 / 暂缓。每条结论都给出数据来源；实验在 `/tmp`，未碰仓库源码。

---

## 0. 结论速览

1. 现有三个类的边界是清楚的：`MovementProfile` 管**静态能力约束**，`SupportModel` 管**瞬时几何支撑**，`PathValidator` 管**整段路径合规判定**；三者都不管"随时间演化的运动状态"。[已验证，源码]
2. "支撑"是布尔瞬时几何关系，把它直接当"是否着地"会出错：小跳（v0=0.4~1.0）时探针仍报 supported，朴素布尔状态机会在半空提前 grounded；footY 下沉 0.001 时支撑又突然消失。[已验证，/tmp 原型]
3. 最小正确状态集合是 **2 个状态**：`GROUNDED` / `AIRBORNE`。`JUMPING`、`FALLING` 不是独立状态，而是"进入 AIRBORNE 的原因"和"AIRBORNE 的 vy 符号"，可由变量推导，故不进最小集。[已验证，原型 11/11]
4. 最小模型需要两件现有代码没有的东西：**带容差的接触带**（对称 margin，避免 1e-9 单侧容差把脚底下沉 0.001 判成无支撑）和**扫掠落地**（避免高速下落穿过薄平台）。[已验证，原型 A2/C1]
5. 本阶段止步于运动学状态机，不做完整物理引擎；摩擦/斜面法线/旋转 CCD/动态平台/真实抛物线跳跃列为技术债。[部分验证 + 未验证，见 §6]

---

## 1. 职责边界：谁管什么

### 1.1 现状梳理（全部来自源码逐行阅读）

| 类 | 输入 | 输出 | 真正管的事 | 不管的事 |
|---|---|---|---|---|
| `MovementProfile` | 构造参数（不可变） | 能力查询（`allowsTranslation`、各 getter） | 形状/膨胀碰撞体、单步水平/上下限、坡度、安全间隙、探针深度、`requiresGroundSupport`、`jumpApproximationAllowed` | 不读环境、不看位置历史、不产生运动、不判碰撞 [已验证：`MovementProfile.java:15-113`] |
| `SupportModel` | `profile` + 一个 `Vector3` 位置 + `CollisionWorld` | `isSupported` 布尔 / `unsupportedFraction` / `supportAlong` | 瞬时几何支撑：足迹向下探针与物体顶面相交 `[footY-probe, footY+1e-9]`；按 profile chunk 采样连续支撑 | 无重力、无速度、无时间、无状态；明确注释"does NOT implement gravity/jumping" [已验证：`SupportModel.java:18-97`] |
| `PathValidator` | `Path` + 环境快照 | `ValidationResult`（ok/fail + 失败清单） | 起终点 free、revision、世界边界、段数一致、每段 `allowsTranslation`、CCD 扫掠不穿、`unsupportedFraction>0` 即失败 | 不维护状态、不模拟执行、不决定"下一帧去哪"；只回答"这条已给出的路径合不合规" [已验证：`PathValidator.java:47-165`] |

依赖方向：`movement`（含 SupportModel）→ `validation`（PathValidator）；`PathValidator` 持有一个 `SupportModel` 实例并使用它（`PathValidator.java:33,40,105-110`）。`Shape3D` 只提供 `localBounds()/worldBounds()/transformed()`，是纯几何接口，无任何支撑/运动语义（`Shape3D.java:5-15`）。[已验证，源码]

### 1.2 把"支撑"当布尔判定的局限

`SupportModel.isSupported` 返回单一布尔，定义是"该参考位置此刻被几何支撑"。它回答的问题是"**能不能站在这**"，不是"**现在是否站着**"。反例（全部 `/tmp` 实测，见 §4）：

- **R1 中途跳起仍报支撑**：v0=0.5 的跳跃，第 1~5 帧 `isSupported` 都为 true，而 vy 在第 4 帧已转负、y 仍高于地面 0.006。若把布尔当 grounded，第 4 帧就会被判落地（提前 3 帧）。[已验证，`/tmp/Naive3.java`]
- **R2 单侧容差导致支撑突变**：当前判定要求 `ob.maxY <= footY + 1e-9`（`SupportModel.java:68`）。脚下沉到 `footY=-0.001` 时，地面顶面 `0.0 > -0.001+1e-9`，支撑立刻变 false——尽管脚离地面只有 1mm，远在 probe=0.05 内。[已验证，`/tmp/MotionStateProbe3.java` A2 + `/tmp/Diag2.java`]
- **R3 无支撑需求 profile 恒 true**：`requiresGroundSupport=false` 时 `isSupported` 在任意高度返回 true（`SupportModel.java:54`）；自由飞行体在 y=5 也"supported"。布尔语义与"着地"彻底脱钩。[已验证，`/tmp/MotionStateProbe3.java` G1]
- **R4 未采样的落地穿透**：支撑是瞬时查询，不是扫掠事件；一帧下落量超过 probe+平台厚度时，采样点会跨过平台，布尔全程 false。[已验证，`/tmp/MotionStateProbe.java` T5]

小结：布尔支撑是**几何约束**，不是**运动状态**。状态机需要的是"接触 + 相对速度 + 时间连续性"三元组，布尔只是其中一个输入。[已验证，原型]

---

## 2. 最小正确状态集合

### 2.1 候选评估（GROUNDED / AIRBORNE / JUMPING / FALLING）

| 候选 | 是否进最小集 | 理由 |
|---|---|---|
| `GROUNDED` | **是** | 唯一"受支撑约束"的状态：可侧向移动、可起跳、y 钉在支撑面；与其它状态的物理规则不同，不可省。 |
| `AIRBORNE` | **是** | 唯一"受重力约束"的状态：y 由 vy 积分、无主动水平推进（本最小模型）、落地需专门条件；与 GROUNDED 规则不同，不可省。 |
| `JUMPING` | 否 | 只是"进入 AIRBORNE 的动作"。区分它只需在 AIRBORNE 上记 `vy>0`（上升段）或"起跳源"标志；若做成独立状态，则需多一组转移边（JUMPING→FALLING/→GROUNDED），而它的落地判定与 FALLING 完全相同，纯属冗余。[已验证，原型 E1 用 ASCENDING 临时态即可正常完成跳跃；但 ASCENDING/DESCENDING 也非最小集，见下] |
| `FALLING` | 否 | 只是 AIRBORNE 中 `vy<0` 的别名。落地条件（扫掠接触且 vy≤0）与"从跳跃最高点下落"一致，无需单独状态。 |

### 2.2 最小集 = {GROUNDED, AIRBORNE}

**为什么是最小**：状态集合的必要性由"转移规则不同"决定。
- 去掉 GROUNDED → 没有"可起跳/钉在地面"的语义，无法定义起跳触发点。
- 去掉 AIRBORNE → 没有"重力积分 + 扫掠落地"的语义，无法表达腾空。
- 加上 JUMPING/FALLING → 不产生新规则（落地判定、重力积分都复用 AIRBORNE），只增加状态数与转移边，违反最小。

辅助量（**不是状态**）：`vy`（带符号垂直速度）、`supportSurfaceY`（当前接触面高度，落地时确定）、`jumpRequested`（本帧是否触发起跳）、`canJump`（profile 的 `jumpApproximationAllowed` 或显式输入）。它们描述状态内的数值，不改变"受哪种约束"。[已验证，原型用 3 状态实现，但 ASCENDING/DESCENDING 仅为诊断拆分；合并成 AIRBORNE 后规则不变——见 §3.3]

---

## 3. 状态转换条件、速度约束、重力、支撑恢复

### 3.1 定义与前提

- 接触高度 `footY = pos.y + collisionShape.localBounds().minY`（本项目 profile 形状 minY=0，故 `footY=pos.y`）。[已验证：`SupportModel.java:55-56`]
- **接触带**（原型修正）：物体顶面 `top` 满足 `top >= footY - m` 且 `top <= footY + probe + m`（`m` 为对称容差，原型取 1e-6）。取代当前 `top <= footY + 1e-9` 的单侧判定，解决 R2。[已验证，`/tmp/MotionStateProbe3.java` A3/A4/A5]
- **扫掠落地**：从上帧 `prevFoot` 到本帧 `newFoot`，若存在 `top ∈ [newFoot - m, prevFoot + m]` 且 `prevFoot >= top - m`，则本帧落地并把 `pos.y` 钉到 `top`。解决 R4。[已验证，C1]
- 重力只作用于 AIRBORNE：`vy -= g*dt`；GROUNDED 时 vy=0。水平位移按外部输入（本模型不主动推进）。

### 3.2 状态转换表

| 当前状态 | 触发条件 | 目标状态 | 动作 / 副作用 | 数据来源 |
|---|---|---|---|---|
| GROUNDED | 本帧无接触（足迹下 probe 内无 top） | AIRBORNE | `vy=0`（开始自由落体） | 原型 F1：整只脚离开平台后才转；`SupportModel.java:64-71` |
| GROUNDED | `jumpRequested && canJump` | AIRBORNE | `vy=v0>0`；**本帧禁止用几何布尔重判落地** | 原型 E1；`/tmp/Naive2.java` 显示 v0∈[0.4,1.0] 时朴素布尔会提前落地 |
| GROUNDED | 接触保持、无跳 | GROUNDED | `vy=0`，`pos.y=supportSurfaceY`（钉住） | 原型 D1：300 帧无抖动 |
| AIRBORNE | `vy -= g*dt` 后仍无任何接触 | AIRBORNE | 积分 `pos.y += vy*dt` | 原型 B1 下落 25 帧 |
| AIRBORNE `vy≤0` | 扫掠落地命中 `top` | GROUNDED | `pos.y=top`，`vy=0`，记录 `supportSurfaceY=top` | 原型 B1/C1/D1 |
| AIRBORNE `vy≤0` | 接触带内出现 top，但扫掠未命中（脚已在面下） | GROUNDED | `pos.y=top`，`vy=0`（防卡在面下） | 原型 A3/A4 + MotionStateProbe3 的 D1 |
| AIRBORNE `vy>0` | 无论是否报"supported" | AIRBORNE | 忽略几何布尔，继续上升 | 原型 E1；`/tmp/Naive3.java` R1 |

### 3.3 速度约束

- GROUNDED：水平位移必须满足 `profile.allowsTranslation(delta)`（`MovementProfile.java:75-85`），垂直位移为 0（除非起跳）。
- AIRBORNE：水平推进本最小模型**不提供**（无空中操控输入，避免引入加速度/摩擦）；若上层要空中 steer，应作为后续显式输入，不属于本阶段。
- 重力：`vy` 每帧减 `g*dt`，无终端速度（本模型）；`g` 为外部配置，不从 `MovementProfile` 读——现有 profile 没有重力字段。[已验证，原型 `G=9.8`]
- 帧率无关性：本原型固定 `dt=1/60`，**未验证**变 dt 下的能量一致性/穿透阈值，列为技术债。

### 3.4 支撑恢复条件

从 AIRBORNE 回到 GROUNDED 必须**同时**满足：
1. 垂直速度 `vy <= 0`（不在上升段）；
2. 扫掠落地命中，或接触带内有 top 且脚不低于它（§3.1）；
3. 水平足迹与该 top 有重叠（原型用 `queryAabb` 的足迹带保证，等价于 `SupportModel` 的足迹定义）。
满足后：`pos.y = top`，`vy = 0`，`supportSurfaceY = top`。[已验证，原型 B1/C1/D1/F1]

---

## 4. `/tmp` 状态转换原型与边界测试

### 4.1 原型说明（不改仓库源码）

- 驱动**真实已编译**的 `SupportModel`（`/tmp/gp3-out`，Java 21）。
- 文件：`/tmp/MotionStateProbe.java`（v1 暴露问题）、`/tmp/MotionStateProbe2.java`（v2 两层）、`/tmp/MotionStateProbe3.java`（v3 修正模型，11/11 通过）、`/tmp/Naive.java`、`/tmp/Naive2.java`、`/tmp/Naive3.java`（朴素布尔反例）、`/tmp/Diag2.java`~`/tmp/Diag4.java`（诊断）。
- 编译运行：`javac -cp /tmp/gp3-out -d /tmp/gp3-probe /tmp/MotionStateProbe3.java && java -Xmx512m -cp /tmp/gp3-out:/tmp/gp3-probe MotionStateProbe3`。无 Gradle daemon，内存 512m。[已验证，命令实跑]

### 4.2 v1 暴露的问题（朴素布尔 = grounded）

| 用例 | 期望 | 实测 | 判定 |
|---|---|---|---|
| T1 脚底恰好接触 top | supported | true | 已验证，`isSupported(y=0)=true` |
| T2 小跳（v0=2）首帧 | 不落地 | 布尔 true 但 vy>0 → 朴素机不落地 | 已验证（本例未暴露） |
| T3 走出边缘 | 整脚离开才 AIRBORNE | `pos.x-0.3>3` 才翻转 | 已验证 |
| T4 从高处下落 | 落到地面 | 朴素机穿过 y=0 落到 y=-23.76 | **已发现逻辑漏洞**：无扫掠落地 |
| T5 高速穿薄台 | 不漏 | 一帧 0.3 直接穿过 | **已发现逻辑漏洞** |
| T7 恰好接触下落 | 落地 | 沉到 y=-0.0194 | **已发现逻辑漏洞** |
| T8 平地连续 300 帧 | 不抖动 | 197 次误翻 | 部分是探针 bug（地面只到 x=10，走 30 到界外） |

### 4.3 v3 修正模型结果（11/11 通过）

| 用例 | 内容 | 结果 |
|---|---|---|
| A1 | 当前模型恰好接触 supported | PASS（true） |
| A2 | 当前模型下沉 0.001 → unsupported | PASS（false，坐实 R2） |
| A3 | 修正接触带在 y=-0.001 仍接触 | PASS（true） |
| A4 | 修正接触带在 y=-0.02（probe 内）接触 | PASS（true） |
| A5 | 修正接触带在 y=-0.06（超 probe）不接触 | PASS（false） |
| B1 | 从 y=2 下落 25 帧精确落地 y=0 | PASS |
| C1 | 高速下落穿薄台被扫掠落地拦住 | PASS |
| D1 | 平地连续 300 帧无抖动 | PASS（0 次） |
| E1 | 完整跳跃弧 24 帧落地、无提前 grounded | PASS（early=0） |
| F1 | 走出边缘后才转 AIRBORNE | PASS（offStep=1，x=3.30） |
| G1 | 无支撑需求 profile 在 y=5 恒 supported | PASS（坐实 R3） |

### 4.4 边界条件与逻辑漏洞清单

- **恰好接触**：当前模型 `footY=top` 为 true（A1）；但 `footY=top-0.001` 变 false（A2）。修正后对称容差解决（A3）。[已验证]
- **刚好离开边缘**：支撑按足迹（不是中心点）判定，整脚离开 `x-0.3>3` 才转 AIRBORNE（F1）。注意浮点累积：0.1×300=30.000000000000156，探针/边界测试必须用容差。[已验证]
- **连续帧更新**：修正模型 300 帧无抖动（D1）；朴素布尔在小跳 v0=0.4~1.0 时第 3~7 帧提前 grounded（`/tmp/Naive2.java`）。[已验证]
- **逻辑漏洞 L1**：布尔支撑不能表达"起跳中仍 within probe"→ 必须忽略上升段的几何布尔。[已验证]
- **逻辑漏洞 L2**：无扫掠落地 → 高速/大 dt 穿薄平台。[已验证]
- **逻辑漏洞 L3**：单侧 1e-9 容差 → 脚微沉即失支撑。[已验证]
- **未验证**：变 dt、斜面法线、旋转姿态、动态支撑面、多帧连续跳跃链。[未验证]

---

## 5. 最小模型 vs 完整物理引擎的边界

### 5.1 本阶段最小模型（建议范围）

- 2 状态 `GROUNDED`/`AIRBORNE` + `vy` + 接触带 + 扫掠落地 + 起跳忽略布尔。
- 重力是标量 `vy -= g*dt`，无空气阻力、无终端速度、无空中操控。
- 接触用 AABB 顶面近似（沿用 `SupportModel` 的足迹/顶面定义），不做任意斜面法线。
- 支撑面是静态 `EnvironmentSnapshot` 的 AABB/Box；不处理移动平台的相对速度。
- 不触碰 `MovementProfile`/`SupportModel`/`PathValidator` 现有接口（原型独立在 `/tmp`）。[已验证，原型可独立运行]

### 5.2 不在本阶段（完整物理引擎边界）

| 能力 | 归属 | 状态 |
|---|---|---|
| 摩擦/静摩擦、加速度曲线、空中操控 | 完整动力学 | 暂缓 |
| 斜面法线支撑、法向反力 | 完整物理 | 未验证（第三阶段已标） |
| 旋转姿态变化的 CCD | 碰撞层 | 未验证（源码 UNSUPPORTED） |
| 动态支撑面（移动平台）与相对速度 | 完整物理 | 未验证（第三阶段已标） |
| 真实抛物线跳跃（抛物线积分 + 落点预测） | 完整物理 | 暂缓（`jumpApproximationAllowed` 只做几何近似） |
| 变 dt / 固定步长累加器 / 能量一致性 | 完整物理 | 未验证 |
| 多 agent 共享环境状态一致性 | 系统集成 | 未验证 |

### 5.3 技术债（按优先级）

1. **TD1（P1）**：`SupportModel` 单侧容差 `1e-9` 改成对称容差（≥1e-6），否则脚微沉即失支撑（R2/A2）。[已验证问题，未改源码]
2. **TD2（P1）**：落地需要扫掠检测（prevFoot→newFoot），否则大 dt/高速穿薄台（R4/C1）。[已验证问题，未改源码]
3. **TD3（P1）**：状态机需显式忽略上升段几何布尔，否则小跳提前落地（R1/Naive2）。[已验证问题，原型已解决]
4. **TD4（P2）**：`requiresGroundSupport=false` 的 profile 必须整体绕过状态机（G1）。[已验证]
5. **TD5（P2）**：若未来引入 dt 变化，需固定步长累加 + 终端速度，当前未验证。
6. **TD6（P2）**：斜面法线、动态平台、旋转 CCD 沿用第三阶段技术债，未动。
7. **TD7（P3）**：`PathValidator.hasGroundSupport`（`PathValidator.java:155-161`）仍保留硬编码 ±0.3 的旧单点查询（与 `SupportModel` 新定义并存）。它未被 `validate()` 使用，属遗留 API；后续应删除或委托给 `SupportModel`，避免误用。[已验证，源码]

---

## 6. 每条结论的状态与数据来源

| # | 结论 | 状态 | 来源 |
|---|---|---|---|
| 1 | 三职责边界清晰，均不管时间状态 | 已验证 | 源码逐行：`MovementProfile.java`、`SupportModel.java`、`PathValidator.java`、`Shape3D.java` |
| 2 | 布尔支撑≠grounded（R1/R2/R3/R4） | 已验证 | `/tmp/Naive2.java`、`/tmp/Naive3.java`、`/tmp/Diag2.java`、`/tmp/MotionStateProbe3.java` A2/G1 |
| 3 | 最小状态集 = {GROUNDED, AIRBORNE} | 已验证（设计推导 + 原型） | 原型 v3 11/11；JUMPING/FALLING 可由 vy 推导 |
| 4 | 需对称容差接触带 + 扫掠落地 | 已验证 | 原型 A3/A4/A5（接触带）、B1/C1（扫掠落地） |
| 5 | 状态转换表与速度/重力/恢复条件 | 已验证 | 原型 B1/D1/E1/F1（下落、连续帧、跳跃、边缘） |
| 6 | 变 dt 一致性 | 未验证 | 原型固定 dt=1/60，无变 dt 实验 |
| 7 | 斜面法线 / 动态平台 / 旋转 CCD | 未验证 | 第三阶段 `PHASE3-SUPPORT.md:69-71`、`ARCHITECTURE.md:80` 沿用 |
| 8 | 完整物理引擎（摩擦/加速度/空中操控） | 暂缓 | 任务书范围限定；无对应实验 |
| 9 | 技术债 TD1~TD4 | 已验证问题 | v1/v3 原型实测；源码未改 |
| 10 | TD7 `hasGroundSupport` 遗留硬编码 | 已验证 | `PathValidator.java:155-161` 源码 |
| 11 | 原型命令可重复、低内存、无 Gradle daemon | 已验证 | 实跑 `javac -cp /tmp/gp3-out` + `java -Xmx512m`，无 daemon |

---

## 7. 与前期文档的一致性

- 继承 `PHASE3-SUPPORT.md` 的支撑定义（接触高度/足迹/探针/顶面约束），不推翻它，只指出其布尔语义不足以当状态。
- 继承 `PHASE3-SUPPORT.md:70-71` 和 `PHASE3-REPORT.md:99,112` 列出的"跳跃状态机未验证"缺口，本阶段给出设计 + 原型验证，但**未改仓库源码**，故仓库能力不变。
- 继承 `MOVEMENT_MODEL.md:22-25` 的"jumpApproximationAllowed 只做几何近似，真实跳跃留给后续 DynamicMovementModel"——本阶段最小模型是该方向的**设计原型**，不是已交付的运行时模块。
- 未声称任何未做的实现：原型在 `/tmp`，不在 `src/`，不推 git。[已验证，本次只写本文]
