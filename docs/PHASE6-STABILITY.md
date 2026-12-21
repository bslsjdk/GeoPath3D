# 第六阶段：支撑稳定性与动态环境

> 日期：2026-12-21。范围：**只写本文**，不改源码、不改其它文件、不推 git。
> 环境：Java 21（`javac -proc:none -Xlint:none -J-Xmx512m`，`java -Xmx512m`），无 Gradle daemon，全程 ≤3G 内存。
> 原则：对照解必须是**独立解析解**（力矩平衡、质心投影凸包、静摩擦锥、凸包单调链），**绝不把项目实现自身公式当对照**；每条结论标注**状态**（已实现 / 已验证 / 部分验证 / 未验证 / 未执行 / 设计建议）与**数据来源**。

## 数据来源

| 缩写 | 含义 |
|---|---|
| `SRC` | 当前源码通读（未修改）。核心：`movement/SupportModel.java:19-130`、`support/{SupportSurface,Contact,PlanarSupportSurface,BoxTopSurface,SurfaceProvider}.java`、`motion/{MotionStateMachine,MotionBody,MotionState}.java`、`dynamic/DynamicWorld.java`、`environment/{EnvironmentSnapshot,CollisionWorld}.java`、`movement/MovementProfile.java`、`math/NumericTolerance.java`、`replan/PathReplanner.java`。全量 95 个 `.java`，`grep` 确认无任何 `friction`/`mass`/`centerOfMass`/`SupportRegion`/`SupportResult` 字段或类型。 |
| `EXP` | `/tmp` 实验，驱动**真实项目类**。编译：`find src/main/java -name '*.java' > /tmp/gp6-src.txt && javac -proc:none -Xlint:none -J-Xmx512m -d /tmp/gp6-out @/tmp/gp6-src.txt`（108 class）；探针 `/tmp/Phase6StabilityProbe.java`（T1–T7）、辅助 `/tmp/DiagT3.java`、`/tmp/DiagNorm.java`；输出 `/tmp/phase6-probe.txt`。注：`/tmp/gp3-out` 的类文件早于 `PlanarSupportSurface.java:21:25` 的改动，故本阶段全新编译到 `/tmp/gp6-out`。 |
| `ANA` | 本报告独立解析解：静力矩平衡、质心投影落支撑凸包、Andrew 单调链凸包 + 半平面点包含、`tanθ_tip = w/h`、静摩擦锥 `tanθ ≤ μ_s`、对称共载 `N_L=N_R=mg/2`。 |
| `P5S` / `P5M` | `docs/PHASE5-SLOPE.md` / `docs/PHASE5-MINECRAFT.md`（只读参考）。 |

---

## 0. 结论速览

| # | 结论 | 状态 | 数据来源 |
|---|---|---|---|
| 1 | `isSupported()` 布尔**不足以支撑运动规划**，且三处缺陷均经实验复现：首命中即返回、默认 `minContactArea=1e-9` 近乎关闭面积门、几何支撑≠静态/动态稳定 | 已验证 | `SRC` `SupportModel.java:71-89`；`EXP` T1/T2；`ANA` |
| 2 | **不需要 `SupportRegion` + `SupportResult` 两套抽象**。最小必要结构是一个只读 `SupportResult`（聚合 contacts + 静态稳定标记 + 解析 revision），`SupportRegion` 不单独建类；`isSupported` 保留为廉价筛选 | 设计建议 | `SRC`；`EXP` T1/T2/T6 |
| 3 | 质心投影是否落在支撑接触区凸包内，给出**独立静态倾覆判据**：T1 中 `cx=0.10/0.20/0.29` 时 `isSupported=true` 但 COM 在凸包外 → 实测倾覆；解析边界 `cx=0` 与判据一致 | 已验证 | `EXP` T1/T5；`ANA` |
| 4 | 摩擦系数归属**接触副**（移动体足底 × 支撑面），质量/质心归属**移动体**，重力归属**环境**；当前源码三者全无 | 已验证（源码缺口）+ 设计归属 | `SRC` 全量 grep；`ANA`；`EXP` T7 |
| 5 | 凸脊/凹谷下 `isSupported` 与 COM 投影凸包判据**均给出相同结果**，证明静态投影判据不足以区分二者，需接触法线/力矩或二阶判据 | 已验证 | `EXP` T3；`ANA` |
| 6 | 动态地形变化下 `DynamicWorld` 用 `AtomicReference<EnvironmentSnapshot>` + revision 保证快照一致；支撑结果可做成 `(snapshot, position, profile)` 的纯函数，用 revision 做身份校验/失效标记，而非“真值” | 已验证（快照）/ 设计建议（结果绑定） | `SRC` `DynamicWorld.java:17-57`、`EnvironmentSnapshot.java:16-56`；`EXP` T6 |

---

## 1. 研究：支撑区域与稳定性七个维度

逐项给出物理定义、当前项目对应、状态与数据来源。

### 1.1 支撑区域与质心投影（COM projection）

- **物理**：静态刚体在重力场中不倾覆的充要条件（忽略摩擦时的法向支撑）是重力作用线穿过支撑接触区的凸包，即质心在水平面的投影 `p_com` 落在全部接触区域的并集凸包内；力矩平衡 `Σ r_i × (n_i N_i) = 0, Σ N_i = mg, N_i ≥ 0` 有非负解。
- **当前项目**：无质心概念、无质心投影检验；`Contact` 只给单个面的 `contactArea` 与 `surfaceNormal`（`SRC` `Contact.java:10-31`）。`SupportModel` 用足迹矩形（不是接触区）做查询窗口（`SRC` `SupportModel.java:73-77`）。
- **独立验证**：`EXP` T1（水平平台部分悬空）与 T5（斜平台 `tanθ_tip=w/h`）。T1 的 `cx=0.10` 处接触区 X 为 `[-0.20, 0.00]`，解析质心投影 `0.10` 在其外 → 倾覆，与 `isSupported=true` 相反；`cx=0.00` 处接触区 `[-0.30, 0.00]`，质心在边界 → 临界稳定。T5 解析 `θ_tip=atan(0.3/0.4)=36.8699°`，`EXP` 中 30°/36.8699° 稳定、37°/45° 倾覆，与 `h·tanθ ≤ w` 一致。
- **状态**：判据已验证；库内未实现。[已验证（独立判据）/ 未实现（库）；`EXP` T1/T5，`ANA`，`SRC`]

### 1.2 凸脊与凹谷

- **物理**：凹谷（V）两接触法线相向倾斜，水平分力互相抵消，接触区为面/线且质心投影易落入凸包；凸脊（∧）两法线背向倾斜，接触趋近脊线，任意微小偏移即产生单侧倾覆力矩，稳定域测度近零。
- **当前项目**：`isSupported` 遍历面列表，任一命中即 `true`（`SRC` `SupportModel.java:80-87`）。
- **独立验证**：`EXP` T3 用两块 30° `PlanarSupportSurface` 拼缝，脚心 `cx∈[-0.4,0.4]` 扫 7 点：凹谷与凸脊的 `isSupported` 全为 `true`，且基于 XZ 接触区并集的 COM 凸包判据也全为 `true`（两者共享同一 XZ 重叠矩形）。**结论**：静态投影判据对凸脊/凹谷不敏感，必须引入接触法线加权力矩或接触区退化（面积/线宽）判据才能区分。
- **状态**：几何行为与判据盲区已验证；区分判据未实现。[已验证（盲区）/ 未实现；`EXP` T3，`ANA`]

### 1.3 部分悬空

- **物理**：足迹部分越出支承面，接触区缩小到足迹与支承面的交集；当质心投影越过接触区边界即倾覆。
- **当前项目**：`Contact.contactArea()` 能算重叠面积（`BoxTopSurface.java:26-28`、`PlanarSupportSurface.java:62-77`），但默认 `minContactArea=1e-9` 只排除零面积（`SRC` `SupportModel.java:37,41,84`）。
- **独立验证**：`EXP` T1 中 `cx=0.29` 时接触区仅 `[-0.01,0.00]`（宽 1 cm、面积 `0.006`），`isSupported=true`；`cx=0.30` 时接触面积 0、`isSupported=false`。`P5S` §2.5 复现相同数据。面积门调大可拒小接触，但**面积阈值不能替代质心投影**：`cx=0.10` 接触面积 `0.06` 仍倾覆，除非阈值设到 `>0.06`，而阈值随足迹尺寸变化、无物理依据。
- **状态**：已验证（默认面积门不足 + 独立判据有效）。[`EXP` T1，`SRC`，`ANA`，`P5S` §2.5]

### 1.4 多支撑面合力

- **物理**：多个接触面共载时，法向反力按力矩平衡分配；对称双盒 `N_L=N_R=mg/2`，非对称则一侧可能卸载（反力为 0 时进入倾覆边界）。
- **当前项目**：`SupportModel.isSupported` 在第一个满足 `touching && area>=minContactArea && normal.y>=cos(maxSlope)-tol` 的面即 `return true`（`SRC` `SupportModel.java:80-87`）；`hasContact` 同样首命中即返回（`:99-102`）。不聚合接触、不计算合力与合力矩。
- **独立验证**：`EXP` T2 两块 `[-2,0]`/`[0,2]` 拼缝，足迹 `[-0.3,0.3]²`、`cx=0`：`Contact` 分别给出 `area_L=0.1800`、`area_R=0.1800`，解析对称共载 `N_L=N_R=mg/2`；而 `isSupported` 在 `cx=-0.4`（仅左面接触）、`cx=0`（双面共载）、`cx=0.4`（仅右面接触）三行**全部返回 `true`**，布尔无法区分单面/双面，更无法表达合力分配。
- **状态**：已验证（布尔信息丢失）。[`EXP` T2，`SRC` `SupportModel.java:80-87`，`ANA`]

### 1.5 静态倾覆边界

- **物理**：刚体半宽 `w`、质心高 `h` 置于倾角 `θ` 的面上，重力投影相对支承中心偏移 `h·tanθ`，倾覆边界 `tanθ_tip = w/h`。
- **当前项目**：无 `h`、无质心、无倾覆判据；`maxSlopeRadians` 仅约束位移向量仰角（`MovementProfile.java:74-85`）和法线门 `n.y ≥ cos(maxSlope)`（`SupportModel.java:78,85`），二者都不是力矩判据。
- **独立验证**：`EXP` T5（`w=0.3,h=0.4`）：`θ_tip=36.8699°`；`30°` 偏移 `0.2309<0.3` 稳定，`36.8699°` 临界，`37°` 偏移 `0.3014>0.3` 倾覆，`45°` 偏移 `0.4000>0.3` 倾覆。与 `P5S` §2.1 的 `θ_tip=36.8699°` 一致。
- **状态**：解析边界已验证；库内未实现。[已验证（解析）/ 未实现；`EXP` T5，`ANA`，`P5S` §2.1]

### 1.6 摩擦滑动边界

- **物理**：斜面上静摩擦锥 `|g_t| ≤ μ_s·g_n` ⇔ `tanθ ≤ μ_s`；越界后沿坡滑移加速度 `a = g(sinθ − μ_k cosθ)`。先滑还是先翻由 `arctan(μ_s)` 与 `arctan(w/h)` 比较决定（`μ_s=0.6` → `30.9638° < 36.8699°`，故先滑后翻）。
- **当前项目**：全量 95 文件无 `μ`/`friction` 字段；`MotionStateMachine` 注释明确 `no air control, no friction, no restitution`（`SRC` `MotionStateMachine.java:16`）。
- **独立验证**：`EXP` T7（`g=9.8, μ_s=0.6`）：`θ=30°` `tan=0.5774` HOLD；`θ_c=30.9638°`；`45°` `tan=1.0` SLIDE、`a=2.7719 m/s²`。状态：解析已验证，库内未实现。[已验证（解析）/ 未实现；`EXP` T7，`ANA`，`SRC`]

### 1.7 动态地形变化

- **物理**：支承面被增删/移动/旋转后，同一世界坐标的支撑判定可能改变；规划器需要能识别“结果来自哪个世界版本”，避免用旧支撑结论驱动新地形上的动作。
- **当前项目**：`DynamicWorld` 用 `synchronized(writeLock)` + `AtomicReference<EnvironmentSnapshot>` 原子发布新版本，每次 `apply/put/remove/replaceAll` 递增 `nextRevision`（`SRC` `DynamicWorld.java:17-57`）；`EnvironmentSnapshot` 不可变并持有 `revision`（`SRC` `EnvironmentSnapshot.java:16-56`）；`Path` 携带 `environmentRevision()`，`PathReplanner.replan` 用几何校验而非单纯 revision 差判定失效（`SRC` `PathReplanner.java:47-58`）。
- **注意**：`SupportModel.isSupported` 内部每次调用 `world.snapshot()`（`SRC` `SupportModel.java:80,99`），**不返回 revision**；`MotionStateMachine` 直接 `surfaces.surfaces(null)`（`SRC` `MotionStateMachine.java:80,95`），完全绕过 `EnvironmentSnapshot`，没有版本一致性保障。
- **独立验证**：`EXP` T6：`rev1=1` 的快照旧 `SupportModel` 在新增盒位置 `x=1` 判 `false`；`rev2=2` 新快照判 `true`；旧快照的 revision 与判定保持不变。状态：快照一致性已验证；支撑结果与 revision 绑定、以及 `MotionStateMachine` 的快照接入均未实现。[已验证（快照）/ 部分验证（结果绑定）；`EXP` T6，`SRC`]

---

## 2. 布尔 `isSupported` 够不够用？要不要 `SupportRegion`/`SupportResult`？

### 2.1 判断：不够用（对运动规划）

用 `EXP` 的三次反例直接坐实：

| 反例 | `isSupported` | 真实物理 | 缺失信息 | 来源 |
|---|---|---|---|---|
| 平台部分悬空 `cx=0.10/0.20/0.29` | `true` | 质心在接触区外 → 倾覆 | COM 投影 vs 接触区凸包 | `EXP` T1，`ANA` |
| 单面 vs 双面共载 `cx=-0.4 / 0 / 0.4` | 均 `true` | 单面承载 vs `N_L=N_R=mg/2` | 接触列表、合力与力矩 | `EXP` T2，`ANA` |
| 凸脊 vs 凹谷 30° | 均 `true` | 稳定域截然不同 | 接触法线分布、接触区退化 | `EXP` T3，`ANA` |

**边界声明**：`isSupported` 作为**廉价几何筛选**是够用的，且必须保留——它回答“脚下有没有符合坡度/面积门槛的支承面”，供 `unsupportedFraction`/`supportAlong` 与规划器快速剪枝（`SRC` `SupportModel.java:107-126`）。它**不够用**于回答“能否安全站立/执行该动作”，尤其不能作为运动规划的支撑可行性终判。

### 2.2 最小必要结构：只加 `SupportResult`，不单列 `SupportRegion`

不为增加抽象而增加抽象。理由：

1. `Contact` 已携带单面 `touching`/`contactArea`/`surfaceNormal`/`signedGap`（`SRC` `Contact.java:10-31`），**支撑区域的信息载体已经存在**；凸包/接触多边形可由聚合后的 `List<Contact>` 直接算出，再包一个 `SupportRegion` 类只是多一层间接引用。
2. 真正缺失的是**“遍历所有合格面后的聚合结果 + 静态判据 + 版本标识”**，一个不可变值对象即可承载：

```java
// 设计建议，未实现；字段均为只读
record SupportResult(
    long environmentRevision,      // 来自所钉住的 EnvironmentSnapshot.revision()
    List<Contact> contacts,        // 所有合格接触，非首命中
    double totalContactArea,       // 聚合面积（用于扩展/诊断，非稳定判据）
    boolean comProjectedInHull,    // COM 投影 ∈ 接触区并集凸包（静态倾覆判据）
    boolean stable                 // 静态稳定 = 合格接触非空 && comProjectedInHull
) {}
```

- 新增 `SupportModel.evaluate(profile, position, Vector3 comWorld)` 返回 `SupportResult`；`isSupported` 保留原签名，内部可委托 `evaluate(...).stable()` 或维持筛选语义。
- 不做 `SupportRegion` 类；若后续需要接触多边形做可视化/力矩积分，再以 `List<Contact>` 上的纯函数形式引入。
- 动态稳定（滑落/加速度/惯性）**不塞进 `SupportResult`**，另留给动力学层；本阶段不引入 `SupportRegion`/`SupportResult` 到源码。
- **状态**：设计建议，未实现。[`SRC` `Contact.java`、`SupportModel.java`；`EXP` T1/T2/T6；`ANA`]

---

## 3. 摩擦系数、质心、质量的参数归属与物理意义

当前源码三者皆无（`SRC` 全量 grep）。归属必须按物理定义区分，避免把接触副参数错塞进单侧：

| 参数 | 归属 | 物理意义 | 库内现状 / 建议落点 | 状态 | 数据来源 |
|---|---|---|---|---|---|
| `μ_s`（静摩擦系数） | **接触副** `(足底材料, 支撑面材料)` | 决定静摩擦锥 `tanθ ≤ μ_s`，即滑移临界角；无量纲，不是环境或移动体的单方属性 | 无。建议 `SupportSurface` 携带 `surfaceFriction`、`MovementProfile` 携带 `footFriction`，合成 `μ_s = combine(foot, surface)`（需明确 `min` 或 `√(μ_a μ_s)`，本阶段不定默认值）；若只允许单侧配置，放支撑面并声明“等效 `μ_s`” | 设计归属 / 未实现 | `SRC` grep；`ANA`；`EXP` T7；`P5S` §4.1 |
| `μ_k`（动摩擦系数） | **接触副** | 滑移后的摩擦力，通常 `μ_k < μ_s`，决定 `a = g(sinθ − μ_k cosθ)` | 无；同上 | 设计归属 / 未实现 | `SRC` grep；`ANA`；`EXP` T7 |
| `mass m` | **移动体** | 惯性质量；在纯静态倾覆/滑落判据中 `m` 在力矩与力平衡两侧约去，只有引入惯性/加速度/冲量时才必要 | 无。`MovementProfile` 是移动体参数载体，可作为归属点 | 设计归属 / 未实现 | `SRC` `MovementProfile.java`；`ANA` |
| `COM` 质心（世界坐标或相对参考点偏移） | **移动体** | 重力作用点；水平投影决定倾覆判据，高度 `h` 决定 `tanθ_tip = w/h` 与重力力矩臂 | 无。`MovementProfile` 描述局部形状与参考点（`SRC` `MovementProfile.java:12-13`），质心偏移应归属移动体；评估时与 `position` 合成世界质心 | 设计归属 / 未实现 | `SRC` `MovementProfile.java:12-13`；`ANA`；`EXP` T1/T5 |
| `gravity g` | **环境** | 重力加速度大小与方向（+Y up，`g>0` 向下）；决定滑移加速度与法向反力大小 | 仅 `MotionStateMachine` 构造器有 `double gravity`（`SRC` `MotionStateMachine.java:25,29-35`），`SupportModel`/`MovementProfile` 无 | 已实现（限 motion 层）/ 环境归属 | `SRC` `MotionStateMachine.java:25,29-35`；`EXP` T7 |

**实验假设说明**：`EXP` T7 取 `g=9.8`、`μ_s=μ_k=0.6`（干燥粗糙地面参考），T5 取 `w=0.3, h=0.4`（质心高为假设），只为让 `θ_c≈30.96°`、`θ_tip≈36.87°` 落在测试角之间以区分判据；**不是库默认值**。状态：解析基准已验证。[`EXP` T5/T7，`ANA`]

---

## 4. 静态稳定性判定与独立验证

完整动力学（速度、加速度、惯性力、接触力分布、滚动、移动平台）不适合本阶段：源码无质量/质心/摩擦，且 `MotionStateMachine` 明确只做竖直速度、无摩擦无恢复（`SRC` `MotionStateMachine.java:14-22`）；`P5S` §4.3/§6 与 `P5M` §5 均将完整物理列为暂缓。**先完成静态稳定性判定**：

### 4.1 判据（独立解析解）

给定所有合格接触 `c_i`（面或面片），质心世界投影 `p_com=(x_c,z_c)`：

1. 取每个接触的水平支撑区域（水平面为足迹∩面投影矩形；斜面按其 XZ 投影多边形），求并集凸包 `H`（`ANA` Andrew 单调链）。
2. `comProjectedInHull = p_com ∈ H`（半平面测试，边界容差 `ε`）；等价于存在非负法向反力 `N_i≥0` 满足 `ΣN_i=mg` 且 `Σr_i×n_iN_i=0`。
3. `stable = (合格接触非空) && comProjectedInHull`。

**物理边界**：只判静态倾覆；不判滑落（`tanθ≤μ_s`）、不判动态惯性、不区分凸脊/凹谷（见 §1.2）、不判接触区退化到线/点时的数值病态。

### 4.2 `/tmp` 实验与解析解对照

探针 `/tmp/Phase6StabilityProbe.java` 驱动真实 `BoxTopSurface`/`PlanarSupportSurface`/`SupportModel`/`DynamicWorld`，凸包与点包含由独立单调链实现。

| 实验 | 场景 | 解析期望 | 实测 | 状态 | 来源 |
|---|---|---|---|---|---|
| T1 | 平台 `x∈[-2,0]`，足迹半宽 0.3，`cx=0.00/0.10/0.20/0.29/0.30/0.31` | `cx≤0` 稳定，`cx>0` 倾覆 | `isSupported` 在 `0.00..0.29` 全 `true`；独立 COM 凸包判据 `0.00=true`、`0.10/0.20/0.29=false`、`0.30/0.31=false`（无接触） | 已验证（判据与解析一致，并暴露布尔缺陷） | `EXP` T1，`ANA` |
| T2 | 双盒拼缝 `cx=-0.4/0/0.4` | 均稳定；`cx=0` 时 `N_L=N_R=mg/2` | `isSupported` 全 `true`；`Contact` 给出 `area_L=area_R=0.1800`；布尔无法区分单双面 | 已验证（布尔信息不足） | `EXP` T2，`ANA` |
| T3 | 30° 凸脊/凹谷，`cx∈[-0.4,0.4]` 7 点 | 静态 XZ 投影判据对二者不敏感 | 两者 `isSupported` 全 `true`，COM 凸包全 `true` | 已验证（判据盲区） | `EXP` T3，`ANA` |
| T4 | 精确 45° 平面 | 有接触 | `touching=true, area=0.18, normalY=0.7071`；`P5S` §2.7 的 dominant-axis 缺陷已在当前源码 `axisTol=1e-9` 修复 | 已验证（回归确认） | `EXP` T4，`SRC` `PlanarSupportSurface.java:49-54` |
| T5 | 斜平台 `w=0.3,h=0.4` | `θ_tip=atan(0.3/0.4)=36.8699°` | `30°/36.8699°` 稳定，`37°/45°` 倾覆 | 已验证（解析） | `EXP` T5，`ANA` |
| T7 | 摩擦滑移边界 `g=9.8,μ=0.6` | `θ_c=30.9638°`，`45°` 滑移 `a=2.7719 m/s²` | 与解析完全一致；库内无对应实现 | 已验证（解析）/ 未实现（库） | `EXP` T7，`ANA` |

---

## 5. 动态地形变化：支撑结果的 revision / 快照一致性

### 5.1 现状（`SRC`）

- `DynamicWorld`：`synchronized(writeLock)` 串行写，`AtomicReference<EnvironmentSnapshot>` 原子发布，`apply/put/remove/replaceAll` 每次递增 `nextRevision`；`current()` 给读者完整不可变快照（`SRC` `DynamicWorld.java:17-57`）。`DynamicWorldTest.concurrentReadersSeeConsistentSnapshots` 已验证无撕裂快照（`SRC` `src/test/java/io/geopath3d/dynamic/DynamicWorldTest.java:50-71`）。
- `PathReplanner.replan` 示范了正确范式：**revision 只做身份，几何重新校验决定是否失效**——“a revision bump whose geometry is unchanged must not invalidate the path”（`SRC` `PathReplanner.java:47-58`）。
- 支撑侧缺口：`SupportModel` 绑定构造时的 `CollisionWorld`（即某一固定 `EnvironmentSnapshot`），每次 `isSupported` 读 `world.snapshot()`，但**不暴露 revision**；`MotionStateMachine` 调 `surfaces.surfaces(null)`，绕开快照与版本（`SRC` `MotionStateMachine.java:80,95`）。

### 5.2 处理策略（设计建议，未实现）

1. **纯函数化**：`SupportResult` 必须绑定 `environmentRevision`，由同一不可变 `EnvironmentSnapshot` 算出。一次规划/一次运动步内**钉住同一个 snapshot**，保证该步内所有支撑查询自洽；`EXP` T6 已验证旧快照不会被新 `put` 污染。
2. **失效判定**：地形变化后的支撑结果用 `oldRev != currentRev` 标记“需复查”，但**不因 revision 变化直接判旧结果非法**；按 `PathReplanner` 范式对关键路径点重新执行 `evaluate`，几何结果一致则沿用，不一致则触发 replan。
3. **运动时的一致性**：`MotionStateMachine` 应改为接收不可变 `EnvironmentSnapshot`（或带 revision 的 surface set），而不是 `surfaces(null)`；否则动态地形下 `highestSupport`/`sweptLanding` 会在无版本约束下读最新表面，导致同一步内前后不一致。
4. **并发语义**：`DynamicWorld` 已保证快照原子性；支撑评估本身无写操作，可在同一 snapshot 上并发执行，无需额外加锁。

### 5.3 `EXP` T6 实测

```
rev1=1 rev2=2 oldSnapshot@newPos=false newSnapshot@newPos=true
oldSnapshot@oldPos=true oldRevUnchanged=true
```

状态：快照一致性已验证；结果 revision 绑定与 `MotionStateMachine` 快照接入为设计建议、未执行。[`EXP` T6，`SRC` `DynamicWorld.java`、`EnvironmentSnapshot.java`、`MotionStateMachine.java`、`PathReplanner.java`]

---

## 6. 未执行项与原因

| 项 | 状态 | 原因 |
|---|---|---|
| 源码修改 / `SupportResult` 落地 / 单元测试重跑 / git 推送 | **未执行** | 任务明确禁止；只写本文 |
| 完整动力学仿真（滑移加速度积分、惯性力、移动平台、滚动） | **未执行 / 暂缓** | 本阶段只做静态稳定性判定 + 独立解析解；源码无质量/质心/摩擦，且 `P5S` §6、`P5M` §5 已列边界 |
| 凸脊/凹谷的力矩平衡数值求解 | **未执行** | 需接触法线加权力分配与线性规划/QP，超出静态投影判据范围；`EXP` T3 已证实投影判据对此不敏感 |
| 摩擦系数合成规则标定、材料表 | **未执行** | 源码无摩擦字段，且需游戏侧材料契约（`P5S` §4.1） |
| `MotionStateMachine` 动态地形快照改造与并发压测 | **未执行** | 不改源码；`DynamicWorldTest` 的快照一致性已在源码侧存在，但 motion 层未接入 |
| 45° dominant-axis 缺陷回归 | **已验证通过** | `EXP` T4；当前 `PlanarSupportSurface.java:49-54` 已含 `axisTol=1e-9`，`P5S` §2.7 的缺陷已修复 |

---

## 7. 结论摘要（逐条状态 + 来源）

1. **布尔 `isSupported` 不足以支撑运动规划**：首命中即返回（`SupportModel.java:80-87`）、默认 `minContactArea=1e-9` 形同虚设（`:37,41,84`）、几何支撑≠静态/动态稳定；`EXP` T1/T2/T3 均给出实证反例。[已验证；`SRC`，`EXP` T1/T2/T3，`ANA`]
2. **最小必要结构是一个 `SupportResult`，不单列 `SupportRegion`**：`Contact` 已承载单面接触信息，只需聚合所有合格接触 + COM 投影凸包判定 + `environmentRevision`；`isSupported` 保留为廉价筛选。[设计建议；`SRC` `Contact.java`，`EXP` T1/T2/T6]
3. **静态倾覆判据已独立验证**：质心投影落在接触区并集凸包内；`EXP` T1 中 `cx=0.10/0.20/0.29` 时 `isSupported=true` 却判倾覆，T5 解析 `θ_tip=atan(0.3/0.4)=36.8699°` 完全吻合。[已验证（判据与解析）/ 未实现（库）；`EXP` T1/T5，`ANA`]
4. **参数归属明确**：`μ_s/μ_k` 属接触副、质量与质心属移动体、重力属环境；源码中三者全无（仅 `MotionStateMachine` 有 `gravity`），`tanθ≤μ_s` 滑移边界与 `tanθ_tip=w/h` 倾覆边界仅做解析对照（`θ_c=30.9638°`, `45°` 滑移 `a=2.7719 m/s²`）。[已验证（缺口与解析）/ 设计归属；`SRC` grep，`EXP` T5/T7，`ANA`]
5. **凸脊/凹谷与动态地形**：凸脊/凹谷下几何支撑与 COM 投影判据均相同，须额外法线/力矩判据；动态地形下 `DynamicWorld` 快照与 revision 一致性已验证（`EXP` T6），支撑结果应按 `(snapshot, position, profile)` 纯函数化并用 revision 做失效标记，而 `MotionStateMachine` 当前 `surfaces(null)` 绕过快照。[已验证（快照）/ 设计建议；`SRC` `DynamicWorld.java`、`MotionStateMachine.java`、`PathReplanner.java`，`EXP` T3/T6]
