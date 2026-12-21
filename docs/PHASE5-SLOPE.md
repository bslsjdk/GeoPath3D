# 第五阶段：斜面运动与稳定性模型

> 日期：2026-12-21。范围：**只写本文**，不改源码、不改其它文件、不推 git。
> 原则：对照解必须是**独立解析解**（重力分解 `g·sinθ`、`g·cosθ`、`tanθ>μ`、平面法线 `n·up=cosθ`、AABB 顶面的解析极值），**绝不用实现自身的公式当对照**。
> 每条结论标注**状态**（已实现 / 已验证 / 部分验证 / 未验证 / 暂缓）与**数据来源**。

## 数据来源

| 缩写 | 含义 |
|---|---|
| `SRC` | 源码通读。因实验期间源码正被并发改写，用固定快照 `/tmp/gp3-src2`（88 个 .java），MD5：`SupportModel.java=15ae4b6a99a84e0c9bae6f7c3ba7ca25`、`MovementProfile.java=59f960dc67d1a076537ec97466eec78d`、`PlanarSupportSurface.java=5cac3e8b3ba23cc18c3cfb018d5ffa6b`、`BoxTopSurface.java=245a4d0afa15215213fe52fd258d0aec`、`Contact.java=77575c347c26c263451581c1cc84962d`、`SupportSurface.java=f82a97aa098ae6a3de184f337c1e07f2`、`SurfaceProvider.java=b800029c89e260d73892eb75b450c39d`。 |
| `EXP` | `/tmp` 实验，Java 21，`-Xmx512m`，无 Gradle daemon。编译：`find /tmp/gp3-src2 -name '*.java' > /tmp/gp3-s2.txt && javac -proc:none -Xlint:none -d /tmp/gp3-out2 @/tmp/gp3-s2.txt`；探针 `/tmp/SlopeMotionProbe2.java`（A–I，`/tmp/slope-probe2-final.txt`）、`/tmp/Debug45.java`、`/tmp/Debug45b.java`、`/tmp/Debug45c.java`、`/tmp/Confirm45.java`。驱动**真实项目类**。 |
| `ANA` | 本报告的独立解析解：牛顿力学重力沿斜面分解、静摩擦滑移判据、倾覆力矩判据、刚体旋转几何求顶面高度与法线。 |
| `P4S` / `P4M` | `docs/PHASE4-SLOPE.md` / `docs/PHASE4-MOTION.md`。 |

**两组实现路径必须区分**（`SRC` `SupportModel.java:36-63`）：
- **默认 provider（defaultSurfaceProvider）**：对每个 `CollisionObject` 取 `o.worldBounds()` 构造 `BoxTopSurface`，即 **AABB 顶面近似**。无需注入，是当前任何 `new SupportModel(world)` 的实际行为。
- **注入 provider（SurfaceProvider）**：通过 `new SupportModel(world, policy, surfaces, minContactArea)` 注入 `SupportSurface` 列表（如 `PlanarSupportSurface` 包裹 `ConvexPolygon`）。**几何能力已具备，但没有自动从 `CollisionWorld` 提取斜面/多边形顶面的默认实现**，需游戏层适配器提供。本阶段不写源码，实验在 `/tmp` 自行注入真实 `PlanarSupportSurface`（用 OBB 自身轴计算其 4 个顶面顶点，见 `EXP SlopeMotionProbe2.obbTopPolygon`）。

---

## 0. 结论速览

| # | 结论 | 状态 | 数据来源 |
|---|---|---|---|
| 1 | 三概念已由源码显式分离：`hasContact`=几何接触，`isSupported`=有效支撑，`Stability` 无实现 | 已实现（概念）/ 已验证（对照） | `SRC` `SupportModel.java:24-28,71-104`；`EXP` G |
| 2 | 默认 provider 在 ≥5° 斜面真实脚位全部 false negative（0° 才 true），与 `P4S` 一致 | 已验证 | `EXP` B；`ANA` 顶面高度 |
| 3 | 注入 `PlanarSupportSurface` 后 5°/15°/30° 与三种倾斜方向、凹谷均正确判有效支撑（30° 内 `n.up=cos30=0.866` 通过法线门） | 已验证 | `EXP` B/C/D；`ANA` `n·up` |
| 4 | **发现 45° 数值缺陷**：`PlanarSupportSurface.contact` 的 dominant-axis 判定 `ay>=ax` 在精确 45° 因 `n.y=0.70710678118654750 < n.x=0.70710678118654760` 为 false，直接放弃 XZ 投影 → 45° 全部无接触；44.9° 正常 | 已验证（缺陷） | `EXP` Debug45/Debug45c/Confirm45；`SRC` `PlanarSupportSurface.java:43-47` |
| 5 | `maxSlopeRadians` 仍只约束位移向量（`allowsTranslation`），与摩擦滑落边界 `θ_c=arctan(μ)` 完全无关；`isSupported` 的法线门只做可站立性筛选，不是动力学稳定性 | 已验证 | `SRC` `MovementProfile.java:74-85`、`SupportModel.java:78,85`；`EXP` G/H；`ANA` |
| 6 | 动态稳定性（滑落/倾覆/加速度/滚动）**未实现**，摩擦系数 nowhere in code；需明确环境参数与默认值假设 | 未实现 / 暂缓 | `SRC` 全文 grep；`ANA` A；`EXP` A/G |

---

## 1. 三个概念的严格区分

`SRC` `SupportModel.java:24-28` 与 `support/Contact.java:5-9` 已在注释中声明三概念分离。本阶段用实验逐条给出判定条件与所需数据。

| 概念 | 定义与回答的问题 | 判定条件（精确） | 所需数据 | 实现归属 | 状态 | 数据来源 |
|---|---|---|---|---|---|---|
| **几何接触** geometric contact | 移动体足底与支承面在探针带内存在公共点/重叠；"碰到了吗？" | 存在 `SupportSurface` 使 `contact()` 返回 `touching=true`：足迹矩形 `[minX,maxX]×[minZ,maxZ]` 与面投影交集面积 >0，且 `gap = footY − surfaceY ∈ [−ε, probe+ε]`。**无方向、无法线、无面积阈值、无力学** | 足迹矩形、`footY`、`probe`、面几何；默认 provider 用 `worldBounds().maxY()`，注入 provider 用 `PlanarSupportSurface.contact` | `SupportModel.hasContact`（`SRC` `:92-104`）；底层 `CollisionDetector`（`SRC` `collision/CollisionDetector.java:29-50`） | 已实现；注入斜面 5°–30° 已验证，45° 未通过（缺陷） | `SRC`；`EXP` B/C/G/Debug45c |
| **有效支撑** effective support | 几何接触且支承面朝向与接触规模满足站立约束；"能站住吗？"（静态、瞬时、无速度） | `hasContact` **且** `contactArea ≥ minContactArea` **且** `surfaceNormal.y ≥ cos(maxSlopeRadians) − tol.angularTolerance()`（即 `angle(n,up) ≤ maxSlope`）。默认 provider 的 `BoxTopSurface` 法线恒 `UNIT_Y`，只靠 `minContactArea` 门 | 几何接触全部数据 + `surfaceNormal` + `minContactArea` + `profile.maxSlopeRadians` | `SupportModel.isSupported`（`SRC` `:71-89`）；`Contact` 持有 `contactArea`/`surfaceNormal` | 已实现；默认水平面/注入斜面 5°–30° 已验证；45° 缺陷；`minContactArea` 默认 `1e-9` 形同虚设，已验证 | `SRC`；`EXP` B/C/D/E/I |
| **动态稳定性** dynamic stability | 在重力、摩擦、惯性下能否保持不滑落、不倾覆、不滚落；"会不会掉下去/翻倒？" | 滑落：`g·sinθ ≤ μ_s·g·cosθ` ⇔ `tanθ ≤ μ_s`；倾覆：重力投影落入支承多边形（盒体 `tanθ ≤ w/h`，`w` 顺坡半宽、`h` 质心高）；运动状态还需速度、加速度、时间积分、扫掠落地 | `g`、静/动摩擦系数 `μ_s,μ_k`、质量与质心、速度/加速度、接触力分布、时间步长 `dt`、支承多边形 | **无实现**。`SRC` `MovementProfile` 无 `g`/`μ`，`SupportModel` 无时间/速度；`P4M` §5.2 已将摩擦/斜面法线列为暂缓或未验证 | 未验证 / 暂缓 | `SRC`；`ANA` A；`P4M` §5.2；`EXP` A/G |

**三概念不可互相替代的实验证据**（`EXP` G，注入 provider，`maxSlope=10°` vs `45°`）：

| 倾角 | `hasContact` | `isSupported(maxSlope=10°)` | `isSupported(maxSlope=45°)` | `ANA` 滑落判据 `tanθ>0.6` |
|---|---|---|---|---|
| 30° | **true** | **false**（法线 `0.866 < cos10°=0.9848`） | **true** | hold（`tan30=0.577<0.6`） |
| 45° | **false**（dominant-axis 缺陷） | false | false | **SLIDE**（`tan45=1>0.6`，`a=2.7719 m/s²`） |

30° 一行直接证明：**几何接触 ≠ 有效支撑**（contact=true 而 support=false）；45° 一行证明：**有效支撑 ≠ 动态稳定性**（若修复 45° 缺陷，`isSupported(maxSlope45)=true` 仍应判滑落）。状态：**已验证**。来源：`EXP` G + `ANA` A。

---

## 2. `/tmp` 实验覆盖与独立解析解对照

### 2.1 独立解析解（对照基准，`ANA`）

斜板 `OBB(hx=4, hy=0.1, hz=3)` 绕 Z 轴旋转 `−θ` 使其顶面沿 `+x` 下降，顶面法线 `n=(sinθ, cosθ, 0)`，中心处顶面高 `y(0)=hy/cosθ`。这些来自刚体旋转几何，**不引用任何项目类公式**。

- 重力沿斜面分量：`g_t = g·sinθ`；法向分量：`g_n = g·cosθ`；法向反力 `N = m·g·cosθ`（静止）。
- 静摩擦滑落边界：`m·g·sinθ > μ_s·m·g·cosθ` ⇔ `tanθ > μ_s`；滑移加速度 `a = g(sinθ − μ_k cosθ)`。
- 倾覆边界（盒体顺坡半宽 `w`、质心高 `h`）：`tanθ_tip = w/h`，重力投影越过下坡支点即倾覆。
- 顶面解析高度（绕 Z 旋转 `−θ`）：`y(x) = hy/cosθ − x·tanθ`。世界 AABB 最高角解析值：`maxY = hx·sinθ + hy·cosθ`（与 `P4S` §2.2 一致，但此处由旋转矩阵独立导出）。
- 支撑面坡度门：`n·up = cosθ ≥ cos(maxSlope)` ⇔ `θ ≤ maxSlope`。

`EXP` A 实算表（`g=9.8`，`μ=0.6`）：

| θ | `g·sinθ` | `g·cosθ` | `tanθ` vs `0.6` | 滑移？ | `a` (m/s²) |
|---|---|---|---|---|---|
| 0° | 0.0000 | 9.8000 | 0.000 | hold | 0 |
| 5° | 0.8541 | 9.7627 | 0.087 | hold | 0 |
| 15° | 2.5364 | 9.4661 | 0.268 | hold | 0 |
| 30° | 4.9000 | 8.4870 | 0.577 | hold | 0 |
| 45° | 6.9296 | 6.9296 | 1.000 | **SLIDE** | **2.7719** |

`θ_c = arctan(0.6) = 30.9638°`；`w=0.30, h=0.40` 时 `θ_tip = arctan(0.75) = 36.8699°`；故该假设下**先滑后翻**。状态：**已验证（解析解）**。来源：`EXP` A + `ANA`。

### 2.2 0°/5°/15°/30°/45° 斜面（`EXP` B）

移动体足迹 `[-0.3,0.3]²`、局部 `minY=0`（`footY=position.y`）、`probe=0.05`、`maxSlope=45°`。把脚精确放在**解析顶面** `y(0)=hy/cosθ` 上：

| θ | 解析 `y(0)` | 解析 AABB `maxY` | `Δ=maxY−y(0)` | 默认 provider `isSupported` | 注入 `PlanarSupportSurface` `isSupported` | 解析期望 |
|---|---|---|---|---|---|---|
| 0° | 0.1000 | 0.1000 | 0.0000 | **true** | **true** | true |
| 5° | 0.1004 | 0.4482 | 0.3479 | **false** | **true** | true |
| 15° | 0.1035 | 1.1319 | 1.0283 | **false** | **true** | true |
| 30° | 0.1155 | 2.0866 | 1.9711 | **false** | **true** | true |
| 45° | 0.1414 | 2.8991 | 2.7577 | **false** | **false**（数值缺陷，见 §2.3） | 接触应 true；`isSupported` 视 `maxSlope` |

- 默认 provider 的 `Δ` 远超 `probe=0.05`，故 ≥5° 全部 **false negative**；与 `P4S` §2.4 完全一致，且本次用新 `BoxTopSurface` 默认 provider 复现，说明**新架构未改变默认斜面行为**。
- 注入 provider 在 5°/15°/30° 全部给出正确有效支撑（`contactArea=0.36`，`gap=0`，`n·up=cosθ ≥ cos45°`）。
- 45° 失败是数值边界 bug，不是物理判据（见下节）。

状态：**已验证**。来源：`EXP` B + `ANA` + `P4S` §2.4。

### 2.3 不同倾斜方向（`EXP` C）

30° 三种朝向，脚放在中心解析顶面 `y=hy/cos30=0.1155`：

| 场景 | 解析法线 `n` | `n·up` | 默认 `isSupported` | 注入 `isSupported` |
|---|---|---|---|---|
| Z 轴 −30°（沿 +x 下坡） | `(0.500, 0.866, 0)` | 0.866 | false | **true** |
| Z 轴 +30°（沿 −x 下坡） | `(−0.500, 0.866, 0)` | 0.866 | false | **true** |
| X 轴 +30°（沿 z 下坡） | `(0, 0.866, 0.500)` | 0.866 | false | **true** |

默认 provider 对方向不敏感（只读 `worldBounds().maxY()`，三种朝向 `maxY` 分别为 2.0866 / 2.0866 / 1.5866，全部 > `footY+probe`），三种全 false negative；注入 provider 对三种方向均正确（法线门只看 `n·up`）。状态：**已验证**。来源：`EXP` C + `ANA`。

### 2.4 凹凸连接面与相邻斜面（`EXP` D）

两块 30° 斜板在 `x=0` 拼接（`hx=4,hy=0.1,hz=3`，中心分别 `x=−1.6` 与 `+1.6`）：

- **凹谷（V 形）**：左板沿 `+x` 下坡、右板沿 `−x` 下坡，两顶面解析交点 `x=0, y=hy/cos30 − 1.6·tan30 = −0.8083`。法线 `n_L=(0.5,0.866,0)`、`n_R=(−0.5,0.866,0)`，均朝上，`n·up=0.866`。默认 `isSupported=false`；注入 `isSupported=true`（`maxSlope=45°`）。解析上谷底是两向上法线的交线，质心投影落在线上即稳定支撑。
- **凸脊（∧ 形）**：左板沿 `−x` 下坡、右板沿 `+x` 下坡，脊顶解析交点 `x=0, y=1.0392`。默认 `isSupported=false`；注入 `isSupported=true`。

**关键区分**：注入模型对凸脊判 `true` 只表示"存在接触且法线坡度合法"，**不表示稳定**——脊线接触区面积趋于 0，质心略偏离即绕脊线倾覆（§1 动态稳定性无实现）。凹谷与凸脊在支持模型里给出相同的布尔结果，但动力学稳定性相反。状态：**已验证（几何层）/ 未验证（凸脊稳定性判据）**。来源：`EXP` D + `ANA`。

### 2.5 斜面边缘与部分悬空（`EXP` E、I）

30° 斜板顶面下坡端解析 `x_edge = hy·sin30 + hx·cos30 = 3.5141`（与 `worldBounds().maxX()` 数值相同属巧合：该角点恰为 AABB 最高/最右点）。沿下坡方向移动脚位：

| 中心 `x` | 解析 `footY` | 解析脚心是否在顶面内 | 默认 `isSupported` | 注入 `isSupported` | 注入 `Contact` 直接测 |
|---|---|---|---|---|---|
| 0.000 | 0.115 | 是 | false | true | area=0.36000, gap=0 |
| 2.000 | −1.039 | 是 | false | true | — |
| 3.000 | −1.617 | 是 | false | true | area=0.36000, gap=0 |
| 3.200 | — | 是 | false | true | area=0.36000, gap=0 |
| 3.300 | — | 是（足迹仍全在面内） | false | **false** | **area=0, gap=−0.02480** |
| 3.414 | −1.856 | 是 | false | false | — |
| 3.514 | −1.913 | 边界 | false | false | area=0, gap=−0.08660 |
| 3.614 | −1.971 | 否 | false | false | — |

`EXP` Debug45c 显示：在 `x=3.300` 时 `gap` 已变负，因为 `PlanarSupportSurface.contact` 用**裁剪后多边形顶点的平均 Y** 与 `footY` 比较；`footY` 是按解析面在脚心 `x` 处算的，而 `avgY` 是裁剪多边形的平均高度，两者在斜坡上不等，产生 `gap<0` 使接触被拒。这是**部分悬空区域的判据不一致**（脚心在面内、面积仍满，却判无接触）。状态：**已验证（缺陷）**。来源：`EXP` E + Debug45c + `ANA`。

**水平平台部分悬空**（平台 `x∈[−2,0]`，顶 `y=0`，足迹半宽 0.3，`footY=0`）：

| 中心 `x` | 足迹 x 范围 | 重叠宽 | 接触面积 | 默认 `isSupported` | 注入 `minArea=1e-9` | 注入 `minArea=0.30` | 解析质心投影在接触区？ |
|---|---|---|---|---|---|---|---|
| 0.00 | [−0.30, 0.30] | 0.3000 | 0.1800 | true | true | **false** | 是（临界） |
| 0.29 | [−0.01, 0.59] | 0.0100 | 0.0060 | true | true | **false** | 是（接触区仅 1cm，物理上临近倾覆） |
| 0.30 | [0.00, 0.60] | 0 | 0 | false | false | false | 否 |
| 0.31 | [0.01, 0.61] | 0 | 0 | false | false | false | 否 |

- 默认 `minContactArea=1e-9` 让 `0.0060` 的极小接触仍算有效支撑；设置 `minArea=0.30` 后全 false（`0.18 < 0.30`）。说明面积门**可用但默认近乎关闭**，且没有"质心投影是否在接触区"判据。
- `EXP` I 在 30° 斜面边缘扫 `minArea∈{1e-9,0.05,0.1,0.2,0.3}`：x=3.014 全 true，x=3.314/3.464 全 false（由上述 `gap` 问题先否决，面积门未起作用）。

状态：**已验证**。来源：`EXP` E/I + `ANA`。

### 2.6 多面共载（`EXP` F）

两块 `[-2,0]×[-1,0]×[-1,1]` 与 `[0,2]×[-1,0]×[-1,1]` 在 `x=0` 拼缝，足迹 `[-0.3,0.3]²` 跨缝，`footY=0`：

- `Contact` 可分别给出 `area_L=0.1800`、`area_R=0.1800`，`normal=(0,1,0)`，总面积 `0.3600`（`ANA`：对称共载 `N_L=N_R=mg/2`）。
- 但 `isSupported` 遍历到**第一个命中即返回 true**（`SRC` `SupportModel.java:80-87`）：两块都在 → true；只留左块 → 仍 true。**布尔结果无法区分单面支撑与双面共载，也不做接触力分配或合力矩平衡**。

状态：**已验证**。来源：`EXP` F + `SRC` + `ANA`。

### 2.7 45° 数值边界缺陷（`EXP` Debug45 / Debug45b / Debug45c / Confirm45）

`PlanarSupportSurface.contact`（`SRC` `PlanarSupportSurface.java:43-47`）以 `projectXZ = ay >= ax && ay >= az` 决定是否投影到 XZ；若 `!projectXZ || normal.y() <= 0` 直接 `Contact.none(0)`。

实测 OBB 顶面旋转出的法线（`EXP` Confirm45）：

| θ | `n.x` | `n.y` | `ay>=ax` | `projectXZ` |
|---|---|---|---|---|
| 44.9° | 0.70587157067868100 | 0.70833983772452890 | true | true |
| **45.0°** | **0.70710678118654760** | **0.70710678118654750** | **false** | **false** |
| 45.1° | 0.70833983772452890 | 0.70587157067868110 | false | false |

45° 时 `n.y` 比 `n.x` 小 1 ULP，`projectXZ=false` 导致 `contact()` 在**所有 x 位置**返回 `touching=false, area=0, gap=0`（`EXP` Debug45c：x=0/0.5/1/2/3 全 false）；`isSupported` 与 `hasContact` 均 false，且微调 `footY` ±1e-12~1e-6 与 `maxSlope` 44°~46° 都无效（`EXP` Debug45b）。而 45° 是用户明确要求的测试角之一，**必须作为已验证缺陷记录**。状态：**已验证（缺陷，未改源码）**。来源：`EXP` Debug45*/Confirm45 + `SRC`。

---

## 3. 坡度限制、重力分量、滑落边界与足迹—接触区关系

### 3.1 坡度限制与位移门（`EXP` H）

`MovementProfile.allowsTranslation`（`SRC` `MovementProfile.java:74-85`）只计算**位移向量**仰角 `atan2(|Δy|, horizontal)` 并与 `maxSlopeRadians` 比较；`maxSlope=10°`：

- 水平位移 `(0.5, 0, 0)` → **true**（即使它在 45° 斜面上水平切过）；
- 顺 30° 坡位移 `(0.5, −0.5·tan30, 0)` → **false**；
- 顺 45° 坡位移 `(0.5, −0.5·tan45, 0)` → **false**。

`maxSlopeRadians` 同时被 `SupportModel.isSupported` 复用为**法线门** `n.y ≥ cos(maxSlope)`（`SRC` `SupportModel.java:78,85`）。所以现在它承担两个不同语义：位移仰角上限 + 站立面坡度上限。二者量纲一致（都是角度），但物理含义不同；`P4S` §2.10 指出的"位移与法线不联动"在注入 provider 后已部分缓解（法线门生效），但**位移门仍不查接触面法线**。状态：**已验证**。来源：`SRC`；`EXP` H；`P4S` §2.10。

### 3.2 重力沿斜面分量与滑落边界（`EXP` A/G）

`ANA` A 给出 `g_t=g·sinθ` 与滑落边界 `θ_c=arctan(μ_s)`；`EXP` G 显示 `isSupported` 对 30°/45° 的结果只由 `maxSlope` 与法线门决定，**与 `μ`、与 `g_t` 完全无关**。物理上 30° 时 `g_t=4.9000 m/s²`、45° 时 `g_t=6.9296 m/s²`；在 `μ=0.6` 下前者静止、后者以 `2.7719 m/s²` 加速下滑，而当前模型对 45° 连几何接触都判不出（§2.7）。状态：**已验证（模型与解析解脱节）**。来源：`EXP` A/G + `ANA`。

### 3.3 足迹 vs 接触区域（`EXP` B/E/F）

| 概念 | 定义 | 本项目对应 |
|---|---|---|
| **足迹** footprint | 移动体碰撞形状的水平投影矩形（`[minX,maxX]×[minZ,maxZ]`），与 `footY` 一起构成查询窗口 | `SupportModel.isSupported` 局部 AABB（`SRC` `:73-77`）；`P4S` §1.2 |
| **接触区域** contact region | 足迹与支承面的真实交集（在斜面上是足迹矩形在倾斜平面上的裁剪多边形，水平投影面积 = 真实面积×`cosθ`） | `Contact.contactArea()`；`PlanarSupportSurface.contact` 的 Sutherland–Hodgman 裁剪（`SRC` `PlanarSupportSurface.java:55-71`） |

实测关系：
- 30° 斜面、脚心在 x=0/0.5/1/2/3 时，足迹完全落在面内，`Contact.contactArea=0.36000`（足迹水平面积 `0.6×0.6=0.36`）；注意该实现返回的是**XZ 投影面积**，不是斜面真实面积 `0.36/cos30=0.4157`。源码注释称"projecting back to 3D"（`SRC` `PlanarSupportSurface.java:13`），但 `polygonArea(clipped)` 在 2D 投影上算（`SRC` `:70,105-112`），**未乘 `1/cosθ`**。面积误差随 θ 增大（30° 时 13.4%，45° 时 29.3%）。
- 足迹部分越出斜板下坡端（x≥3.3）时，`PlanarSupportSurface` 的 `gap` 判据用裁剪多边形平均 Y 而非脚心处面高，导致满面积接触被误判无接触（§2.5）。
- 水平平台部分悬空（x=0.29）时，足迹重叠 0.01、接触面积 0.006，默认 `minArea=1e-9` 仍有效支撑。

状态：**已验证**。来源：`EXP` B/E/F + `SRC` + `ANA`。

---

## 4. 摩擦系数归属、默认值与简化模型假设边界

### 4.1 摩擦系数归属（明确）

当前源码**完全没有摩擦参数**（`SRC` 全量 88 文件通读，`MovementProfile`、`SupportModel`、`Contact` 均无 `μ`）。因此：

- **归属判定**：摩擦是**移动体表面与支承面之间的相互作用参数**，既不是纯环境属性，也不是纯移动体属性。物理上 `μ_s` 由接触副 `(material_agent, material_surface)` 共同决定（如橡胶-岩石与冰-橡胶差异巨大）。
- **建议的数据归属（设计，未实现）**：
  - 环境侧：每个 `SupportSurface` 携带 `surfaceMaterial` → 查表得 `surfaceFriction`；
  - 移动体侧：`MovementProfile` 携带 `footFriction`（移动体参数）；
  - 接触时合成 `μ_s = combine(footFriction, surfaceFriction)`（游戏中常用几何平均 `√(μ_a·μ_s)` 或最小值 `min`；需明确选一种并写进契约）。
  - 若只允许单侧配置，应放在**环境面**上（同一 agent 在不同地面摩擦不同更常见），但契约需声明"单侧配置为等效 `μ_s`"以免误用。
- 状态：**设计 / 未实现**。来源：`SRC` + `ANA`。

### 4.2 默认值与物理意义（本阶段假设，用于实验对照）

`EXP` A/G 采用 `μ_s = μ_k = 0.6`、`g = 9.8 m/s²`：

| 参数 | 取值 | 物理意义与假设 |
|---|---|---|
| `μ_s = 0.6` | 静摩擦系数 | 近似干燥粗糙地面（混凝土/木板/干岩石）上的鞋底等效摩擦；**不是通用常数**，湿滑/冰面可低至 0.05–0.2，高抓地橡胶可达 1.0+。选 0.6 只为让 `θ_c≈30.96°` 落在测试角 30° 与 45° 之间，便于区分"可站立"与"会滑落"。 |
| `μ_k = 0.6` | 动摩擦系数 | 简化取与静摩擦相等；真实 `μ_k < μ_s`，本阶段未区分静/动摩擦。 |
| `g = 9.8` | 重力加速度 | 地球标准值；`MovementProfile` 无此字段，实验从外部常量传入。 |
| `probe = 0.05` | 探针深度 | 沿用 `MovementProfile.Builder` 默认（`SRC` `MovementProfile.java:96`）。 |
| `minContactArea = 1e-9` | 最小接触面积 | 沿用 `SupportModel` 默认（`SRC` `SupportModel.java:37,41`），仅排除零面积，不构成稳定性阈值。 |
| `w=0.30, h=0.40` | 半宽/质心高 | 与实验足迹半宽 0.3 一致；质心高 0.4 为假设（盒高 0.6、均匀质量则质心高 0.3，`θ_tip=45°`；取 0.4 使滑移先于倾覆更清晰）。 |

状态：**已验证（解析基准）**。来源：`EXP` A + `ANA`。

### 4.3 本阶段简化模型的物理假设边界

| 假设 | 内容 | 违反后果 / 未覆盖 |
|---|---|---|
| A1 静态瞬时 | 只回答"此刻该位置是否被支撑/可站立"，无时间、无速度、无加速度 | 不能判滑落、下滑加速度、跳跃落地、移动平台（`P4M` §1.2/§5.2） |
| A2 刚体与固定姿态 | 足迹是局部 AABB 水平投影，移动体始终竖直（未随斜面法线倾斜） | 斜面上真实足迹与接触面是旋转 box 的交集，与轴对齐矩形不同；旋转姿态 CCD 未支持（`P4M` §5.2） |
| A3 平面/盒顶面为主 | `SupportSurface` 支持凸多边形平面片；默认 provider 仅 AABB 顶面；凹面/曲面/三角网格需外部 `SurfaceProvider` 适配器 | 无内置从 `CollisionWorld` 提取斜面/多边形顶面的机制 |
| A4 面积门仅作数值去零 | 默认 `minContactArea=1e-9`，无质心投影检验、无最小支撑多边形判据 | 0.01 重叠（x=0.29）仍判有效支撑 |
| A5 无摩擦/无力学 | 法线门 `θ≤maxSlope` 是**运动学可站立性**近似，不是 `tanθ≤μ_s` 的力学判据 | 30°/45° 的滑落与否完全不由模型决定 |
| A6 探针带为单侧 | `gap ∈ [−1e-9, probe+1e-9]`（`BoxTopSurface.java:29`），脚微沉即失支撑 | `P4M` R2/A2 已坐实（脚沉 0.001 判 false），建议改对称接触带 |
| A7 首命中即返回 | `isSupported` 遇第一个合格面即 `return true` | 多面共载、合力矩、接触区连续性均不聚合 |

状态：**已验证（边界清单）**。来源：`SRC` + `EXP` + `P4M` + `ANA`。

---

## 5. 设计建议（不改源码，供后续阶段）

1. **修 `PlanarSupportSurface` dominant-axis 缺陷**（P0）：45° 用 `ay + 1e-12 >= ax` 或直接对 `n.y>0` 的面统一 XZ 投影（法线朝上的支撑面本就应投影 XZ），并把 `gap` 判据从"裁剪多边形平均 Y"改为"脚心处解析面高 `heightAt(x,z)`"（新接口 `SupportSurface.heightAt` 已见于 `SRC` 21:19 版，可直接利用）。
2. **接触面积改为斜面真实面积**：`polygonArea(clipped) / normal.y()`，与 `P4S` §1.2 的"接触区域"定义一致。
3. **补默认 `SurfaceProvider`**：从 `OBB` 顶面顶点自动构造 `PlanarSupportSurface`（本实验 `/tmp/SlopeMotionProbe2.obbTopPolygon` 可复用），否则普通 `new SupportModel(world)` 仍对斜面全 false negative。
4. **三概念契约固化**：`hasContact` 保持纯几何；`isSupported` 增加面积阈值与质心投影选项；动态稳定性另建 `DynamicStabilityEvaluator`，输入 `g, μ_s, μ_k, 质心, 速度, dt`，输出滑落/倾覆判定与下滑加速度。
5. **摩擦参数契约**：`SurfaceProvider` 的面带 `surfaceFriction`，`MovementProfile` 带 `footFriction`，合成规则显式写入文档；默认值 0.6 仅作参考基准，不作库默认。

状态：**设计 / 未执行（本阶段禁止改源码）**。来源：`EXP` B/D/E/G + `SRC` + `ANA`。

---

## 6. 未执行项与原因

| 项 | 状态 | 原因 |
|---|---|---|
| 源码修改、测试重跑、git 推送 | **未执行** | 任务明确禁止；并发另有 agent 正在改 `SupportModel`/`support/`，本阶段只固定快照实验 |
| 动态滑落/倾覆仿真（真实时间积分、速度、加速度） | **未执行 / 暂缓** | 本阶段只做几何与稳定性模型设计 + 解析解对照；`P4M` §5.2 已列为完整物理引擎边界 |
| 摩擦/动摩擦系数在库中的实现与标定 | **未实现 / 暂缓** | 源码无任何摩擦字段；需先定材料与合成契约 |
| 变 `dt`、移动平台、旋转姿态 CCD | **未验证** | 超出本阶段范围，沿用 `P4M` §5.2 |
| 凸脊/谷底接触区的力矩平衡数值验证 | **未验证** | 接触区线/面与质心投影的力学积分需要稳定性模块，当前未实现 |

---

## 7. 结论摘要（逐条状态 + 来源）

1. **三概念已显式分离，但只有前两层有实现**：`hasContact`（几何接触）、`isSupported`（有效支撑=接触+面积门+法线门）、动态稳定性无实现。[已实现 / 已验证；`SRC` `SupportModel.java:24-28,71-104`，`EXP` G]
2. **默认 AABB 顶面 provider 在 5°/15°/30°/45° 真实脚位全 false negative**（0° true），`Δ` 从 0.3479 增至 2.7577，远超 `probe=0.05`；与 `P4S` 一致。[已验证；`EXP` B，`ANA`，`P4S` §2.4]
3. **注入 `PlanarSupportSurface` 后 5°/15°/30°、3 种倾斜方向、凹谷均正确判定有效支撑**；但凸脊与凹谷同样返回 true，无法区分稳定性。[已验证；`EXP` B/C/D，`ANA` `n·up`]
4. **发现两个已验证数值缺陷**：① 精确 45° 因 `n.y` 比 `n.x` 小 1 ULP 致 dominant-axis 判否、全部无接触（`EXP` Debug45*/Confirm45）；② 斜面边缘 x≥3.3 时 `avgY` 与脚心解析高度不一致致满面积接触被拒（`EXP` E/Debug45c）。[已验证（缺陷）；`SRC` `PlanarSupportSurface.java:43-47,59-69`]
5. **坡度限制与动态滑落解耦**：`maxSlopeRadians` 只约束位移向量与法线门；`g·sinθ` 与 `tanθ>μ_s`（`μ=0.6` 时 `θ_c=30.9638°`，45° 滑移加速度 `2.7719 m/s²`）在模型中无对应实现；摩擦系数归属接触副、默认值 0.6 为实验假设，需材料契约。[已验证（解耦）/ 未实现（动力学）；`EXP` A/G/H，`SRC` `MovementProfile.java:74-85`，`ANA`]
