# 第四阶段：斜面与支撑几何研究报告

> 范围：只研究支撑几何，不改源码、不推 git。所有结论标注**状态**（已实现 / 已验证 / 部分验证 / 未验证 / 暂缓）与**数据来源**。
> 数据来源缩写：
> - `SRC` = 源码通读（见文末"来源清单"的具体文件与行号）
> - `EXP` = 本阶段 `/tmp` 实验，JDK 21，编译产物 `/tmp/gp3-out`，用真实项目类运行：
>   - `/tmp/SlopedSupportProbe.java`（S1–S8）
>   - `/tmp/SlopedSupportProbe2.java`（S9–S12）
>   - 命令：`javac -proc:none -Xlint:none -cp /tmp/gp3-out -d /tmp/gp3-out <probe>.java && java -Xmx256m -cp /tmp/gp3-out <Probe>`
> - `P3` = `docs/PHASE3-SUPPORT.md`
> - `TEST` = `src/test/java/io/geopath3d/regression/SupportModelTest.java`

---

## 1. 支撑面几何定义

### 1.1 三个必须区分的概念

| 概念 | 定义 | 回答的问题 | 本项目由谁负责 | 状态 |
|---|---|---|---|---|
| **几何接触** (geometric contact) | 两个形状的点集存在公共点（相交或相切）。纯几何谓词，无方向、无物理。 | "碰到了吗？" | `CollisionDetector` / `ContinuousCollisionDetector`（`SRC` `collision/*`） | 已实现 |
| **稳定支撑** (stable support) | 存在朝上的支承面，其**接触区域**能抵抗重力——通常要求支承面法线有向上分量、接触区覆盖（或足够接近）质心水平投影、且有足够面积/连续性。 | "站得住吗？" | `SupportModel`，但**只做了 AABB 顶面近似**（见 §2） | 部分验证 |
| **允许移动** (allowed movement) | 单步位移满足运动学约束：水平步长、上/下台阶、最大坡度。 | "这一步能走吗？" | `MovementProfile.allowsTranslation`（`SRC` `MovementProfile.java:74-85`） | 已实现 |

`P3` 已明确"接触 ≠ 支撑"，本节进一步把"支撑"与"允许移动"也分开：**`maxSlopeRadians` 约束的是位移向量，不是支撑面法线**（`EXP` S8 证据，见 §2.7）。

### 1.2 支撑面几何要素（定义，非现状声明）

- **支撑面** `S`：环境物体上用于承托 agent 的**有向有界表面**。局部由一组顶点 + 法线 `n` 定义；世界空间经 `Transform3D` 变换。平面情形可写成 `Plane3D`（`n·p = d`，`SRC` `geometry/Plane3D.java:7-31`）。
- **法线** `n`：单位外法线。稳定支撑要求 `n·up > 0`（`up=(0,1,0)`），且通常 `n·up ≥ cos(maxSlope)` 才算可行走；`n·up ≤ 0` 是顶面/倒挂，不能承托。
- **接触区域** `C`：agent 足底与 `S` 的实际交集，是 `S` 的有界子集（水平面上一片区域；斜面上通常是一条窄带/小面）。与"足迹"不同：
  - **足迹** = agent 形状的**水平投影矩形**（`SupportModel` 用的 `footprintLocal`，`SRC` `SupportModel.java:47-50`）；
  - **接触区域** = 足底与支承面的真实交集，依赖支承面法线与几何，不是投影矩形。
- **有效支撑条件**（理论）可分解为：
  1. 存在 `S` 使足底与 `S` 接触（几何接触，且是"上方承托"而非"头顶悬吊"）；
  2. `n·up > 0` 且满足坡度上限；
  3. `C` 非空，且按某判据（面积阈值 / 质心投影落入 `C` / 多点采样）达到"稳定"；
  4. 沿规划时段该条件持续成立（时间连续性）。

**状态**：概念定义 = 已实现（写入本报告）；`Plane3D` 法线原语 = 已实现（`SRC`）；把定义 1–4 落到 `SupportModel` = **未实现**（现状见 §2、§3）。

---

## 2. 当前 SupportModel 用 AABB 顶面近似，对斜面会怎样？

### 2.1 现状算法（事实基线）

`SupportModel.isSupported`（`SRC` `SupportModel.java:53-73`）：

1. `footY = position.y + local.minY`（脚底 y）；
2. 探针 = 足迹矩形向下 `probe` 的薄 AABB：`[footY-probe, footY-1e-9]`；
3. 遍历 `world.queryAabb(probeBox)` 的候选，**只取 `o.worldBounds().maxY()`**（环境物体世界 AABB 的最高点）；
4. 若 `ob.maxY ∈ [footY-probe, footY+1e-9]` 即判支撑，立刻返回 true。

即：**用环境物体世界 AABB 的顶面 y 代表整个支承面**。对轴对齐水平盒顶面正确；对任意斜面，AABB 顶面是一个"包围盒最高角"的高度，与接触点真实高度无关。

**模型与维护状态**：`PathValidator` 构造时 `new SupportModel(world, policy)`（`SRC` `PathValidator.java:40`），支撑判定走 `unsupportedFraction`（`SRC` `PathValidator.java:105-110`）。`hasGroundSupport`（`SRC` `PathValidator.java:155-161`）是遗留 API，硬编码 ±0.3 且**未被主流程调用**（`SRC` grep：仅定义处出现）。水平面行为有 7 个回归测试覆盖（`TEST`，`P3` §4/§5）。**状态：已实现（水平面）、已验证（水平面 TEST + EXP S1）**。

### 2.2 理论推导：AABB 顶面近似对斜面的系统误差

设斜板为绕 Z 轴旋转 `θ` 的 OBB，半长 `hx`、半厚 `hy`、半宽 `hz`，中心在 `(0,0,0)`。其世界 AABB 顶面（`SRC` `OBB.java:54-63` 的 `worldBounds` 公式）：

```
ob.maxY = hx·|sinθ| + hy·|cosθ|          （绕 Z 轴时 z 分量不贡献 y）
```

板顶面在横坐标 `x` 处的真实高度（顶面法线 `n=(-sinθ, cosθ, 0)`）：

```
y_true(x) = x·tanθ + hy/cosθ            （|x| ≤ hx·cosθ − hy·sinθ，位于顶面范围内）
```

差值（AABB 顶面高于真实接触面）：

```
Δ(x) = ob.maxY − y_true(x)
     = hx·sinθ + hy·cosθ − x·tanθ − hy/cosθ
```

关键推论：

1. `Δ(x)` 随 `x` 线性变化，**只在板的最高边缘附近才接近 0**；中心低处 `Δ(0) = hx·sinθ + hy(cosθ − 1/cosθ) ≈ hx·sinθ`（小 θ 时）。倾角越大、板越长，误差越大。
2. 判定条件 `ob.maxY ∈ [footY−probe, footY+1e-9]` 等价于 `footY ∈ [ob.maxY−1e-9, ob.maxY+probe]`。**只有脚底被放在 AABB 最高点附近才可能判支撑**——于是斜面上按真实表面放脚的位置几乎全部 false negative。
3. 反向假阳性：若脚底被放在 `ob.maxY`（例如沿斜面爬升时脚正好到 AABB 顶），斜面低处物理悬空，`ob.maxY` 仍命中 → 判支撑。
4. 由于 `queryAabb` 用宽相 AABB、`maxY` 又是 AABB 极值，**任何与足迹矩形有交集的环境物体只凭一个角点高度 decides**，无法表达"接触区域大小/位置/法线"。

**状态**：理论推导 = 已完成（本报告）。是否等于实现行为 → 用 §2.3–§2.9 实验验证。

### 2.3 水平面基线（EXP S1）

| 场景 | 结果 |
|---|---|
| 顶面 y=0，脚 y=0 | `supported=true`（符合预期） |
| 顶面 y=0，脚 y=0.5（> probe 0.05） | `supported=false`（符合预期） |

**状态：已验证（水平面）。来源：EXP S1 + TEST。**

### 2.4 不同倾角斜面（EXP S2、S9）

斜板 `OBB(hx=4, hy=0.1, hz=3)`，按**真实顶面** `y_true(x)` 放脚，测 `isSupported`：

| 倾角 | 脚在 x=0（板中心） | 脚在 x≈0.5·半长 | 脚在 x≈0.85·半长 | AABB maxY − 真实顶面(x=0) |
|---|---|---|---|---|
| 0° | true | true | true | 0.0000 |
| 5° | **false** | **false** | **false** | 0.3479 |
| 15° | **false** | **false** | **false** | 1.0283 |
| 30° | **false** | **false** | **false** | 1.9711 |
| 45° | **false** | **false** | **false** | 2.7577 |

- 只要倾斜 ≥5°，真实的脚位几乎全部判 `unsupported`（**false negative**）。原因就是 §2.2 的 `Δ(x)`：脚底真实高度 < `ob.maxY`，差值远超 probe。
- S9 补充：30° 斜板上，只有接近最高边缘（x≈3.51）才可能 `supported`；且把脚放在 `ob.maxY=2.0866`（物理悬空 1.9711）时判 `supported=true`——**false positive**。

**状态：已验证（斜面 false negative + false positive 均复现）。来源：EXP S2、S9。**

### 2.5 相邻斜面连接（EXP S3）

两块 30° 斜板拼成 V 谷（左 -30°、右 +30°，谷底真实顶面 y≈0.1155）。两板 AABB `maxY` 都是 3.2413。

- 谷底 `x=0`、脚放在真实顶面 → `supported=false`（物理上应支撑）；
- 左板高端 `x=-3.4`、脚放在真实顶面 → `supported=false`。

结论：相邻斜面拼接处，模型无法识别"谷底"作为支撑点；AABB 顶面把每块斜板的最高角当成其唯一支撑高度。

**状态：已验证（相邻斜面连接失效）。来源：EXP S3。**

### 2.6 不规则多边形支撑面（EXP S4、S12）

`ConvexPolygon` 存在（`SRC` `geometry/ConvexPolygon.java:1-39`），提供顶点、Newell 法线、AABB，但**不实现 `Shape3D`**，不能直接作为 `CollisionObject.shape()`；`Plane3D` 也不实现 `Shape3D`。因此环境中"不规则多边形支撑面"只能用 `OBB` / `CompoundShape` 近似。

实验用 `CompoundShape` 表示两块分离柱（x∈[-2,-1] 与 x∈[1,2]，顶 y=0）：

- `worldBounds` 合并为 `[-2,2]×[-1,0]×[-2,2]`，中间空洞被包围盒填满；
- 脚在 `x=0`（物理上空洞）→ `supported=true`（**false positive**）；
- 脚在 `x=1.5`（真实在右柱上）→ `supported=true`。

根因：判定只看 `o.worldBounds().maxY()`，而 `CompoundShape.worldBounds` 是所有子形状 AABB 的并集（`SRC` `CompoundShape.java:34-39`），子形状间的空洞完全丢失。

**状态：已验证（不规则/带洞支撑面被 AABB 并集填洞，产生假阳性）。来源：EXP S4、S12 + SRC。**

### 2.7 足迹部分悬空（EXP S5、S10）

平台仅在 x∈[-2,0]、顶 y=0，agent 足迹半宽 0.3：

| agent 中心 x | 足迹 x 范围 | 与平台重叠 | `supported` |
|---|---|---|---|
| 0.00 | [-0.30, 0.30] | 0.30 | true |
| 0.29 | [-0.01, 0.59] | 0.01 | true |
| 0.30（S10 x=0.2999/0.3001） | 边界 ±0.0001 | 微量 | true / **false** |
| 0.31 | [0.01, 0.61] | 0 | false |
| 0.60 | [0.30, 0.90] | 0 | false |

结论：判定基于"探针 AABB 与物体 AABB 相交"（`SRC` `SupportModel.java:60-71`，`AABB.intersects` 含端点），**任意微小重叠（1e-4）就算支撑**，没有面积比例、质心投影或最小接触区阈值。半宽处（仅 0.01 重叠）仍判支撑——物理上这已是临界倾覆。

**状态：已验证。来源：EXP S5、S10。**

### 2.8 多面共载（EXP S6、S11）

- 两块顶面同高（y=0）的盒子在 x=0 相接，agent 跨在两者上 → `supported=true`；
- 只保留其中一块 → 仍 `supported=true`。

模型只回答"是否存在任一命中对象"，**不区分一个面还是多个面共载**，也不统计接触数量或分布。
S11 补充：相邻不等高面（高面顶 y=2、低面顶 y=0），脚在低面 y=0 时判定靠低面命中，高面 AABB 顶高于脚不误判——但这仍依赖每块对象各自 AABB 顶恰好等于其真实顶面（轴对齐盒成立；斜面不成立）。

**状态：已验证（单命中即支撑，无共载聚合）。来源：EXP S6、S11。**

### 2.9 支撑面动态变化（EXP S7）

`SupportModel` 构造时绑定一个 `CollisionWorld`（内含一个不可变 `EnvironmentSnapshot`，`SRC` `CollisionWorld.java:17-45`、`EnvironmentSnapshot.java:17-56`）。实验：

- rev1 有地板 → 旧模型在 (0,0,0) 判 `true`；
- 世界换成 rev2（无地板）→ **旧模型仍判 `true`**（仍读 rev1 快照）；
- 用 rev2 新建模型 → 判 `false`。

结论：模型对动态变化不是"实时感知"，而是**绑定快照的静态视图**。要响应变化必须重建模型/世界——`PathValidator` 在每次 validate 时读 `world.snapshot()`（`SRC` `PathValidator.java:60`），但 `supportModel` 只在构造时建立（`SRC` `PathValidator.java:40`），若 world 对象本身替换则需重建 validator。这属于"动态支撑面"**部分验证**：静态快照语义已验证，移动平台/带速度的时序支撑未验证。

**状态：部分验证。来源：EXP S7 + SRC。**

### 2.10 坡度约束与支撑面法线无关（EXP S8）

`MovementProfile.maxSlopeRadians` 只在 `allowsTranslation` 中约束**位移向量**的仰角 `atan2(|Δy|, horizontal)`（`SRC` `MovementProfile.java:74-85`）：

- `maxSlope=0.1` rad，位移 `(0.5,0.289,0)`（≈30°）→ `false`；
- 位移 `(0.5,0,0)`（水平）走过 30° 斜面 → `true`（根本不查支撑面法线）。

结论：即便 profile 限制了坡度，站在斜面上做水平移动仍被允许；坡度上限与支撑面朝向是两套独立机制，当前没有联动。

**状态：已验证。来源：EXP S8 + SRC。**

---

## 3. 当前模型适用边界

### 3.1 能表达（状态：已实现 + 已验证）

| 能力 | 依据 |
|---|---|
| 轴对齐水平顶面（台阶、平板、地板）的支撑判定 | `SRC` `SupportModel.java:53-73`；`EXP` S1；`TEST` 7 例 |
| 脚底在 probe 内的"接触高度"容差 | `SRC` `SupportModel.java:68`；`TEST` gapTooFarIsNotSupport / touchingFloorIsSupport |
| agent 尺寸影响探针宽度（不再硬编码 ±0.3） | `SRC` `SupportModel.java:47-50,60-62`；`TEST` agentSizeAffectsSupport |
| 头顶物体不算支撑 | `SRC` `SupportModel.java:68` 的 `ob.maxY ≤ footY`；`TEST` overheadObjectIsNotSupport |
| 沿线段逐 chunk 采样支撑连续性 | `SRC` `SupportModel.java:77-97`；`TEST` longSegmentWithMiddleGapIsNotContinuouslySupported |
| 自由飞行 profile 恒判支撑 | `SRC` `SupportModel.java:54`；`TEST` noRequirementMeansAlwaysSupported |
| 足迹任意重叠即支撑（保守宽相语义） | `EXP` S5、S10 |

### 3.2 不能表达（明确说，不硬凑）

| 不能表达 | 现状证据 | 状态 |
|---|---|---|
| 任意斜面真实接触高度（`n·up` 与 `y_true(x)`） | `EXP` S2/S9：≥5° 时真实脚位全 false negative；`SRC` 只用 `worldBounds().maxY()` | 已验证（失效） |
| 支撑面法线与坡度上限联动 | `EXP` S8；`SRC` `maxSlopeRadians` 只约束位移 | 已验证（失效） |
| 相邻斜面拼接的谷底/鞍点支撑 | `EXP` S3 | 已验证（失效） |
| 不规则/带洞多边形支撑面 | `EXP` S4；`ConvexPolygon`/`Plane3D` 不实现 `Shape3D` | 已验证（失效） |
| 接触区域面积/质心投影/最小支撑区阈值 | `EXP` S5/S10：1e-4 重叠即支撑 | 已验证（失效） |
| 多面共载的聚合判定 | `EXP` S6：单命中即 true | 已验证（失效） |
| 动态支撑面（移动平台、随时间变化并即时反映） | `EXP` S7：绑定静态快照 | 部分验证（动态未验证） |
| 摩擦、倾覆稳定性、重力/跳跃 | `SRC` `SupportModel.java:31-32` 明确声明不实现 | 未实现 / 暂缓 |

### 3.3 一句话边界

> 当前 `SupportModel` 是**"轴对齐水平盒 + AABB 顶面近似 + 任意重叠即支撑"的保守几何谓词**：适合 Minecraft 式方块世界（每个支撑面就是轴对齐盒顶面）；不适合连续斜面、曲面、拼接面、带洞面或需要稳定支撑/摩擦判定的场景。

---

## 4. 若需数据结构调整：兼容成本分析

> 本节只分析，**本阶段不改源码**。

### 4.1 最小可行改法（不换架构）

为支撑面引入轻量抽象，例如 `SupportSurface`（顶点/法线/有界平面片）或让现有 `Plane3D`/`ConvexPolygon` 实现 `Shape3D`，并在 `SupportModel` 中增加一个 narrow-phase 查询：给定 `footY` 与足迹，求"支承面在足迹内的真实接触高度与法线"，再按 §1.2 条件判定。

- `SRC` `CollisionWorld.queryAabb` 返回的 `CollisionObject` 已带 `shape()` 与 `transform()`（`SRC` `CollisionObject.java:10-20`），**理论上具备取真实几何做 narrow-phase 的入口**；缺的是"足底—表面接触"算法和统一接口。
- 风险：这会改变 `isSupported` 的语义（从"任意重叠"变成"真实接触 + 法线条件"），斜坡场景判定会翻转。

### 4.2 对 `MovementProfile` 的影响（状态：分析完成，未验证）

- 现状：`maxSlopeRadians` 仅用于 `allowsTranslation`（`SRC` `MovementProfile.java:74-85`），Builder 默认 `π/2`、校验 `[0,π/2]`（`SRC` `:43,94`）。
- 若按表面法线判坡度：可在 `allowsTranslation` 增加"表面法线"参数或新增 `allowsStance(normal)`，并把坡度上限复用到支撑判定。
- 兼容成本：**低**。新增方法/字段不破坏现有构造链；Builder 默认值不变；已有 profile 行为不变。

### 4.3 对 `PathValidator` 的影响（状态：分析完成，未验证）

- 主流程只调 `supportModel.unsupportedFraction(profile, from, to)`（`SRC` `PathValidator.java:105-110`），接口不变即可无痛替换内部实现。
- `hasGroundSupport`（`SRC` `:155-161`）硬编码 ±0.3 且未被调用：建议标记 deprecated 或委托给 `SupportModel.isSupported`，否则与"agent 尺寸影响探针"的设计冲突（这是既有隐患，非新引入）。
- `validate` 的 revision 守卫（`SRC` `:60-63`）与支撑模型快照绑定（§2.9）需协调：若环境 revision 变化，validator 会失败，但 `supportModel` 仍持旧 world 引用——语义上应保持一致或通过重建解决。

### 4.4 对现有测试的影响（状态：分析完成，未验证）

- `SupportModelTest` 7 例均用 `BoxShape` + 轴对齐盒顶面（`TEST`），语义在新模型下应保持不变，**可原样保留**。
- 注意 `agentSizeAffectsSupport` 用两柱跨立（`TEST` :45-51）：新模型若引入"接触区覆盖质心"，中心悬空的宽 agent 可能由 true 变 false——需明确策略（是"任一接触即可"还是"质心投影必须在接触区"）。这是设计决策，不是 bug。
- 需新增斜面/拼接面/带洞面/法线坡度测试（OBB 旋转、`Plane3D` 适配器），覆盖本报告 §2.4–§2.10 的失败案例。
- 全量 69/69 测试基线见 `P3` §5 与 `docs/PHASE3-REPORT.md`（本阶段未重跑测试，见 §5）。

### 4.5 数据结构改动清单（建议，非实施）

| 改动 | 文件 | 成本 | 风险 |
|---|---|---|---|
| `Plane3D` / `ConvexPolygon` 实现 `Shape3D` 或直接新增 `SupportSurface` | `geometry/*` | 中：需实现 `localBounds`/`worldBounds`，并让 `CollisionDetector` 支持新形状 narrow-phase | 影响碰撞检测的路径，需回归 |
| `SupportModel` 增加表面法线/接触区查询 | `movement/SupportModel.java` | 中：核心判定逻辑重写 | 语义翻转，需新测试 |
| `MovementProfile` 坡度语义扩展到支撑法线 | `movement/MovementProfile.java` | 低：新增字段/方法 | 默认值兼容 |
| `PathValidator` 委托 `hasGroundSupport`、协调 revision | `validation/PathValidator.java` | 低 | 遗留 API 行为变化 |
| 新测试 + 回归 | `test/.../SupportModelTest.java` 等 | 中 | 需校准期望值 |

**状态：兼容成本分析 = 已验证（基于 SRC/TEST 的静态分析）；实际改动验证 = 未执行（本阶段禁止改源码）。**

---

## 5. 未执行项与原因

| 项 | 状态 | 原因 |
|---|---|---|
| 真正动态支撑面（移动平台带速度、时序支撑连续性） | **未验证** | 模型绑定静态快照（`EXP` S7）；需要新的时间维度状态机接口，超出本阶段"只研究几何"范围 |
| 摩擦 / 倾覆稳定性 / 重力跳跃 | **暂缓** | `SRC` `SupportModel.java:31-32` 明确不实现；需物理引擎或状态机，非几何判定 |
| 任意凹多边形 / 曲面 / 网格三角面支撑 | **未验证** | `ConvexPolygon`/`Plane3D` 不实现 `Shape3D`，环境无法直接承载；用 `CompoundShape` 近似会填洞（`EXP` S4） |
| 全量测试重跑（69/69）与性能基准 | **未执行** | 本阶段任务限定"只写报告、不改源码、不跑重活"；手机内存 ≤3G 且禁 Gradle daemon；`P3` 已记录基线，无理由重复 |
| 源码修改与 git 推送 | **未执行** | 任务明确禁止 |

---

## 6. 结论摘要

1. **当前模型仅对轴对齐水平盒顶面正确**（`EXP` S1 + `TEST` 7 例），本质是"面积不设阈值的 AABB 顶面重叠谓词"。
2. **斜面系统性失效**：≥5° 时把脚放在真实表面全判 unsupported（false negative，`EXP` S2/S9）；把脚放在 AABB 顶面时低处物理悬空却判 supported（false positive，`EXP` S9）。根因是 `ob.maxY` 代表整面而非接触点（§2.2 推导）。
3. **相邻斜面谷底、带洞面、接触区悬空、多面共载、坡度—法线联动均无法表达**（`EXP` S3/S4/S5/S6/S8/S10）；`ConvexPolygon`/`Plane3D` 虽有法线原语但不接入支撑（`EXP` S12）。
4. **动态支撑绑定静态快照**（`EXP` S7），不是实时感知；移动平台语义未验证。
5. **兼容成本集中在 `SupportModel` 判定重写 + 几何接口扩展**；`MovementProfile`/`PathValidator` 改动为低到中，现有水平面测试可保留，但需新增斜面/法线/接触区测试并校准期望值（§4）。

---

## 来源清单（源码行号）

- `src/main/java/io/geopath3d/movement/SupportModel.java:47-73`（足迹/探针/顶面判定）、`:77-97`（连续性）
- `src/main/java/io/geopath3d/movement/MovementProfile.java:23,43,74-85,94,108`（坡度字段/位移约束/Builder）
- `src/main/java/io/geopath3d/validation/PathValidator.java:40,60-63,105-110,155-161`（支撑接入/revision/遗留 API）
- `src/main/java/io/geopath3d/geometry/AABB.java:54-63,72-77`（相交/交集）
- `src/main/java/io/geopath3d/geometry/OBB.java:54-63`（旋转盒 worldBounds）
- `src/main/java/io/geopath3d/geometry/Plane3D.java:7-31`（平面/法线原语）
- `src/main/java/io/geopath3d/geometry/ConvexPolygon.java:8-26`（多边形，非 Shape3D）
- `src/main/java/io/geopath3d/geometry/BoxShape.java:7-35`、`CompoundShape.java:34-39`（AABB / 并集包围盒）
- `src/main/java/io/geopath3d/environment/CollisionWorld.java:17-45`、`CollisionObject.java:10-20`、`EnvironmentSnapshot.java:17-56`（快照/查询）
- `src/test/java/io/geopath3d/regression/SupportModelTest.java:29-76`（7 例水平面测试）
- `docs/PHASE3-SUPPORT.md`（第三阶段定义与验证基线）
