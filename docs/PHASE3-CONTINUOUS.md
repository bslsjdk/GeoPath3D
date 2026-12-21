# 第三阶段：连续移动路径验证报告

验证对象：`ContinuousCollisionDetector`（CCD 扫掠）、`PathValidator`、`ProfileMotionChecker`、三种移动体形状（球体 / 盒体 / 复合形状与 OBB）在相邻节点间连续运动、转弯、转向空间占用与窄通道中的行为；并对比 CCD 与逐点离散检测的一致性。

状态标记：`[已验证]` / `[部分验证]` / `[未验证]` / `[已发现问题]` / `[暂定结论]`。每条均注明数据来源。

---

## 0. 运行环境与数据来源

**环境**：OpenJDK 21.0.13.1（手机 proot，Java 21）。全程 `javac -J-Xmx512m -proc:none -Xlint:none -d /tmp/gp3-out` 编译、`java -Xmx512m` 运行；**未启动 Gradle daemon**，未做长编译。所有临时 Java 程序写在 `/tmp`，**未改仓库任何文件、未改源码、未推 git**。

**数据来源编号**：

| 编号 | 来源 | 内容 |
|---|---|---|
| S1 | `src/test/java/io/geopath3d/regression/Phase2RegressionTest.java` | 3 个第二阶段回归测试，本次实测 **3/3 successful, 0 failed**（JUnit console `/tmp/junit-console.jar`，Jupiter 6.1.3）。用于确认切向滑行修复在当前代码中存在。 |
| S2 | `/tmp/Phase3ContinuousProbe.java`（v1） | 首轮探针。部分用例因探针自身几何设置错误失败，已在 S3 修正；有效输出仍作为旁证保留，并在文中标明哪些是探针侧错误。 |
| S3 | `/tmp/Phase3ContinuousProbe2.java`（修正版） | 8 项断言 **8 PASS / 0 FAIL**，含转弯、多节点、薄墙相邻节点、Compound/OBB 支持边界、Sphere/Box 聚焦、OBB 反例。 |
| S4 | `/tmp/Phase3SphereBug.java` | 最小隔离复现：球体完全穿过墙体时 `ALLOW_TOUCHING` 下的漏检。 |
| S5 | 源码静态阅读 | `ContinuousCollisionDetector.java`、`PathValidator.java`、`ProfileMotionChecker.java`、`MovementProfile.java`、`SweepResult.java`、`CollisionDetector.java` 等。 |

**关键语义（S5 `SweepResult.java:45-51`）**：`collides(ALLOW_TOUCHING)` 在 `tPenetration` 为有限值时才返回 true；接触（`tPenetration=NaN`）在默认策略下不算碰撞。t 值为 `[0,1]` 区间比例，`NaN` 表示对应事件不发生。

**并行改动说明**：实验期间其他协作者在并行修改 `PathValidator.java`（地面支撑改用 `SupportModel`）与 `GridSearchPlanner.java`，并重建了 `/tmp/gp3-out`。本阶段实验所用的 `PathValidator` 用例均设 `requiresGroundSupport=false`（不触发该分支），且 `ContinuousCollisionDetector.java` 未变动；全部探针已在重建后的 class 上复跑，数值与本报告一致。

---

## 1. 逐项验证状态总览

| # | 要求项 | 状态 | 数据来源 | 一句话结论 |
|---|---|---|---|---|
| 1a | 相邻路径节点之间的连续运动 | `[已验证]` | S2 E1a/E1b/E1e、S3 R2/R3 | 盒体/球体/多节点路径的穿墙线段均被 CCD 拦下，实测 tContact 见 §4 |
| 1b | 转弯处碰撞安全 | `[已验证]` | S2 E2、S3 R1 | 两端点合法的“切角”线段被扫掠拦下；贴边安全转弯放行 |
| 1c | 移动体转向时的空间占用 | `[部分验证]` | S2 E3、S5 | 静态多姿态占用可算；**转向过程本身无 CCD API**，记为未执行 |
| 1d | 窄通道实际可通过性 | `[已验证]` | S2 E4、S3 R4 | 盒/球/复合/OBB 的宽度阈值与安全边距行为符合几何预期 |
| 2 | 球 / 盒 / 复合形状分别测 | `[已验证]`（含支持边界） | S2 E1/E4、S3 R4/R6 | 三类形状均实测；Compound/BoxShape 对 OBB 扫掠为 UNSUPPORTED，已明确记录 |
| 3 | CCD 与离散检测一致性、分歧点 | `[已发现问题]` | S2 E5、S3 R5、S4 | 找到真实分歧：球体/盒体在 `ALLOW_TOUCHING` 下漏检穿透（§5） |
| 4 | “节点全合法但整段不安全”反例 + 实测 tContact | `[已验证]` | S3 R1/R2/R3/R6、S2 E1e | 多组反例，tContact = 0.425 / 0.485 / 0.125 / 0.425857864 等（§4） |
| 5 | 基于第二阶段切向滑行修后代码 | `[已验证]` | S1（3/3 绿）、S2 E5c、S3 X6 对应 S2 | 修复存在且有效；但该修复引入的残留问题见 §5 |
| 6 | 跑不了的项目 | `[未验证]` | S5、S3 R4 | 旋转扫掠、Compound/BoxShape-vs-OBB、球/OBB 加安全边距：明确未执行及原因（§7） |

---

## 2. 实验方法

- **连续检测**：直接调用 `CCD.sweep(moving, start, translation, obstacle, obstacleTransform, policy)`，打印 `supported / hit / tContact / tPenetration / initialOverlap / normal / collides(ALLOW) / collides(TOUCH)`。
- **离散对照**：对同一平移在 `t=i/N (i=0..N)` 逐点做静态 `CollisionDetector.test`，记录最早的 `PENETRATING` 时刻；`N` 取 100~500。
- **一致性判定**：比较“连续 sweep 是否 `collides(ALLOW_TOUCHING)`”与“逐点离散是否曾被判 PENETRATING”。
- **路径级验证**：`ProfileMotionChecker.check(from,to)` 与 `PathValidator.validate(Path.of(...))`，均使用各自默认 `ALLOW_TOUCHING`。
- 所有数值为实际打印输出，未估算、未编造。

---

## 3. 三种移动体形状实测

### 3.1 盒体（BoxShape）—— `[已验证]`

S2 E1a：agent 半尺寸 `(0.3,0.9,0.3)`，墙 `AABB[4,-1,-2 .. 6,4,2]`，`(0,0,0)→(10,0,0)`。
- 起点/终点静态均 `SEPARATED`；sweep `hit tContact=0.370000000 tPen=0.370000000 n=(-1,0,0)`；离散 201 点 `firstPenetrating=0.375000`。
- tContact=0.37 与解析值 `(4-0.3)/10=0.37` 一致；离散首穿透 0.375 略晚于连续接触，符合“接触先于穿透”的语义。
- `ProfileMotionChecker` 拒绝（`reason=swept collision`），`PathValidator` 拒绝（`segment 0 collides (t=0.37, initial=false)`）。

S3 R3：薄墙 `x=[4.95,5.05]`、agent 半宽 0.1，相邻节点 `4.8→5.2`（两点均 SEPARATED），sweep `tContact=0.125000000 tPen=0.125000003`，离散首穿透 0.130000；与解析 `(4.95-0.1-4.8)/0.4=0.125` 一致。

### 3.2 球体（Sphere）—— `[已验证]`（但见 §5 缺陷）

S2 E1b：半径 0.5、y=0.5，`(0,0.5,0)→(10,0.5,0)` 穿墙 `x=[4,6]`。
- sweep `hit tContact=0.350000000 tPen=NaN n=(1,0,0)`，离散首穿透 0.355000。tContact 与解析 `(4-0.5)/10=0.35` 一致。
- **但** `collides(ALLOW_TOUCHING)=false`，`ProfileMotionChecker` 与 `PathValidator` 均**放行**。这是 §5 的漏检。

S2 E4c/E4d：球在宽 1.2 通道中，r=0.5（直径 1.0）放行；r=0.65（直径 1.3）**未按预期被拦**（同一漏检，见 §5）。

### 3.3 复合形状与 OBB —— `[已验证]`（含支持边界）

S2 E4e/E4f：`CompoundShape.ofAabbs` 的 T 形 agent，躯干宽 0.8、臂宽 1.4，在宽 1.2 通道中：臂宽 1.4 时被拦（左右墙均 `tContact=0.370000000`），臂宽缩到 1.0 时 `noHit`。多子形状取最早接触的逻辑成立。

S2 E1d/E5e、S3 R6：OBB agent（45°）对 45° 旋转 OBB 障碍，sweep `tContact=0.443431458`（E1d）/ `0.425857864`（R6），离散首穿透 0.445 / 0.4275，法线 `(-0.7071,0,-0.7071)` 与旋转面法线一致。S3 R6 中起点/终点均 SEPARATED，扫掠命中并 `collides(ALLOW)=true`，反例成立。

**支持边界 `[部分验证]`**：S3 R4 实测 `CompoundShape(子形状为 BoxShape) vs OBB` 的 sweep 与静态检测均返回 `UNSUPPORTED(BoxShape vs OBB)`。原因是 `ContinuousCollisionDetector.sweep` 的分派中只有 `BoxShape vs BoxShape`、`Sphere vs Sphere`、`Sphere vs BoxShape`、`BoxShape vs Sphere`、`OBB vs OBB`，**没有 BoxShape-vs-OBB 分支**（S5 `ContinuousCollisionDetector.java:45-64`）。复合形状的子形状是 BoxShape，因此对 OBB 障碍不可用。这是已记录的能力缺口，不是本阶段改码范围。

---

## 4. 节点合法但整段运动不安全的反例（含实测 tContact）

全部来源 S3（修正版）与 S2 有效输出：

| 反例 | 几何 | 节点状态 | 实测 tContact | 来源 |
|---|---|---|---|---|
| R1 切角 | 角块 `x=[4,10],z=[4,10]`，P=(2,0,6)→Q=(6,0,2)，两端均 SEPARATED | 两端合法 | **0.425000000**（盒）；**0.375000000**（球 r=0.5） | S3 R1 |
| R2 多节点 | 薄墙 `x=[4.95,5.05]`，半宽 0.1 agent，26 个节点 x=0..10 步长 0.4 | 26 节点全部未被静态判碰撞 | 整段 **0.485000000**；PathValidator 定位到 segment 12 的 **t=0.12499999999999972** | S3 R2 |
| R3 相邻节点 | 同上，A=4.8、B=5.2，两点均 SEPARATED | 两端合法 | **0.125000000**（解析 0.125） | S3 R3 |
| R6 OBB | 45° 旋转 OBB 障碍，OBB agent 起点/终点均 SEPARATED | 两端合法 | **0.425857864** | S3 R6 |
| E1e 多节点 | 墙 `x=[4,6]`，11 节点 x=0..10 步长 1 | 中间节点 x=4,5,6 实际被静态判 PENETRATING（见下） | segment 3 起 **t=0.7000000000000002** | S2 E1e |

**结论 `[已验证]`**：离散节点合法不能推出节点间安全。`PathValidator`（逐段 sweep）与 `ProfileMotionChecker`（分块 sweep）均能拦下盒体类穿墙线段；R2 的 26 节点反例尤其说明——即便每个节点都被静态检查放过，段内 sweep 仍能定位到真实接触。

**探针侧错误更正（不计为产品缺陷）**：
- S2 E2a 的 Q=(6,0,6) 落在角块内、S2 X3 的 x=4/5/6 节点落在墙 `x=[4,6]` 内、S2 X4 的 4.8/5.2 节点因 agent 半宽 0.3 已与薄墙重叠、S2 X7 对 UNSUPPORTED 结果调用 `collides()` 抛异常——这四处是探针几何设置错误，已在 S3 用正确几何重测通过。
- S2 E1c 的 `Compound(box) vs OBB UNSUPPORTED` 是真实支持边界，见 §3.3。

---

## 5. CCD 与离散检测的一致性：分歧点与真实缺陷

### 5.1 薄墙高速下的离散采样不可靠（非产品缺陷，`[已验证]`）

S2 E5a：薄墙厚 0.2、单步 100，盒体 sweep `tContact=0.046000000`，未隧穿。离散采样结果随采样数剧烈震荡：N=10（间距 10）`anyCollision=false`，N=20（间距 5）`firstPenetrating=0.050000`，N=50（间距 2）`anyCollision=false`。这是逐点采样的走样（aliasing）现象，说明必须用 CCD 而非仅靠加密节点。

### 5.2 系统扫描 `[已发现问题]`

S2 E5f：11×11 网格、121 组运动，盒体对盒体 **0 处分歧**；球体对盒体 **5 处分歧**——均为“离散在 t≈0.29~0.33 找到 PENETRATING，但 sweep 的 `collides(ALLOW_TOUCHING)=false`”。分歧形态与 S3 R5 一致，根源见 §5.3。

### 5.3 真实缺陷：球体/盒体在默认 `ALLOW_TOUCHING` 下漏检穿透 `[已发现问题]`

**最小复现（S4）**：墙 `x=[2,3]`，球半径 0.5，`(0,0.5,0)→(4,0.5,0)`。
- 起点静态 `SEPARATED`，终点静态 `SEPARATED`（球终点 AABB `x=[3.5,4.5]`，已**完全穿过**墙），中点 x=2.5 静态 `PENETRATING`（穿透深度 1.0）。
- sweep：`hit=true tContact=0.375000000 tPen=NaN initial=false`，`collides(ALLOW_TOUCHING)=false`。
- `ProfileMotionChecker(ALLOW, 默认) = MoveCheck[allowed=true, cost=4.0, reason=null]`；`PathValidator(ALLOW, 默认) = ValidationResult[valid=true, failures=[]]`。
- 对照：同足迹盒体 agent 的 sweep `tPen=0.37500000025093544`，`collides(ALLOW)=true`，被正确拦下。
- 若改用 `TOUCHING_IS_COLLISION`，球体检出（`checker=MoveCheck[allowed=false, reason=swept collision]`）。

**泛化（S3 R5）**：8 种步长（2.6~10.0）全部出现 `tPen=NaN`、`collides(ALLOW)=false`，而离散在 tContact 后约 0.0025~0.005 即找到 PENETRATING。其中步长 3.5~10.0 的终点已脱离墙体，导致 checker 与 validator **全部放行**（8/8 漏检）。

**根因（S5 `ContinuousCollisionDetector.java:220-233`）**：`sweepSphereBox` 的保守推进在 `gap<=0` 时先做静态判定；推进恰停在接触面上，静态状态为 `TOUCHING` 而非 `PENETRATING`，于是走 `return SweepResult.hit(t, Double.NaN, n)` 分支。`collides(ALLOW_TOUCHING)` 依赖有限 `tPenetration`，因此永远返回 false。`PENETRATING` 分支仅在推进因浮点误差越过接触面且深度超过 eps 时才触发，常规逼近下不触发。这与盒体 `sweepAabb` 明确计算 `tPen=tContact+eps/speed` 的做法不一致（S5 `ContinuousCollisionDetector.java:149-158`）。

**与第二阶段修复的关系**：第二阶段把切向滑行误报修成了“`gap<=0` 时以 `tPen=NaN` 记录接触”（S5 `ContinuousCollisionDetector.java:230-232`），这一修复本身有效（S1 三项回归全绿；S2 E5c、S2 X6：球沿盒顶面切向滑行 `collides(ALLOW)=false`、`collides(TOUCH)=true`）。但同一改动把“真正逼近并穿透”的情形一并压成了 NaN，属于**修后残留**。现有回归测试 `sphereBoxTPenetrationNearContact` 用 `if (!Double.isNaN(...))` 跳过断言，NaN 使其通过，因此未覆盖该漏检。

**影响范围**：任何使用球体 collisionShape 且采用默认接触策略的路径/移动检查，都可能把“球体穿过障碍”的路径判为合法。改法建议（不在本阶段执行）：在 `gap<=0` 的 TOUCHING 分支继续做一次小步推进或沿法线的深度判定，仅在确认无后续穿透时才返回 NaN；并将该情形纳入回归测试。

---

## 6. 转弯、转向占用与窄通道细节

### 6.1 转弯处碰撞安全 `[已验证]`（S2 E2、S3 R1）

- S2 E2a：对角切角线段盒体 sweep `tContact=0.616666667`（但该探针 Q 点本身被墙体判 PENETRATING，端点不合法，故仅作旁证）。
- S3 R1（修正，两端均合法）：盒体切角 `tContact=0.425000000`，离散首穿透 0.430000；球 r=0.5 切角 `tContact=0.375000000`，离散 0.380000。
- S2 E2b：贴角块平行安全腿 `(2,0,0)→(2,0,6)` 得 `noHit`，checker `allowed=true, collisionChecks=1`。
- S2 E2c：把转弯节点直接放在角顶点 (4,0,4) 会被静态判 `PENETRATING, pen=0.300000000` —— 节点本身非法，与“节点合法但段不安全”互补。

### 6.2 转向时的空间占用 `[部分验证]`（S2 E3）

- 长 2.0×宽 0.6 的 OBB agent，yaw=0 时占用 `x=[-1,1], z=[-0.3,0.3]`；yaw=90 时 `x=[-0.3,0.3], z=[-1,1]`；yaw=45 时 `x,z=[-0.919239,0.919239]`。转向会显著改变水平占用。
- 宽 1.0 的门缝（`z=[-0.5,0.5]`）：yaw=0（半宽 0.3）`noHit`；yaw=30/45/60/90 均命中（例如 yaw=45 对左墙 `tContact=0.417157`、右墙 `0.615147`）。
- 原地 yaw 0→90 的静态逐角检查：0° 时 `SEPARATED`，15° 起对侧墙持续 `PENETRATING`（穿透深度 0.048596793→0.543571540）。
- **不可执行部分 `[未验证]`**：`CCD.sweep` 没有起止姿态参数，把旋转塞进 `startTransform` 只会当作固定朝向平移（S2 E3c：该调用返回 `initial=true`）。源码注释亦明确旋转不支持（S5 `ContinuousCollisionDetector.java:20-21`）。因此“转向过程中的连续碰撞安全”本阶段**未执行连续扫掠**，原因：接口不提供旋转扫掠能力。静态多姿态占用已验证。

### 6.3 窄通道实际可通过性 `[已验证]`（S2 E4）

通道墙 `x=[4,6]`，缝 `z=[-0.6,0.6]`（宽 1.2）：

| 情形 | 结果 | 来源 |
|---|---|---|
| 盒宽 1.0 居中 | 左右墙均 `noHit`；checker `allowed=true`；validator `valid=true` | E4a |
| 盒宽 1.0 偏移 z=0.2 | 右墙 `tContact=0.370000000`，checker 拒绝 | E4b |
| 球 r=0.5（直径 1.0） | 放行 | E4c |
| 球 r=0.65（直径 1.3） | **漏检放行**（§5.3 缺陷） | E4d |
| 复合 臂宽 1.4 | 左右墙均 `tContact=0.370000000`，拒绝 | E4e |
| 复合 臂宽 1.0 | 左右墙均 `noHit` | E4f |
| OBB 45°（半宽 0.919239） | 左墙 `tContact=0.318578644`、右墙 `0.417573593`，拒绝 | E4g |
| 盒宽 1.0 + `safetyClearance=0.2`（膨胀后宽 1.4） | 左右墙均 `tContact=0.350000000`，拒绝 | E4h |

结论：宽度阈值与安全边距膨胀行为符合几何预期；唯一异常是球体漏检（§5.3）。

---

## 7. 未执行 / 未验证项及原因

| 项目 | 状态 | 原因 |
|---|---|---|
| 旋转扫掠（agent/障碍在运动中转向）的连续碰撞 | `[未验证]` | `CCD.sweep` 无起止姿态参数；源码明确不支持旋转（S5）。仅做了静态多姿态占用（§6.2）。 |
| `CompoundShape`（子形状 BoxShape）对 OBB 障碍的 sweep / 静态检测 | `[未验证]` | 实测返回 `UNSUPPORTED(BoxShape vs OBB)`（S3 R4），分派缺少该分支（S5）。 |
| 球体 / OBB 形状叠加 `safetyClearance` | `[未验证]` | `MovementProfile.inflate` 仅为 box / compound-of-box 定义，对 sphere/OBB 抛异常（S5 `MovementProfile.java:48-56`）；本阶段未构造该用例。 |
| `sweepSphereSphere` 退化情形（同心球、零半径） | `[未验证]` | 本阶段未构造专项用例；沿用第二阶段状态。 |
| `Capsule/ConvexPolygon/Triangle3D` 等复杂形状 | `[未验证]` | CCD 与静态检测均不支持（S5 及第二阶段记录），本阶段未扩展。 |

---

## 8. 结论

1. **核心命题成立**：`[已验证]` 节点合法 ≠ 整段安全。盒体、复合形状、OBB 的穿墙/切角线段均被 CCD 拦下，实测 tContact 覆盖 0.125 / 0.37 / 0.425 / 0.485 / 0.425857864；R2 的 26 节点反例证明“每个节点都过静态检查”仍不安全。
2. **三类形状均已实测** `[已验证]`：球体、盒体、复合形状（含 OBB）分别覆盖了相邻节点、转弯、窄通道；Compound/BoxShape 对 OBB 为 UNSUPPORTED，已作为能力边界记录而非伪造结果。
3. **转向占用** `[部分验证]`：静态多姿态可用，转向过程无连续扫掠 API，明确未执行。
4. **发现一个真实残留缺陷** `[已发现问题]`：球体/盒体在默认 `ALLOW_TOUCHING` 下，保守推进停在第一接触点并给出 `tPen=NaN`，导致 `collides(ALLOW_TOUCHING)=false`；球体能完全穿过墙体而 `ProfileMotionChecker` 与 `PathValidator` 均放行（S4：8/8 步长漏检；S2 E5f：121 组中 5 组分歧）。第二阶段切向滑行修复有效，但把真实穿透一并压成 NaN，现有回归测试因 NaN 跳过断言而未覆盖。
5. **数据来源真实**：所有数值来自 `/tmp` 临时程序的实际打印输出；未编造数据；跑不了的项目均在 §7 写明未执行及原因。本阶段未改源码、未改仓库其它文件、未推 git。

---

## 附：复现命令

```bash
cd /root/workspace/GeoPath3D
# 若 /tmp/gp3-out 被清掉：
find src/main/java -name '*.java' > /tmp/s.txt && javac -proc:none -Xlint:none -d /tmp/gp3-out @/tmp/s.txt
# 编译并运行探针（程序均在 /tmp，不写仓库）
javac -proc:none -Xlint:none -cp /tmp/gp3-out -d /tmp/gp3-out /tmp/Phase3ContinuousProbe.java
javac -proc:none -Xlint:none -cp /tmp/gp3-out -d /tmp/gp3-out /tmp/Phase3ContinuousProbe2.java
javac -proc:none -Xlint:none -cp /tmp/gp3-out -d /tmp/gp3-out /tmp/Phase3SphereBug.java
java -Xmx512m -cp /tmp/gp3-out Phase3ContinuousProbe
java -Xmx512m -cp /tmp/gp3-out Phase3ContinuousProbe2
java -Xmx512m -cp /tmp/gp3-out Phase3SphereBug
```
