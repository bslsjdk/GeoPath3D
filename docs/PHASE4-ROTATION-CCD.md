# 第四阶段：旋转姿态 CCD 研究报告

主题：当前 `ContinuousCollisionDetector` 对「带旋转的运动」的能力边界，以及三种候选近似方案（保守包围体 / 分段姿态采样 / 连续旋转碰撞算法）的漏检、误报与成本。

**约束遵守**：只新增本文件；未改源码、未改其它文件、未推 git。临时程序全部写在 `/tmp`，源码独立编译到 `/tmp/p4-classes`（94 个 class），未启动 Gradle daemon。

状态标记：`[已验证]` / `[部分验证]` / `[未验证]` / `[暂缓]`。每条给出数据来源。

---

## 0. 运行环境与数据来源

**环境**：OpenJDK 21.0.13.1（手机 proot，Java 21）；`javac -J-Xmx512m -proc:none -Xlint:none -d /tmp/p4-classes @/tmp/p4-sources.txt`，`java -Xmx512m`。编译期其他协作者在改 `GridSearchPlanner.java`，故用独立输出目录，避免混用陈旧 class。所有数值均为实际打印输出，未估算、未编造。t 为 `[0,1]` 区间比例，`NaN` 表示事件不发生。

| 编号 | 来源 | 内容 |
|---|---|---|
| S1 | 源码静态阅读 | `ContinuousCollisionDetector.java`、`SweepResult.java`、`CollisionDetector.java`、`Transform3D.java`、`Quaternion.java`、`BoxShape.java`、`OBB.java`、`PathValidator.java`、`ProfileMotionChecker.java`、`LineOfSight.java` |
| S2 | `/tmp/P4RotationProbe.java` | A/B/C/D/E 组实验：能力边界、AABB 膨胀、误报、窄通道漏检、成本 |
| S3 | `/tmp/P4RotationProbe2.java` | F/G/H 组：原地旋转漏检、分段采样、UNSUPPORTED 语义 |
| S4 | `/tmp/P4RotationProbe3.java` | G1' 分段采样细化（后被 S5 取代，因 BoxShape 世界包围盒本身保守） |
| S5 | `/tmp/P4RotationProbe4.java` | G2 精确 OBB SAT 分段采样漏检（有效数据） |
| S6 | `/tmp/P4RotDir.java` | 确认绕 +Y 的 yaw 把 +X 转向 −Z（用于修正探针几何） |

**注意**：S4 用 `BoxShape` 做静态判定，而 `BoxShape.worldBounds` 是旋转角点 AABB（`BoxShape.java:16-34`），本身已保守，故 S4 的采样命中数偏大，不能用来证明分段漏检；分段漏检结论以 S5 的精确 OBB SAT 为准。这是探针选型修正，不计为产品缺陷。

---

## 1. 当前能力边界（源码确认）

### 1.1 接口形状：没有起止姿态参数 `[已验证]`（S1）

`ContinuousCollisionDetector.java:33-34`：

```java
public SweepResult sweep(Shape3D moving, Transform3D start, Vector3 translation, Shape3D obstacle,
                         Transform3D obstacleTransform, ContactPolicy policy)
```

只有 `start`（单个姿态）和 `translation`（纯平移向量）。没有 `endOrientation`、没有角速度、没有 `slerp` 区间。`Transform3D` 本身是 `record Transform3D(Quaternion rotation, Vector3 translation)`（`Transform3D.java:7`），只能表示**一个**姿态。`SweepResult.java:6` 与 `ContinuousCollisionDetector.java:17` 的类注释都写明 `fixed-orientation translation`。

**结论**：API 层面无法表达「从姿态 A 转到姿态 B」的请求。

### 1.2 明确 UNSUPPORTED 的位置 `[已验证]`（S1）

`ContinuousCollisionDetector.java:20-21`：

```java
* a distance bound (no sparse sampling). Rotating motion is not supported and returns
* an explicit unsupported result.
```

但注意这句注释与实现**不完全一致**：唯一的 `unsupported(...)` 返回点是 `ContinuousCollisionDetector.java:64`，它是**形状对分派失败**时触发：

```java
return SweepResult.unsupported(moving.getClass().getSimpleName() + " vs " + obstacle.getClass().getSimpleName());
```

即 UNSUPPORTED 针对的是「不支持的几何组合」（如 `BoxShape vs OBB`），**不是**针对「旋转请求」。详见 §4。

### 1.3 固定姿态平移支持什么 `[已验证]`（S1，`ContinuousCollisionDetector.java:41-64`）

| 组合 | 分支 | 算法 |
|---|---|---|
| `CompoundShape` 任一角色 | :41-44, :67-90 | 子形状展开，取最早接触 |
| `BoxShape vs BoxShape` | :45-47 | swept AABB slab（`sweepAabb`，:101-159） |
| `Sphere vs Sphere` | :48-50 | 解析二次方程（`sweepSphereSphere`，:162-192） |
| `Sphere vs BoxShape` | :51-53 | 保守推进 + 精确球盒距离（`sweepSphereBox`，:195-248） |
| `BoxShape vs Sphere` | :54-58 | 交换角色，法线翻转 |
| `OBB vs OBB` | :59-63 | 15 轴 swept SAT（`sweepObbObb`，:251-301） |
| 其它 | :64 | `SweepResult.unsupported(...)` |

**关键点**：`OBB vs OBB` 路径在 `:60` 调用 `CollisionDetector.worldObb(mo, start)`，而 `worldObb`（`CollisionDetector.java:83-87`）只做一次 `t.rotation().multiply(local.orientation())` 得到**固定**的世界轴向。`sweepObbObb` 全程使用这组轴（`:252` `aa = a.axes()`），**没有**在 t 上插值姿态。`Quaternion.slerp` 虽然存在（`Quaternion.java:111`），但 CCD 包内没有任何调用。

### 1.4 原地旋转 / 平移同时旋转 `[已验证：错误放行，非拒绝]`（S2 A1、S3 H1）

- **A1**：把 45° 姿态塞进 `start`，`translation=(10,0,0)`，返回 `supported=true, reason=null, initialOverlap=true, collides(ALLOW)=true`（S2）。旋转被**静默烘焙成固定朝向**，无任何告警。
- **A2**：OBB 细杆 yaw=0 平移 10 命中 `tContact=0.390000000`，全程朝向不变（S2）。
- **H1**：`sweep` 对任意 `start` 旋转都返回 `supported=true`、`reason=null`；唯一的 `supported=false` 是形状对不支持（S3）。

**结论 `[已验证]`**：当前 sweep 对带旋转的请求**不是**返回 `supported=false`，而是**错误地按固定姿态平移放行**。这是本报告最重要的发现，见 §4。

---

## 2. 保守包围体方案实测

细长盒体：本地 `BoxShape`，半长 2.0（沿 X）、半厚 0.1（Y/Z），绕 +Y 旋转 0°→90°。（S2 B）

### 2.1 AABB 膨胀 `[已验证]`（S2 B）

| yaw | sizeX | sizeZ | XZ 截面积 |
|---|---|---|---|
| 0° | 4.000000 | 0.200000 | 0.800000 |
| 15° | 3.915467 | 1.228461 | 4.810000 |
| 30° | 3.564102 | 2.173205 | 7.745524 |
| 45° | 2.969848 | 2.969848 | 8.820000 |
| 60° | 2.173205 | 3.564102 | 7.745524 |
| 75° | 1.228461 | 3.915467 | 4.810000 |
| 90° | 0.200000 | 4.000000 | 0.800000 |

- 0..90° 每 0.5° 取并集的保守 AABB：`sizeX=4.004985, sizeZ=4.004985`（即 `[−2.0025, 2.0025]²`），XZ 面积 `16.039907496`。
- 相对 yaw=0 的膨胀倍数 **20.05×**。
- 真实扫掠区域在 XZ 平面是半径 `R=√(2.0²+0.1²)=2.002498` 的**圆盘**（厚度 Y=0.2）。保守 AABB 是外接正方形，多出的四个角是纯虚构占用。

### 2.2 误报实证 `[已验证]`（S2 C1）

障碍盒中心 `(1.8, 0, 1.8)`、半边长 0.05：
- 到原点距离 `2.545584412 > R=2.002498439` → 细杆转到任何角度都**够不到**它。
- 保守 AABB `[−2.0025,2.0025]²` 与该盒 `intersects = true` → 保守方案**误报碰撞**。
- 精确多姿态静态扫描（0..90° 步长 0.5°，181 个采样）：`anyCollision=false, firstAngle=NaN` → 确认无真实碰撞。

对照组（S2 C2）：障碍在 `(1.0,0,0.3)`，半径 `1.044<R`，保守 AABB 相交，精确扫描在 `4.5°` 首次命中 → 真阳性。保守方案**无法区分**这两种情况。

### 2.3 漏检风险 `[已验证]`（S2 D1）

保守包围体是「放大」，不会漏掉真实碰撞：在 §2.4 的窄通道例子中，整个运动的保守并集 AABB 与两面墙都相交（`wallTop=true, wallBot=true`），成功检出。

### 2.4 旋转过窄通道：当前 CCD 漏检 `[已验证]`（S2 D）

通道：墙 `z=[1,2]` 与 `z=[-2,-1]`，`x=[-10,10]`；细杆从 `(0,0,0)` yaw=0 运动到 `(5,0,0)` yaw=90（边平移边旋转）。yaw 绕 +Y，末端 +X 转向 −Z。

- **终点真值**：`(x=5, yaw=90)` 对 `wallTop` 为 `PENETRATING, depth=1.000000000`，对 `wallBot` 也是 `PENETRATING`（S2 D0）。
- **保守包围体**：并集 AABB 与两墙都相交 → 检出（S2 D1）。
- **分段姿态采样**（N=100，x=0..5 线性、yaw=0..90 用 `slerp`）：首个碰撞样本 `i=31, t=0.310000000, yaw=27.9°` → 检出（S2 D2）。
- **当前 `CCD.sweep`**（固定 yaw=0 起步、平移 +X5）：对 `wallTop` 和 `wallBot` 均 `supported=true, hit=false, tC=NaN, tP=NaN, collides(ALLOW)=false` → **两墙都漏检，静默放行**（S2 D3）。
- 若调用方把终态 yaw=90 烘焙进 `start`：返回 `initialOverlap=true`（S2 D4）——这是把「旋转后的静止姿态」误判成起始重叠，不是旋转感知扫掠，且会丢失真实接触时刻。

### 2.5 原地旋转漏检 `[已验证]`（S3 F1）

- `start yaw=0, translation=0`，扫掠 vs 放在 `(1.8,0,1.0)` 的盒：返回 `supported=true, hit=false, reason=null`。
- 真实 0..90° 旋转静态扫描：在 `24°` 起发生重叠。
- **结论**：`translation=0` 时 sweep 只看单一姿态，旋转全程不检查 → 漏检。

---

## 3. 方案比较

### 3.1 保守包围体（旋转角点 AABB 或扫掠圆盘的外接盒）

| 维度 | 评估 | 数据来源 |
|---|---|---|
| 漏检风险 | **低**。放大包围体不会漏掉真实碰撞（S2 D1） | S2 D1 `[已验证]` |
| 误报风险 | **高**。20.05× 面积膨胀；够不到障碍仍报碰（S2 C1） | S2 B/C1 `[已验证]` |
| 成本 | 低。一次 `worldBounds`（8 角点变换）或角度并集；无迭代 | S1 `BoxShape.java:16-34` `[已验证]` |
| 适用 | 宽相位筛选（broad phase），不适合作为最终碰撞判定 | 分析 `[部分验证]` |

改进方向：用扫掠圆盘半径 `R=√(L²+t²)` 做球/圆柱近似，比外接 AABB 紧得多，但仍含角区误报。本报告未实现该变体 `[暂缓]`。

### 3.2 分段姿态采样（姿态按 `slerp` 离散，每段做静态检测或固定姿态扫掠）

| 维度 | 评估 | 数据来源 |
|---|---|---|
| 漏检风险 | **中高，取决于步长**。N=100 能抓到窄通道旋转（S2 D2）；但步长 5° 会漏掉细杆扫过的薄障碍 | S2 D2 / S5 G2 `[已验证]` |
| 误报风险 | 低。每个采样姿态用精确判定，接近真值 | S5 G2 `[已验证]` |
| 成本 | 线性于采样数。本机 91000 次静态测试耗时 135 ms（指示性，非基准） | S2 E1 `[已验证]` |

**分段漏检实证（S5 G2，精确 OBB SAT）**：细杆半长 2.0、半厚 0.01，薄障碍 OBB 半边长 0.01 放在半径 2.0、角度 42.5° 处：
- 步长 5°（19 个采样，落在 40°/45°）：`hits=0` → **漏检**。
- 步长 0.25°：`everHit=true, firstAngle=42.000000°` → 检出。
- 解析覆盖半窗 `asin(0.01/1.9)=0.302°`（约 0.3°），远小于 2.5° 半步长 → 解释了为何漏。
- 推论：步长需满足 `Δθ < 2·asin(最小特征厚度 / 距旋转轴半径)` 才不漏；薄物体/大半径时采样数爆炸。

### 3.3 连续旋转碰撞算法（Minkowski 扫掠 / 保守 advancement）

| 维度 | 评估 | 数据来源 |
|---|---|---|
| 漏检风险 | 理论上可做到零（连续求根），但实现复杂 | 分析 `[未验证]` |
| 误报风险 | 理论低（精确求首次接触时刻） | 分析 `[未验证]` |
| 成本 | 高。需四元数姿态插值 + 旋转扫掠体（OBB 相对 OBB 的 15 轴随姿态非线性变化），现有 15 轴 SAT 假设轴恒定，不适用 | S1 `ContinuousCollisionDetector.java:251-287` `[已验证：前提不成立]` |
| 现状 | 仓库无此实现；本次未实现、未跑通 | `[暂缓]` |

**为何现有 swept SAT 不能直接复用**：`sweepObbObb`（`:251-287`）把 3+3+9 共 15 条轴当作**常量**构建（`:252-260`），投影半径 `ra/rb` 也按固定轴算（`:265-266`）。一旦姿态随时间变，`axes(t)` 与 `v(t)` 都是 t 的非线性函数，`tEnter/tExit` 的线性区间求交不再成立。要支持旋转，需重建为随 t 变化的分离轴或改用保守推进框架——工作量大。

---

## 4. 重点：能力边界与「明确拒绝」要求

### 4.1 当前行为：错误放行，不是拒绝 `[已验证]`（S2 A1、S3 H1、S2 D3、S3 F1）

- `sweep` 的签名无法表达旋转请求（§1.1）。
- 把旋转塞进 `start` 的误用被**静默接受**：`supported=true, reason=null`（S2 A1）。
- 由此产生的实际后果：旋转穿越窄通道、原地旋转进墙，均 `noHit` 且 `collides(ALLOW)=false`，调用方**放行**（S2 D3、S3 F1）。
- 唯一会返回 `supported=false` 的是形状对不支持，如 `BoxShape vs OBB`：`reason='BoxShape vs OBB'`（S3 H1）。此时若调用 `SweepResult.collides()` 会抛 `IllegalStateException: Unsupported sweep: BoxShape vs OBB`（`SweepResult.java:47`，S3 H1）——这是**正确**的拒绝模式，但触发条件与旋转无关。

### 4.2 上层调用方的处理 `[已验证]`（S1）

- `ProfileMotionChecker.java:81`：`if (!r.supported()) return MoveCheck.reject("unsupported sweep: " + r.reason(), checks);` —— 见到 `supported=false` 会拒绝。
- `PathValidator.java:149`：`if (!r.supported()) return r;` —— 向上传播。
- `LineOfSight.java:45`：`if (!r.supported()) throw new IllegalStateException(...)` —— 抛异常。
- **问题**：因为旋转请求根本不会产出 `supported=false`（§4.1），这三处拒绝逻辑**对旋转全部不生效**。且这些调用点都用 `Transform3D.translation(pos)`（无姿态）构造 start，连旋转信息都传不进去。

### 4.3 建议的能力边界（决策建议，非本次实现）`[部分验证 / 待 lead 决策]`

1. **明确拒绝**：给 `sweep` 增加显式起止姿态参数（或独立的 `sweepRotating` 入口）。当检测到 `start.rotation != end.rotation` 且无旋转扫掠实现时，返回 `SweepResult.unsupported("rotating sweep not supported")`，让 §4.2 的既有拒绝链路生效。**不允许**静默按固定姿态放行。
2. **可接受近似（低成本、明确标注）**：
   - 用保守包围体做**宽相位**：凡保守体相交就进入精检或直接拒绝（宁可误报，不可漏报）。
   - 精检用**分段姿态采样**，步长按 `Δθ < 2·asin(t_min / r_max)` 自适应（§3.2），并在文档中写明「近似，非连续保证」。
   - 对 `translation=0` 的纯原地旋转，至少做起止姿态以外的中间采样，不要只测起点。
3. **不可接受**：现状（旋转被吞掉、返回 `noHit`、上层放行）。这违反「不支持的情况必须明确拒绝，不能静默放行」。

**成本判断**：完整连续旋转碰撞（方案 3.3）在现有代码结构上代价高（15 轴 SAT 前提失效、无四元数插值扫掠框架），本机 3G 内存/禁 Gradle daemon 的条件下本次 `[暂缓]`。推荐先落地「明确拒绝 + 保守包围体宽相位 + 自适应分段采样」的可接受近似，并把旋转 CCD 列为后续独立工作项。

---

## 5. 逐条状态汇总

| # | 条目 | 状态 | 数据来源 |
|---|---|---|---|
| 1 | `sweep` 无起止姿态参数 | `[已验证]` | S1 `ContinuousCollisionDetector.java:33-34`；S2 A |
| 2 | 固定姿态平移支持的 6 类形状对 | `[已验证]` | S1 `CCD.java:41-64` |
| 3 | 注释声称旋转 UNSUPPORTED，但实际 UNSUPPORTED 只针对形状对 | `[已验证]` | S1 `:20-21` vs `:64`；S3 H1 |
| 4 | 旋转请求被静默接受（非拒绝） | `[已验证]` | S2 A1；S3 H1 |
| 5 | OBB 扫掠全程固定轴向、无 slerp | `[已验证]` | S1 `CCD.java:60`、`CollisionDetector.java:83-87`、`Quaternion.java:111`；S2 A2 |
| 6 | 90° 旋转 AABB 膨胀 20.05× | `[已验证]` | S2 B |
| 7 | 保守包围体误报（够不到仍报碰） | `[已验证]` | S2 C1 |
| 8 | 保守包围体不漏检（窄通道检出） | `[已验证]` | S2 D1 |
| 9 | 当前 CCD 对旋转穿窄通道漏检 | `[已验证]` | S2 D3 |
| 10 | 当前 CCD 对原地旋转漏检 | `[已验证]` | S3 F1 |
| 11 | 分段采样 N=100 可检出窄通道旋转 | `[已验证]` | S2 D2 |
| 12 | 分段采样步长 5° 漏检薄障碍 | `[已验证]` | S5 G2 |
| 13 | 上层对 `supported=false` 的拒绝链路存在 | `[已验证]` | S1 `ProfileMotionChecker.java:81`、`PathValidator.java:149`、`LineOfSight.java:45` |
| 14 | 上述拒绝链路对旋转不生效 | `[已验证]` | S2 A1 + S1 §4.2 |
| 15 | 连续旋转碰撞算法实现 | `[暂缓]` | 本次未实现，成本分析见 §3.3 |
| 16 | 精确旋转扫掠的零漏检保证 | `[未验证]` | 无实现，未测 |
| 17 | 保守体改用扫掠圆柱/球近似的紧度 | `[暂缓]` | 未实现该变体 |

---

## 6. 结论

1. `[已验证]` 当前 CCD **不支持旋转，且不会明确拒绝**：`sweep` 无起止姿态参数；把旋转塞进 `start` 被静默按固定姿态平移处理（`supported=true, reason=null`），导致旋转穿窄通道、原地旋转进墙全部 `noHit` 并被上层放行（S2 D3、S3 F1、S3 H1）。这违反「不支持必须明确拒绝」。
2. `[已验证]` 注释（`CCD.java:20-21`）声称旋转返回 UNSUPPORTED，但唯一的 `unsupported` 返回点（`:64`）只针对形状对（如 `BoxShape vs OBB`），与旋转无关；`SweepResult.collides()` 对 UNSUPPORTED 抛 `IllegalStateException`（`:47`），这是正确拒绝模式但触发条件不对。
3. `[已验证]` 保守包围体方案：细杆 90° 旋转 AABB 面积膨胀 **20.05×**（0.8→16.04），实测误报（半径 2.545>R=2.002 的障碍被判碰，181 采样确认无真碰）；但不漏检，适合做宽相位而非最终判定。
4. `[已验证]` 分段姿态采样漏检风险与步长直接相关：N=100 能抓窄通道旋转（首个 t=0.31/yaw=27.9°），但 5° 步长漏掉薄障碍（0 命中，0.25° 步长在 42° 命中）；需按 `Δθ < 2·asin(t_min/r_max)` 自适应。
5. `[暂缓]` 连续旋转碰撞（Minkowski/保守 advancement）理论最优但代价高：现有 15 轴 swept SAT 假设轴恒定，姿态变化后前提失效；本机条件下未实现。建议先落地「明确拒绝 + 保守宽相位 + 自适应分段采样」近似，并把旋转 CCD 列为后续独立工作项。
