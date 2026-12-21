# 第九阶段：动态障碍物数学模型报告

> 日期：2026-12-21。范围：**只写本文**，不改源码、不改其它文件、不推 git（本文之外未写仓库任何文件；工作区其它文件均为他人/并行任务，非本阶段产生）。
> 原则：把「当前代码里真实存在的机制」与「可安全复用的设计推断」严格分开；每条结论标**状态**并给出**数学依据 / 实验数据**。实验只在 `/tmp`，驱动**真实项目类**（`BoxShape`/`AABB`/`Transform3D`/`Quaternion`/`Vector3`），未改任何仓库类。
> 状态标记：`[已验证]` / `[部分验证]` / `[未验证]` / `[已发现问题]` / `[设计结论]` / `[未执行+原因]`。
> 环境：JDK 21.0.13.1，手机 proot（≤3G 内存，无 Gradle daemon）；复用主类 `/tmp/gp3-out`（`.class` 时间戳 22:32:26+，晚于全部相关源码，为当前版本）；`javac -proc:none -Xlint:none -J-Xmx512m` / `java -Xmx512m`。实验程序 `/tmp/gp9-model/DynamicObstacleExperiment.java`，输出 `/tmp/gp9-model/output.txt`，编译+运行退出码 0。

## 0. 数据来源

| 编号 | 来源 | 内容 |
|---|---|---|
| S1 | 源码静态阅读（本阶段指定 8 个文件） | `environment/{EnvironmentSnapshot,CollisionObject}.java`、`geometry/{Shape3D,BoxShape,AABB,TransformedShape}.java`、`math/Transform3D.java`（旁证 `math/{Vector3,Quaternion}.java`）、`dynamic/DynamicWorld.java`。 |
| S2 | `/tmp/gp9-model/DynamicObstacleExperiment.java` → `output.txt` | 真实 `BoxShape`/`AABB`/`Transform3D`/`Quaternion`/`Vector3` 驱动的恒速扫掠 AABB 保守性 + 预测误差膨胀 + 旋转反例实测。 |
| S3 | 既有文档 | `docs/MOVEMENT_MODEL.md`（真实跳跃留待 DynamicMovementModel）、`docs/COLLISION_SEMANTICS.md`（旋转姿态 CCD 为 UNSUPPORTED）、`docs/PHASE8-REUSE-IMPROVEMENT.md`（revision 非充分非必要）。 |
| S4 | 并行任务的工作区未跟踪文件（只读，非本阶段产物） | `src/main/java/io/geopath3d/dynamic/{DynamicObstacle,ConstantVelocityObstacle}.java`、`collision/{DynamicCollisionDetector,DynamicSweepResult}.java`（当前 `git status` 显示为 `??`）。仅作一致性参考，不作为本阶段已实现/已验证的结论；本阶段不修改、不编译、不担保这些文件。 |

**S1 关键事实（逐行核对）**：

- `Transform3D`（S1 `Transform3D.java:7-14,33-54`）是不可变刚体变换 `T(t) = (R(t), p(t))`：作用 `T(p)=R.rotate(p)+p_trans`；复合 `compose` 为 `(A∘B)(p)=A(B(p))`，旋转四元数构造时自动归一化（`Math.abs(len-1)>1e-6` 时 `normalize()`）。
- `Shape3D`（S1 `Shape3D.java:6-15`）是**局部空间不可变**描述：`localBounds()` 与 `worldBounds(Transform3D)` 两个查询；`default transformed(T)` 返回 `TransformedShape(this,T)`。
- `BoxShape.worldBounds`（S1 `BoxShape.java:16-35`）把 8 个局部角点经 `transform.transformPoint` 变换后取 min/max——是**精确**的旋转盒世界 AABB。
- `TransformedShape`（S1 `TransformedShape.java:6-19`）把形状与一个刚体变换捆绑，`worldBounds(extra)=shape.worldBounds(T.compose(extra))`——注意复合顺序是**先自身的 T，再 extra**。
- `AABB`（S1 `AABB.java:20-90`）不可变，`contains(AABB)` 为逐轴包含（`:48-52`），`union` 逐轴 min/max（`:66-70`），`expand(double)`/`expand(Vector3)` 要求非负、逐轴向外扩（`:82-90`），`intersects` 为闭区间相交（`:54-58`）。
- `CollisionObject`（S1 `CollisionObject.java:10-20`）是 `record(id, shape, transform, metadata)`，`worldBounds()=shape.worldBounds(transform)`——**单时刻、静态**。
- `EnvironmentSnapshot`（S1 `EnvironmentSnapshot.java:16-57`）是「revision + 碰撞对象 map + 空间索引 + 世界边界」的不可变快照，索引在构造时**一次性**由各对象 `worldBounds()` 建立，之后只读。
- `DynamicWorld`（S1 `DynamicWorld.java:17-58`）用 `AtomicReference` 原子发布不可变快照，`apply/put/remove/replaceAll` 每次 `revision+1`；读者 `current()` 拿到完整快照，飞行中的规划器持有自己的引用。**当前没有任何随时间连续演化的障碍模型**——更新只能靠外部显式 `put/apply` 离散发布。

---

## 1. 通用 DynamicObstacle 模型设计

**结论先行**：动态障碍不应新建一套碰撞系统，而应把「静态障碍」表达为时间函数 `O(t)=O₀` 的特例，统一走同一套 `shape.worldBounds(T)` 查询与同一套宽/窄相位。本节给的是**接口规格与设计结论**，不是已实现代码（S1 现状无此类型）。

### 1.1 接口与时间基准 `[设计结论]`

```
interface DynamicObstacle {
    long       id();
    Shape3D    shape();                       // 局部不可变几何（对应现有 Shape3D）
    Transform3D transformAt(double t);        // t 时刻的刚体变换 (R(t), p(t))
    AABB       boundsOver(double t0, double t1); // 预测窗内的保守扫掠 AABB（含误差膨胀）
    double     validFrom(), validTo();        // 预测有效绝对时间窗
    double     errorAt(double t);             // t 时刻保守位置误差界 >=0；NaN=未知/不可靠
}
```

- **时间基准**：`t` 用**规划器统一的绝对时间轴**（与轨迹时间同一原点，见 S3 `MOVEMENT_MODEL.md` 把时间参数化留给 DynamicMovementModel），不用「相对帧数」。所有 `t0<t1` 且必须落在 `[validFrom, validTo]` 内；窗外 `transformAt` 抛异常或调用方先查 `validFrom/validTo`，**禁止外推当真值**。
- **位置/方向/速度/加速度**：位姿 `T(t)=(R(t),p(t))`，其中 `p(t)` 为局部原点在世界的位置（S1 `Transform3D.translation`），`R(t)` 为单位四元数（S1 `Quaternion`）；速度 `v(t)=dp/dt`，加速度 `a(t)=d²p/dt²`，角速度 `ω` 描述 `R(t)` 演化。一阶/二阶运动模型分别假设 `a=0` 与 `a=常量`。
- **形状**：局部 `Shape3D` 不可变（S1 `Shape3D` 注释），动态性只体现在 `T(t)`；`shapeAt(t) = shape().transformed(transformAt(t))`（复用 S1 `TransformedShape`）。
- **预测有效窗**：`[validFrom, validTo]`；窗外预测**不可信**，调用方须转保守策略（见 §3）。
- **预测误差与不确定性**：`errorAt(t)` 给出保守位置误差标量界 `ε(t)`；`boundsOver` 必须把它膨胀进 AABB。无法给出界时返回 `NaN`，表示「未知」，调用方不得把它当 0。

### 1.2 统一碰撞：静态是特例 `[设计结论]`

- 静态障碍 = `v=0, a=0, ω=0, errorAt≡0` 的 `DynamicObstacle`，`transformAt(t)≡T₀`，`boundsOver(t0,t1)=shape.worldBounds(T₀)`。
- 因此宽相位仍可用 `AABB.intersects`（S1 `AABB.java:54-58`），窄相位仍可用现有 `CollisionDetector`/`ContinuousCollisionDetector`（S3 `COLLISION_SEMANTICS.md`）；**不引入第二套静态/动态碰撞代码**。
- 与 `DynamicWorld` 的关系：`DynamicWorld` 的离散发布是「可观测到的最新真值」；`DynamicObstacle` 的 `transformAt/boundsOver` 是在两次发布之间对未来的**预测**。规划器持有某 revision 快照（S1 `current()`），对窗内时间用预测、对窗外用保守策略；预测误差随 `t−validFrom` 增长（§3）。这与 S3 `PHASE8-REUSE-IMPROVEMENT.md` 的结论一致——revision 变化只是「可能有变」的提示，非充分非必要，几何/预测判定才是判据。

> **可读性边界**：S1 `EnvironmentSnapshot` 的空间索引在构造时按对象 `worldBounds()` 一次性建立（`:37-43`）。动态障碍若要在宽相位里正确参与，索引键必须是 `boundsOver(规划窗)` 而非某一时刻的 AABB，且每次预测窗变化需重建索引——这是落地时必须处理的接口约束（`[设计结论]`，本阶段不改源码）。

---

## 2. 运动模型研究

**结论先行**：每类只描述 `T(t)` 如何演化；`boundsOver(t0,t1)` 都是「窗内所有时刻 `shape.worldBounds(T(t))` 的 AABB 并集」的保守近似。只有当该并集能在端点/解析求出时才精确，否则需显式的保守膨胀。

记 `B(t) = shape.worldBounds(transformAt(t))`，目标 `boundsOver(t0,t1) ⊇ ⋃_{t∈[t0,t1]} B(t)`。

| 模型 | transformAt(t) | boundsOver(t0,t1) | 适用边界 | 状态 |
|---|---|---|---|---|
| **恒速（固定朝向）** | `p(t)=p₀+v(t−t₀)`，`R(t)=R₀` | `B(t0) ∪ B(t1)`，再 `expand(ε_max)` | 角速度=0、加速度=0；直线平移时角点关于 t 线性 → 窗内并集端点取到，**精确**（S2 Case A） | `[已验证]` |
| **恒加速度（固定朝向）** | `p(t)=p₀+v₀τ+½aτ²`，`τ=t−t₀`，`R=R₀` | `B(t0)∪B(t1)∪B(t*)`，`t*=−v₀/a`（各轴驻点，clamp 到窗内），再膨胀 | 二次位置；极值可能在内部 `t*`，仅取两端点**不保守** | `[设计结论]`（未实测） |
| **分段线性（折线轨迹）** | 各子区间 `[tᵢ,tᵢ₊₁]` 用恒速段；`p` 连续、`v` 在 `tᵢ` 跳变 | 各段 `boundsOver` 的并集，再膨胀 | 适合「先直走再转向」的分段；跳变点处 `v` 不连续，须把每段单独当恒速处理 | `[设计结论]` |
| **离散轨迹输入（路点+时间戳）** | 给定 `(tᵢ,pᵢ,Rᵢ)`；`t∈[tᵢ,tᵢ₊₁]` 用线性插值（姿态用 slerp） | 相邻样本间若有插值，取各采样 `B(tᵢ)` 并集 + 由采样间隔/最大速度推出的半程膨胀；纯离散点则只能保证「已观测点」，点间未知 | 数据来自观测/外部系统；`t` 严格落在采样点内才可信，间隙须膨胀 | `[部分验证]`（滑动窗口思想由 S1 `DynamicWorld` 离散发布支撑；插值膨胀未实测） |
| **有限预测窗** | 仅在 `[validFrom,validTo]` 定义 `transformAt`，窗外拒绝 | `boundsOver` 校验 `validFrom≤t0≤t1≤validTo`，否则 `unsupported` | 超出窗即视为未知，禁止外推（§3） | `[设计结论]` |
| **未知未来** | 无 `transformAt`，或 `errorAt=NaN` | 不能用 `boundsOver` 构造安全界；退化为「以当前观测 AABB 为中心、按最大可能速度×窗长膨胀」的最坏情况盒，或直接标记为不可规划 | 预测不可得时的兜底（§3）；不能把预测当真值 | `[设计结论]` |

**旋转必须单独处理** `[已验证]`（S2 Case C）：恒角速度、固定中心的盒子，`B(t0)∪B(t1)` **不保守**——0° 与 90° 时 AABB 相同（都是 `[-1,1]×[-0.5,0.5]×[-1,1]`），但 45° 时 X 半宽达 `√2≈1.414`，5001 个采样中 **4999 个落在端点并集之外**。正确做法是外包围球半径 `r=√(1²+0.5²+1²)=1.5` 的盒 `[-1.5,1.5]³`（5001/5001 全包含）。这与 S3 `COLLISION_SEMANTICS.md`「旋转姿态变化过程 UNSUPPORTED」一致：**旋转障碍要么用包围球保守盒，要么标 unsupported，不能用端点并集**。

---

## 3. 预测误差

**结论先行**：`p̂(t)=p(t)+ε(t)`，预测永远是不确定的；`boundsOver` 必须显式容纳误差，且当可靠预测不可得时**不能把预测当真实位置**。

### 3.1 误差模型分类 `[设计结论]`

| 类型 | ε(t) 形式 | 对 boundsOver 的影响 | 状态 |
|---|---|---|---|
| **固定误差界** | `‖ε(t)‖≤ε₀`（常数） | `boundsOver` 各轴 `±ε₀` | `[设计结论]` |
| **随时间增长** | `‖ε(t)‖≤ε₀ + ė·(t−validFrom)`（如速度估计误差 `δv` 导致 `‖δv‖·τ`） | `boundsOver` 用窗内最大误差 `ε₀+ė·(t1−validFrom)` 膨胀 | `[已验证]`（S2 Case B） |
| **方向相关** | 各轴误差界不同 `ε=(εx,εy,εz)` | 用 `AABB.expand(Vector3)` 逐轴膨胀（S1 `AABB.java:87-90` 要求非负） | `[设计结论]` |
| **形状膨胀** | 把误差折进几何：有效形状 = 局部盒半长 `+ε` | 等价于 AABB 膨胀；对旋转盒还需先取包围球再膨胀 | `[设计结论]` |
| **最坏情况安全界** | 未知速度上界 `v_max` → `‖ε(t)‖≤v_max·(t₁−t₀)` | 以当前观测 AABB 膨胀 `v_max·Δt`；无 `v_max` 则不可给安全界 | `[设计结论]` |

### 3.2 保守策略（不可把预测当真值）`[设计结论]`

1. **误差随窗增长必须膨胀**：S2 Case B 中真实速度 `v`、预测速度 `v̂=v+δv`（`δv=(0.6,0,0.3)`，`‖δv‖·T=3.354102`）。未膨胀的预测扫掠盒在 5001 个采样中 **漏掉 2143 个**真实盒（直到 t=5.0 仍漏）；用 `‖δv‖·T` 膨胀后 **0/5001 漏**。`[已验证]`
2. **窗外即未知**：`t>validTo` 或 `errorAt=NaN` 时，禁止 `transformAt` 外推；调用方须转 §2「未知未来」的最坏情况盒或拒绝规划。
3. **膨胀要覆盖整个窗**：误差取窗内最大值（`ε(t1)` 对随时间增长模型），不是起点值。
4. **与 revision 的关系**：`DynamicWorld` 每次发布新快照（S1 `:40-44`），预测相对于旧真值的误差随 `t−validFrom` 增长；新 revision 到达时应重置 `validFrom` 并重新校准，不累积旧误差（呼应 S3 revision 非充分非必要）。

---

## 4. `/tmp` 实验验证：恒速扫掠 AABB 保守性

**实验设置**（S2）：驱动真实 `BoxShape(AABB.of(-1,-0.5,-2,1,0.5,2))`、`Transform3D`、`Quaternion.fromAxisAngle(Y,30°)`、`Vector3`。恒速障碍 `p₀=(0,0,0)`、`v=(1.5,0.2,-0.7)`，预测窗 `T=5s`，`N=5001` 个采样点。扫掠盒用两端点 AABB 并集（S1 `AABB.union`）。程序 `/tmp/gp9-model/DynamicObstacleExperiment.java`，输出 `/tmp/gp9-model/output.txt`，退出码 0。

| 检查 | 结果 | 状态 |
|---|---|---|
| 恒速+固定朝向：`boundsOver(0,5)` 是否包含全部 5001 个采样时刻的真实 AABB | `all 5001 sampled true AABBs contained = true` | `[已验证]` 保守成立 |
| 端点并集是否等于采样并集（紧性） | `sweptVol = 178.906388 = sampleUnionVol`，`tight = true` | `[已验证]` 恒速直线平移下**精确** |
| 随时间增长误差未膨胀是否漏检 | `raw predicted swept misses = 2143/5001`（`lastMissT=5.0`） | `[已验证]` 不膨胀不安全 |
| 用 `‖δv‖·T=3.354102` 膨胀后是否漏检 | `inflated swept misses = 0/5001`，`maxObservedErr=3.354102` | `[已验证]` 膨胀后保守 |
| 旋转障碍端点并集是否保守（反例） | `naive misses = 4999/5001`，`firstMissT=0.0010`，`maxXhalf=1.414214` | `[已验证]` 端点并集**不保守** |
| 旋转障碍用包围球盒 `[-1.5,1.5]³` 是否保守 | `sphere-conservative misses = 0/5001` | `[已验证]` 包围球盒保守 |

**数学依据**：恒速固定朝向时，盒的 8 个角点 `cᵢ(t)=p₀+v·t+R·cᵢ_local` 对每个世界轴都是 `t` 的线性函数；线性函数在闭区间 `[t0,t1]` 上的极值必在端点取到，故 `⋃B(t)=B(t0)∪B(t1)`，`boundsOver` 精确（S2 Case A 的体积相等证实）。旋转时角点含 `R(t)` 项，非 `t` 的线性函数，端点并集失效（S2 Case C），须用包围球 `r=‖半长向量‖` 给出保守界。

---

## 5. 未执行 / 未验证项及原因

| 项目 | 状态 | 原因 |
|---|---|---|
| 恒加速度 / 分段线性 / 离散插值的 `boundsOver` 实测 | `[未执行+原因]` | §2 给出数学表达与适用边界（`[设计结论]`），本阶段只写报告，未为每类写独立实验程序；恒速一类已按任务书要求实测（§4）。 |
| 方向相关误差 `AABB.expand(Vector3)` 专项实测 | `[未执行+原因]` | 基于 S1 `AABB.java:87-90` 语义给设计结论，未单独构造非均匀误差向量实验。 |
| 把 `DynamicObstacle` 接入 `EnvironmentSnapshot` 空间索引并端到端规划验证 | `[未执行+原因]` | 当前 S1 索引按单时刻 `worldBounds()` 构造（`:37-43`），接入需改源码，本阶段禁止。 |
| S4 并行任务的 `DynamicCollisionDetector` 等文件的编译与正确性验证 | `[未执行+原因]` | 这些文件是他人并行产物（当前 `git status` 为 `??`），本阶段不编译、不担保；本报告结论仅基于指定 8 个源文件与 `/tmp` 实验。 |
| 任务书原文逐字核对 | `[未执行+原因]` | 仓库内无任务书全文；5 条要求按父代理下发定义落点，若与原文有出入以原文为准。 |

> 所有结论均可由 S1 源码、S2 `/tmp/gp9-model/output.txt` 与 S3 既有文档复核；未执行项已明确标注，未虚构任何实测结果。
