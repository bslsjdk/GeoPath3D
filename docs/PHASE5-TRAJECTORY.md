# 第五阶段：路径到运动轨迹衔接设计报告

本报告讨论**几何路径（`Path`）如何转成可执行运动轨迹**，并区分两件长期被混为一谈的事：
几何长度（`Path.totalLength()`）与运动时间（本仓库**没有**任何时间/速度/帧字段）。
报告为**设计 + `/tmp` 实验**，本阶段**未改任何源码、未改其它文件、未推 git**。

状态标记：`[已验证]` / `[部分验证]` / `[未验证]` / `[已发现问题]` / `[设计结论]` / `[未执行+原因]`。
每条结论后标注数据来源。运行日期：2026-12-21；JDK 21.0.13.1；手机 proot（≤3G 内存，无 Gradle daemon）。

---

## 0. 运行环境与数据来源

**环境**：全程 `javac -proc:none -Xlint:none -J-Xmx512m` 编译、`java -Xmx512m` 运行；复用已编译主类 `/tmp/gp3-out`（class 时间戳 21:14 晚于源码 21:01，为当前版本），**未启动 Gradle daemon**。临时 Java 程序写在 `/tmp/gp5/`，编译产物在 `/tmp/gp5/out/`，**未写仓库任何文件**。

**数据来源编号**：

| 编号 | 来源 | 内容 |
|---|---|---|
| S1 | 源码静态阅读（本阶段指定 8 个文件） | `Path.java`、`PathSegment.java`、`GridSearchPlanner.java`、`PathResult.java`、`MovementProfile.java`、`MotionPrimitive.java`、`PathValidator.java`、`PathOptimizer.java` |
| S2 | `/tmp/gp5/TrajExperiment.java` → `/tmp/gp5/exp-output.txt` | 长度/时间/可行性/CCD/地面支撑/平滑安全实测，48 行输出 |
| S3 | `/tmp/gp5/SameEndpointCounterExample.java` → `/tmp/gp5/counter-output.txt` | 同端点「几何最短但时间更长」反例 |
| S4 | `/tmp/gp5/OptFallbackProbe.java` → `/tmp/gp5/opt-output.txt` | `PathOptimizer` 重验+回退守卫实测 |
| S5 | `docs/PHASE2-ALGORITHMS.md`、`docs/PHASE3-CONTINUOUS.md`、`docs/PHASE4-MOTION.md`、`docs/MOVEMENT_MODEL.md` | 既有算法/连续碰撞/运动状态结论 |

**关键事实（S1）**：

- `Path` 只存 `waypoints / segments / totalLength / movementProfile / environmentRevision / validationStatus / failures`。`totalLength` 是构造时对所有 `segments.length()` 求和，**纯几何，与弧度/时间无关**。
- `PathSegment` = `(start, end, type, primitive, cost)`；`PathSegment.translate()` 生成 `MotionType.TRANSLATE` 段，`cost = start.distance(end)`（仍是长度）。
- `MotionPrimitive` = `(start, end, type, trajectorySegments, cost, metadata)`；第一版只有**固定朝向直线平移**，`trajectorySegments` 缺省为单条 `LineSegment3D(start,end)`，`metadata` 缺省为空 Map。
- `MovementProfile` 只描述**静态能力**：形状、`maxHorizontalStep`、`maxUpStep/maxDownStep`、`requiresGroundSupport`、`maxSlopeRadians`、`safetyClearance`、`groundSupportProbe`、`jumpApproximationAllowed`。**没有速度、加速度、重力、时间字段**。
- `GridSearchPlanner` 用欧氏长度作边权（`g += mc.cost()`，即 `moveCheck.allow(delta.length())`），启发式 `h` 为欧氏距离；对结果做一次整体 `PathValidator.validate` 才返回 SUCCESS。
- `PathValidator.validate` 逐段分块（chunk）+ CCD 扫掠 + 地面支撑检查，任一段失败即 INVALID。
- `PathOptimizer.optimize` 生成候选后**必过** `validator.validate`，失败即 `return path`（回退原路径）。

---

## 1. 几何路径 → 可执行轨迹的转换分析

逐项给出「现状 + 状态 + 数据来源」。

### 1.1 拐角转向 `[部分验证]`（S1 + S2 §(a)）

- 几何路径在 waypoint 处**方向突变**：`Path.of` 只把相邻点连成两段直线，拐角处没有圆弧/速度过渡。实测 `(0,0,0)→(4,0,4)→(8,0,0)`：转折角 = **90.00°**，经拐点长度 **11.313708**，而直接弦长 **8.0**（差 3.313708）；两段 primitive 均为 `TRANSLATE`、`trajectorySegments=1`、`metadata={}`。
- 结论：拐角在几何层是**两段直线 + 一个折点**，不是可执行的速度连续转向。真实执行需要在拐点插入减速/转向/再加速（属于轨迹层，仓库无此能力）。`[设计结论]`：转向量化可用内部 waypoint 方向夹角（S2 `internalTurns`），但角度—时间关系只是假设（见 §2.2）。
- 数据来源：S2 `(a)` 输出；S1 `Path.of`、`PathSegment.translate`。

### 1.2 斜面速度方向 `[部分验证]`（S1 + S2 §(b)）

- 斜段 `(0,0,0)→(4,3,0)`：水平 4.0、上升 3.0、坡角 **36.87°**、段长 5.0；紧接平段 `(4,3,0)→(8,3,0)` 坡角 0°。
- `MovementProfile.allowsTranslation` 用 `atan2(|vertical|, horizontal)` 与 `maxSlopeRadians` 比较；实测 `limited profile(step≤1, up≤0.5, slope≤45°)`：`(1,1,0)` → **false**（45° 恰在边界但垂直 1 > 0.5 被拒），`(1,0.4,0)` → **true**。
- 结论：几何层只保证**方向**（delta 向量）合法；「速度方向」不是字段，执行时坡面上的速度矢量需由轨迹层按 delta 分解。仓库无速度矢量概念。`[已验证]`（约束判定）+ `[设计结论]`（速度方向映射）。数据来源：S2 `(b)`、PART 3 allowsTranslation；S1 `MovementProfile.java:75-85`。

### 1.3 地面/空中转换 `[部分验证]`（S1 + S2 §(c) + S5）

- 地面约束 profile（`maxUpStep=maxDownStep=0`、`requiresGroundSupport=true`）实测：
  - 地面路径 `(0,0,0)→(3,0,0)`（地面顶面 y=-0.01，agent 脚 y=0）：`valid=true failures=[]`。
  - 抬升路径 `(0,0,0)→(3,5,0)`：`valid=false`，失败 = `segment 0 violates movement constraints` + `lacks ground support on 66.67% of chunks`。
- 结论：几何层用 `SupportModel` 按 chunk 采样做**瞬时几何支撑**（`unsupportedFraction`），`jumpApproximationAllowed` 仅做几何近似，**不是真实抛物线**；第三阶段已证「布尔支撑 ≠ 运动状态」，第四阶段原型补了 GROUNDED/AIRBORNE 状态机，但那是**独立原型**，未接入 `Path`/`PathValidator`。`[已验证]`（几何支撑判定）+ `[未验证]`（时间演化的地面/空中状态机接入）。数据来源：S2 `(c)`；S1 `SupportModel.java`、`PathValidator.java:105-110`；S5 `PHASE4-MOTION.md`、`MOVEMENT_MODEL.md`。

### 1.4 节点间连续性 `[已验证]`（S1 + S2 §(d)）

- `Path.of` 由 waypoint 列表派生 segments，天然 `end_i == start_{i+1}`；`Path.fromSegments` 由 segment 端点派生 waypoints（`pts.add(segments.get(0).start())` 后逐个 add end）。实测两段 `fromSegments`：`segments=2 continuous=true`。
- 结论：几何层**位置连续**成立；但**速度连续**（C¹）不成立——折点处方向突变（见 1.1），仓库无切线/曲率概念。`[已验证]`（位置连续）+ `[设计结论]`（速度连续缺失）。数据来源：S2 `(d)`；S1 `Path.java:43-58`。

### 1.5 运动体积 vs 路径空间 `[已验证]`（S1 + S2 §(e)）

- 参考点折线长度 4.0；agent 碰撞形状 `Box[-0.3,0,-0.3 .. 0.3,1.8,0.3]` 从 `x=0` 扫到 `x=4` 的并集 AABB = `[-0.3,0,-0.3] → [4.3,1.8,0.3]`。即**运动体积远大于参考点路径**。
- `PathValidator` 用 `collisionShape()`（含 `safetyClearance` 膨胀）扫掠，因此安全判定基于**运动体积**而非点路径。`[已验证]`。数据来源：S2 `(e)`；S1 `PathValidator.java:143-153`、`MovementProfile.java:39,48-56`。

### 1.6 平滑后是否仍安全 `[已验证]`（S1 + S2 §(f) + S4）

- 绕障原路径 `(0,0,6)→(6,0,6)→(6,0,0)`：`valid=true`；平滑捷径 `(0,0,6)→(6,0,0)`：`valid=false failures=[segment 0 collides (t=0.45)]`。
- `PathOptimizer.optimize` 的候选**必过** `validator.validate` 才返回，失败回退原路径（S4 实测：checker 认可的捷径若被 validator 因 revision 拒绝，输出 `out==stale=true`）。`[已验证]`。数据来源：S2 `(f)`；S4；S1 `PathOptimizer.java:44-54`。

---

## 2. `/tmp` 实验：长度、时间、可行性、CCD

### 2.1 几何路径长度 `[已验证]`（S2）

来源：`Path.totalLength()` 实际打印。

| 路径 | waypoints | 长度 |
|---|---|---:|
| A 直线 | `(0,0,0)→(10,0,0)` | 10.000000 |
| B 绕行 | `(0,0,0)→(5,0,-4)→(10,0,0)` | 12.806248 |
| C 陡升 | `(0,0,0)→(3,6,0)` | 6.708204（=√(9+36)） |
| D 平路 | `(0,0,0)→(10,0,0)` | 10.000000 |

结论：长度是纯欧氏求和，可由解析值核对（C=√45=6.708204）。`[已验证]`。数据来源：S2 PART 1。

### 2.2 预计运动时间（基于假设） `[部分验证：模型是假设，数值是实算]`（S2 + S3）

**重要**：`MovementProfile` 无速度/跨度时间字段，所以时间**必须显式假设**。采用两套假设，均注明：

- **假设 A（S2，速度/跨度假设）**：水平速度 `vh=1.0 m/s`、垂直速度 `vy=0.5 m/s`；每段 `t=max(horizontal/vh, |vertical|/vy)`；每个内部转向罚 `0.2 s`。
  - A：`10.000000 s`；B：`13.006248 s`（长度更长、时间也更长，非反例）。
  - C（陡升 6m）：`12.000000 s`；D（平路）：`10.000000 s`。
  - 结果：`C 长度 6.708204 < D 的 10.0，但 C 时间 12.0 > D 的 10.0` → **反例成立**；对 `turnPenalty∈{0,0.2,1,5}` 均成立（陡升 Dominance 来自垂直慢速，与转向罚无关）。
- **假设 B（S3，同端点转向惩罚假设）**：`t = length/v + K·Σθ²`，`v=1.0 m/s`，`K=2.0 s/rad²`（理由：急弯需近停+再加速，二次项惩罚急弯远重于多个缓弯）。两条路径**端点完全相同** `S=(0,0,0)→G=(10,0,10)`：
  - P1（尖角经 `(10,0,0)`，2 个 90° 拐）：长度 **20.000000**，`Σθ²=2.4674`，时间 **24.934802 s**。
  - P2（8 段平滑弧）：长度 **22.803884**，`Σθ²=0.9911`，时间 **24.786042 s**。
  - 结果：`P1 几何更短（20.0 < 22.8039）但时间更长（24.9348 > 24.7860）` → **同端点反例成立**。
  - 敏感性：`K∈{0,0.5,1}` 时交叉不成立，`K≥2` 成立。说明**结论依赖转向惩罚假设**，不是无条件真理。

结论：两套独立假设都构造出「几何最短但运动时间更长」的例子，证明**几何长度 ≠ 运动时间**；但时间值的大小是**假设驱动的**，仓库本身不含时间模型。`[部分验证]`（反例逻辑已验证，绝对时间依赖假设）。数据来源：S2 PART 1、S3。

### 2.3 运动可行性 `[已验证]`（S2 PART 3）

- `profile.allowsTranslation((1,0,0))=true`；`(1,1,0)` 在无限坡度 profile 下 `true`（45°）。
- `limited profile(step≤1, up≤0.5, slope≤45°)`：`(1,1,0)=false`、`(1,0.4,0)=true`。
- `PathValidator` 对抬升路径给出 `violates movement constraints` + `lacks ground support`。
- 结论：可行性由 `MovementProfile` 的**静态跨度/坡度/支撑**约束判定，属于几何可行性，不含动力学可行性（加速度/摩擦/空中操控，S5 阶段 4 已暂缓）。`[已验证]`。数据来源：S2 PART 3；S1 `MovementProfile.java:75-85`。

### 2.4 CCD 验证结果 `[已验证]`（S2 PART 3）

| 用例 | 结果 | 失败信息 |
|---|---|---|
| 穿墙 `(0,0,0)→(10,0,0)`（墙 x[4,6]） | `valid=false` | `segment 0 collides (t=0.37)` |
| 净空车道 `(0,0,6)→(10,0,6)` | `valid=true` | — |
| 切角 `(2,0,6)→(6,0,2)`（角块 x[4,10],z[4,10]，端点均自由） | `valid=false` | `segment 0 collides (t=0.425)` |
| revision 守卫（path rev=99 vs world rev=1） | `valid=false` | `path environmentRevision 99 != snapshot 1`；`ignoreRevision=true` 时 `valid=true` |
| 接触策略 `TOUCHING_IS_COLLISION` 擦边 | `valid=false` | `segment 0 collides (t=0.37)` |

- 结论：CCD 逐段扫掠能拦下穿墙/切角；revision 守卫与接触策略按源码语义生效。与第三阶段 `t=0.37/0.425` 数值一致。`[已验证]`。数据来源：S2 PART 3；S5 `PHASE3-CONTINUOUS.md` §4。
- **已知限制（继承第三阶段）** `[已发现问题]`：球体在默认 `ALLOW_TOUCHING` 下 `tPen=NaN` 漏检穿透；本报告实验用盒体 agent，未触及该缺陷，但**任何球体轨迹方案必须在设计上排除该漏检**。数据来源：S5 `PHASE3-CONTINUOUS.md` §5.3。

---

## 3. 「几何搜索 + 轨迹生成两层」是否合理

**问题**：当前搜索器（`GridSearchPlanner`）按几何长度搜索，不适合直接考虑运动时间；是否应保留两层，还是改成时间感知的 A*？

### 3.1 支持两层的理由 `[设计结论]`（S1 + S2 + S5）

1. **接口层就没有时间量**：边权 `mc.cost()=delta.length()`、`h=欧氏距离`、启发式一致性证明依赖欧氏长度（S1、`PHASE2-ALGORITHMS.md` §4）。要时间感知，必须先引入速度/转向模型，而 `MovementProfile` 无此字段（S1、S2 §2.2）。
2. **反例证明两者不同目标**：§2.2 两套假设都得到「几何最短 ≠ 时间最短」。若把时间塞进 A* 边权，最优性证明的「欧氏一致启发式」不再适用，等于推翻第二阶段已验证的最优性保证（S5 `PHASE2-ALGORITHMS.md` §4）。
3. **职责分离已存在**：`PathValidator` 独立于 planner/optimizer（S1 注释明确），`PathOptimizer` 负责几何改进且必回退。再加一层轨迹生成（时间参数化）不破坏现有不变量。
4. **成本/可测性**：几何搜索可解析核对（√34、√45，S2），时间模型是假设驱动的；把假设耦合进搜索会让「最优」变成相对某个未验证假设的最优。

### 3.2 反例与两层方案的代价 `[设计结论]`（S2 + S3）

- **反例（说明几何搜索会选错路径）**：§2.2 中 P1 被几何搜索选为最短，但按假设 B 时间更长。若上层目标含时间，纯几何搜索**确实会选到更慢的路径**——这是保留两层、并在轨迹层做时间评估的**直接动机**。
- **两层方案的代价**：
  1. 几何最短路径可能不是时间最优，需在轨迹层重新评估/二次规划（可能推翻原搜索结果）。
  2. 轨迹层若改路径，必须回到 `PathValidator` 重验（§4），可能触发二次搜索。
  3. 时间模型是假设，两层间需要契约（速度/转向参数也必须进入 `MovementProfile` 或新配置），否则轨迹层无法独立决策。
- **反例（说明不该盲目改 A*）**：若把时间当边权，同一路径的时间依赖**转向历史**（进入方向），状态从「位置」扩成「位置+入射方向」，A* 状态空间 ×方向数；找到的「时间最优」只对某个速度假设成立（S3 `K` 敏感性显示 `K<1` 时反例消失），假设错则结果错。

### 3.3 是否改 A* 及代价分析 `[设计结论]`（S1 + S2 + S3）

- **结论**：**倾向保留两层**；当前不改 `GridSearchPlanner`。但这是**条件性设计判断**，不是已验证事实——若上层明确以时间为首要目标且能给出可信速度模型，则应改。
- **若改时间感知 A* 的代价**：
  1. **状态扩张**：节点从格点 `(x,y,z)` 变为 `(x,y,z,incomingDir)`，26 邻居 × 方向离散数；内存/时间显著上升（本机 ≤3G，禁止 daemon，S0 环境约束）。
  2. **启发式失效**：欧氏 `h` 不再是时间下界（速度有限、转向罚非线性），一致性/最优停止（S1 `GridSearchPlanner.h`、S5 `PHASE2-ALGORITHMS.md` §4.1）需重证；否则会像 octile 那样早期停止返回劣路（S1 注释已记录 4/120 案例）。
  3. **模型耦合**：需把速度/转向参数写入 `MovementProfile`（新字段）或新配置，破坏「profile 只管静态能力」的边界（S1、`PHASE4-MOTION.md` §1）。
  4. **验证重做**：时间最优性无可解析核对（对比几何 √34），且依赖假设，回归测试难写。
- **数据来源**：S1 源码、S2/S3 反例、S5 既有阶段结论。**未执行**真实的时间感知 A* 实现与基准（原因见 §6）。

---

## 4. 轨迹生成的安全护栏

**强制规则（设计）** `[设计结论]`（S1 + S2 §(f) + S4）：

1. **任何平滑/插值输出必须经 `PathValidator` 重验**。`PathOptimizer.optimize` 已实现此模式：候选 → `validator.validate(candidate)` → 失败 `return path`（S1 `PathOptimizer.java:44-54`）。
2. **失败回退**：重验失败必须回退到**已验证的原路径**（`validationStatus=VALID`），不得输出未验证候选。S4 实测：validator 因 revision 拒绝候选时，输出 `out==stale`，仍是原对象。
3. **checker 不是 validator**：`PathOptimizer` 的 `mergeVisibleSegments`/`removeRedundantNodes` 用 `MotionChecker.check()` 做局部判定，但最终安全由独立 `PathValidator` 兜底；checker 忽略 revision，validator 检查 revision（S4 case2）。轨迹层不能只靠 checker。
4. **revision 一致性**：轨迹生成后必须以当前 `environmentRevision` 重建 Path（`withEnvironmentRevision`），否则 validator 因版本不符拒绝（S2 PART 3 revision 守卫）。
5. **接触策略**：默认 `ALLOW_TOUCHING` 对球体有漏检（S5 §5.3），轨迹层若用球形 agent 须显式 `TOUCHING_IS_COLLISION` 或修复该缺陷后再用。
6. **支撑连续性**：地面路径平滑后必须重新检查 `unsupportedFraction`（S1 `PathValidator.java:105-110`），不能假设几何段细分后仍连续支撑。
7. **未验证状态不可交付**：`Path.ValidationStatus.UNVALIDATED/INVALID` 的路径不得作为可执行轨迹（S1 `Path.java:11-15`、`PathResult.java:7-10` 明确 `partialPath` 不可当已验证路径）。
8. **转角/速度连续性不替代安全**：轨迹层插入的减速/转向/圆弧若改变几何，必须把新几何**回写为 Path 的 waypoints/segments** 再整体重验，而不是只在轨迹层记录速度曲线（否则 CCD 扫掠的是旧几何）。

数据来源：S1 `PathOptimizer.java`、`PathValidator.java`、`Path.java`、`PathResult.java`；S2 `(f)`；S4；S5 阶段 3 缺陷。状态：`[设计结论]` + 回退守卫 `[已验证]`。

---

## 5. 本阶段范围声明

- 本阶段**未改源码、未改其它文件、未推 git**（S0 `git status` 中出现的 `SupportModel.java` 修改与 `motion/`、`support/`、`MotionStateTest.java` 等新增，均为其它协作者并行改动，非本阶段所为）。
- 报告只写 `docs/PHASE5-TRAJECTORY.md` 一个文件。
- 全部数值来自 `/tmp/gp5/` 三个程序的实际打印输出，输出已存 `/tmp/gp5/exp-output.txt`、`/tmp/gp5/opt-output.txt`、`/tmp/gp5/counter-output.txt`；未估算、未编造。

---

## 6. 未执行 / 未验证项及原因

| 项目 | 状态 | 原因 |
|---|---|---|
| 时间感知 A* 的实现与基准（状态扩张、时间启发式） | `[未执行+原因]` | 本阶段只做设计与分析，不改源码；且 `MovementProfile` 无速度字段，需先定义模型。本机 ≤3G、禁 daemon，不宜跑大搜索基准。 |
| 真实轨迹（速度曲线/圆弧/减速）生成与执行 | `[未验证]` | 仓库无时间/速度/加速度模型，只有固定朝向直线平移的 `MotionPrimitive`；无法生成真实时间参数化轨迹。 |
| 球体漏检缺陷的修复与回归 | `[未执行+原因]` | 属阶段 3 已记录缺陷，本阶段不改源码；设计上已在 §4.5 列为护栏。 |
| 转向过程连续碰撞（旋转扫掠） | `[未验证]` | `CCD.sweep` 无起止姿态参数，阶段 3 已明确未执行（S5 `PHASE3-CONTINUOUS.md` §7）。 |
| 时间模型绝对值的物理正确性 | `[未验证]` | 时间来自显式假设（§2.2 假设 A/B），仓库无真值来源；只用于证明「几何≠时间」，不声称物理精确。 |
| 其它协作者并行的 motion/support 改动 | `[未验证]` | 与本阶段任务无关，未纳入本报告验证范围。 |

---

## 附：复现命令

```bash
cd /root/workspace/GeoPath3D
# 若 /tmp/gp3-out 被清掉：
find src/main/java -name '*.java' > /tmp/s.txt && javac -proc:none -Xlint:none -d /tmp/gp3-out @/tmp/s.txt
# 编译实验（程序均在 /tmp，不写仓库）
mkdir -p /tmp/gp5/out
javac -proc:none -Xlint:none -J-Xmx512m -cp /tmp/gp3-out -d /tmp/gp5/out /tmp/gp5/TrajCommon.java
javac -proc:none -Xlint:none -J-Xmx512m -cp /tmp/gp3-out:/tmp/gp5/out -d /tmp/gp5/out /tmp/gp5/TrajExperiment.java
javac -proc:none -Xlint:none -J-Xmx512m -cp /tmp/gp3-out:/tmp/gp5/out -d /tmp/gp5/out /tmp/gp5/SameEndpointCounterExample.java
javac -proc:none -Xlint:none -J-Xmx512m -cp /tmp/gp3-out:/tmp/gp5/out -d /tmp/gp5/out /tmp/gp5/OptFallbackProbe.java
java -Xmx512m -cp /tmp/gp3-out:/tmp/gp5/out TrajExperiment
java -Xmx512m -cp /tmp/gp3-out:/tmp/gp5/out SameEndpointCounterExample
java -Xmx512m -cp /tmp/gp3-out:/tmp/gp5/out OptFallbackProbe
```
