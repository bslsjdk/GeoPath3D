# 第七阶段：状态压缩与自适应离散化

> 日期：2026-12-21。范围：**只写本文**，不改源码、不改其它项目文件、不推 git。
> 原则：把「当前代码里真实存在的事实」「`/tmp` 实测数据」「理论推导/设计建议」严格分开；每条结论标**状态**并给出**数据来源**。实验程序与输出全在 `/tmp/gp7-disc/`，驱动真实项目类（改造副本仅改朝向数量，碰撞/校验/代价语义不变）。
> 状态标记：`[已验证:源码]` / `[已验证:实测]` / `[已验证:算术]` / `[设计结论]` / `[未执行+原因]`。
> 环境：JDK 21.0.13.1（OpenJDK 64-Bit Server VM，mixed mode, sharing），手机 proot（≤3G 内存，无 Gradle daemon）；全程 `javac -proc:none -Xlint:none -J-Xmx512m` / `java -Xmx512m~1g`，复用已编译主类 `/tmp/gp3-out`（`TimeAwarePlanner.class` 时间戳 21:50 晚于源码 21:42，为当前版本）。
> 数据来源缩写见下表；文中形如 `(S2, N=8, wallGap)` 表示来自 S2 的某条实测行。

## 数据来源

| 缩写 | 含义与内容 |
|---|---|
| S1 | 源码静态阅读（本阶段指定 5 个文件）：`trajectory/{TimeAwarePlanner,VelocityProfile}.java`、`planning/{GridSearchPlanner,GridSpec}.java`、`movement/MovementProfile.java`；旁证 `trajectory/{TrajectoryGenerator,Trajectory,TrajectoryPoint}.java`、`validation/{PathValidator,ProfileMotionChecker}.java`、`environment/{CollisionWorld,EnvironmentSnapshot,CollisionObject}.java`。 |
| S2 | `/tmp/gp7-disc/src/gp7/TimeAwarePlannerN.java` + `HeadingExperiment.java` → `/tmp/gp7-disc/heading-output.txt`。`TimeAwarePlannerN` 是 `TimeAwarePlanner` 的 `/tmp` 改造副本：`HEADINGS=8` 改为可配 `N∈{4,8,16,32}`，`dx/dz` 改为 `round(cos/sin)`，**其余碰撞 CCD、转向罚、代价、启发式、最优停止、PathValidator 复核全部沿用真实类**。24 个场景（12 空旷 + 2 墙缝 + 2 窄通道 + 8 随机障碍）每场景跑 4 种 N。 |
| S3 | `/tmp/gp7-disc/src/gp7/DuplicateEdgeProbe.java` → `/tmp/gp7-disc/dup-output.txt`。量化「朝向数 > 8 时方向向量在格点上的别名/重复」。 |
| S4 | `/tmp/gp7-disc/src/gp7/VelocityProbe.java` → `/tmp/gp7-disc/velocity-output.txt`。驱动真实 `VelocityProfile` / `TrajectoryGenerator` / `PathValidator` / `MovementProfile`，核对速度语义、d_stop 数值、垂直步合法性。 |
| S5 | `/tmp/gp7-disc/src/gp7/MemoryExperiment.java` → `/tmp/gp7-disc/memory-output.txt`。用 `ThreadMXBean.getThreadAllocatedBytes()` 实测 JVM 每对象/每节点分配字节；理论布局按 JDK 21 + 压缩指针推算。 |
| S6 | 已有文档 `docs/PHASE6-STATE-SPACE.md`（第六阶段状态空间模型）、`docs/PHASE3-DATASSTRUCTURES.md`、`docs/PHASE5-TRAJECTORY.md`。 |

**S1 关键事实（逐行核对）**：

- `TimeAwarePlanner` 头部注释声明「PHASE 6 prototype，NOT a replacement for geometric A*」（S1 `TimeAwarePlanner.java:16-17`）。状态 = `(grid cell, 离散朝向 0..7)`，边权 `c = dist/vmax + turnWeight·|Δθ|/maxTurnRate`（`:19-20`）。
- `HEADINGS = 8` **硬编码**（S1 `TimeAwarePlanner.java:28`）；`dx[]={1,1,0,-1,-1,-1,0,1}`、`dz[]={0,1,1,1,0,-1,-1,-1}` 是 8 邻域格子偏移（`:83-84`）；扩展循环 `for dir=0..HEADINGS-1`（`:105`）。朝向角 `h = key.h()·2π/HEADINGS`（`:96`）。
- 搜索状态键 `Key(ix,iy,iz,h)` 是 `record`（`:55`），`Map<Key,State>` 用 `HashMap`，`PriorityQueue<Entry>` 用 `Entry(Key f seq)`（`:56-65,74-75`）。`State` 是 `{g, parent, closed}` 对象。
- 启发式 `h = dist/vmax`，**旋转罚非负、实际速度不超过 vmax**，故可采纳；最优停止 `open.peek().f >= bestGoalTime - 1e-12`（`:87-90,137`）。
- 每条边都经 `ProfileMotionChecker.check`（CCD，`:69-70,108`），最终路径经 `PathValidator.validate(raw,true)` 复核（`:131-134`）；失败从不返回成功。
- `VelocityProfile`：`maxSpeed=5, maxAccel=8, maxDecel=10, maxTurnRate=π, turnWeight=1`（S1 `VelocityProfile.java:24`）；**没有离散速度档位字段，速度是标量上限 vmax**（`:8-31`）。
- `GridSearchPlanner.Node.key()` 只用 cell 三维坐标（虚拟节点用 pos 字符串），**没有速度/朝向维度**；节点是 `{pos, cell[], g, parent, closed, virtual, seq}` 对象，边权用 `mc.cost()`（欧氏长度），启发式欧氏（S1 `GridSearchPlanner.java:42-56,53-55,124-131,337-345`）。
- `GridSpec` 规则网格 `(origin, resolutionX/Y/Z, bounds)`；`toWorld/toCell` 用 `Math.round`，`toCell` 每次 `new int[]`（S1 `GridSpec.java:7-46`）。
- `MovementProfile` 描述静态能力（形状、单步水平/上下限、坡度、间隙、探针），**无速度、重力、时间、加速度**；`allowsTranslation` 对单步 delta 做水平/垂直/坡度约束（S1 `MovementProfile.java:15-85`）。默认 `maxHorizontalStep=1, maxUpStep=0, maxDownStep=0`（`:90-92`）。
- `TrajectoryGenerator` 逐 waypoint 取速度 `v=vmax`（转向时限速到 `max(vmax·0.3, len·turnRate/dθ)`），**速度是路径参数化派生量，不是搜索状态**；生成失败回退到 30% 速度的原路径（S1 `TrajectoryGenerator.java:39-87`）。

---

## 1. 朝向离散化比较 N_θ ∈ {4,8,16,32}

**状态：实测 `[已验证:实测]`（S2，24 场景）+ 别名分析 `[已验证:实测]`（S3）+ 结论 `[设计结论]`。**

### 1.1 实测汇总（S2，`heading-output.txt`）

24 场景 = 12 空旷 + 2 墙缝 + 2 窄通道 + 8 随机障碍（随机种子 1–8）；扩展预算 20000。`turnWeight=0`（纯时间最优），`vmax=5`。

| N_θ | 成功/总数 | 成功率 | 路径时间 mean/P50/P95 (s) | 搜索状态数 mean/P50/P95 | 扩展节点 mean/P50/P95 | 转向次数 mean/P95 | 平均边长碰撞失败率 |
|---:|---:|---:|---|---|---|---|---|
| 4  | 22/24 | 91.7% | 4.51 / 4.10 / 7.41 | 292 / 5 / 1077 | 247 / 1 / 945 | 0.45 / 2 | 3.36% |
| 8  | 22/24 | 91.7% | 4.20 / 4.10 / 6.26 | 322 / 9 / 1349 | 207 / 1 / 954 | 2.73 / 12 | 5.82% |
| 16 | 22/24 | 91.7% | 4.20 / 4.10 / 6.26 | 653 / 17 / 2741 | 436 / 1 / 2006 | 2.73 / 12 | 5.04% |
| 32 | 22/24 | 91.7% | 4.20 / 4.10 / 6.26 | 1296 / 33 / 5439 | 848 / 1 / 3912 | 2.73 / 12 | 5.43% |

### 1.2 关键观察（逐条带数据）

1. **[已验证:实测] 方向多不提升成功率。** 四种 N 的成功率同为 22/24（91.7%），失败的两个场景（rand1、rand6）在所有 N 下都因「超过 20000 扩展预算」失败——是随机障碍密度下的预算问题，不是朝向分辨率问题。成功路径全部通过 `PathValidator`，`valFail=0`（S2 各 SUMMARY 行）。
2. **[已验证:实测] 路径质量在 N=8 处饱和。** 时间 mean 从 N=4 的 4.51 s 降到 N=8 的 4.20 s（−6.9%），N=16/32 与 N=8 **完全相同**（4.20 s；P50=4.10、P95=6.26 三者一致）。路径长度同理：N=4 长 22.55 m，N=8/16/32 同为 21.01 m。即 8 方向已把「可走格点边」穷尽，加密朝向不再产出更短/更快的路径。
3. **[已验证:实测+算术] 状态数近线性膨胀，换不来收益。** 空旷场景状态数恰为 `N+1`（N=4→5、8→9、16→17、32→33，S2 open0–open11 逐行）：起点 8/16/32 个朝向键 + 目标格点，因为一次直线 CCD 就到目标。墙缝场景从 N=4 的 418 涨到 N=32 的 2479（≈5.9×），随机障碍从 ~630–1267（N=4）涨到 ~2901–6343（N=32）。mean 状态数 292→322→653→1296（N=32 是 N=4 的 4.4×）；mean 扩展 247→207→436→848。
4. **[已验证:实测] 转向次数在 N=4 偏少但路径更长，N≥8 一致。** N=4 的 mean 转向 0.45、N=8/16/32 均 2.73（P95=12）。N=4 转向少是因为 4 邻域只能走横竖，绕障靠少而长的直线段；N=8 起允许 45° 斜走，路径更短但转弯更多。N≥8 三者逐场景转向数完全相同（S2 rand2–rand8 行），再次说明 8 已够。
5. **[已验证:实测] 碰撞失败率反映的是「试探边被拒」比例，非规划失败。** 平均边长碰撞失败率 N=4 为 3.36%、N=8 为 5.82%、N=16 为 5.04%、N=32 为 5.43%。这是被 CCD/MovementProfile 拒绝的邻域试探占比；随机障碍场景最高（N=8 的 rand8 达 15.7%），空旷场景为 0。它是搜索开销指标，不是成功率指标（成功率已单列）。
6. **[已验证:实测] P50/P95 时间分布。** P50=4.10 s 对所有 N 一致；P95 从 N=4 的 7.41 s 降到 N=8 的 6.26 s 后不再变。N=4 的 P95 偏高来自绕障代价。

### 1.3 为什么 N>8 无效：格点别名（S3，`dup-output.txt`）

`TimeAwarePlannerN` 沿袭原实现：方向角 θ 只用于①转向罚计算、②`round(cos),round(sin)` 得到格点偏移。在 1 m 方格上：

| N_θ | 不同格点落点 | 重复方向数 | 最大步长 (m) | 各落点方向数重数 |
|---:|---:|---:|---:|---|
| 4  | 4  | 0 | 1.000 | 1 1 1 1 |
| 8  | 8  | 0 | 1.414 | 1×8 |
| 16 | 8  | 8 | 1.414 | 1 3 1 3 3 1 3 1 |
| 32 | 8  | 24 | 1.414 | 3 5 3 5 5 3 5 3 |

**[设计结论]** 一个格点的 8 邻域只有 8 个目标；N=16/32 时多个方向向量 `round` 到同一邻格，产生**重复边**（同一 `nx,nz`，不同 `h`）。这些重复边走同一条几何线段、经同一 CCD 检查，只是转向罚的离散角不同。结果是状态数 ×2/×4、CCD 检查 ×2/×4（S2 的 `edgesChecked`：N=8 rand1 为 160000、N=32 rand1 为 640000），但可达格点与路径长度不变——**纯粹的算力浪费**。实测（S2）与别名分析（S3）一致：N≥8 无收益。

### 1.4 边界与说明

- **[已验证:源码]** 当前 `TimeAwarePlanner` 的 `HEADINGS=8` 与 `dx/dz` 表是**绑定**的：若只改常量不改方向表，`dir=8..N-1` 会越界。S2 的副本同步改成 `round(cos/sin)`，是「在保持 8 邻域几何语义下」扩展 N 的最自然方式；若改为连续角度 + 任意长度边（any-angle），结论会不同（需重跑，见 §5 未执行项）。
- **[设计结论]** 8 方向是「格点搜索 + 转向罚」这一特定模型的甜点：它恰好穷尽 8 邻域，再加密只在转向罚粒度上有意义（`π/4` → `π/8` → `π/16`），而转向罚粒度对本实验的时间最优（`turnWeight=0`）完全无影响。若 `turnWeight>0` 且要求细微转向偏好，更多朝向可能改变代价排序——本实验未覆盖该组合（§5）。

---

## 2. 速度离散化比较 N_v ∈ {4,8,16,24,32}

**状态：源码事实 `[已验证:源码]` + 数值 `[已验证:实测]`（S4）+ 推导 `[设计结论]`。速度离散化在当前代码中不存在，本节为「若要引入应如何做」的分析。**

### 2.1 当前代码的速度语义（S1、S4）

- **[已验证:源码]** `VelocityProfile` 只有标量 `maxSpeed=5`，`maxAccel/maxDecel/turnRate` 是连续参数，**没有任何速度档位/离散字段**（S1 `VelocityProfile.java:8-31`；S4 实测 `vmax=5.0 amax=8.0 dmax=10.0 turnRate=3.1416`）。
- **[已验证:源码]** `TimeAwarePlanner` 只把速度当常量分母：边权 `travel = dist/vmax`、`h=dist/vmax`（S1 `:101,110,137`）。
- **[已验证:实测]** `TrajectoryGenerator` 每个 waypoint 取 `v=vmax`（转向时限速到 `max(vmax·0.3, len·turnRate/dθ)`）：S4 输出 3 点路径的速度为 `(5,0,0) |v|=5`、`(3.72,0,3.34) |v|=5`、`(0,0,0) |v|=0`（末点停）。**同一段内速度是参数化派生量，搜索状态里没有速度维度。**
- **[设计结论]** 因此「N_v 离散化」在当前代码中是**假设性改造**：真实搜索只有一个速度档（vmax），引入 N_v 档会乘性放大状态空间（与 S6 的乘性模型一致）。

### 2.2 均匀 vs 非均匀离散（区分水平/垂直/方向/大小）

设速度向量 `v=(v_x, v_y, v_z)`，可分解为四个量：

| 分量 | 物理含义 | 建议离散 | 依据 |
|---|---|---|---|
| 水平速率 `v_h=√(v_x²+v_z²)` | 决定行程时间 `t=L/v_h`、停止距离 `d_stop` | 对**时间**敏感：均匀网格在低速区时间误差 `Δt=L·Δv/v²` 大，宜低速细、高速粗（非均匀） | `[设计结论]` |
| 垂直速率 `v_y` | 决定跳跃顶点 `h=v_y²/2g`、落地时刻 | 对**可达性**敏感：`Δh≈v_y·Δv_y/g` 在高速区大，宜高速细（非均匀） | `[设计结论]` + S6 §2 反例 |
| 方向 `θ=atan2(v_z,v_x)` | 决定转向罚与扫掠姿态 | 与 §1 朝向共用离散，`φ` 分辨率受格点别名限制（8 个有效值） | `[已验证:实测]` S3 |
| 大小 `‖v‖` | 与 `v_h,v_y` 组合决定总动能 | 一般不建议独立作为轴；拆成水平/垂直两轴更贴合约束 | `[设计结论]` |

- **[设计结论] 均匀离散**：`v_i = v_max·i/(N_v−1)`，`i=0..N_v−1`，步长 `Δv = v_max/(N_v−1)`。S4 实测 default `Δv` 与 d_stop 量化误差：

| N_v | Δv (m/s) | v=5 时 d_stop 最大量化误差 (m, 用 decel=10) |
|---:|---:|---:|
| 4  | 1.6667 | 0.694 |
| 8  | 0.7143 | 0.332 |
| 16 | 0.3333 | 0.161 |
| 24 | 0.2174 | 0.106 |
| 32 | 0.1613 | 0.079 |

- **[设计结论] 非均匀离散**：按误差密度分配档位——让相邻档的「代价增量」近似相等。对水平速率用 `v_i = v_max·(i/(N_v−1))²`（低速密、高速疏，因 `∂t/∂v` 在低速大）；对垂直速率用 `v_i = v_max·√(i/(N_v−1))` 或按 `h=v²/2g` 等分（高速密，因 `∂h/∂v` 在高速大）。但该结论未在本项目实测（§5）。
- **[设计结论] 停止档**：`v=0` 必须单独成档（原地停/起步），不能用均匀网格的某个端点近似——S4 实测 `TrajectoryGenerator` 末点确实是 `|v|=0`。

### 2.3 停止距离 d_stop = v²/(2a) 的适用性

**推导（匀减速直线运动）**：沿运动方向恒定制动加速度 `a`，初速 `v`，末速 0，运动学 `v_f² = v_i² − 2a·d` → `0 = v² − 2a·d_stop` → `d_stop = v²/(2a)`。用 `a=maxDecel` 得最短制动距离；用 `a=maxAccel` 是保守上界（若制动能力不超过加速能力）。S4 实测 default `v=5`：`d_stop(decel=10)=1.250 m`、`d_stop(accel=8)=1.563 m`。

**[设计结论] 适用性边界**：

1. **恒定制动假设**：公式要求沿运动方向有恒定减速度。本仓库没有制动/摩擦力模型（`MovementProfile` 无加速度字段，S1），`VelocityProfile` 的 `maxDecel` 是参数上限，不是实际执行的制动曲线——`TrajectoryGenerator` 实际只做分段梯形限速（S4 验证），不保证恒定减速度。因此 `d_stop` 只能作为**保守安全裕度估计**，不能当作精确停车点。
2. **不能直接用于任意三维**：三维速度下制动方向可与速度方向不一致（侧向摩擦、重力沿坡分量、空中无支撑）。公式隐含「制动与速度共线且模为 a」，三维一般情形应使用矢量形式：给定减速度矢量 `a⃗`（`‖a⃗‖≤a_max`），最短停止距离是解 `min ∫‖v⃗‖dt` s.t. `v⃗(t)=v⃗₀+a⃗t, v⃗(T)=0`，当 `a⃗` 取 `−v⃗₀` 方向时退化为 `‖v⃗₀‖²/(2a)`。若存在重力/坡度分量，`v_y` 的制动受 `g` 与支撑面约束（S6 §2 空中 vs 地面转移不同），不能用同一个标量 `d_stop`。
3. **与离散化的关系**：`v` 离散到档位后，`d_stop` 按档位取上界（保守），误差 `Δd ≈ (v/a)·Δv`。S4 的量化误差表即由 `Δd≈(v/a)Δv`（v=5, a=10）给出。档位越粗，安全裕度必须越大，否则会「以为能停其实停不住」。

---

## 3. 自适应离散化

**状态：全部 `[设计结论]`（机制设计，未实现、未实测——本阶段只写报告）。**

### 3.1 场景到分辨率的映射

| 场景 | 需要细化的维度 | 理由 | 状态 |
|---|---|---|---|
| 空旷区 | 全部**粗化**（朝向 4/8、速度档少、格距大） | 无遮挡，直线/少转向即可，细化无收益（S2 open 场景 N=4 与 N=32 时间相同） | `[设计结论]` 证据 S2 |
| 障碍附近 | 位置格距细化 + 朝向细化 | 碰撞可行性在障碍边界变化快，粗格漏检/假堵 | `[设计结论]` |
| 窄通道 | **朝向精**（8+ 方向） + 位置细化 | 通行方向受限，`round(cos/sin)` 别名可能把可通行方向压到被堵邻格 | `[设计结论]` 证据 S3 |
| 落地区 | **垂直速度 `v_y` 精** | `h=v_y²/2g` 对 `v_y` 敏感，粗档会误判能否落到平台（S6 §2 反例 B：v=7 达 y=2，v=5 不达） | `[设计结论]` 证据 S6 |
| 停止点 | **速度档精**（低速区密） | `d_stop=v²/2a` 在低速区 `Δd≈(v/a)Δv` 小但 `Δt` 大，且 `v=0` 需独立档 | `[设计结论]` |

### 3.2 误差上界

设状态 `s=(p,v,m,θ)`，局部误差估计器 `e_est(s)` 来自：位置截断误差 `O(δ²·‖∇²f‖)`、速度档误差 `Δv`、朝向角误差 `Δθ`。

- **位置**：`‖p_exact − p_grid‖ ≤ δ/2·√3`（3D 每轴 ±δ/2）。代价误差上界 `|Δg| ≤ L_g·δ/2·√3`（`L_g` 为代价对位置的 Lipschitz 常数）。
- **速度→时间**：`|Δt| ≤ L·Δv/v_min²`（行程 `L`，`v≥v_min`）。
- **速度→可达（垂直）**：`|Δh| ≤ (v_y/g)·Δv_y + O(Δv_y²)`（由 `h=v_y²/2g` 求导）。
- **朝向**：`|Δθ|` 导致转向罚误差 `≤ turnWeight·Δθ/maxTurnRate`；旋转扫掠漏检角误差 `≤ Δθ/2`。

**自适应准则**：局部细化直到 `e_est(s) ≤ ε`（全局误差预算），即 `δ(s) ∝ 1/‖∇f‖`（S6 §4.1 已给出同一形式）。细化只在误差估计超阈值处触发，避免全域细化。

### 3.3 状态映射与跨分辨率转换

- **映射函数**：`map_R(s) = (round(p/δ_R), quantize(v, bins_R), quantize(θ, N_R))`，把连续状态投影到分辨率 R 的离散格。粗分辨率 R_c 的状态是细分辨率 R_f 状态的**聚合**（多个 R_f 键映到一个 R_c 键）。
- **跨分辨率转换**：
  - 粗→细：一个粗格展开为多个细格，需重新做 CCD 可达性验证（不能假定粗格可行则所有细格可行）。
  - 细→粗：多个细状态合并为一个粗状态，须证明支配关系（S6 §4.2：同 p、同 m、速度同向且 `‖v₁‖≥‖v₂‖` 时高能态可达集包含低能态），否则会丢失可达性。
- **可达性与最优性影响**：
  - **可达性**：过粗离散会把「窄通道可通过」误判为不可达（假阴性），或把「不可通过」误判为可达（假阳性，由 CCD 复核兜底）。当前 `PathValidator` 复核（S1）能拦住假阳性，但拦不住假阴性。
  - **最优性**：A* 最优性依赖「同一状态最优子结构」与启发式一致性（S6 §2.3）。非均匀格距破坏 `h=欧氏` 的一致性（S6 §4.1 已指出），需重证；否则会出现类似 phase-3 的 4/120 早停劣路（S1 `GridSearchPlanner.java:341-343` 注释）。
  - **实测边界**：本报告中 §1 的 N 比较是**均匀**朝向离散；自适应离散（非均匀、多层）未实现、未实测（§5）。

---

## 4. 压缩存储

**状态：理论 `[设计结论]` + JVM 分配实测 `[已验证:实测]`（S5）。**

### 4.1 当前实现的存储结构（S1）

`TimeAwarePlanner` 用 `HashMap<Key,State> states` + `PriorityQueue<Entry> open`；`Key` 是 `record(int ix,iy,iz,h)`，`State={g,parent,closed}` 对象，`Entry={key,f,seq}` 对象。`GridSearchPlanner` 还用 `Map<String,Node>`（**字符串键** `"x,y,z"`，S1 `:53-55,124-131,347`），节点额外持有 `Vector3 pos` 与 `int[] cell` 对象。

理论静态布局（JDK 21，压缩 oops + 压缩类指针，header 12B、对齐 8B、ref 4B）：

- `Key record` = 12 + 4×4 = 28 B（对齐 28）。
- `State` = 12 + 8(g) + 4(parent) + 1(closed) = 25 → 32 B。
- `Entry` = 12 + 4(key) + 8(f) + 8(seq) = 32 B。
- `Vector3` = 12 + 3×8 = 36 → 40 B。
- `HashMap.Node` = 12 + 4(hash) + 4(next) + 4(key) + 4(val) = 28 → 32 B；`Integer` = 16 B。
- 装箱 `HashMap` 单项 ≈ Node 32 + Key 28 + State 32 + 表槽 4 ≈ **96 B**；`GridSearchPlanner` 的字符串键还多一个 String 对象（≈24 + 字符数组）。

### 4.2 实测分配（S5，`memory-output.txt`）

`ThreadMXBean.getThreadAllocatedBytes()` 逐线程累计分配字节（N=200000）：

| 操作 | 实测分配 (B/op) | 理论静态 (B) | 说明 |
|---|---:|---:|---|
| `new Key` | 36.0 | 28 | 含对齐 + 数组槽摊薄 |
| `new State` | 36.0 | 32 | 一致 |
| `new Entry` | 68.0 | 32+Key28=60 | 含内嵌 Key |
| `new Vector3` | 44.1 | 40 | 一致 |
| `HashMap<Key,State>.put` | 120.7 | ~96 | Node + Key + State + 表扩容 |
| `HashMap<String,State>.put` | 141.8 | >96 | String 键额外开销 |
| `PriorityQueue<Entry>.add` | 77.8 | ~60+表槽 | 含数组扩容 |
| SoA 4 原始数组 | 17.0 | 17 | 精确（4+8+4+1） |
| 紧凑 `int[]` id | 4.0 | 4 | 精确 |
| `Integer.valueOf(1000+i)` | 20.0 | 16 | 装箱 |

### 4.3 压缩手段与收益

1. **[设计结论] 紧凑整数 ID**：把 `(ix,iy,iz,h)` 编码为单个 int（如 `((ix·NY+iy)·NZ+iz)·N_θ+h`），替代 `Key` 对象。实测 `int[]` 4 B/节点 vs 装箱 Key+State ≈96 B，**约 24× 静态内存节省**（理论 96→4）。编码需边界尺寸已知且不溢出 int（例：`64×64×16×8=524288 < 2³¹`，安全）。
2. **[设计结论] 分离数组 (SoA)**：`g[]/parent[]/closed[]/h[]` 原始数组代替 `State` 对象数组。实测 SoA 17 B/节点 vs 装 State 36 B/op，**约 2× 分配节省**，且消除 GC 扫描对象头、提升缓存局部性。
3. **[设计结论] primitive collections**：用 `IntIntHashMap`/`LongDoubleHashMap`（如 fastutil/Eclipse Collections）替代 `HashMap<Key,State>`，避免 `Integer`/`Node` 装箱。实测 `Integer.valueOf` 20 B/次（S5），百万级键可省数十 MB。
4. **[设计结论] 减少临时对象**：`GridSpec.toCell` 每次 `new int[]`（S1 `GridSpec.java:36-41`），`GridSearchPlanner` 邻居循环 `new int[]{nx,ny,nz}`、`new ArrayList<> neighbors`（S1 `:241-245`）——高频路径上应复用缓冲或改 primitive 输出参数。
5. **[设计结论] HashMap 装箱**：`Map<String,Node>` 的字符串键（S1 `GridSearchPlanner.java:53-55`）应改为整数 ID；实测 `HashMap<String,·>` 141.8 B/op vs `HashMap<Key,·>` 120.7 B/op（S5），字符串再贵约 17%。
6. **[设计结论] PQ 紧凑化**：`PriorityQueue<Entry>` 的 Entry 含对象引用；可改并行原始数组堆（`int[] id, double[] f, long[] seq`），实测 PQ add 77.8 B/op（S5），SoA 化可降到接近 20 B/op（f 8 + seq 8 + id 4）。
7. **[设计结论] 与 §1 联动**：当前 `N=32` 比 `N=8` 状态数多 ~4×（S2），叠加每节点 ~96 B 装箱，浪费被放大。压缩存储 + 朝向固定在 8，是低风险高收益组合。

> 说明：S5 的 B/op 是**分配量**（含对象头与对齐），理论静态 B 是**驻留布局**；两者口径不同，已在表中并列标注，不混用。heap-delta 法在本机受 GC 时机干扰（曾出现 SoA 5.2 B/节点 < 理论 17 B 的假象），故弃用，只保留 ThreadMXBean 累计分配数据。

---

## 5. 未执行 / 未验证项及原因

| 项目 | 状态 | 原因 |
|---|---|---|
| `turnWeight>0` 与 N_θ 的交互 | `[未执行+原因]` | 本实验固定 `turnWeight=0`（纯时间最优）以隔离朝向影响；S2 无法回答「细转向罚偏好是否让 N>8 有价值」。需另跑 `turnWeight∈{1,5}` 矩阵。 |
| any-angle 边（任意长度/角度）下的 N_θ 比较 | `[未执行+原因]` | `TimeAwarePlannerN` 沿用 8 邻域 `round(cos/sin)` 语义；改成 `grid.toWorld(起点+cos·L, …)` 的连续边是另一模型，需重做 CCD 与最优停止验证。 |
| 速度维度真正接入搜索并跑 N_v 基准 | `[未执行+原因]` | 本阶段只写报告、不改源码；`VelocityProfile` 无档位字段，`MovementProfile` 无加速度，需先定义状态模型；本机 ≤3G、禁 daemon，不宜跑百万节点级搜索。 |
| 非均匀离散（§2.2、§3）的效果量化 | `[未执行+原因]` | 机制均为设计建议，未实现；误差估计器 `e_est` 未标定。 |
| 自适应离散对可达性/最优性的实测 | `[未执行+原因]` | 多层分辨率搜索未实现；S6 §4.1 已指出非均匀格破坏启发式一致性，需重证后才能实现。 |
| 压缩存储（SoA/primitive collections/PQ 紧凑化）集成到真实 planner 后的端到端收益 | `[未执行+原因]` | 只做了 `/tmp` 微基准（S5），未改源码；端到端收益需改 `GridSearchPlanner`/`TimeAwarePlanner` 后重测，本阶段禁止改源码。 |
| 旋转姿态 θ 的离散化与旋转扫掠 | `[未验证]` | 当前旋转 CCD 默认拒绝/UNSUPPORTED（S1 `MotionPrimitive`、S6），无真实旋转转移可驱动。 |
| 大规模（>100 万节点）内存/时间基准 | `[未验证]` | 本机 ≤3G 且禁 daemon；S5 为 20 万节点微基准，S2 为 24 场景小规模搜索；未做百万节点级压测。 |

---

## 附：复现命令

```bash
cd /root/workspace/GeoPath3D
# 若 /tmp/gp3-out 被清掉，重建主类：
find src/main/java -name '*.java' > /tmp/gp7-disc/s.txt && javac -proc:none -Xlint:none -d /tmp/gp3-out @/tmp/gp7-disc/s.txt
# 编译实验程序（全在 /tmp，不写仓库）：
mkdir -p /tmp/gp7-disc/out
javac -proc:none -Xlint:none -J-Xmx512m -cp /tmp/gp3-out -d /tmp/gp7-disc/out \
  /tmp/gp7-disc/src/gp7/*.java
# 运行：
java -Xmx1g -cp /tmp/gp3-out:/tmp/gp7-disc/out gp7.HeadingExperiment | tee /tmp/gp7-disc/heading-output.txt
java -Xmx512m -cp /tmp/gp3-out:/tmp/gp7-disc/out gp7.DuplicateEdgeProbe | tee /tmp/gp7-disc/dup-output.txt
java -Xmx512m -cp /tmp/gp3-out:/tmp/gp7-disc/out gp7.VelocityProbe | tee /tmp/gp7-disc/velocity-output.txt
java -Xmx1g  -cp /tmp/gp3-out:/tmp/gp7-disc/out gp7.MemoryExperiment | tee /tmp/gp7-disc/memory-output.txt
```
