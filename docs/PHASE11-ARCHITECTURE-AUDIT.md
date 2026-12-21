# 第十一阶段：架构审计与运动语义一致性报告

> **范围声明**：只审计固定源码快照的真实行为；**只写本文件**，不改源码、不改其它文件、不推 git。所有临时实验（快照、编译产物、探针）写在 `/tmp`，未触碰项目源码。
> **原则**：每条结论标**状态**并给出**源码行号 / 探针实测**；不编造。跑不了的项明确标「未执行 + 原因」。
> **状态标记**：`[已核实·未修]`（源码逐行可核 + 探针实测，问题属实）/ `[部分核实]` / `[未接入主链]`（类已实现但无调用方）/ `[设计结论]` / `[未执行+原因]`。

## 0. 环境、固定快照与漂移记录

**环境**（`/tmp`，未写仓库）：手机 proot Ubuntu 24.04，OpenJDK `21.0.13.1`；内存上限 3G；**未启动 Gradle daemon**。编译用 `javac` 直编，不依赖 Gradle：
```
javac -encoding UTF-8 -d /tmp/p11-audit-out @/tmp/p11-audit-sources.txt   # 退出码 0
```
`src/main/java` 无外部依赖（`import org/com/junit` 为零），故 main 源码可脱离 JUnit 独立编译。

**固定快照（并行改源码风险规避）**：
- 基线 commit：`4ae77d181adc49ee694e4d97ef1827c8c88fc591`（`git rev-parse HEAD` 核对一致；提交时间 `2026-12-21 23:13:19 +0500`，subject "phase10 final: 200-scene differential, performance benchmark, 9 reports, README; 153 tests green"）。
- 快照复制时间：**2026-12-21T18:23:00Z（= 23:23 +0500）**；`src/main/java` → `/tmp/p11-audit-src`，**107 个 `.java`**，编译到 `/tmp/p11-audit-out`，**131 个 `.class`**，`javac` 退出码 **0**。
- 本文**所有源码行号一律指此快照**。

**快照关键文件 md5（= 基线 commit 内容）**：

| 文件（快照） | md5 |
|---|---|
| `trajectory/Trajectory.java` | `2dcd5a65fb7193ae30e418dbfe5b1add` |
| `trajectory/TrajectoryPoint.java` | `a68ad738e2f721dd569585cb8d66ac5c` |
| `trajectory/TrajectorySegment.java` | `02cf3457446c4dbe92436558768ea22f` |
| `trajectory/TrajectoryGenerator.java` | `145dce91dbc643dbdf2aa1807d5b4826` |
| `trajectory/TrajectoryValidator.java` | `16e9ec893ea2007d62df7012943de5fe` |
| `trajectory/VelocityProfile.java` | `ef242b5e30edb2a01349038bfa8b6a03` |
| `collision/DynamicCollisionDetector.java` | `652c8fd6748b0ac6fe066c565af91e65` |
| `api/GeoPath3D.java` | `8eef0d3eb2d04ebad9d0c3a09ffffc9e` |
| `environment/TemporalEnvironmentSnapshot.java` | `b48f81df7426575624871dc003f82c22` |

**并行漂移（如实记录，结论不受影响）**：复制快照后再次 `diff -rq`，当前工作副本已相对快照发生 3 处变化，均为并行 agent 产物，**本文不采纳、不评价其正确性**：
- `trajectory/Trajectory.java` 35 行 → 75 行（新增 `startTime` 字段/`startTime()`/`endTime()`；快照无此字段，见 Q2）。
- `trajectory/TrajectoryGenerator.java` 变化（新增 `generate(..., double startTime)` 重载、`double t = startTime`；快照为 `double t = 0`）。
- `trajectory/TrajectorySegment.java`：快照抓取时刚被并行新增（mtime 23:22:54 +0500），`git status` 为 `??` **未跟踪**，不在基线 commit 中；但它确实落在快照里，故本文按快照如实审计其「零引用」状态（见 Q1）。

**探针**（驱动快照编译出的真实项目类，非被测方法自证）：
- `/tmp/p11-probe/AuditProbe.java` → `/tmp/p11-probe/probe-output.txt`（编译 + 运行退出码 0）。
- `/tmp/p11-probe/AuditProbe2.java` → `/tmp/p11-probe/probe2-output.txt`（编译 + 运行退出码 0）。

**数据来源**：S1 固定快照 `/tmp/p11-audit-src`；S2 编译产物 `/tmp/p11-audit-out`；S3 两探针；S4 `git show/ls-tree/diff/md5sum/grep`；S5 参考 `docs/PHASE10-*.md`、`docs/PHASE6-ARCHITECTURE-AUDIT.md`。

## 1. 快照中的真实调用链（文字版）

```
【静态主链】GeoPath3D(direct/plan/validate) → PathValidator → ContinuousCollisionDetector
            —— 单时刻 EnvironmentSnapshot，无时间维。

【时间支线 —— 官方入口】GeoPath3D.generateTemporal() :93-96
   → TrajectoryGenerator.generate() :62-125
        → 梯形速度剖面分段 :85,:132-155；发射子点 :88-105
        → 用 PathValidator 对 generated 几何做静态校验 :118-123
        → Trajectory.of(pts, path, true, null) :116   （validated 硬编码 true）
GeoPath3D.validateTemporal() :68-90
   → 静态：PathValidator.validate(traj.sourcePath()) :76-85
   → 动态：TrajectoryValidator(VelocityProfile.defaults(), ...) :87
        → tv.validate(traj, env.candidatesOver(t0,t1), t0, t1) :88
             → 段恒速 segVel :89 → DynamicCollisionDetector.sweep :97
                  → motionOver/maxErrorOver 能力契约 :50-61
                  → 球球解析 / 膨胀 AABB 窄相 :73-94

【游离类型】TrajectorySegment.java —— 全仓零引用（仅自身定义），未接入生成器/验证器/CCD。
```

贯穿事实：**点序列**是唯一轨迹表示；段运动由验证器「临时用位移/时间算恒速」解释，而非由显式段对象解释；生成器与验证器各自持有独立的速度模型假设。

## 2. 九条必答问题（逐条：状态 + 源码行号 + 探针）

### Q1. 当前 Trajectory 是点序列还是显式段序列？点间运动由谁解释？生成器梯形加速、验证器 CCD 恒速——是否一致？
**状态：`[已核实·未修]`（结构为点序列；「统一段模型」类存在但未接入；生成器与验证器速度模型不一致）**
- **点序列**：`Trajectory.java:9` `private final List<TrajectoryPoint> points;`；无段列表。`TrajectoryPoint.java:7-12` 为 `(position, velocity, time, motionState, heading)` record。`Trajectory.of` 在 `Trajectory.java:24-27` 仅用末点时间算 duration。
- **显式段类型存在但零引用**：快照 `TrajectorySegment.java:13-81` 定义了带二次运动 `p(τ)=p0+v0τ+½aτ²`（`:10,:52-58`）的显式段，注释自称「generator/validator/CCD 共用同一解释」。但全仓 `grep -rn TrajectorySegment` 命中**仅该文件自身**——生成器、验证器、CCD 均未引用。属 `[未接入主链]` 的空壳；且该文件未纳入基线 commit（`??`）。
- **点间运动由谁解释**：由 `TrajectoryValidator.validate` 临时解释——`TrajectoryValidator.java:89` `segVel = (b.pos − a.pos)/segT`，`:97` `dynamicCcd.sweep(agentShape, agentPose, segVel, obs, s0, s1, ...)`，即**恒速直线扫掠**。验证器 javadoc `TrajectoryValidator.java:18-22` 自述「段内不建模加速度，靠段足够短使恒速近似保守」。
- **生成器模型**：`TrajectoryGenerator.java:85` 调 `trapezoid(...)`，`:132-155` 为梯形（加速/巡航/减速）剖面；`:88-105` 在剖面断点发射子点。注释 `:28-30` 声称「每段相邻点对都是恒速，与验证器模型一致」。
- **不一致证据（探针）**：`probe-output.txt` 对路径 `(0,0,0)→(5,0,0)→(5,0,5)`：
  - 段 0（起步加速段）：`segVel=(2.5,0,0)`，起点 `p.velocity=(0,0,0)`——**不相等**；验证器把 0→5 m/s 的加速段当成恒速 2.5 m/s 扫掠，**低估峰值速度**，非保守。
  - 段 5（末段减速）：`segVel=(0,0,2.5)`，起点 `p.velocity=(0,0,5)`——**不相等**。
  - 只有巡航段 `segVel == p.velocity`。
  结论：生成器注释「相邻点对恒速」**对加速/减速子段不成立**；「点速度」与「段位移速度」两种语义并存且互不校验，梯形加速与恒速 CCD **不一致**。

### Q2. 时间轴：生成器从 t=0，动态环境用绝对时间，是否同一基准？Trajectory.duration() 定义？
**状态：`[已核实·未修]`（快照无起始时间偏移；仅当绝对出发时刻=0 时二者才同基准）**
- 生成器：`TrajectoryGenerator.java:74` `double t = 0;`；探针 `probe-output.txt` 首点 `t=0.000000`。快照**无 startTime 参数**（漂移后的工作副本才新增，本文不采纳）。
- 动态环境用**绝对时间**：`ConstantVelocityObstacle.java:40-43` `transformAt(t)=start+velocity*(t−validFrom)`；`:35-38` `errorAt(t)=errorRate*(t−validFrom)`；`DynamicObstacle.java:17-18` `validFrom/validTo` 为绝对时刻。
- 验证器直接混用：`TrajectoryValidator.java:85` 用 `a.time()/b.time()` 作绝对时刻，`:87` 裁剪出 `s0/s1`，`:95` 以 `s0 < obs.validFrom() || s1 > obs.validTo()` 做绝对比较。
- **同基准条件**：若真实出发时刻为绝对 `T>0`，快照无法表达（轨迹时间恒从 0 起），轨迹局部时间与障碍绝对时间**不同基准**。`TemporalIntegrationTest` 取 `env.validFrom=0, t0=0`，只是“零原点巧合”，非机制保证。
- **`Trajectory.duration()` 定义**：`Trajectory.java:25` `duration = points.isEmpty()?0:points.get(last).time()`，即**末点绝对时间戳**，不是 `last−first`。探针 `duration=2.5625, first=0, last−first=2.5625, equal=true`——因首点恰为 0 才相等。验证器 `TrajectoryValidator.java:62-64` 强制 `|duration − (last−first)| ≤ 1e-9`，把「首点必须为 0」锁成隐含不变量；一旦首点非 0（如漂移版 startTime），按快照定义算出的 duration 会与该检查冲突。

### Q3. 节点速度与段位移速度语义；多路点共享路点是否重复时间戳？
**状态：`[已核实·未修]`（两种速度语义并存且不一致；共享路点确实重复时间戳）**
- **节点速度**：`TrajectoryPoint.velocity`（`TrajectoryPoint.java:9`），验证器 javadoc 称其为「该点处速度」（`TrajectoryValidator.java:18`），生成器却把它赋成「出段速度」（`TrajectoryGenerator.java:89,94,100,104`）。`TrajectoryValidator.java:73-75` 逐点检查其 `≤ vmax`。
- **段位移速度**：`TrajectoryValidator.java:89` `(b.pos−a.pos)/segT`，用于 CCD（`:97`）与段速检查（`:90-92`）。二者**分别检查、不要求相等**。探针段 0/段 5 显示二者背离（见 Q1）。
- **重复时间戳：是**。`TrajectoryGenerator.java:103-104` 无论 `tDec` 是否为 0 都发射段末点；`:89` 下一段以 `t` 不变发射共享路点起点。探针在共享路点 `(5,0,0)` 得到 **3 个 `t=1.3125` 的点**（`duplicate timestamps: [1.3125x3]`），产生 2 个零时长段（`seg 2/seg 3: DUPLICATE TIMESTAMP dt=0`）。
- **后果（探针 2）**：`probe2-output.txt`——拐角轨迹 `GEN status=VALIDATED`，但 `validateTemporal status=INVALID reason="time not strictly increasing at 3"`（验证器 `TrajectoryValidator.java:72` 拒绝非严格递增）。**生成器判 VALIDATED 的轨迹过不了自己的官方验证 API**。

### Q4. safetyClearance 是否被 Validator 真正用于窄相？
**状态：`[已核实·未修]`（存而不用；实测零效果）**
- `TrajectoryValidator.java:29` 字段、`:33-34` 构造赋值/校验；`validate()` 全文（`:52-105`）**再未读取**该字段。
- 窄相 `TrajectoryValidator.java:93-98` 直接把 `agentShape` 原样传给 `dynamicCcd.sweep(...)`；`DynamicCollisionDetector.java:73-94` 用 `agentShape` 的球半径/盒包围盒，只把**障碍预测误差** `err` 膨胀（`:58,:80,:133`），**没有膨胀 agent clearance**。
- **实测**（`probe-output.txt`）：障碍位于 y=4（间隙 3.5 m）时，`clearance=0/1/100` 全部 `VALIDATED`；障碍 y=0.55 时三种 clearance 全在 `t=1.419` 判 `INVALID`。**safetyClearance 对窄相结果无任何影响**。
- 补充：`ValidationProfile` 侧 `MovementProfile` 有 `collisionShape()=inflate(shape, clearance)`（`MovementProfile.java:36,45-53`），但 `GeoPath3D.validateTemporal` 接的是**调用方传入的 agentShape + 独立 clearance**（`GeoPath3D.java:68-70,87`），不会自动膨胀；clearance 参数在动态窄相被静默丢弃。

### Q5. validateTemporal 是否用默认 VelocityProfile 而非生成器的？
**状态：`[已核实·未修]`**
- `GeoPath3D.java:87`：`new TrajectoryValidator(VelocityProfile.defaults(), agentShape, safetyClearance)`——**硬编码默认**（`VelocityProfile.java:24` = `vmax=5, a=8, dec=10, turnRate=π`）。
- `GeoPath3D.generateTemporal` 接收调用方 `vp`（`GeoPath3D.java:93-95`），但 `validateTemporal` 签名（`:68-70`）**没有 vp 参数**，无法传回生成器所用 profile。
- 后果：用自定义 vp（如 `maxSpeed=20`）生成的轨迹会被默认 `vmax=5` 误判 INVALID（`TrajectoryValidator.java:73-75,90-92`）；用更小 vp 生成则检查过松。运动学验证与生成 profile 脱节。

### Q6. static 验证是否只查 sourcePath 而没查真实轨迹运动段？
**状态：`[已核实·未修]`（属实）**
- `GeoPath3D.java:78-85`：`Path geom = traj.sourcePath();` 静态检查 `sv.validate(geom)`（`:83`）作用于**原始 sourcePath 几何**，不是轨迹实际发射的子点。`:80` `if (geom != null)` 表示 sourcePath 为 null 时**整段静态检查被跳过**。
- 生成器虽然把轨迹位置汇编成 `generated` 并在 `generate` 内做静态校验（`TrajectoryGenerator.java:118-123`），但那是生成阶段的行为；`validateTemporal` 阶段重新静态校验时只看 `sourcePath`。
- 由于 `Trajectory.of(pts, path, true, null)`（`TrajectoryGenerator.java:116`）把**原始 path** 存为 sourcePath，加速/减速子点不在静态检查范围内。结论：静态验证未直接检查真实轨迹运动段，属结构性缺口。

### Q7. GENERATED vs VALIDATED 语义是否混淆？
**状态：`[已核实·未修]`（混淆属实）**
- `TrajectoryGenerator.GenResult.status` ∈ `{VALIDATED, INVALID, UNSUPPORTED}`（`TrajectoryGenerator.java:51-60`），其中 VALIDATED 依据的是 `PathValidator.validate(generated)` 的**静态几何**结果（`:121`），而非 `TrajectoryValidator` 的时域/动态结果。
- `Trajectory.of(pts, path, true, null)`（`:116`）**硬编码 `validated=true`**；探针 2 显示该 validated=true 的拐角轨迹在官方 `validateTemporal` 下是 INVALID。即「VALIDATED」实为「静态几何通过」，不等于「时域安全」。
- `validateTemporal`（`GeoPath3D.java:68-90`）既不读取也不更新 `traj.validated()`，只返回独立 `TemporalValidation`，故带 `validated=true` 的轨迹仍可能时域无效。
- `fallbackReason` 字段（`Trajectory.java:13,33`）与生成器中「fallback 再验证」注释（`TrajectoryGenerator.java:26`）名不副实：快照生成路径失败即 `INVALID`（`:122`），**无 fallback 代码**，reason 恒为 null（`:116`）。

### Q8. 时间窗口裁剪是否更新 agent 起始位置/速度？
**状态：`[已核实·未修]`（未更新；且快照无轨迹裁剪 API）**
- `TrajectoryValidator.java:87` 只裁剪扫掠区间 `s0=max(a.time(),t0), s1=min(b.time(),t1)`；但 `:93` `agentPose=translation(a.position())` 与 `:89` `segVel=(b.pos−a.pos)/segT` 用的是**整段**起点与整段位移速度，**没有**按 `s0` 重算 agent 位置 `a.pos+segVel*(s0−a.time())` 或分段速度。
- 后果：当 `t0 > a.time()`，扫掠从错误的起点 a.pos 开始（保守地夸大扫掠体积、接触时刻偏移），裁剪后的起点状态不真实。
- 全仓 `grep clip|trim|subTraj|window` 在 `trajectory/`、`api/` 下**无轨迹裁剪方法**（仅验证器内的区间裁剪）。快照无法「把轨迹裁到 [t0,t1] 并返回起点/速度已更新的新 Trajectory」。

### Q9. 空间宽相 candidatesOver 是否只做时间过滤？
**状态：`[已核实·未修]`（只做时间过滤；文档声称的 boundsOver 空间宽相不成立）**
- `TemporalEnvironmentSnapshot.java:45-52`：`for (DynamicObstacle d : dynamicObstacles) if (d.validFrom() <= t1 && d.validTo() >= t0) out.add(d);`（`:49`）——**纯时间区间重叠**，无任何空间过滤，未调用 `boundsOver()`。
- `grep -rn boundsOver src/main/java`：仅 `DynamicObstacle.java:16` 定义与 `ConstantVelocityObstacle.java:45` 实现，**零调用方**。
- 文档 `docs/PHASE10-INTEGRATION.md:29`、`docs/PHASE10-PREDICTION-ERROR.md:19` 声称「宽相位 `candidatesOver(boundsOver)` 按整个时间窗筛选」——**与快照实现不符**。属性能缺口（宽相退化为全量时间过滤），非正确性漏洞（窄相仍检查）。

## 3. 「运动解释不一致」清单（源码依据 + 后果）

| # | 不一致点 | 源码依据（快照） | 后果 |
|---|---|---|---|
| 1 | 点速度 vs 段位移速度两套语义 | `TrajectoryValidator.java:18-22,73-75,89-92,97`；`TrajectoryGenerator.java:89,94,100,104`；探针段 0/5 背离 | 加速/减速段被当恒速扫掠，低估峰值速度，可能漏检碰撞 |
| 2 | 生成器梯形剖面 vs 验证器恒速 CCD | `TrajectoryGenerator.java:85,132-155` vs `TrajectoryValidator.java:89,97`；注释 `:28-30` 谎称一致 | 同一段在生成器是加速、在验证器是恒速，无单一数学解释 |
| 3 | 显式段类型 `TrajectorySegment` 未接入 | `TrajectorySegment.java:13-81` 全仓零引用；`??` 未纳入 commit | 声称「统一段模型」的空壳，实际仍靠验证器临时算恒速 |
| 4 | 共享路点重复时间戳 / 零时长段 | `TrajectoryGenerator.java:89,103-104`；探针 `[1.3125x3]` | 生成判 VALIDATED 的轨迹被 `validateTemporal` 以「time not strictly increasing」拒绝 |
| 5 | 时间基准：局部 0 vs 绝对时间 | `TrajectoryGenerator.java:74` vs `ConstantVelocityObstacle.java:40-43`；`Trajectory.java:25` duration=末点时间 | 出发时刻非 0 时无法表达；duration 硬锁首点=0 假设 |
| 6 | safetyClearance 存而不用 | `TrajectoryValidator.java:29,33-34` 后再无读取；窄相 `:93-98` 直接用 agentShape；探针三档 clearance 同结果 | 用户要求的净空在动态窄相被静默忽略 |
| 7 | validateTemporal 用默认 vp | `GeoPath3D.java:87` 硬编码 `VelocityProfile.defaults()` | 自定义速度 profile 生成结果被错误运动学判定 |
| 8 | 静态验证只看 sourcePath | `GeoPath3D.java:78-85` | 轨迹真实子点未做静态检查；sourcePath=null 时静默跳过 |
| 9 | VALIDATED 语义混淆 | `TrajectoryGenerator.java:116,121`；`TrajectoryGenerator.java:51-60`；探针 2 | 静态几何通过被标成整体 VALIDATED，含未验证的时域/动态维度 |
| 10 | 窗口裁剪不更新起点状态 | `TrajectoryValidator.java:87-93` | 裁剪后扫掠起点/速度不真实，接触时刻偏移 |
| 11 | 宽相只按时间过滤 | `TemporalEnvironmentSnapshot.java:45-52`；`boundsOver` 零调用 | 文档声称的空间宽相不存在，性能退化 |

## 4. 未执行项与原因（如实标注）

- **`[未执行+原因]` 完整 Gradle 测试套件（153 tests）/ 新回归测试**：环境禁止 Gradle daemon，且 3G 内存下跑全套 JUnit 风险高；本文不声称任何测试通过或失败。仅以 `javac` 编译（退出码 0）与两个 `/tmp` 探针（退出码 0）作为实证。
- **`[未执行+原因]` 漂移工作副本（startTime 版）的验证**：按任务口径结论以快照为准，未对并行改动后的 `Trajectory.java`/`TrajectoryGenerator.java` 做编译或行为审计；其新增 `startTime` 可能缓解 Q2/Q5，但未验证，不计入本文结论。
- **`[未执行+原因]` 图像/渲染类验收**：本报告为静态架构审计，无渲染产物，不适用。

## 5. 结论摘要

基线 `4ae77d1`（快照 23:23 +0500，107 源码/131 class，编译退出码 0）沿链审计表明：当前轨迹是**点序列**（显式 `TrajectorySegment` 未接入且未纳入 commit），点间运动由验证器临时按恒速解释，与生成器的梯形加速模型**不一致**（加速/减速段 `segVel ≠ p.velocity`，恒速 CCD 低估峰值）。九问全部有源码依据，其中 8 项由探针复现。最严重的可实测后果：拐角轨迹 `GEN=VALIDATED` 却被官方 `validateTemporal` 判 `INVALID`（重复时间戳）；`safetyClearance` 在动态窄相零效果；`validateTemporal` 硬编码默认 `VelocityProfile`、静态只查 `sourcePath`；`candidatesOver` 仅时间过滤（文档声称的 `boundsOver` 空间宽相不存在）。以上均为「已核实·未修」，建议交主 agent 按第 3 节清单决定是否安排修复；漂移工作副本未纳入本文结论。
