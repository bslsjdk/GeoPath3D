# 第十阶段：最新架构审计与假象清单（沿调用链逐层核查 + 九阶段假象逐条复核）

> **范围声明**：本文只审计固定源码快照的真实行为，只写本文件；不改源码、不改其它文件、不推 git。所有临时实验写在 `/tmp`，未触碰项目源码。
> **快照身份（重要）**：主 agent 可能并行改源码，故先把 `src/main/java` 全量复制到 `/tmp/p10-audit-src` 固定快照，再编译到 `/tmp/p10-audit-out`。**逐文件比对证明快照与基线 commit `76244ee32c56586177da880d1cb6a80c1b22d4db` 完全一致**（无差异文件、无缺失文件）。
> - 基线 commit：`76244ee`（提交时间 `2026-12-21 22:45:58 +0500`，subject "phase9: fix sphere tangency bug, 7 reports, 100-scene differential, dynamic benchmark; 134 tests green"）。
> - 快照复制时间：`2026-12-21 22:55:59 +0500`；103 个 `.java`，编译产出 121 个 `.class`，`javac` 退出码 0。
> - **工作副本已漂移**：审计时当前 `src/main/java` 相对快照已有 5 处差异（`DynamicCollisionDetector.java`、`DynamicSweepResult.java`、`ConstantVelocityObstacle.java`、`DynamicObstacle.java` 改动 + 新增 `dynamic/MotionSegment.java`），系并行 agent 产物。**本文所有行号、结论、296 字节探针结果一律以快照 `76244ee` 为准**，不代表漂移后的工作副本。
> **环境**：JDK `21.0.13.1`；手机 proot ≤3G 内存，禁 Gradle daemon；编译命令 `javac -encoding UTF-8 --release 21 -d /tmp/p10-audit-out @/tmp/p10-sources.txt`（退出码 0）；探针 `/tmp/p10-probe/AuditProbe.java` 驱动快照 class，`java -Xmx512m`，退出码 0。
> **状态标记**：`[已核实·仍未修]`（源码逐行可核 + 探针实测，假象属实）/ `[已核实·已修]` / `[部分核实]` / `[未接入主链]`（类已实现但无主链调用方）/ `[不适用]`（任务点名对象在快照中不存在）。
> 说明：任务书称"第六/第九阶段假象共 9 条"，本文逐条回答全部 9 条，不遗漏。

---

## 0. 数据来源与审计口径

| 编号 | 来源 | 内容 |
|---|---|---|
| S1 | 固定快照 `/tmp/p10-audit-src`（= commit `76244ee`） | 全部 103 个 `.java`；本文所有行号均指此快照 |
| S2 | 编译产物 `/tmp/p10-audit-out` | 121 个 `.class`，`javac --release 21` 退出码 0 |
| S3 | 探针 `/tmp/p10-probe/AuditProbe.java` | 驱动 S2 中真实项目类，`-Xmx512m` 退出码 0；结果写入第 2 节各条 |
| S4 | `git show`/`git ls-tree`/`diff`/`md5sum`/`grep` | 基线身份、快照=HEAD 证明、工作副本漂移、全仓引用计数 |
| S5 | 既有文档 | `docs/PHASE9-REPORT.md`、`docs/PHASE9-ARCHITECTURE-AUDIT.md` |

**调用链对象说明**：任务点名的 `Environment/TemporalEnvironment` 中，`Environment` 在快照里对应三件套——`environment/EnvironmentSnapshot.java`（不可变单时刻快照）、`environment/CollisionWorld.java`（只读视图）、`dynamic/DynamicWorld.java`（快照发布器）；**`TemporalEnvironment` 类在快照中不存在**（`git ls-tree HEAD` 全仓无此类，仅 `docs/PHASE9-TEMPORAL-PLANNING.md` 文档）。PHASE9-REPORT.md §4 P9-8 明示"TemporalEnvironmentSnapshot 结构 → 暂缓（用 DynamicObstacle 列表替代）"。故时间维由 `dynamic/DynamicObstacle` 列表 + `collision/DynamicCollisionDetector` 承担，本文按此真实分层审计。

---

## 1. 当前真实调用链图（文字版，基于快照 `76244ee`）

```
【静态主链 —— 唯一被 GeoPath3D 门面驱动的可执行链】
GeoPath3D(api/GeoPath3D.java)
  ├─ direct() :28-32  → DirectPathPlanner.plan() →（直线快检，无 CCD）
  ├─ plan()   :35-39  → GridSearchPlanner.plan()
  │                       └─ ProfileMotionChecker → ContinuousCollisionDetector.sweep()
  │                          (validation/ProfileMotionChecker.java:80)
  │                       └─ PathValidator.validate(Path) :57-114
  │                          └─ sweepAgainstEnvironment :143-153
  │                             → CollisionWorld.queryAabb :37-45（宽相，单时刻索引）
  │                             → ccd.sweep(shape,start,delta,o.shape(),o.transform(),policy) :148
  │                               （静态 CCD：一个 translation + 一个固定 obstacleTransform）
  │                             → CollisionDetector.test()（窄相，stateless static）
  └─ validate() :42-46 → new PathValidator(new CollisionWorld(snapshot),
                          new ContinuousCollisionDetector(), policy).validate(path)

【环境层 —— 单时刻】
DynamicWorld.apply/put/replaceAll :33-57 → revision+1 → EnvironmentSnapshot（不可变，索引构造时一次性建）
  EnvironmentSnapshot :16-57 → 字段仅 revision/objects/spatialIndex/worldBounds，无 time、无 transformAt(t)
  CollisionObject :10 → record(id, shape, transform, metadata)，单个静态 transform

【游离动态支线 —— 已实现但无主链调用方】
TrajectoryGenerator.generate(path, env) :31-88   ← 全仓无调用方（ORPHAN）
  → new TrajectoryPoint(..., MotionState.GROUNDED, ...) :64,:84（硬编码）
  → PathValidator.validate(generated, true) :77（注入的静态 validator，env 不参与）
  → Trajectory.of(pts, path, validated, reason) :78/:87

TrajectoryValidator.validate(traj, obstacles, t0, t1) :33-63 ← 全仓无调用方（ORPHAN）
  → DynamicCollisionDetector.sweep(agent, start, segVel, obs, s0, s1, policy) :56-57
       → obsVel = (obstacle instanceof ConstantVelocityObstacle ? cvo.velocity() : ZERO) :52-53
       → 球-球解析 analyticSphereSphere :58-60,:72-87（无 policy）
       → 其余复用静态 ccd.sweep :62

DynamicObstacle / ConstantVelocityObstacle → 仅被 DynamicCollisionDetector / TrajectoryValidator 引用
DynamicWorld → 全仓无调用方（ORPHAN）
```

**贯穿全链的事实**：① 静态主链只持一个 `EnvironmentSnapshot`（单时刻），障碍只有一个 `CollisionObject.transform`；② 静态 CCD 只解"一个运动体 vs 一个静止障碍"的单一相对平移；③ 时间/速度/运动状态只存在于游离的 `trajectory`/`motion`/`dynamic` 层，与门面主链无连接；④ 动态支线内部自洽（dynamic CCD + validator）但两端都不接主链。**类名含 `Dynamic`/`TimeAware` 不等于接入主链**（`DynamicWorld` 仅离散快照发布，`TimeAwarePlanner` 自述原型）。

**全仓引用计数（ORPHAN = 除自身定义外零引用）**：`TrajectoryGenerator`、`TrajectoryValidator`、`DynamicWorld`、`TimeAwarePlanner`、`MotionStateMachine`、`PathReplanner`、`AnytimePlanner`、`PathOptimizer`、`ConfigSpaceView`、`LineOfSight` 均为 ORPHAN。`DynamicCollisionDetector` 仅被 `TrajectoryValidator` 引用；`TrajectoryValidator` 零引用。

---

## 2. 九条假象逐条复核（每条：状态 + 源码行号证据 + 探针）

### 假象 1. `DynamicCollisionDetector` 用 `obstacle instanceof ConstantVelocityObstacle ? velocity() : ZERO` 把未知运动当静止
**状态：`[已核实·仍未修]`**
- 源码 `collision/DynamicCollisionDetector.java:52-53`：`Vector3 obsVel = obstacle instanceof io.geopath3d.dynamic.ConstantVelocityObstacle cvo ? cvo.velocity() : Vector3.ZERO;`
- `:50-51` 注释自认："unknown implementations are treated as static (conservative only if they truly are static - otherwise caller must use a known type)"——非保守回退，无运行时保护。
- 探针 D1b：构造一个 `transformAt(t)` 真实移动到 `x=5t` 的匿名 `DynamicObstacle`，用 `agentVelocity=0` 扫 `[0,1]` → `DynamicSweep{supported=true, hit=true, t=0.0}`：被当静止，真实运动信息完全丢失。
- 结论：假象属实，未修。

### 假象 2. `errorAt()` / `boundsOver()` 未进入窄相碰撞
**状态：`[已核实·仍未修]`**
- 窄相路径 `DynamicCollisionDetector.sweep`（`:34-69`）只消费 `obstacle.shape()`（`:58,62`）、`obstacle.transformAt(t0)`（`:46,59,62`）、`cvo.velocity()`（`:52-53`）；**全文未调用 `errorAt()` 或 `boundsOver()`**。
- `errorAt()` 仅定义在 `dynamic/ConstantVelocityObstacle.java:35-38`，`boundsOver()` 在 `:45-55`（含 `err = errorRate*(t1-validFrom)` 膨胀）；全仓 grep 显示两者除自身定义外无任何调用方。
- 后果：PHASE9-DYNAMIC-MODEL 里验证的"预测误差膨胀"只存在于独立测试/文档，未进动态 CCD。预测有误差时窄相仍按无误差的标称轨迹判定，存在漏检风险。
- 结论：假象属实，未修。

### 假象 3. 球-球解析分支未用 `ContactPolicy`
**状态：`[已核实·仍未修]`**
- `DynamicCollisionDetector.sweep` 签名带 `ContactPolicy policy`（`:35`），但球-球分支 `:58-60` 调用 `analyticSphereSphere(sa, sb, agentStart.translation(), obstacle.transformAt(t0).translation(), relativeVelocity, t0, t1)`——**未传 policy**。
- `analyticSphereSphere`（`:72-87`）无 policy 参数：`c <= 0` 直接 `hit(t0)`（`:77`，把初始接触当碰撞）、`disc < 0` noHit（`:82`）、`tau` 在窗内即 hit（`:85-86`）——等价于硬编码 `TOUCHING_IS_COLLISION`。
- 对比静态 CCD 的 `sweepSphereSphere`（`collision/ContinuousCollisionDetector.java:177-214`）有 policy 形参，并在 `:207-212` 对相切置 `tPen=NaN`，使 `ALLOW_TOUCHING` 放行。动态解析分支缺此逻辑。
- 结论：假象属实，未修。

### 假象 4. `TrajectoryValidator` 硬编码 agentR=0.3
**状态：`[已核实·仍未修]`**
- `trajectory/TrajectoryValidator.java:49`：`double agentR = 0.3;`；`:50`：`Sphere agent = new Sphere(agentR);`
- 构造器 `:19-22` 只吃 `VelocityProfile`，无 agent 碰撞形状/半径参数——验证用固定球代替真实 agent footprint。
- 探针 D4：`agentR=0.3` vs 障碍球 `R=0.35`，路径穿过球心距离 0.5（`0.3+0.35=0.65>0.5` 应命中）→ 结果 `valid=false`（命中），但用的是硬编码球而非真实形状；若真实 agent 更小/更大，判定会偏离。
- 结论：假象属实，未修。

### 假象 5. `TrajectoryValidator` 的 `t0`/`t1` 未真正参与验证
**状态：`[已核实·仍未修]`**
- `validate(Trajectory traj, List<DynamicObstacle> obstacles, double t0, double t1)`（`:33`）方法体内 **`t0`/`t1` 从未被引用**。实际使用：时间递增检查用 `pts.get(i).time()`（`:36,39`）；段碰撞用 `s0=a.time(), s1=b.time()`（`:53,:56`）传入 CCD；预测窗检查用 `obs.validFrom()/validTo()`（`:54`）。
- 探针 D5：同一轨迹同一障碍，`validate(t2,obs,0,1)` 与 `validate(t2,obs,99,100)` 结果完全相同（均 `false`，同 reason `"dynamic collision at t=0.0 segment 1"`）——`t0/t1` 是死参数。
- 结论：假象属实，未修。

### 假象 6. `TrajectoryPoint.velocity` 与段速度语义不一致；只检查第二个点起的速度
**状态：`[已核实·仍未修]`**
- 语义不一致：`TrajectoryGenerator.generate` 把"该点出发的下一段速度"存进当前点（`:44-62` 计算下一段 `dir` 的 `vel`，`:64` 存入点），末点 `velocity=ZERO`（`:41`）；而 `TrajectoryValidator` 段碰撞用 `(b.position-a.position)/(b.time-a.time)` 另算"段速度"（`:47`）。两套语义并存，验证的碰撞速度与点的 `velocity` 字段不是同一量。
- 只查第二个点起：速度上限循环 `for (int i = 1; i < pts.size(); i++)`（`:37`），检查 `p.velocity().length() > vp.maxSpeed()`（`:40`）从 `i=1` 开始，**跳过第 0 个点的速度检查**。
- 结论：假象属实，未修。

### 假象 7. `TrajectoryGenerator.generate` 的 `env` 参数是死参数
**状态：`[已核实·仍未修]`**
- `generate(Path path, EnvironmentSnapshot env)`（`:31`）：全文件 `env` 仅出现在 import（`:3`）与签名（`:31`）。生成用 `path.environmentRevision()`（`:76`），验证用构造时注入的 validator（`:77`，`ignoreRevision=true`），完全不碰 `env`。
- 探针 D1：validator 建在 `s2(rev=2)`，却以 `generate(p, s1(rev=1))` 调用 → `validated=true, fallback=null`；同一 `Path(rev=1)` 直接 `validate` 对 `s2` → `valid=false`（revision 1≠2）。证明 `env` 被忽略。
- 结论：假象属实，未修。

### 假象 8. `MotionState` 恒 `GROUNDED` 硬编码
**状态：`[已核实·仍未修]`**
- `TrajectoryGenerator.java:64` 与 `:84`（fallback 分支）两处 `new TrajectoryPoint(..., MotionState.GROUNDED, ...)` 硬编码；无重力积分、无 `AIRBORNE` 转换。
- 真实 `MotionStateMachine`（`motion/MotionStateMachine.java:38-74`）有 GROUNDED/AIRBORNE 与重力积分、扫掠落地，但全仓零调用方（ORPHAN，见 §1 计数）。
- 结论：假象属实，未修。

### 假象 9. 动态类与静态主链互不调用
**状态：`[已核实·仍未修]`**
- 静态主链（§1）全部经 `GeoPath3D` → `GridSearchPlanner`/`DirectPathPlanner` → `PathValidator`/`ProfileMotionChecker` → 静态 `CollisionDetector`/`ContinuousCollisionDetector`，无任何 `dynamic`/`trajectory` 类。
- `DynamicCollisionDetector` 仅被 `TrajectoryValidator.java:17,21,56` 引用；`TrajectoryValidator` 零调用方；`TrajectoryGenerator` 零调用方；`DynamicWorld` 零调用方；`DynamicObstacle`/`ConstantVelocityObstacle` 仅被动态 CCD/validator 引用。
- 结论：假象属实，未修——动态支线是完整孤立子系统，静态主链能力不变。

### 汇总
| # | 假象 | 状态 | 关键行号（快照 `76244ee`） |
|---|---|---|---|
| 1 | 未知运动当静止 | 仍未修 | `DynamicCollisionDetector.java:50-53` |
| 2 | errorAt/boundsOver 未入窄相 | 仍未修 | `DynamicCollisionDetector.java:34-69`（无调用）+ `ConstantVelocityObstacle.java:35-55` |
| 3 | 球-球解析未用 policy | 仍未修 | `DynamicCollisionDetector.java:35,58-60,72-87` |
| 4 | agentR 硬编码 0.3 | 仍未修 | `TrajectoryValidator.java:49-50` |
| 5 | t0/t1 死参数 | 仍未修 | `TrajectoryValidator.java:33,36-56` |
| 6 | velocity 语义冲突 + 跳过 i=0 | 仍未修 | `TrajectoryGenerator.java:41,44-64` + `TrajectoryValidator.java:37,40,47` |
| 7 | env 死参数 | 仍未修 | `TrajectoryGenerator.java:3,31,76-77` |
| 8 | 恒 GROUNDED | 仍未修 | `TrajectoryGenerator.java:64,84`；`MotionStateMachine.java:38-74` 未接 |
| 9 | 动态/静态互不调用 | 仍未修 | §1 调用图 + 全仓引用计数 |

**九条全部属实、全部未修**，与 PHASE9-REPORT.md §3 的 P9-2/P9-3/P9-4（env 死参数、GROUNDED 硬编码、动态类未接主链）"已发现未修"一致；其余六条为本阶段新增逐行确认的具体缺陷。

---

## 3. 已实现但未接入主链的类（基于快照引用计数）

| 类 | 实现程度 | 主链接入 | 依据 |
|---|---|---|---|
| `DynamicCollisionDetector` | 双方恒速 CCD + 球-球解析，完整 | 未接入 | 仅 `TrajectoryValidator` 引用；无 Planner/CollisionWorld/PathValidator 引用 |
| `TrajectoryValidator` | 逐段动态碰撞+运动学检查，完整 | 未接入 | 全仓零调用方（ORPHAN） |
| `TrajectoryGenerator` | 梯形速度+转弯限速+fallback，完整 | 未接入 | 全仓零调用方（ORPHAN） |
| `DynamicObstacle`/`ConstantVelocityObstacle` | 接口+恒速实现+误差模型，完整 | 未接入 | 仅动态 CCD/validator 引用；未入 `EnvironmentSnapshot` 索引 |
| `DynamicWorld` | 原子快照发布，完整 | 未接入 | 全仓零调用方（ORPHAN） |
| `MotionStateMachine` | GROUNDED/AIRBORNE+重力+扫掠落地，完整 | 未接入 | 全仓零调用方（ORPHAN） |
| `TimeAwarePlanner` | 时间感知原型（自述非替代几何 A*） | 未接入 | 全仓零调用方（ORPHAN） |
| `PathReplanner`/`AnytimePlanner`/`PathOptimizer`/`ConfigSpaceView`/`LineOfSight` | 各自实现 | 未接入 | 全仓零调用方（ORPHAN） |

说明：`TemporalEnvironment` 类在快照中不存在，无可接入对象（见 §0）。

---

## 4. 未执行 / 未验证项及原因

| 项目 | 状态 | 原因 |
|---|---|---|
| 审计并行漂移后的工作副本 | `[未执行+原因]` | 任务要求固定快照；漂移文件非 `76244ee`，不纳入本快照结论 |
| 把动态类接入主链的改法验证 | `[未执行+原因]` | 需改源码+架构决策，本阶段禁止 |
| 完整 JUnit 套件复跑 | `[未执行+原因]` | 本阶段聚焦架构审计；134/134 属 PHASE9 既有结论，不写为本阶段实测 |
| 大规模/多 agent 动态场景压测 | `[未执行+原因]` | 本地 ≤3G、禁 daemon；且主链无动态链可压测 |
| 加减速/旋转 CCD | `[不适用]` | 快照无加速度 API、旋转明确拒绝（Phase-5 结论） |

---

## 5. 数据真实性声明

- 本文每条 `[已核实]` 结论均由 S1（快照 `76244ee` 逐行源码）核对；关键动态行为由 S3 探针（`/tmp/p10-probe/AuditProbe.java`，驱动 `/tmp/p10-audit-out` 真实项目类，`-Xmx512m`，退出码 0）实测，输出原文写入 §2 各条。
- **快照一致性可复核**：`git show HEAD:<file>` 与 `/tmp/p10-audit-src/<file>` 逐文件无差异；`md5sum` 汇总一致；HEAD=`76244ee`。工作副本漂移已如实记录，未把漂移后代码冒充快照。
- 未编造任何实测数字；未执行项逐条写明原因。引用计数用全仓 `grep -rlw` 得出，ORPHAN 定义明确（除自身定义外零引用）。
- 本文是本阶段唯一写入的仓库文件；未改源码、未推 git。审计期间工作副本的其它变化均为并行 agent 产物，非本阶段产物。
