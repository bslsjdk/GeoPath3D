# 第九阶段：真实源码架构审计报告（动态/时间能力沿调用链逐层核查）

> 范围声明：本文**只审计当前工作副本的真实源码行为**，只写本文件；不改源码、不改其它文件、不推 git。所有临时实验写在 `/tmp`，未触碰项目源码。
> 基线说明：任务下发基线 `78c5c6a`（phase8）；**审计进行中，并行代理把动态类提交为 `e7e802e`，当前 `git rev-parse --short HEAD` = `e7e802e`**。本文所有行号以审计结束时工作副本为准。关键事实：任务基线里**没有任何**真正的动态碰撞/动态障碍/轨迹验证代码；`e7e802e` 新增了这套类，但**它们没有接入主规划/验证链**（`DynamicCollisionDetector` 仅被 `TrajectoryValidator` 调用，而 `TrajectoryValidator` 全仓无调用方），因此"主链层面动态规划仍未实现"的结论不变。
> 环境：JDK `21.0.13.1`，手机 proot ≤3G 内存，禁止 Gradle daemon；主类编译 `find src/main/java -name '*.java' > /tmp/p9-audit-sources.txt && javac -proc:none -Xlint:none -d /tmp/p9-audit-out @/tmp/p9-audit-sources.txt`（退出码 0）。探针 `/tmp/p9-probe/ArchProbe.java`，`java -Xmx512m`，退出码 0。
> 状态标记：`[已验证]`（源码逐行可核 / 本报告内探针实测）/ `[部分验证]` / `[已发现问题]` / `[已跟踪·主链未接入]`（`e7e802e` 新增但未被 Planner/Validator/CollisionWorld 调用）/ `[设计结论]` / `[未执行+原因]` / `[与X文档不一致]`。
> **任务书称"6 问题"但实际列了 7 条编号（1–7）；本文逐条回答全部 7 条，不遗漏。**

## 0. 数据来源与调用链现状

| 编号 | 来源 | 内容 |
|---|---|---|
| S1 | 指定源码（逐行阅读，任务基线已跟踪） | `dynamic/DynamicWorld.java`、`environment/{EnvironmentSnapshot,CollisionObject,CollisionWorld}.java`、`collision/{CollisionDetector,ContinuousCollisionDetector,SweepResult}.java`、`trajectory/{Trajectory,TrajectoryPoint,TrajectoryGenerator,TimeAwarePlanner}.java`、`replan/PathReplanner.java`、`validation/PathValidator.java`（旁证 `ProfileMotionChecker.java`）、`movement/MovementProfile.java`、`motion/MotionStateMachine.java`、`path/Path.java`、`trajectory/VelocityProfile.java` |
| S2 | `e7e802e` 新增源码（并行代理 `p9-ccd`/`p9-temporal` 产物，只读，非本阶段产物） | `dynamic/{DynamicObstacle,ConstantVelocityObstacle}.java`、`collision/{DynamicCollisionDetector,DynamicSweepResult}.java`、`trajectory/TrajectoryValidator.java` |
| S3 | `/tmp/p9-probe/ArchProbe.java` | 驱动 `/tmp/p9-audit-out` 中真实项目类的探针（快照可变性、静态/动态 CCD、轨迹验证） |
| S4 | `git status --short` / `git ls-tree -r --name-only HEAD` / `stat` / `git log --oneline` | 基线跟踪状态、并发提交识别、修改时间核对 |
| S5 | 既有文档 | `docs/PHASE2-DYNAMIC.md`、`PHASE5-TRAJECTORY.md`、`PHASE6-ARCHITECTURE-AUDIT.md`、`PHASE7-ARCHITECTURE-AUDIT.md`、`PHASE8-REPORT.md`、`PHASE9-DYNAMIC-MODEL.md` |

### 0.1 主链调用图（全部静态、单时刻，未包含 S2 动态类）

```
DynamicWorld.apply/put  ──发布不可变快照(revision+1)──> EnvironmentSnapshot
  [dynamic/DynamicWorld.java:33-57]                    [environment/EnvironmentSnapshot.java:16-57]
        │                                                    │ 单时刻 objects + 一次性空间索引
        └──────────────> CollisionWorld(快照只读视图) <────────┘
                          [environment/CollisionWorld.java:17-74]
                             ├─ queryAabb :37-45（宽相）
                             └─ testCollision :47-69 → detector.test(o.shape(), o.transform()) :57
                                    └─ CollisionDetector（"Stateless static", :19-23）
        Planner: GridSearchPlanner / TimeAwarePlanner
          → checker = ProfileMotionChecker [:43-87] → ccd.sweep(shape,start,chunk,o.shape(),o.transform()) :80
          → PathValidator.validate(Path) [:57-114] → sweepAgainstEnvironment :143-153（o.transform() 静态）
        Path（纯几何 + revision）──> TrajectoryGenerator.generate(Path, env) ──> Trajectory
                                    [trajectory/TrajectoryGenerator.java:31-88]（env 参数未使用）

S2 动态支线（e7e802e 新增，尚未接入上面任何一环）：
  DynamicObstacle / ConstantVelocityObstacle  →  DynamicCollisionDetector.sweep（双方恒速）
                                              →  TrajectoryValidator.validate(Trajectory,...)（全仓无调用方）
```

**贯穿主链的 4 个事实**：① 整条链只持有一个 `EnvironmentSnapshot`（单时刻）；② 障碍只有 `CollisionObject.transform`（单个静态变换，`environment/CollisionObject.java:10,19`）；③ CCD 只有"一个运动体 vs 一个静止障碍"的一个相对平移向量；④ 时间/速度/运动状态不在 `Path`/`MovementProfile` 中，只在游离的 `trajectory`/`motion` 层。**类名含 `Dynamic` / `TimeAware` 不等于动态规划已实现**——`DynamicWorld` 只做离散快照发布，`TimeAwarePlanner` 自述为原型（`trajectory/TimeAwarePlanner.java:16-17`）。

---

## 1. 七问逐条回答（每条标状态 + 源码行号依据）

### Q1. 当前是否存在真正的动态碰撞检测？

**答：任务基线没有；`e7e802e` 新增了双方运动的 CCD 类，但未接入主链，主链能力不变。**

- `[已验证] 基线为静态：`DynamicWorld`（`dynamic/DynamicWorld.java:17-58`）只有 `AtomicReference<EnvironmentSnapshot>` + `revision` + 写锁（`:18-21`）；"移动"= `put(同 id 新 transform)`（`:47`）离散覆盖，无时间轴、无速度、无预测。`CollisionObject` 是 `record(id, shape, transform, metadata)`（`environment/CollisionObject.java:10`），`worldBounds()` 只算该单变换（`:19`）。`CollisionDetector` 类注释明确 "Stateless static collision detector"（`collision/CollisionDetector.java:19-23`）。`CollisionWorld.testCollision` 把 agent 与障碍各自**一个** transform 送入窄相（`environment/CollisionWorld.java:57`）。`PathValidator.sweepAgainstEnvironment` 用 `o.transform()` 静态值（`validation/PathValidator.java:148`）。
- `[已验证] 探针：静态 `ccd.sweep` 只需一个 translation，命中 `tContact=0.37`（S3）。
- `[已跟踪·主链未接入] `collision/DynamicCollisionDetector.java:21-88` 实现"双方恒速运动"的相对系 CCD（详见 Q2）；`git log` 确认由 `e7e802e` 引入（S4）。全仓引用 grep：`DynamicCollisionDetector` 仅出现在自身与 `TrajectoryValidator.java:17,21`；`TrajectoryValidator` 全仓无调用方；`CollisionWorld`/`PathValidator`/`GridSearchPlanner`/`TimeAwarePlanner` 均不引用 S2 任何类。**主链的动态碰撞检测仍不存在。**
- 结论状态：`[已验证]`（主链无）+ `[已跟踪·主链未接入]`（有独立实现类）。

### Q2. CCD 是否支持双方同时运动？

**答：基线 CCD 不支持；`e7e802e` 的 `DynamicCollisionDetector` 支持（仅恒速、固定朝向），但未被主链使用。**

- `[已验证] 基线签名只给一个运动体：`ContinuousCollisionDetector.sweep` 参数是 `sweep(Shape3D moving, Transform3D start, Vector3 translation, Shape3D obstacle, Transform3D obstacleTransform, ContactPolicy)`（`collision/ContinuousCollisionDetector.java:34-35`）——**只有一个 `translation`**（运动体位移），障碍是**一个固定 `obstacleTransform`**。类注释 "fixed-orientation translation"（`:18`）；旋转一律 `unsupported`（`:46-55`）。四个分支 `sweepAabb :116-174`、`sweepSphereSphere :177-207`、`sweepSphereBox :210-263`、`sweepObbObb :266-316` 都以单一相对平移对静止障碍求解。数学上它能表达"把相对速度手工塞进一个 translation"，但主链从不这么做（Q1 证据）。`SweepResult` 的 t 是 `[0,1]` 相对比例（`collision/SweepResult.java:6-8,14-15`），不是绝对时间。
- `[已跟踪·主链未接入] `DynamicCollisionDetector.sweep`（`collision/DynamicCollisionDetector.java:34-69`）接收 `agentVelocity` + `DynamicObstacle` + 绝对窗 `[t0,t1]`；`obsVel = obstacle instanceof ConstantVelocityObstacle ? cvo.velocity() : ZERO`（`:52-54`），`relativeVelocity = agentVelocity - obsVel`（`:54`），`translation = relativeVelocity * dt`（`:55`），再复用静态 CCD（`:62`）→ 对恒速直线**精确**；球-球另有独立解析二次式（`:72-87`）。限制：窗外 `unsupported`（`:40-42`）、旋转 `unsupported`（`:45-48`）、非 `ConstantVelocityObstacle` 实现被当静止（`:52-53`，可能不安全）。探针实测 `supported=true, hit=true, t=0.925`（S3）。
- 结论状态：`[已验证]`（基线不支持）+ `[已跟踪·主链未接入]`（独立类恒速支持）。

### Q3. 当前轨迹是否能被动态环境验证？

**答：主链不能。`TrajectoryGenerator` 的 `env` 参数是死参数；验证用的是注入 validator 的静态快照。新增的 `TrajectoryValidator` 能验证动态障碍，但无调用方且用硬编码球半径。**

- `[已验证] `TrajectoryGenerator.generate(Path path, EnvironmentSnapshot env)`（`trajectory/TrajectoryGenerator.java:31`）：grep 全文 `env` 只出现在 import（`:3`）、签名（`:31`）和 `path.environmentRevision()`（`:76`，并没有用 `env`）——**`env` 从未被使用**。生成的 Path 用原路径 revision（`:76`），`validator.validate(generated, true)`（`:77`）传 `ignoreRevision=true` 跳过 revision 检查，校验的是构造时注入的 validator 所持静态 `CollisionWorld`，与 `env` 无关。探针：`generate(p, s1 rev=1)` 而 validator 建在 `s2 rev=2` 上 → `validated=true`（env 被忽略）；同一 `PathValidator.validate(oldPath)` → `valid=false, reason=[revision 1 != snapshot 2]`（S3）。
- `[已验证] 验证器只吃 `Path` 不吃 `Trajectory`：`PathValidator.validate(Path, boolean)`（`validation/PathValidator.java:57-114`）无时间参数。`Trajectory` 仅存 `points/duration/sourcePath/validated/fallbackReason`（`trajectory/Trajectory.java:8-35`），`duration` 取末点时间（`:25`）；`TrajectoryPoint` 有 `time/velocity/motionState/heading`（`trajectory/TrajectoryPoint.java:7-12`），但 `TrajectoryGenerator` 把 `motionState` 恒置 `GROUNDED`（`:64,84`），不做重力/跳跃。`MotionStateMachine`（`motion/MotionStateMachine.java:38-74`）虽有真实 GROUNDED/AIRBORNE 与重力，但全仓仅有自身定义与测试引用，**未接入轨迹/验证链**（grep）。
- `[已跟踪·主链未接入] `trajectory/TrajectoryValidator.java:15-64`：`validate(Trajectory, List<DynamicObstacle>, t0, t1)`（`:33`）逐段用动态 CCD 查动态障碍（`:44-60`），检查时间严格递增（`:39`）、速度上限（`:40`）、预测窗（`:54-55`）。但：全仓无调用方、agent 用**硬编码半径 0.3 的球**（`:49`）而非真实碰撞形状，`e7e802e` 引入。
- 结论状态：`[已验证]`（主链不能）+ `[已跟踪·主链未接入]`（有独立验证器）。

### Q4. EnvironmentSnapshot 是否只能表示单一时刻？

**答：是。确认无时间维，时间演化靠外部离散重新发布。**

- `[已验证] 字段只有 `revision / objects / spatialIndex / worldBounds`（`environment/EnvironmentSnapshot.java:17-20`），无 time、无 `transformAt(t)`、无 `boundsOver`。构造时按对象**单时刻** `worldBounds()` 一次性建 `UniformGridSpatialIndex`（`:33-43`），之后只读。
- `[已验证] `DynamicWorld.apply/put/remove/replaceAll`（`dynamic/DynamicWorld.java:33-57`）每次 `revision+1` 并 `current.set(fresh)`（`:42,54`），产生的是**一串单时刻快照**，不是连续时变模型。探针：同一 world 中 `s1.rev=1, obj1.x=10`，`put` 后 `s2.rev=2, obj1.x=20`——两个独立快照，旧快照不变（S3）。`e7e802e` 新增的 `DynamicObstacle` 是旁支接口，**并未改变 `EnvironmentSnapshot` 的字段**。
- 结论状态：`[已验证]`。

### Q5. 动态障碍物预测数据应该放在哪一层？

**答：不应放进 `EnvironmentSnapshot`/`CollisionObject`（单时刻、静态索引），应独立成"时间感知障碍模型层"，被动态 CCD 与轨迹验证层消费。**

- `[已验证] 源码分层约束：`EnvironmentSnapshot` 索引按单时刻 `worldBounds()` 建（`environment/EnvironmentSnapshot.java:37-43`）；`CollisionObject` 只有单 transform（`environment/CollisionObject.java:10`）。把预测塞进这两层会让一次性空间索引失效。
- `[设计结论] 放置方案（依据现有分层）：`① 预测契约放独立 `DynamicObstacle` 接口——`transformAt(t)/boundsOver(t0,t1)/validFrom()/validTo()/errorAt(t)`；② 具体运动模型放实现类，含 `velocity`、`errorRate` 与保守 `boundsOver`；③ 消费方在碰撞层（相对系 CCD）与轨迹验证层（按 `[t0,t1]` 逐段校验）；④ `DynamicWorld` 继续只做"最新观测真值"的离散发布，预测锚定某 revision 的 `validFrom`，新 revision 到达时重置基准、不累积旧误差。
- `[已跟踪·主链未接入]` `dynamic/DynamicObstacle.java:12-21`（接口）与 `dynamic/ConstantVelocityObstacle.java:9-57`（`errorAt :35-38`、`boundsOver :45-54`）正是这一设计的实例，但仍未接 `EnvironmentSnapshot` 索引——索引仍按单时刻 `worldBounds()` 构造；接索引需改源码，本阶段禁止，未执行。
- 结论状态：`[设计结论]` + `[已跟踪·主链未接入]`（接口实现存在但未接索引）。

### Q6. 时间参数是否能与运动状态保持一致？

**答：主链不能——时间由速度曲线分配、运动状态被硬编码、二者不在同一层。独立验证器只做部分一致性检查。**

- `[已验证] `TrajectoryPoint` 同时有 `time/velocity/motionState/heading`（`trajectory/TrajectoryPoint.java:7-12`），但 `TrajectoryGenerator` 把 `motionState` 恒写 `GROUNDED`（`trajectory/TrajectoryGenerator.java:64,84`），时间由梯形速度/转弯限速推进（`:39-71`），没有重力积分、没有 AIRBORNE 转换。真实 `MotionStateMachine`（`motion/MotionStateMachine.java:38-74`）独立存在但未接入（grep 仅自身+测试）。`MovementProfile` 无速度/重力/时间字段（`movement/MovementProfile.java:15-26`），`Path` 无时间字段（`path/Path.java:19-25`）。
- `[已验证] `TimeAwarePlanner` 的"时间"是标量代价 `dist/vmax + turn·|Δθ|/ωmax`（`trajectory/TimeAwarePlanner.java:19-20,101-109,117-120`），其状态 `Key(ix,iy,iz,h)`（`:55`）没有速度大小、没有 motionState、没有连续时间；目标边转向惩罚在本基线已补齐（`:102-108`，PHASE7 审计曾发现约 0.56s 漏算）。这不是与运动状态一致的时间戳。
- `[已跟踪·主链未接入]` `TrajectoryValidator` 仅检查时间严格递增（`:39`）与速度上限（`:40`），且用固定球半径（`:49`），是部分一致性，非物理耦合。
- 结论状态：`[已验证]`（主链不一致）+ `[已跟踪·主链未接入]`（部分原型检查）。

### Q7. 现有 TimeAwarePlanner 是否能直接扩展？

**答：不能直接扩展。它是状态定义、代价模型、环境耦合都不同的 PHASE-6 原型，扩展接近重写。**

- `[已验证] 自述："Minimal time-aware planner prototype (PHASE 6). NOT a replacement for the geometric A*."（`trajectory/TimeAwarePlanner.java:16-17`）。
- `[已验证] 状态不同：`Key(ix,iy,iz,h)`（`:55`），8 个水平方向、同格点高度扩展（`:111-114`），无垂直移动、无虚拟起终点、无速度大小、无 motionState、无时间索引。主规划器是 position-only（PHASE7 审计）。
- `[已验证] 静态环境：`plan(..., EnvironmentSnapshot env, ...)`（`:67`）在入口建一个 `CollisionWorld`（`:68`）与固定 checker/validator（`:69-71`），无预测窗、无 `DynamicObstacle`、无时间变障碍。要支持动态需把 time 维加进 Key、消费预测、接 `VelocityProfile`，非参数调整。
- `[已验证] 终止判据 `open.peek().f >= bestGoalTime`（`:90`）依赖 `h=dist/vmax`（`:144`）可采纳；新增时间维后可采纳性需重证。另 PHASE8 已记录搜索上下文不可复用、节点不重开、revision 无缓存作废（`PHASE8-REPORT.md §7`），扩展为 anytime/动态同样受阻。
- 结论状态：`[已验证]`（不能直接扩展）。

---

## 2. 源码与文档不一致 / 差异记录

| # | 文档说法 | 源码事实（以源码为准） | 状态 |
|---|---|---|---|
| D1 | `PHASE2-DYNAMIC.md §2.3`："局部重规划明确未实现，全仓无 replan 命中" | 该结论在 phase-2 当时成立；当前基线已有 `replan/PathReplanner.java:25-108`（前缀保留+局部修补+全量回退）。属**文档过时**而非当前错误 | `[与P2文档不一致]`（时点差异） |
| D2 | `PHASE6-ARCHITECTURE-AUDIT.md §0/§2 Q5`：`trajectory` 包是"未跟踪新文件" | 基线 `78c5c6a` 下 `git ls-tree` 确认 5 个 trajectory 文件**已跟踪**（PHASE7 审计已记录此事实变化） | `[与P6文档不一致]`（事实变化） |
| D3 | `PHASE5-TRAJECTORY.md §6`：时间感知 A* / 真实轨迹"未执行+原因" | 基线确有 `TimeAwarePlanner`（原型）与 `TrajectoryGenerator`（时间参数化），但均非"真实时间感知 A*"；文档对"未做完整实现"的判断仍成立，只是术语上需区分"原型存在" | `[部分不一致]` |
| D4 | `PHASE9-DYNAMIC-MODEL.md §0/§5`（`e7e802e` 引入）：`DynamicObstacle` 是"设计结论、当前 S1 无此类型"，且声明"不编译、不担保 S4 并行文件" | 同一提交已包含 `DynamicObstacle`/`ConstantVelocityObstacle`/`DynamicCollisionDetector` 实现。本文审计时这些类已跟踪，故以源码为准记录其真实行为；两文档属**同阶段并发产物**，互不担保 | `[与P9并行文档不一致]`（并发时点） |
| D5 | 任务书提示"不能因类名含 Dynamic/TimeAware 就认定动态规划已实现" | 与源码一致：`DynamicWorld` 仅离散快照、`TimeAwarePlanner` 自述原型；真正的双方运动 CCD 虽已在 `e7e802e` 实现，但未接主链 | `[已验证]`（提示成立） |

---

## 3. 未执行 / 未验证项及原因

| 项目 | 状态 | 原因 |
|---|---|---|
| 把 `DynamicObstacle` 接入 `EnvironmentSnapshot` 空间索引并端到端验证 | `[未执行+原因]` | 需改源码（索引键改 `boundsOver(规划窗)` 并随窗重建），本阶段禁止改源码 |
| 把 `DynamicCollisionDetector` / `TrajectoryValidator` 接入 Planner/PathValidator 主链 | `[未执行+原因]` | 需改源码且涉及架构决策，本阶段禁止改源码；当前它们仅是孤立实现类 |
| 完整 JUnit 套件复跑 | `[未执行+原因]` | 本阶段聚焦静态架构审计；119→131 是 PHASE8/并行代理既有结论，不写为本阶段实测。探针仅验证本文引用的具体行为 |
| 大规模/多 agent 动态场景压力测试 | `[未执行+原因]` | 本地 ≤3G、禁 daemon；且主链无动态链可压测 |
| `DynamicCcdTest` / `TrajectoryValidatorTest` 结果核对 | `[未执行+原因]` | 非本阶段产物，未纳入本次验证口径 |

---

## 4. 数据真实性声明

- 本文所有 `[已验证]` 结论均可由 S1 逐行源码核对，或由 S3 探针（`/tmp/p9-probe/ArchProbe.java`，驱动 `/tmp/p9-audit-out` 中真实项目类，`-Xmx512m`，退出码 0）复核；探针输出关键行已写入 Q1/Q2/Q3。
- S2 全部文件在审计期间由并行代理提交为 `e7e802e`（S4 `git log`/`ls-tree` 确认），**已跟踪但未被主规划/验证链调用**；本文一律标 `[已跟踪·主链未接入]`，不冒充"主链已交付"。行号以审计结束时工作副本为准，后续并发改动可能使其漂移。
- 未编造任何实测数字；未执行的项已逐条写明原因。
- 本文是本阶段唯一写入的仓库文件；未改源码、未推 git。审计期间 `git status` 的其它变化（新增 `docs/PHASE9-CCD.md`、`regression/DynamicDifferentialTest.java` 等未跟踪文件）均为并行代理产生，非本阶段产物。
