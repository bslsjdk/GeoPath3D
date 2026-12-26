# GeoPath3D 第一轮报告（阶段 0 审计 + 阶段 1 接口方案）

- 仓库：`bslsjdk/GeoPath3D`
- 日期：2026-12-27
- Agent：A（GeoPath3D）
- 基线：`bootstrap` @ `60aebf10fb`（Phase37 收尾）
- 工作分支：`joint/interface-v1`（含契约草案 rev3、审计文档、旧适配子工程归档移除提交）
- 关联契约：`docs/INTEGRATION_CONTRACT.md`（rev3 修订版，已采纳 mc-ai 5 条评审意见）
- 旧适配归档分支：`archive/mc-fabric-adapters-20261227` @ `60aebf10fb`

## 1. 仓库实际状态（阶段 0）

| 项 | 实际值 |
|---|---|
| 默认分支 | `bootstrap` |
| 当前 HEAD | `60aebf10fb`（2026-12-26T15:18:35Z） |
| 工作区（本地主 checkout） | 干净（旧 `phase27` 分支仅作历史 checkout；本轮工作用 worktree `/tmp/gp3-joint`） |
| 远程分支 | `bootstrap`、`joint/interface-v1`（本轮新建，d09f222 起）、`archive/mc-fabric-adapters-20261227`（本轮归档） |
| 开放 PR | 0 |
| 最近 Actions | 全部在 `60aebf10fb` 上 success：`fabric-adapter` 51967107424、`benchmark-phase2` 51967107418、`benchmark` 51967107373、`fabric-client-autonav` 51967107370、`fabric-client-selftest` 51967107367（另有 build 等） |
| 根构建 | 纯 Java 21 + JUnit 6.1.3；`settings.gradle` 只含根工程 |
| 源码规模 | `src/main/java` 171 个 Java 文件；`src/test/java` 119 个测试文件 |
| 核心测试 | 本地重跑（移除旧适配子工程后，javac + junit-console，`-Xmx512m`）：**640/640 通过，0 失败**（耗时约 363s）；新增 `ProtocolVersionTest` 2/2 通过（合计 642） |

### Phase34 之后实际发生的变化（核对结果）

Phase34 基线 `4bb77f4` 到 `bootstrap` `60aebf1` 共 **31 个提交**，对应三个已完成阶段：

- **Phase35**（`dd45be3` 报告）：动态规划器性能优化（profiling 驱动、热路径减分配、取消检查）、
  A*/SIPP 对比与等待安全区间、Phase26/27 验收 harness 稳定性修复。
- **Phase36**（`629b1e4` 报告）：执行器可靠性与恢复闭环修复（输入接管/释放、AutoJump 恢复、偏离
  PAUSED 生命周期、空中恢复 continuation 索引、TimedPath/动态 revision 发布门禁、区块生命周期与
  取消语义）。
- **Phase37**（`60aebf1` 报告）：全链路性能优化与真实手机验证。云端真实客户端（Xvfb + Mesa 软件
  GL，Render Distance 4）11/11 场景通过（run `51964686905`），主线程执行阶段 P50 约 0.1–0.35ms，
  采集分片 P50 425–833µs；真实手机（aarch64）核心链路实测，但**手机端真实 Minecraft 客户端
  JSON 未采集**（报告已如实标注）。核心测试 640/640（636 基线 + 4 项优化正确性测试）。

未发现 Phase35 之后的未提交/未合并分支；本轮**没有启动旧 Phase35 工作**（Phase35 已历史完成）。

## 2. 现有能力审计（对照任务书 §7 / §8）

### 2.1 已实现且可直接集成

- **空间/几何/碰撞**：`math`/`geometry`/`collision`（静态 + 连续 CCD，解析 sphere-box 等，独立参考
  差分验证）、`configspace`、`spatial`、`environment`、`support`（SupportModel/SupportSurface）。
- **路径规划**：`GeoPath3D.plan/direct/validate`（A*、Dijkstra、DirectPath、Theta*/Lazy 系列、
  SearchBudget/CancellationToken），`Path`/`PathSegment`/`PathValidator` 独立验证。
- **动作规划**：`ActionKind` = WALK/STEP_UP/STEP_DOWN/JUMP/FALL/LAND/WAIT，`ActionTrajectory` 逐 tick
  样本（position/velocity/onGround/Control），`MotionParameters.minecraftDefaults()`，动作验证与
  参考差分。
- **动态环境**：`EntityObservation`/`EntityMotionTracker`/`EntityPrediction`（恒速/有界加速度/
  UNKNOWN，误差膨胀）、`TemporalActionPlanner`（时间扩展 A*/Dijkstra + WAIT）、`SippActionPlanner`、
  `TemporalActionValidator`、`RunningDynamicMonitor`、`DynamicRevision`/`DynamicAdapter`。
- **失效与恢复**：`RegionVersion`/`ChunkCoverage`/`WorldChangeLog`/`PathVersionGate`、
  `IncrementalSnapshotCollector`（≤1024 块/tick 分片、版本一致性）、`NavigationCoordinator`
  （异步规划 + 发布门禁）、`NavigationExecutionController`（IDLE/READY/RUNNING/PAUSED/ARRIVED/
  STALE/FAILED/STOPPED，逐 tick Input→Output）、`RecoverySession`（BrakePlanner/AirborneRecovery/
  ReplanTransaction/ReplanRetryPolicy，有界重试与失败原因）。
- **世界状态契约**：`WorldStateSource`（chunkState、collisionShapeAt 多盒、surfacePropertiesAt、
  版本/生命周期/世界身份/变更历史）。

### 2.2 需要改进/补齐（对照任务书）

| 任务书要求 | 现状 | 处理 |
|---|---|---|
| §7.2 精确空间定位（WORLD_POSITION/BLOCK_CENTER/CORNER/EDGE/FACE/SURFACE_POINT/RELATIVE/ENTITY/REGION/CUSTOM_GEOMETRY） | **未实现**，只有 Vector3 起点/终点 | 契约 §11 定接口；阶段 6 实现 GoalSpec/GoalResolver |
| §7.3 移动模式（SPRINT/SNEAK/SWIM/CLIMB/STOP/LOOK_AT） | 仅 WALK/STEP_UP/STEP_DOWN/JUMP/FALL/LAND/WAIT；ground profile 排除水/熔岩/飞行/游泳/骑乘 | STOP/LOOK_AT 归执行层原语；SPRINT/SNEAK 阶段 6 评估；SWIM/CLIMB 明确 UNSUPPORTED；契约 §12 + `Capabilities` 查询 |
| §7.4 动态/恢复细节 | 核心已实现，契约缺端口细节 | 契约 §14 写明 `RecoverySession.Ports`/`SnapshotSession`/`PlanHandle`/`Output` 与失败交接 |
| §7.5 复杂移动程序（SEQUENCE/LOOP/NESTED_LOOP/CONDITIONAL/WAIT/TASK/SUBTASK/RETRY/FALLBACK/PAUSE/RESUME/CANCEL/MODIFY） | **未实现**程序 AST/编译器/求值器 | 契约 §15：GeoPath3D 负责空间/移动程序 AST + 纯函数编译/条件求值；mc-ai 负责任务生命周期与调度；阶段 6 实现 |
| §8 交互操作规划（放置/破坏/容器/实体） | **未实现**；核心不认 Minecraft 方块/物品 | 契约 §16：GeoPath3D 出 `InteractionPlanner`（站位/朝向/距离/视线/碰撞/前置条件/期望后置状态），mc-ai 执行并用真实游戏反馈验证；阶段 6 实现 |
| §10 结构化协议/版本 | 无 `ProtocolVersion` 常量/Release 制品 | 契约 §2/§17：加 `ProtocolVersion`、MANIFEST、GitHub Release（0.1.0 起步，协议 1.0，E2E 后 1.0.0） |
| 能力查询 | 无 | 契约 §12：`GeoPath3D.capabilities()` 返回支持的目标/模式/动作/限制 |
| 统一计划输出 | 分散在 PathResult/Path/TimedPath/ActionTrajectory | 契约 §13：`PlanOutput` 信封（planId/status/preconditions/expectedMotionState/validity 等），阶段 5 实现 |

## 3. 现有测试能否证明真实规划能力

- **能证明（核心层）**：640/640 测试覆盖 A*/Dijkstra 对照、CCD 独立参考差分（Box/Sphere 0 误报
  漏报）、动态实体预测/跟踪、时间扩展规划与 WAIT、SIPP 对照、恢复状态机/制动/空中恢复/重试耗尽、
  区块覆盖/版本门禁/取消、分片采集、碰撞与支撑模型等；并有 Phase37 优化前后正确性回归。
- **不能证明（边界）**：核心测试基于纯 Java 合成世界/夹具，**不证明真实 Minecraft 客户端内的
  采集、输入执行与网络环境**；这些属于 mc-ai Bridge 与阶段 5 真实客户端集成验收。本轮按新边界
  移除了仓库内旧 `fabric-adapter`，真实客户端验证改由 mc-ai 侧负责，GeoPath3D 提供接口与夹具。
- **缺口**：GoalSpec、SPRINT/SNEAK、程序 AST、交互规划尚无实现与测试；已在契约中列为阶段 5/6。

## 4. 接口方案（阶段 1）

见 `docs/INTEGRATION_CONTRACT.md` rev3：低层契约 rev2 已获 mc-ai 确认；本轮补齐 §11–§18 高层接口：
GoalSpec、移动模式与能力查询、PlanOutput、恢复 Ports、复杂程序归属、交互规划、第一轮范围与排期。
核心原则：纯 Java、零 Minecraft/加载器依赖；mc-ai 依赖固定版本 GeoPath3D 制品；未知≠安全；
所有拒绝语义显式化；采集路线无关。

## 5. 旧 Fabric/Minecraft 适配代码处置

- 审计记录：`docs/ADAPTER_AUDIT.md`。
- 已创建归档分支 `archive/mc-fabric-adapters-20261227`（指向 `60aebf10fb`，含原 `mc-adapter/`、
  `fabric-adapter/` 与 5 个相关 workflow）。
- 已在 `joint/interface-v1` 删除 `mc-adapter/`、`fabric-adapter/` 及 5 个 workflow，并更新
  `README.md`/`settings.gradle`；核心测试仍 640/640 通过。**尚未合并 `bootstrap`**，待第一轮审查。
- mc-ai 已确认不需要参考旧 `fabric-adapter` 代码，不复制。

## 6. 风险与验证办法

| 风险 | 验证办法 |
|---|---|
| 接口字段/语义与 mc-ai 采集能力不匹配 | 契约逐条互审；阶段 5 用 mc-ai 适配器真实客户端联调 |
| Java Agent 路线无法提供可靠变更钩子 | `reliableChunkVersions=false` 走保守 STALE；阶段 4/5 实测 |
| GoalSpec 解析（角落/边缘/面）与玩家碰撞箱冲突 | 阶段 6 用真实子盒 + 独立参考测试 + 真实客户端验收 |
| 复杂程序归属不清导致重复运行时 | 契约 §15 明确 GeoPath3D 编译/求值、mc-ai 调度；双方评审确认 |
| 交互规划不认方块语义 | mc-ai 提供 BlockDescriptor/规则并验证真实结果；GeoPath3D 只做空间/可达性/视线 |
| 旧适配删除影响历史验收 | 归档分支保留完整快照；核心测试重跑 640/640；CI 只保留纯 Java workflow |
| 制品版本漂移 | GitHub Release 固定版本 + SHA-256；mc-ai 构建时校验 |

## 7. 第一轮交付清单

1. 本报告：GeoPath3D 实际现状、Phase34 后变化、能力审计、测试证据、风险。
2. `docs/INTEGRATION_CONTRACT.md` rev3：低层 + 高层接口协议。
3. `docs/ADAPTER_AUDIT.md`：旧适配审计与归档移除记录。
4. 归档分支 + `joint/interface-v1` 分支提交（待 mc-ai 评审后合并）。
5. 制品准备（已完成代码，待审查通过后打 tag 发布）：`ProtocolVersion` 常量（MAJOR=1, MINOR=0,
   `GeoPath3D-Protocol-Version` 写入 jar MANIFEST）、`withSourcesJar()`、`archivesName=geopath3d`、
   `tools/check_release_jar.py` 与 `.github/workflows/release.yml`（tag `v*` 触发，产出
   `geopath3d-0.1.0.jar` + `geopath3d-0.1.0-sources.jar` + `SHA256SUMS` 到 GitHub Release）。
6. 下一步（待审查通过）：打 `v0.1.0` 发布制品，再按阶段 5/6 实现 `Capabilities`、`PlanOutput`、
   `GoalSpec`、程序编译/求值、`InteractionPlanner`。
