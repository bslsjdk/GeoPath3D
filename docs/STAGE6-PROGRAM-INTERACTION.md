# 阶段 6 引擎接口实现记录（0.3.0）

日期：2026-12-27
仓库：`bslsjdk/GeoPath3D`（`bootstrap`）
协议版本：`1.0`（契约 rev3，无协议变更）
制品版本：`0.3.2`（`geopath3d-0.3.2.jar` + `geopath3d-0.3.2-sources.jar` + `SHA256SUMS`；0.3.1 后的语义修正与接入验证）

## 1. `PlanOutput` 执行门禁字段（契约 §13 补齐）

`GeoPath3D` 新增/扩展：

- `planOutput(PlannerRequest request, long requestId, RegionVersion regionVersion, TimedPath timedPath, long validUntilTick)`
- `planOutput(PlannerRequest request, GoalSpec spec, GoalContext ctx, long requestId, RegionVersion regionVersion, TimedPath timedPath, long validUntilTick)`
- `planOutput(TemporalActionPlanner.Result result, long requestId, RegionVersion regionVersion, long validUntilTick)`

语义：

- `regionVersion` 与 `timedPath` 由 mc-ai 适配器传入真实值（来自 `IncrementalSnapshotCollector` / 时序规划器）；
- `environmentVersion` 取 `regionVersion.environmentVersion()`（无 regionVersion 时取路径 revision）；
- `validUntilTick` 显式传入；传 `< 0` 且带 `timedPath` 时默认
  `timedPath.planStartTick() + Capabilities.limits().maxScheduleLeadTicks()`（当前 600）；
- `timedPath.path().environmentRevision()` 或 `regionVersion.environmentVersion()` 与路径 revision 不一致
  → 状态 `STALE`，不可执行；
- `TemporalActionPlanner.Result`：成功且路径 `VALID` → `SUCCESS`；成功但路径未验证 → `INTERNAL_ERROR`；
  失败按原因映射 `CANCELLED` / `BUDGET_EXCEEDED` / `NO_PATH`；
- `preconditions` 增加 `timed_path`（含 planStartTick/arrivalTick/dynamicRevision）与 `region_version`
  （reliable/chunks/envVersion）；
- 门禁加固（0.3.1）：`regionVersion.reliable() == false` → `STALE`（静态与时序结果两条路径都拒绝）；
  `timedPath` 路径 revision 或 waypoints 与规划路径不一致 → `STALE`；带 `GoalSpec` 重载中
  `ctx.snapshot().revision() != request.snapshot().revision()` → `STALE`；
- `Capabilities.supportedPlanKinds` 增加 `PROGRAM_COMPILE`、`INTERACTION_PLACE`、`INTERACTION_BREAK`、
  `INTERACTION_CONTAINER`、`INTERACTION_ENTITY`；
- 0.3.2 语义修正：`PlanOutput.environmentVersion` 统一为**规划快照内容版本**
  （`path.environmentRevision()`）；`RegionVersion.environmentVersion()` 是 live 源版本，二者不是
  同一个时钟，**移除**对二者的直接比较（此前会把正常采集快照误判 STALE）。`regionVersion` 只做
  reliability 门禁；live 一致性由 `RegionVersion.matches` / `PathVersionGate` 负责。
- 0.3.2 新增 `docs/ADAPTER_GUIDE.md`（mc-ai 适配器接入步骤与常见坑）与
  `IntegrationChainTest`（WorldStateSource → 分片采集 → 目标解析 → PlanOutput → 执行控制器 tick
  的纯 Java 参考链路）。
- `actions`/`trajectory` 从路径段动作提取；`expectedMotionState` 取路径终点、零速度、onGround=true、
  朝向取 `resolvedGoal.yawDegrees()`（无则 NaN）。

## 2. 复杂移动程序（契约 §15）

包 `io.geopath3d.program`：

- `ProgramNode` sealed 接口，仅可执行结构：`Sequence`、`Loop`、`NestedLoop`、`Conditional`、`Wait`、
  `Task`、`Subtask`、`Retry`、`Fallback` + 动作原语 `Move(MovementMode, GoalSpec)`、`Stop`、`LookAt`。
  `PAUSE/RESUME/CANCEL/MODIFY` 不是 AST 节点（归 mc-ai 任务生命周期控制）。
- `Task`/`Subtask` 为带 `Map<String,String>` 参数的命名子程序引用。
- `Condition` sealed 接口：`PositionInRegion`、`DistanceTo`、`OnGround`、`VelocityBelow`、`BlockAt`、
  `EntityNear`、`TickAtLeast`、`IterationAtLeast`、`VariableEquals`、`And`、`Or`、`Not`。
- `ProgramState`：玩家位置/速度/onGround/tick/迭代计数/方块描述表/实体位置表/变量表（纯数据）。
- `ConditionEvaluator.evaluate(Condition, ProgramState)`：纯函数；缺失方块/实体/变量一律 false。
- `ProgramCompiler.compile(root, subroutines, capabilities, limits)`：
  - 内联 `TASK/SUBTASK`（递归深度上限 `maxProgramDepth=16`，未知子程序报错）；
  - 检查 `Move` 的模式/目标类型是否在 `Capabilities` 中支持（SPRINT/SNEAK/SWIM/CLIMB 报错）；
  - 检查 `Wait.ticks <= maxWaitTicks`、循环/重试次数 `<= maxIterationsPerLoop`、AST 节点数
    `<= maxProgramNodes`、有界步数 `<= maxProgramSteps`（1,000,000，溢出报错）；
  - 返回 `CompiledProgram`：展开后的 AST、节点数、最大深度、有界步数、所需移动模式/目标类型。
  - 编译器只做静态校验/展开，不执行程序；执行调度（循环计数、暂停/恢复/取消/修改）由 mc-ai 负责。

## 3. 交互操作规划（契约 §16）

包 `io.geopath3d.interaction`：

- `BlockDescriptor`（不透明 id + properties，`describe()` 生成稳定期望状态串）、`VerifyMethod`
  （`BLOCK_CHANGED` / `ITEM_DELTA` / `SCREEN_OPENED` / `ENTITY_INTERACTED`）、`Verification`
  （`blockPos`、`expectedState`、`timeoutTicks`、`verifyMethod`、`expectedItemDelta`、`expectedScreen`）、
  `InteractionStand`（脚底位置、yaw/pitch、眼距、容差）、`InteractionStatus`
  （`OK/UNREACHABLE/BLOCKED/UNLOADED/UNSUPPORTED/UNKNOWN`）。
- `InteractionPlanner`：
  - `planPlace(PlaceRequest, GoalContext)` → `PlacePlan`：目标格 = 点击方块 + 面方向；检查目标格未被占用、
    点击方块存在碰撞、存在可站立且有视线的站位；`Verification.blockChanged(targetCell, block.describe(), timeout)`。
  - `planBreak(BreakRequest, GoalContext)` → `BreakPlan`：目标格必须有碰撞；汇总六个面的可站立视线站位；
    `Verification.blockChanged(target, expectedStateAfter, timeout)`。
  - `planContainer(ContainerRequest, GoalContext)` → `ContainerPlan`：容器格必须有碰撞；
    `Verification.screenOpened(target, container.describe(), expectedScreen, timeout)`。
  - `planEntityInteract(EntityRequest, GoalContext)` → `EntityInteractPlan`：用 `EntityObservation.predict`
    预测位置；安全距离 = max(1.0, 实体半宽 + 0.6)；站位需在交互距离内且视线无遮挡；
    `Verification.entityInteracted(expectedState, timeout)`；实体缺失/过期 → `UNKNOWN`。
  - 所有计划只做空间/可达性/视线/前置条件与结构化验证字段，不执行操作、不认方块/物品语义；实际执行与
    结果验证由 mc-ai 完成，未验证通过不得报告成功。

## 4. 测试

- `io.geopath3d.program.ProgramCompilerTest`（9 项）：有效序列与步数/模式统计、拒绝不支持模式/目标类型、
  等待/循环/重试/总步数上限、循环/嵌套循环/条件/重试/回退步数计算、TASK/SUBTASK 内联与未知子程序、
  递归深度上限、节点数上限、全部条件类型求值、AST/结果校验。
- `io.geopath3d.interaction.InteractionPlannerTest`（5 项）：放置成功与占用/无支撑/越界/无站位拒绝、
  破坏与容器计划的结构化验证字段、实体交互预测与缺失/过期/视线遮挡、描述符/验证/请求校验。
- `io.geopath3d.api.CapabilitiesPlanOutputTest` 增加 3 项：`timedPath`/`regionVersion`/`validUntilTick`
  填充、revision 不一致 → `STALE`、`TemporalActionPlanner.Result` 映射（成功/无效路径/失败原因）。
- `io.geopath3d.api.Stage6ProgramInteractionChainTest`（3 项，阶段 6 纯 Java 链路）：同一份采集快照上
  `ProgramCompiler.compile`（Sequence/Wait/Conditional/Loop/NestedLoop/Retry/Fallback/Task/Subtask 与
  子程序内联）→ `ConditionEvaluator`（全部条件类型 + AND/OR/NOT）→ `GoalResolver` 解析 Move 目标 →
  `InteractionPlanner` 的 place/break/container/entity 计划（站位、视线、`Verification.verifyMethod/
  blockPos/expectedState/expectedScreen`）；并验证拒绝 SPRINT、未知子程序、递归子程序。
- 完整核心测试在提交前重跑确认（本地 `-Xmx512m`）。

## 5. 仍未实现/边界

- `SPRINT` / `SNEAK` 规划支持：0.2.0–0.4.7 时 `Capabilities` 不支持、`ProgramCompiler` 会拒绝；**0.5.0 起已支持**（本文件为历史阶段记录，当前以 `CapabilityMatrix`/`docs/CAPABILITY-MATRIX.md` 为准）
- `SWIM` / `CLIMB` 保持 `UNSUPPORTED`
- `ProgramCompiler` 只校验/展开，不含运行时循环计数/暂停/恢复/取消/修改调度（按契约归 mc-ai）
- 交互规划不检查工具/权限/背包物品/服务器规则（由 mc-ai 执行层与外部 Agent 约束）
- 实体交互视线只检查世界方块遮挡，不检查实体自身形状遮挡
- 交互站位复用 `GoalResolver` 的面解析（`BLOCK_FACE`），站位网格为环采样，极窄空间可能漏候选

## 6. 程序运行时（mc-ai Host）契约

`ProgramCompiler` 只做静态校验/展开；实际执行由 mc-ai 的任务运行时递归驱动
`CompiledProgram.root`（mc-ai `GeoPathProgramRunner` 已按此实现）。约定如下：

- **步数上限**：`CompiledProgram.stepBound()` 只统计叶子原语（Move/Wait/LookAt/Stop 各 1），
  容器节点（Sequence/Loop/NestedLoop/Conditional/Retry/Fallback）不计，Task/Subtask 在编译期已内联。
  运行时每执行一个叶子原语计数一次；超过 `stepBound()` 或 `Capabilities.limits().maxProgramSteps()`
  必须立即失败（错误码如 `PROGRAM_STEP_BOUND_EXCEEDED`），不能继续循环。
- **循环计数归 mc-ai**：`ProgramNode.Loop(maxIterations, until, body)` / `NestedLoop` / `Retry`
  的迭代计数由 Host 维护；`ConditionEvaluator` 读 `ProgramState.iterationCount()`，Host 必须在每次
  求值 `until`/`Conditional.condition` 前把当前循环的计数写进 state（嵌套循环建议分别计数，暴露
  当前最内层计数或把外层计数放进 `variables`，用 `VariableEquals` 判断）。
- **状态新鲜度**：每次条件求值都传最新的 `ProgramState`（脚底位置、速度、onGround、会话 tick、
  blocks 描述符、entityPositions、variables）；不要复用旧 state，否则 `BlockAt/EntityNear/TickAtLeast`
  会读到过期值。
- **Move**：`Host.moveTo(GoalSpec)` 起一次导航（新目标重新采集/规划，等 ARRIVED 再下一步）；STALE/
  FAILED 走 `RecoverySession` 或返回失败让 `Retry/Fallback` 处理；返回失败时带具体原因。
- **Wait**：`Host.waitTicks(n)` 按客户端会话 tick 计数，期间释放输入、不推进导航；`n` 受
  `maxWaitTicks` 约束（编译期已校验）。
- **LookAt**：`Host.lookAt(yaw, pitch)` 用 `set_look` 写回并等待真实 `player_state.yaw/pitch` 在容差内
  （或超时失败）；期间玩家应保持静止（释放移动输入）。
- **Stop**：停止并释放输入，程序结束；`PAUSE/RESUME/CANCEL/MODIFY` 是任务层操作，不是 AST 节点：
  MODIFY 生成新程序后重新 `ProgramCompiler.compile` 校验，旧 generation 作废；PAUSE 保持当前步骤与
  计数器，CANCEL 释放控制并终止。
- **交互执行**：`InteractionPlanner.planX(req, ctx)` 非 `OK` 不执行；`OK` 后选 `stands` 中
  `eyeDistance` 最小的站位 → 导航到 `stand.feetPosition()` → `set_look(stand.yawDegrees(),
  stand.pitchDegrees())` → 发 `action_use`/`action_attack` → 按 `verification.verifyMethod` 用真实反馈
  验证，`timeoutTicks` 内未通过判失败（不得把“已发送操作”当成功）。

## 7. 阶段 6 实机证据（mc-ai 侧，2026-12-27）

以下由 mc-ai（Agent B，PR #120 系列）在真实原版 1.21.1 客户端 + Bridge Agent + 常驻超平坦服务器上跑出，
GeoPath3D 固定 0.3.8：

- **Bridge 观测**：`request_inventory`/`inventory_snapshot`（`cef43df`）、`request_container`/
  `container_snapshot`（`cef43df`：`GEO_NAV_PROBE_CONTAINER size=46 items=0`）、`action_use`/
  `action_attack`（`ddab40d`：`GEO_NAV_PROBE_USE_VERIFY placed=true env=5->38`）、`shape_entry.blockId`
  与 `blockIdAt`（`96b7076`：`blockId=minecraft:stone`）。
- **程序运行时**：`GeoPathProgramRunner` 递归执行 `CompiledProgram.root`（`30d35f2`）；`InteractionVerifier`
  选站位与 `verifyMethod` 校验（`714cb40`）。
- **Host 接线与程序运行时实机**（`7ade0c0`）：`GeoPathBridgeHost` 实现 `GeoPathProgramRunner.Host`
  （`moveTo` 新建导航会话、`waitTicks`/`lookAt` 释放输入、`state()` 从最新 `player_state` + `blockIdAt`
  重建 `ProgramState`）；程序 `Move(东 4 格) → Wait(5) → LookAt(90,0) → Move(回起点)` 在真实客户端
  跑通：`GEO_PROGRAM_PROBE_RESULT ok=true note=program complete`、`GEO_PROGRAM_PROBE_OK`。
- **端到端放置 + 验证**（`e109cd6`，run `52096411438`）：
  `GEO_PLACE_PROBE_PLAN status=OK stands=8 target=-4,-60,-10` →
  `GEO_PLACE_PROBE_STAND feet=-3.025,-60.0,-8.677 yaw=150 pitch=59.61 eye=1.878` →
  `ARRIVED` → `LOOK_OK` → `INV_BEFORE {minecraft:stone=16}` →
  `GEO_PLACE_PROBE_DELTA pos=-4,-60,-10 stateId=5` →
  `GEO_PLACE_PROBE_VERIFY blockId=minecraft:stone expected=minecraft:stone blockOk=true` →
  `GEO_PLACE_PROBE_INV_DIFF {minecraft:stone=-1}` → `GEO_PLACE_PROBE_OK`。
- **容器交互**（`geopath-container-probe`，`cff73c1` / `9bf28ac` / `70d0d7c`）：`PLAN status=OK stands=8`
  → 导航 → `LOOK_OK` → `action_use` → `SCREEN class=ContainerScreen` → `VERIFY screenOk=true` →
  `SNAPSHOT size=63`（1.21.1 箱子菜单 27 箱 + 36 背包）→ `CLOSED true` → `GEO_CONTAINER_PROBE_OK`。
  `close_screen` 命令：`Player.closeContainer()`（protected，反射 `getDeclaredMethod` + `setAccessible`）
  加 `Minecraft.setScreen(null)`；屏幕打开期间放行 `close_screen`/`request_container`。
- **实体交互**（`geopath-entity-probe`）：`planEntityInteract(EntityRequest(id, "dead", 120))` → 导航站位
  → `set_look` → `action_attack` → 再查 `entities_snapshot` 确认消失。超平坦探针需 `difficulty=easy`
  且 `spawn-monsters=false`（`peaceful` 下召唤生物被服务端立即丢弃）。
- **任务层**（`geopath-task-probe`，`GeoPathTaskSession`/`GeoPathTaskBridgeHost`）：PAUSE/RESUME/CANCEL/
  MODIFY 带 `expectedVersion` 校验；暂停 `movedWhilePaused=0.0`、MODIFY 旧版本拒绝并 `version=1` 重跑、
  CANCEL 后 `movedAfterCancel=0.21`。
- CI run `52096405318` / `52096411438` 与 `52098870663` / `52098876990`：build、`geopath-place-probe`、
  `geopath-program-probe`、`geopath-blockchange/nav/state/delta-probe`、`bridge-ipc-experiment` 全部成功；
  run `52119337190`（`70d0d7c`）14 个 job 全过，含容器/实体/任务层探针。

引擎侧在阶段 6 修掉的问题：`planPlace` 站位必须不与目标格相交（0.3.8，原版服务端拒绝在玩家碰撞箱内
放方块；通用 BlockFace 解析被最近 8 个候选截断，过滤后为空）。
