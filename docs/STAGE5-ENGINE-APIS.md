# 阶段 5 引擎接口实现记录（0.2.0）

日期：2026-12-27
仓库：`bslsjdk/GeoPath3D`（`bootstrap`）
协议版本：`1.0`（契约 rev3 中的 §11/§12/§13 首次落地，无协议版本变更）
制品版本：`0.2.0`（`geopath3d-0.2.0.jar` + `geopath3d-0.2.0-sources.jar` + `SHA256SUMS`）

## 已实现（契约 §11/§12/§13）

### 1. `Capabilities`（契约 §12）

`io.geopath3d.api.Capabilities` + `GeoPath3D.capabilities()`：

- `protocolVersion = "1.0"`
- 支持全部 10 种目标类型：`WORLD_POSITION, BLOCK_CENTER, BLOCK_CORNER, BLOCK_EDGE, BLOCK_FACE,
  SURFACE_POINT, RELATIVE_POSITION, ENTITY_POSITION, REGION, CUSTOM_GEOMETRY`
- 支持移动模式：`WALK, STEP_UP, STEP_DOWN, JUMP, FALL, WAIT, STOP, LOOK_AT`
- 明确**不支持**：`SPRINT, SNEAK, SWIM, CLIMB`
- 支持动作：`ActionKind` 全部当前枚举（WALK/STEP_UP/STEP_DOWN/JUMP/FALL/LAND/WAIT）
- 支持计划类型：`PATH, TIMED_ACTION_PATH, SIPP_ACTION_PATH, GOAL_RESOLUTION`
- `Limits`：`maxExpansions=20000`、`maxWaitTicks=200`、`maxScheduleLeadTicks=600`、
  `atRestVelocityThreshold=0.003`、`maxProgramDepth=16`、`maxIterationsPerLoop=10000`、
  `maxProgramNodes=4096`、`maxSnapshotBlocksPerSlice=1024`、`defaultInteractionReach=4.5`、
  `eyeHeight=1.62`
- `motionModel` 明确为地面逐 tick 模型；`dynamicEntityModel` 为恒速/有界加速度/UNKNOWN 加误差膨胀、
  过期按 UNKNOWN；`worldStateRequirements` 列出采集要求

### 2. `GoalSpec` / `GoalResolver`（契约 §11）

`io.geopath3d.api.goal`：

- `GoalType` 10 种；`Direction`（UP/DOWN/NORTH/SOUTH/WEST/EAST）；`GoalSpec` 为 sealed 接口，包含
  10 个 record：`WorldPosition`、`BlockCenter`、`BlockCorner`、`BlockEdge`、`BlockFace`、
  `SurfacePoint`、`RelativePosition`、`EntityPosition`、`RegionGoal`、`CustomGeometry`
- `GoalContext`：快照、真实 `PlayerState`、玩家 yaw、会话 tick（与规划/执行同一时钟）、实体观测表、
  移动 profile、交互距离、眼高
- `GoalResolver.resolve(GoalSpec, GoalContext)` → `GoalResolution`（`RESOLVED/UNREACHABLE/
  GOAL_BLOCKED/UNLOADED/UNSUPPORTED/UNKNOWN_ENTITY` + 候选 `ResolvedGoal` 列表 + `requiredModes`）
- 站立判定：玩家 AABB 不碰撞（真实碰撞形状）、脚下有真实支撑（`SupportModel`）、在世界边界内；
  候选按玩家距离或眼睛到目标距离排序，最多 8 个
- `BLOCK_FACE` / `SURFACE_POINT`：候选站位必须可站立，yaw/pitch 由眼睛位置到面上目标点计算
  （yaw 0=+Z 顺时针，pitch 0=水平、正=向下），并用视线检测排除遮挡（目标面自身不算遮挡）
- `ENTITY_POSITION`：使用 `EntityObservation.predict(nowTick)` 预测位置；缺失或过期返回
  `UNKNOWN_ENTITY`，不猜测
- `RELATIVE_POSITION`：`localToYaw=true` 时 dx=右移、dz=前移（yaw 0 面向 +Z，右侧为 -X）；
  `false` 时按世界轴偏移
- 不支持玩家状态（水中/熔岩/飞行/游泳/骑乘）→ `UNSUPPORTED`

### 3. `PlanOutput`（契约 §13）

`io.geopath3d.api.PlanStatus`（含 `UNREACHABLE/UNSUPPORTED/STALE`）与 `PlanOutput`：

- 字段：`planId, protocolVersion, requestId, status, path, actions, timedPath, trajectory,
  resolvedGoal, preconditions, expectedMotionState, environmentVersion, regionVersion,
  validUntilTick, statistics, diagnostics`
- `executable()` 仅当 `status == SUCCESS` 且 `path.validationStatus() == VALID`
- `GeoPath3D.planOutput(PlannerRequest)`：包装普通规划请求（`resolvedGoal` 为 null）
- `GeoPath3D.planOutput(PlannerRequest, GoalSpec, GoalContext, requestId)`：先解析目标，成功则对
  `best().feetPosition()` 规划并回填 `resolvedGoal`；解析失败直接返回对应拒绝状态（不规划）
- `GeoPath3D.resolveGoal(GoalSpec, GoalContext)`：公开目标解析入口
- `PlannerRequest.withGoal(Vector3)`：不可变副本，保留 profile/环境/网格/预算

## 测试

新增测试类（纯 Java，合成世界夹具）：

- `io.geopath3d.api.goal.GoalResolverTest`（12 项）：WORLD_POSITION 精确/阻挡/无支撑/越界、
  不支持玩家状态、BLOCK_CENTER（实心/空气）、BLOCK_CORNER/BLOCK_EDGE 候选与容差、BLOCK_FACE/
  SURFACE_POINT 朝向与视线、遮挡拒绝、RELATIVE_POSITION 世界/局部/yaw90、ENTITY_POSITION 预测与
  缺失/过期、REGION/CUSTOM_GEOMETRY、yaw/pitch 约定、GoalSpec 参数校验
- `io.geopath3d.api.CapabilitiesPlanOutputTest`（4 项）：能力表与限制、PlanOutput 包装/可执行性/
  planId 单调、GoalSpec 解析后规划与拒绝、facade `resolveGoal`、空值/状态校验
- 既有 `ProtocolVersionTest`（2 项）
- 本轮新测试 18 项全部通过；完整核心测试在提交前重跑确认

## 未实现（后续阶段）

- `SPRINT` / `SNEAK` 的规划支持（需扩展 `MotionParameters`、碰撞箱/边缘规则与 `Control`）
- `ProgramCompiler` / `ConditionEvaluator`（契约 §15，复杂移动程序 AST，阶段 6）
- `InteractionPlanner`（契约 §16，放置/破坏/容器/实体操作规划，阶段 6）
- `TimedPath` / `RegionVersion` 在 `PlanOutput` 中的填充：当前 `planOutput` 仅覆盖静态路径与动作，
  时序计划由 `TemporalActionPlanner` 单独产出；适配器集成阶段 5 后续补齐字段映射
- `validUntilTick` 目前为 -1（不按 tick 过期，按 `environmentVersion` 校验）

## 兼容性

- 0.2.0 保持协议版本 `1.0`，相对 0.1.0 为向后兼容新增；mc-ai 可在阶段 5 升级固定版本到 0.2.0
- 所有新增 API 均为纯 Java，无 Minecraft/Fabric 依赖；核心 `src/main/java` 仍无任何 MC/Fabric import
