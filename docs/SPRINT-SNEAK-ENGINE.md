# 阶段 7/8 · SPRINT / SNEAK 引擎侧支持（PHASE-40）

日期：2026-12-28 · 对应制品：GeoPath3D 0.4.1（协议 1.0，向后兼容新增）· Agent A（GeoPath3D）

任务书 §7.3 移动模式要求考虑 SPRINT/SNEAK；导航验收至少覆盖「潜行」；复杂移动程序示例包含
「到达后潜行」「冲刺到坐标 C」。此前两者在 `Capabilities` 中明确为 `UNSUPPORTED`。本次把引擎侧
能力补齐（参数化、旧行为不变），真实客户端验证需要 mc-ai Bridge 配合（见 §6）。

## 1. 运动参数（MotionParameters，向后兼容）

新增 3 个字段，`minecraftDefaults()` 取 vanilla 参考值：

| 字段 | 含义 | vanilla 参考 | 15 参兼容构造默认 |
|---|---|---|---|
| `sprintGroundSpeedFactor` | 疾跑时地面输入速度因子 | 1.3 | 1.0（保持旧行为） |
| `sneakGroundSpeedFactor` | 潜行时地面输入速度因子 | 0.3 | 1.0（保持旧行为） |
| `sneakEdgeBackOff` | 潜行边缘退让步长（格） | 0.05 | 0.0（禁用） |

- 新增 15 参兼容构造（旧调用方零改动，语义与旧版完全一致）；`withSlipperiness/withStepHeight/
  withJumpVelocity/withVelocityZeroThreshold` 保留新字段；新增 `withSprintGroundSpeedFactor`、
  `withSneakGroundSpeedFactor`、`withSneakEdgeBackOff`。
- 校验：三者必须有限且 >= 0。

## 2. 状态与逐 tick 动力学（JumpDynamics）

- `State` 增加 `boolean sneaking`（6 参 canonical；保留 5 参兼容构造 = 不潜行）；`grounded`/
  `withYaw`/`withSprinting` 保留 sneaking；新增 `withSneaking`。
- `stepCore`/`stepFast`/`step`/`stepReference` 透传 sneaking：
  - 潜行取消疾跑（`effectiveSprint = sprinting && !sneaking`）：空中速度用 airSpeed、无 sprint-jump boost；
  - 地面输入速度：潜行 × `sneakGroundSpeedFactor`，否则疾跑 × `sprintGroundSpeedFactor`；
  - **潜行边缘保护**（vanilla `LivingEntity.maybeBackOffFromEdge` 风格）：在 `onGround && sneaking &&
    sneakEdgeBackOff > 0` 时，对水平位移 (x, z, 对角) 逐次按步长回退，直到「身体盒平移后的候选位置
    下移 1 格」与场景碰撞盒有正重叠（即下方有地）；不支持形状保守视为有地（不回退）。回退后的
    位移用于碰撞解析，hitX/hitZ 仍按**回退前**的请求位移比较，因此被边缘挡住的轴速度会被清零
    （不会在边缘累积速度）。
  - 非潜行/非疾跑状态的所有运算与旧实现逐位一致（`StepFastEquivalenceTest` 现在同时随机
    sprinting/sneaking，2400 组与 `stepReference` 逐位相等；旧 `dec2bf8` 构建的 1316 行动作输出
    与 WAIT 场景 206 行仍逐位一致）。

## 3. 动作生成与验证

- `ActionGenerator.generate(from, to, allowJump, MovementMode mode)`：支持 `WALK`/`SPRINT`/`SNEAK`，
  其余模式明确 reject（`unsupported movement mode`）。WALK 输出与旧版逐位一致，params 不变；
  SPRINT/SNEAK 动作 params 追加 `mode=<MODE>`。`generateJump(from, to, mode)` 同步支持（疾跑跳
  有 sprint-jump boost；潜行时按 WALK 速度因子且无 boost）。地面制动预测的 `groundInput` 按模式
  因子缩放。
- `ActionMotionChecker(world, profile, allowJump, MovementMode mode)`：按模式生成动作，`mode()` 查询；
  旧 2/3 参构造 = WALK。构造时校验 mode 必须是 WALK/SPRINT/SNEAK，其余（含 SWIM/CLIMB/
  STEP_UP 等）抛 `IllegalArgumentException`（生成器 `generate` 对不支持的 mode 仍返回
  `Result.reject("unsupported movement mode: ...")`）。
- `ActionTrajectoryVerifier`：从 `params.mode` 读取模式并以此重放（SPRINT/SNEAK 逐 tick 速度按模式
  因子验证）；未知 mode 值直接 invalid。
- `MinecraftPlayerProfiles.fromStateForMode(state, motion, env, requireEnv, mode)`：SNEAK 使用 1.5
  高潜行碰撞箱（`SNEAK_HEIGHT = 1.5`），其余用采集到的身高；mode 为 null 抛 `IllegalArgumentException`；
  旧 `fromState` 委托 WALK。
- `NavigationExecutionController.Output` 新增 `sprint()`/`sneak()`（旧 8/11 参兼容构造 = false），
  动作执行时按 action params 的 `mode` 设置，供适配器向客户端注入疾跑/潜行按键。

## 4. 测试

- `SprintSneakDynamicsTest`（4 项）：
  - 疾跑/潜行地面速度因子 1.3/0.3（单 tick 速度比逐位验证），中性 15 参构造保持旧行为；
  - 平台边缘：不潜行走会掉落，潜行停在边缘（1.0 < x ≤ 1.31）且不下落、被退让轴速度清零；
  - 生成器+验证器：WALK/SPRINT/SNEAK 均生成并通过验证，疾跑 tick 更少、潜行更多，WALK params
    不含 mode，SWIM 被 reject，checker 模式透传；
  - 低天花板（65.5）：站立 1.8 高被拒，潜行 1.5 高通过。
- `Phase21ExecutionTest.actionOutputCarriesSprintAndSneakFlags`：控制器执行 SPRINT/SNEAK 动作时
  Output 分别携带 sprint=true / sneak=true。
- 全量 709/709 通过；新旧构建对拍（`dec2bf8` vs 新构建）动作 1316 行 + WAIT 206 行完全一致。

## 5. 能力声明（诚实标注）

**（0.4.1 当时）本次不改 `Capabilities`**：`supportedMovementModes` 仍不含 SPRINT/SNEAK——真实客户端探针
（把实际疾跑/潜行轨迹与引擎模拟逐 tick 对比、确认 1.3/0.3/0.05/1.5 等常数与边缘退让行为）尚未
进行。等 mc-ai Bridge 增加输入/状态字段并跑通真实客户端探针后，再在下一个版本把它们加入
`Capabilities`（属于能力表变更，需双方确认）。

## 6. 需要 mc-ai Bridge 配合（待办）

- `set_input`：增加 `sneak` / `sprint` 按键（或写原版 `Input` 对应字段），`release_input` 一并清零。
- `player_state`：增加 `sneaking` / `sprinting` 标记（如可直接取 `isCrouching()`/`isSprinting()`）；
  潜行时碰撞箱高 1.5 / eyeHeight 1.27 若客户端字段可取一并上报，适配器用
  `MinecraftPlayerProfiles.fromStateForMode` 与 `GoalContext` 的 eyeHeight。
- 适配器：按模式构造 profile/checker，执行时把 `Output.sprint()/sneak()` 写回输入。
- 真实客户端探针：WALK vs SPRINT 同距离 tick 数对比（约 1.3×）；SNEAK 沿平台边缘走不掉落；
  潜行穿过 1.5 高缝隙；把实测轨迹与引擎轨迹对拍。

## 7. 版本

- 0.4.1（tag `v0.4.1`，commit 见下）新增上述全部引擎侧 API（均为向后兼容新增/兼容构造），协议
  1.0 不变；`Capabilities` 未变。发布后 mc-ai 可先升级 pin 并在 Bridge 侧开发，探针通过后再把
  SPRINT/SNEAK 加入能力表。

## 8. 0.4.3：facade 请求入口支持 movement mode

0.4.1 的 SPRINT/SNEAK 动作只能通过低层 `ActionGenerator`/`ActionMotionChecker` 使用；本轮把模式
接到公开 facade：

- `PlannerRequestBuilder.mode(MovementMode)`（默认 `WALK`）与 `PlannerRequest.mode()`；
  `withGoal(...)` 保留 mode。
- 校验（构造请求时抛 `IllegalArgumentException`）：mode 为 null；既非 WALK/SPRINT/SNEAK；非 WALK
  但 profile 没有 motion 参数。`ActionMotionChecker` 按 mode 生成动作，因此 facade `plan()`
  返回的路径段动作带 `params.mode=SPRINT/SNEAK`，`planOutput` 同路径同样生效；WALK 默认行为与
  输出逐位不变。
- `MinecraftPlayerProfiles.fromStateForMode(state, motion, env, requireEnv, MovementMode.SNEAK)`
  给潜行 1.5 高碰撞箱（与上一节一致）。
- 测试 `PlannerRequestModeTest`（3 项）：facade 规划 WALK/SPRINT/SNEAK —— sprint 路径 tick 少于
  walk、sneak 多于 walk、SPRINT/SNEAK 动作 params.mode 正确且 WALK 不含 mode；`planOutput(request)`
  与 `planOutput(request, WorldPosition, ctx, ...)` 均保留模式；SWIM/null/无 motion profile 抛 IAE；
  低天花板下站立 profile 即使 mode=SNEAK 也不能通过、潜行 profile（1.5 高）通过。
- 全量 **717/717** 测试；旧构建对拍动作 1316 行 + WAIT 206 行仍完全一致。
- 版本 0.4.3（tag `v0.4.3`，commit `cae26f9`，release run `52283388485` success；jar SHA-256
  `04a93c07ac89985825f9a3449d54d0beb67fa28d18467391d3d984d594de8393`，791750 字节 / 392 classes；
  协议 1.0 不变，`Capabilities` 仍不声明 SPRINT/SNEAK，等真实客户端探针）。
- CI（`cae26f9`）：build run `52282549929` 首次因 Maven Central 429 下载 junit-platform-launcher
  失败，重跑成功；external-consumer `52282549982`、benchmark `52282549949`、benchmark-phase2
  `52282549919` success。
- 云端基准 run `52282549944`（Xeon 8573C，reps=5 rounds=12）：空障碍 79.25 MB/5（15.85/次）、
  1 障碍 358.26 MB/5（71.65/次）、长稳 207.39 MB、retained heap 10.5–10.9 MB 无泄漏——与 0.4.2
  持平；外部消费者用 v0.4.3 发布 jar 跑通 31 项检查。

## 9. PHASE-46：SNEAK/SPRINT 引擎侧边界补测（给 mc-ai 真实客户端探针兜底）

红测先行（`SprintSneakBoundaryTest` 8 项：先在旧 main `0847d79` 上运行，2 项失败；修后 8/8 全绿）：

- `ActionMotionChecker` 构造曾接受 `SWIM`/`CLIMB`/`STEP_UP` 等不支持的 mode，之后所有边静默 reject；
  修复为构造时抛 `IllegalArgumentException`（只允许 WALK/SPRINT/SNEAK）。
- `MinecraftPlayerProfiles.fromStateForMode(..., null)` 曾静默按 captured height 构造 profile；
  修复为抛 `IllegalArgumentException("movement mode required")`。
- 边界用例（全部通过）：
  - 潜行在平台四方向 + 四对角方向走 80 tick：不掉落、不离开地面、体盒可悬边但不超过约 0.3 格、
    轴速度清零；`sneakEdgeBackOff=0` 时保护禁用并掉下平台。
  - 净空边界：顶棚间隙 1.50 / 1.49 / 1.51 与站立 1.8 的通过/拒绝矩阵；profile 高度
    SNEAK=1.5、WALK/SPRINT=1.8、宽度 0.6。
  - 速度因子 1.3/0.3、`with*` 保留新字段、15 参中性构造 1.0/1.0/0、三模式 profile 携带调用方
    motion 不变；ActionGenerator 三模式 tick 顺序与 `params.mode`；疾跑跳 boost 隔离、潜行取消疾跑。
  - 重放规则：`ActionTrajectoryVerifier` 从 `params.mode` 读取模式并用 `stepFast` 重放；
    篡改 mode（WALK/SPRINT/BOGUS）或低顶棚下用站立 profile 验证 SNEAK 动作均被拒绝；与代码
    `JumpDynamics.step`/`ActionMotionChecker(...,mode)` 文档流程一致。
- 全量测试 **733/733**（原 725 + 8 项新边界测试）；公开 API 与 `public-api-v0.4.6.txt` 逐行一致。
- 0.5.0 开能力表的前置证据与双方确认流程见 `docs/0.5.0-CAPABILITY-OPEN-CHECKLIST.md`；
  `Capabilities` 仍不声明 SPRINT/SNEAK。
- 上述 PHASE-45/46 修复已随 **v0.4.7** 发布（tag `v0.4.7` → commit `7f3d51b`，release run
  `52306883270`，`geopath3d-0.4.7.jar` SHA-256 `54266cf4…f22499`，392 classes，协议 1.0）；
  `api-compat/public-api-v0.4.7.txt` 与 v0.4.6 逐行一致。

## 10. 0.5.0：能力表开启（2026-12-28）

- 真实客户端证据（mc-ai PR #125 merge `cd96dda` / head `1064cb6` / 探针 `6ea173a`，run
  `52340232591` job `161882076938`，artifact `18067843578`）：
  - 逐 tick 稳态（30 预热 + 40 采样，tick 连续、输入回显恒定）：WALK 0.21586、SPRINT 0.28062
    （1.3000×）、SNEAK 0.06476（0.3000×）、SNEAK+SPRINT 0.06476 且 `sprinting=false`；
    SNEAK bbox height=1.500、eyeHeight=1.270；
  - 跳跃 boost：SPRINT 0.2000，WALK/SNEAK/SNEAK+SPRINT 0；边缘保护 8 方向（overhang ≤0.2944、
    全程 onGround、lastStep=0）、WALK/SPRINT 掉落、`sneakEdgeBackOff=0` 模拟掉落；
    1.50 净空 SNEAK 通过/站立+疾跑被挡、1.375 净空 SNEAK 被挡（精确 1.49 由引擎单测覆盖）；
  - 逐 tick 重放：WALK/SPRINT/SNEAK 均 VALID，位置误差 ≤1.4e-8、速度误差 ≤2e-8（容差 1e-6），
    tamper/BOGUS mode INVALID；
  - 输出/清零：NORMAL/PAUSE/FAIL 均 `cleared=true`；能力门禁：adapter 在 0.4.7（未开表）下
    拒绝 undeclared SPRINT/SNEAK，`SWIM`/`CLIMB` 被 `ActionMotionChecker` 拒绝。
- GeoPath3D 复核报告：`docs/0.5.0-REVIEW-R2-2026-12-28.md`（2.1–2.9 通过，2.10 按管理员判定
  不阻塞）；双方确认记录已写入契约 §18。
- 0.5.0 变更：`GeoPath3D.CAPABILITIES.supportedMovementModes` 加入 `MovementMode.SPRINT`、
  `MovementMode.SNEAK`；`motionModel` 文案更新（`...WAIT/SPRINT/SNEAK); SWIM/CLIMB unsupported`）；
  协议保持 1.0；公开 API 签名与 v0.4.7 完全相同；测试 733/733。
- 发布：tag `v0.5.0` → commit `ec8981c91b97db4c8d97e8137432638cd0626471`，release run
  `52348247242` success；`geopath3d-0.5.0.jar` 793076 B / 392 classes / SHA-256
  `0b790f7c6b64faa4f5c3ac825770111d0f3df243b4b3c87ddfff5d8ca7ce7b44`，sources 370727 B /
  SHA-256 `0645fddcc3c85323f92c8087dde4e8b7a9e2256fa3b99a7e4e74d67ec2224bb9`；发布 jar 跑外部
  消费者 32/32；CI 六条全绿（build `52348238350`、api-compat `52348238413`、external-consumer
  `52348238361`、benchmark-stage8 `52348238454`、benchmark `52348238362`、benchmark-phase2
  `52348238486`）。后续待 mc-ai 独立 PR 升 pin 0.5.0 并验证开表后能力声明/facade mode。
