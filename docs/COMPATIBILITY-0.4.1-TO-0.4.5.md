# GeoPath3D 0.4.1 → 0.4.5 公开 API / 语义 / 门禁兼容性摘要（给 mc-ai）

日期：2026-12-28 · 对应仓库 `bslsjdk/GeoPath3D`（`bootstrap`）· 基线 **v0.4.1**（mc-ai 当前 pin）
· 目标 **v0.4.5 / v0.4.6 / v0.4.7 / v0.5.0**（0.4.6/0.4.7 无公开 API 变化；0.5.0 仅能力值变化，见 §7/§8/§9）· 协议版本始终 **1.0**

本文基于真实代码与发布制品核对，不是凭记忆整理：

- 源码对比：`git diff v0.4.1..v0.4.5 -- src/main/java`（11 个文件）
- 发布 jar 对比：`geopath3d-0.4.1.jar` vs `geopath3d-0.4.5.jar`，用 JDK `javap -protected -s`
  提取全部 public/protected 签名（`api-compat/public-api-v0.4.1.txt` / `public-api-v0.4.5.txt`，
  工具 `tools/check_api_compat.py`）
- 门禁/契约：`docs/INTEGRATION_CONTRACT.md` §12、§18；`docs/STAGE7-EXTENSION-API.md`；
  `docs/SPRINT-SNEAK-ENGINE.md`；`docs/STAGE8-PERFORMANCE-BASELINE.md`

## 0. 结论（给 mc-ai 的一句话）

**v0.4.1 → v0.4.5 是向后兼容的新增与性能优化，无破坏性公开 API 变更、无协议字段/门禁字段变化。**
升级 pin 不需要改调用方代码；唯一需要留意的是 0.4.2 的 `resolveGoal(null, ctx)` 现在抛
`IllegalArgumentException`、0.4.3 的 `PlannerRequestBuilder.mode(...)` 拒绝非
WALK/SPRINT/SNEAK 模式、0.4.4 的 `DynamicObstacle.isTimeInvariant` 默认 false（自定义障碍
保持旧行为）。`Capabilities` 仍不声明 SPRINT/SNEAK（保持 `UNSUPPORTED`，等真实客户端探针通过后
升 0.5.0 再开）。

## 1. 版本与制品

| 版本 | tag commit | 类型 | jar 大小 / classes | jar SHA-256 | 测试 |
|---|---|---|---|---|---|
| v0.4.1 | `66c7d6f` | SPRINT/SNEAK 引擎侧支持 | 789495 B / 392 | `c2bb02ece0bcfeaeec9f991bad0064345571f559dd12b8f0397e87720777d7e7` | 709 |
| v0.4.2 | `37a87c0`（代码 `d19a6aa`） | 扩展 API 补全 + 外部消费者验证 | 790974 B / 392 | `7025995434a867a067642f23b2d7de4919e7c31dd57e13de06637daac9ede1ec` | 714 |
| v0.4.3 | `cae26f9` | facade movement mode | 791750 B / 392 | `04a93c07ac89985825f9a3449d54d0beb67fa28d18467391d3d984d594de8393` | 717 |
| v0.4.4 | `ededa40`（代码 `89e190d`） | 时间不变障碍跳过 WAIT | 792168 B / 392 | `6d202c67199b00f9e0c74f0c15b4ba044b88227dec0f628ff49f63431d38c13a` | 720 |
| v0.4.5 | `c8fa3fb`（代码 `e2fa545`） | 动作物化/支撑查询分配优化 | 792503 B / 392 | `8188bed237e49754984689ece8d0a801997a76f43a52e3da224a21e03e4e2d64` | 720 |
| v0.4.6 | `6efbf96`（tag `v0.4.6`） | PHASE-44 动态预测/恢复门禁修复发布 | 792502 B / 392 | `7389547133dbfac666374273e37198059cf8e07550fdd5c15c3e9f41a8bd87e3` | 722 |
| v0.4.7 | `7f3d51b`（tag `v0.4.7`） | 收录 PHASE-45/46 修复与边界校验 | 793049 B / 392 | `54266cf489b0a6f93445b3394f821e3fbaf5bd74e51efc83ae0800a185f22499` | 733 |
| v0.5.0 | `ec8981c`（tag `v0.5.0`） | SPRINT/SNEAK 能力表开启（API 签名不变） | 793076 B / 392 | `0b790f7c6b64faa4f5c3ac825770111d0f3df243b4b3c87ddfff5d8ca7ce7b44` | 733 |

所有版本 manifest 均为 `GeoPath3D-Protocol-Version: 1.0`，`Implementation-Version` 随版本更新；
POM/依赖不变（纯 JDK，无第三方运行时依赖）。sources jar 各版本随 release 上传，0.4.5 sources
SHA-256 `df2219e49c4fd7322b3839acae5a70bcf876086f58ab6620f4f8b9c210dab2de`；0.4.6 sources
370277 B，SHA-256 `9b3aade13590c1be888766dd647fec4f91f61ef22ba83ebfe83f28893069da83`；0.4.7 sources
370722 B，SHA-256 `0624b0ed59b30581afacbe321e2b1f2d682b4a1b820c6b7a5d0637d8dbd099d0`；0.5.0 sources
370727 B，SHA-256 `0645fddcc3c85323f92c8087dde4e8b7a9e2256fa3b99a7e4e74d67ec2224bb9`。

## 2. 公开 API 签名差异（0.4.1 → 0.4.5）

签名提取结果：public/protected 类型 341（两版相同）、字段 243（相同）、方法
**3085 → 3094（+9）**；删除 0、descriptor 修改 0、可见性收窄 0、类/字段新增 0。全部 9 个新增
公开方法如下（均向后兼容）：

### 0.4.2 扩展 plan kind（5 个）
```java
// io.geopath3d.api.extension.PlanningExtension（default 方法，返回 null = 不处理）
default PathResult plan(String planKind, PlannerRequest request)

// io.geopath3d.api.GeoPath3D
PlanOutput planOutput(String planKind, PlannerRequest request, long requestId)
PlanOutput planOutput(String planKind, PlannerRequest request, long requestId,
                      RegionVersion regionVersion, TimedPath timedPath, long validUntilTick)
PlanOutput planOutput(String planKind, PlannerRequest request,
                      GoalSpec spec, GoalContext ctx, long requestId)
PlanOutput planOutput(String planKind, PlannerRequest request,
                      GoalSpec spec, GoalContext ctx, long requestId,
                      RegionVersion regionVersion, TimedPath timedPath, long validUntilTick)
```

### 0.4.3 facade 移动模式（2 个）
```java
// io.geopath3d.api.PlannerRequest
MovementMode mode()                       // 默认 WALK

// io.geopath3d.api.PlannerRequestBuilder
PlannerRequestBuilder mode(MovementMode m)
```

### 0.4.4 时间不变障碍判定（2 个）
```java
// io.geopath3d.dynamic.DynamicObstacle（default 返回 false）
default boolean isTimeInvariant(double t0, double t1)

// io.geopath3d.dynamic.ConstantVelocityObstacle（override）
boolean isTimeInvariant(double t0, double t1)
```

0.4.5 无公开 API 变化。其余公开类/方法/字段/构造器签名与 v0.4.1 逐条一致（含 v0.4.1 已有的
`PlanningExtension` 基础接口、`GeoPath3D` 扩展构造/`withExtensions`/`extensions()`、
`ActionGenerator.generate(...,mode)`、`ActionMotionChecker(...,mode)`、
`MinecraftPlayerProfiles.fromStateForMode`、`NavigationExecutionController.Output.sprint()/sneak()`、
`MotionParameters`/`JumpDynamics.State` 的兼容构造等，它们自 v0.4.1 起就在）。

## 3. 语义 / 行为变化（按版本）

### 0.4.2
- 扩展 `plan(planKind, request)`：按扩展**注册顺序**调用声明了该 plan kind 的扩展；扩展返回
  `null` 继续下一个；无人处理返回显式 `PlanOutput(PlanStatus.UNSUPPORTED)`（不会伪造路径）。
  扩展返回 success 的路径会由 facade **独立重验**：路径非 null、`validationStatus()==VALID`、
  `environmentRevision()==request.snapshot().revision()`、并通过
  `request.validator().validate(path)`；不满足则返回 `INTERNAL_ERROR` 并附带诊断。
- `planOutput(planKind, request, spec, ctx, ...)`：先检查 `ctx.snapshot().revision()` 与
  `request.snapshot().revision()` 一致，不一致直接返回 `STALE`；再走扩展/内置目标解析，
  解析失败按状态映射（UNREACHABLE→UNREACHABLE、GOAL_BLOCKED→GOAL_BLOCKED、UNLOADED→STALE、
  UNSUPPORTED→UNSUPPORTED、UNKNOWN_ENTITY→UNREACHABLE）。`planKind` 空白或 request/spec/ctx
  为 null 抛 `IAE`。
- **行为变化**：`resolveGoal(null, ctx)` 和 `resolveGoal(spec, null)` 现在先抛
  `IllegalArgumentException("spec and context required")`，不再把 null 传给扩展或内置解析器。
- 新增外部消费者示例与 CI（只用发布 jar 编译/运行，无外部依赖），不影响库 API。
- 测试 709→714；无协议字段/门禁字段/规划语义变化。

### 0.4.3
- `PlannerRequestBuilder.mode(MovementMode)`：默认 `WALK`；`build()` 与 `PlannerRequest` 构造时
  校验：
  - `mode == null` 抛 IAE；
  - 仅支持 `WALK` / `SPRINT` / `SNEAK`，其它值（`SWIM`/`CLIMB`/`STEP_UP` 等）抛 IAE；
  - 非 `WALK` 且 `profile.motion() == null` 抛 IAE。
- `PlannerRequest.mode()` 返回模式；`withGoal(...)` **保留** mode。
- facade `plan()` / `planOutput(request)` / `planOutput(request, spec, ctx, ...)` 的路径段动作
  按 mode 生成：SPRINT/SNEAK 动作 `params` 带 `"mode": "SPRINT"/"SNEAK"`；**WALK 默认输出与
  0.4.1 逐位不变、params 不含 mode**。
- 测试 714→717；`Capabilities` 仍不含 SPRINT/SNEAK。

### 0.4.4
- `DynamicObstacle.isTimeInvariant(t0,t1)` 默认 **false**（未知/自定义障碍保持时间扩展搜索，
  不会误跳过 WAIT）。
- `ConstantVelocityObstacle` 仅当**速度为零 + errorRate==0 + [t0,t1] 在有效期内 + 有限时间**
  时返回 true；移动障碍、误差增长障碍、窗口外均 false。
- `CompactTemporalActionPlanner` 与 `TemporalActionPlanner`（参考实现）：当全部障碍
  `isTimeInvariant(startTick, predictionWindowEnd)` 为 true 时跳过 WAIT 展开（等价于
  `allowWait=false` 的最短路径，不再因静态障碍展开时间层）；移动/未知障碍行为与旧版一致。
- 测试 717→720；无协议/门禁/API 变化；旧构建动作 1316 行 + WAIT 206 行逐位一致。

### 0.4.5
- 纯性能优化：ActionGenerator 连续相同 Control 复用；Action params 改用不可变 `Map.of`；
  WaitAction.paramsFor 用 Map.of；SupportModel supplier 构造期缓存。
- **无 API/语义/门禁变化**；动作/拒绝/WAIT 输出与旧构建逐位一致。
- 云端基准（`benchmark-stage8` run `52291124731`，EPYC 7763，-Xmx1g，reps=5 rounds=12）：
  动态规划空障碍 76.39 MB/5（15.28/次）、1 障碍 74.40 MB/5（14.88/次）、长稳 12 轮
  197.29 MB、retained heap 10.1–10.4 MB 稳定。

## 4. 门禁 / 协议兼容性

- **协议版本 1.0 不变**（manifest `GeoPath3D-Protocol-Version: 1.0`）；`PlanOutput`、`PlanStatus`、
  `Capabilities` record 字段、schema（`docs/schemas/`）均无变化。
- `Capabilities` 默认表与 v0.4.1 相同：`supportedMovementModes` 仍只含
  WALK/STEP_UP/STEP_DOWN/JUMP/FALL/WAIT/STOP/LOOK_AT，**不含 SPRINT/SNEAK/SWIM/CLIMB**；
  `motionModel` 字符串不变；`supportedGoalTypes`/`supportedActions`/`supportedPlanKinds`/
  `limits` 不变。`isTimeInvariant` 属于低层 `DynamicObstacle` 接口，不改变能力表。
- 执行门禁字段（`regionVersion`/`timedPath`/`validUntilTick`/`environmentVersion`）语义不变；
  `planOutput` 对无效/伪造扩展路径返回 `INTERNAL_ERROR`，未处理 kind 返回 `UNSUPPORTED`，
  均为显式拒绝而非可执行路径。
- `resolveGoal`/`planOutput` 的扩展相关语义仅在注册扩展时生效；无扩展时默认表与行为不变。
- 新增 `api-compat` CI（`.github/workflows/api-compat.yml`）：每次 push/PR 提取编译后 public/
  protected 签名，对照 `api-compat/public-api-v0.4.1.txt` 拦截破坏性变更，并对照
  `api-compat/public-api-v0.4.5.txt` 检查未记录的公开 API 漂移。

## 5. mc-ai 升级 0.4.1 → 0.4.5 检查清单

1. 无需改动现有 WALK 调用：`plan()`/`planOutput()` 输出、动作 params、门禁字段与 0.4.1 一致。
2. SPRINT/SNEAK：若通过 facade 规划，改用 `api.request()...mode(MovementMode.SPRINT|SNEAK)`；
   动作 `params.mode` 可用于回写按键/验证；`SWIM` 等仍必须拒绝。驱动器若直接调用低层
   `ActionGenerator`/`ActionMotionChecker`，0.4.1 起已有 mode 重载。`Capabilities` 在升 0.5.0
   前仍不宣称支持 SPRINT/SNEAK——客户端探针通过前不要把能力位当已通过。
3. 若调用 `resolveGoal`，确保 `spec`/`ctx` 非 null（现在显式 IAE）。
4. 若自定义 `DynamicObstacle`，不要随便覆盖 `isTimeInvariant` 返回 true；默认 false 保持旧行为。
5. 时间规划器（`CompactTemporalActionPlanner` 等）对静态障碍不再展开 WAIT 边，`stats` 中
   `waitTransitions` 可能为 0；到达 tick/路径不变，移动障碍/未知障碍行为不变。
6. 可选用 0.4.2 扩展 plan kind API（`PlanningExtension.plan` + `planOutput(planKind, ...)`）；
   扩展返回路径会被 facade 独立重验，失败为 `INTERNAL_ERROR`。
7. 0.4.5 只有分配优化，无接口/协议变更；jar 仍 392 classes / 无外部依赖。

## 6. 本次兼容性/回归验证（GeoPath3D 侧）

- 签名门禁工具自测 9/9（`python3 tools/test_check_api_compat.py`）。
- v0.4.1 基线 → v0.4.5 制品：无破坏性变更；新增 9 个方法（见 §2）。
- 本地全量测试 **722/722**（原 720 + 新增 2 项 PHASE-44 回归；见下）。
- 新增失败测试先行（先红后修）：
  - `Phase44DynamicPredictionRecoveryTest.delayedUnknownEnvelopeCoversTravelFromObservation`：
    UNKNOWN 运动预测的保守包络曾按查询区间宽度 `(t1-t0)` 计算最坏位移，而包络锚定在观测时刻，
    延迟查询会低估/漏掉实体内风险。修复为按 `(hi - observedTick)` 计算最坏位移；同时覆盖
    `DynamicAdapter.boundsOver`。
  - `Phase25RuntimeDynamicGateTest.dynamicRiskStillInvalidatesWhenRevisionUnsupported`：
    `RecoverySession` 曾把 `dynamicRiskInEnvelope` 检查放在 `currentDynamicRevision() != null`
    分支内，适配器不支持 revision 跟踪时会跳过动态风险回调。修复为 revision 检查（支持时）
    与风险回调始终都检查（风险时立即 releaseInput + generation bump + INVALIDATED）。
- commit 链：红测 `2618453`（新增测试，未修代码时本地失败：UNKNOWN 保守包络 maxX=20.3 < 30.3；
  generation 未 bump）→ 修复 `92266f9` → 门禁/文档/CI `3242171`。push 到 `bootstrap` 后
  `3242171` 六条 workflow 全绿：build `52297988192`（test job `161737601914`）、api-compat
  `52297988171`（job `161737481737`：341 classes / 243 fields / 3085→3094 methods，9 项新增、
  0 破坏性、快照完全一致）、external-consumer `52297988381`、benchmark `52297988241`、
  benchmark-phase2 `52297988150`、benchmark-stage8 `52297988181`（空障碍 77.10 MB/5、
  1 障碍 77.40 MB/5、长稳 196.75 MB、retained heap 10.1–10.5 MB）。
- 详细 API 差异与 CI 说明见 `api-compat/README.md`；重跑：
  `python3 tools/check_api_compat.py check --baseline api-compat/public-api-v0.4.1.txt --current <current.txt> --snapshot api-compat/public-api-v0.4.5.txt`。

## 7. v0.4.6 增量（相对 v0.4.5）

- 公开 API 签名：与 v0.4.5 **完全相同**（`api-compat/public-api-v0.4.6.txt` 与
  `public-api-v0.4.5.txt` 逐行一致）；协议 1.0、`PlanOutput`/`Capabilities`/门禁字段无变化，
  `Capabilities` 仍不含 SPRINT/SNEAK。
- 运行时修复（PHASE-44，先红后修，红测 `2618453` / 修复 `92266f9`）：
  1. `EntityPrediction.conservativeBoundsOver` 的 UNKNOWN 分支改为按
     `speed * max(0, hi - observedTick)` 计算最坏位移；原按查询区间宽度 `(t1-t0)` 会低估延迟
     窗口（宽相剪枝可能漏掉真实风险），修复同时覆盖 `DynamicAdapter.boundsOver`。
  2. `RecoverySession.checkEnvelopeConsistency` 始终检查 `dynamicRiskInEnvelope`（不再因
     `currentDynamicRevision()==null` 跳过）；revision 过期检查仅在适配器支持 revision 时执行。
- 测试 **722/722**（原 720 + PHASE-44 2 项回归）；`build.gradle` version 0.4.6，release workflow
  jar 名称同步 0.4.6。
- 制品（tag `v0.4.6`，commit `6efbf96`，release run `52299699889` success；
  manifest `GeoPath3D-Protocol-Version: 1.0` / `Implementation-Version: 0.4.6`）：
  - `geopath3d-0.4.6.jar` 792502 B / 392 classes / SHA-256
    `7389547133dbfac666374273e37198059cf8e07550fdd5c15c3e9f41a8bd87e3`
  - `geopath3d-0.4.6-sources.jar` 370277 B / 205 java / SHA-256
    `9b3aade13590c1be888766dd647fec4f91f61ef22ba83ebfe83f28893069da83`
  - `SHA256SUMS` 下载后 `sha256sum -c` 通过，`tools/check_release_jar.py` 通过
  - 同 commit `6efbf96` bootstrap 六条 workflow 全绿：build `52299691938`、api-compat
    `52299691958`、external-consumer `52299691895`、benchmark-stage8 `52299691828`、benchmark
    `52299691939`、benchmark-phase2 `52299691827`。

### 0.4.6 之后（bootstrap post-release，PHASE-45）

- commit `abb34d6`（红测 `f6a5757`）在 `v0.4.6` 发布 tag 之后修复三处边界，**不在 v0.4.6 资产内**：
  `EntityObservation` 构造拒绝负/无限 `errorRatePerTick`；`PathVersionGate` 对未被变更记录覆盖的
  变化 path chunk 保守 STALE；`RecoverySession` 非计划 Output 携带当前 generation/requestId。
  公开 API 签名与 `public-api-v0.4.6.txt` 快照仍完全相同，协议 1.0，`Capabilities` 不变；
  725/725 测试；详见 `docs/PHASE45-BOUNDARY-HARDENING.md`。

## 8. v0.4.7 增量（相对 v0.4.6）

- 公开 API 签名：与 v0.4.6（及 v0.4.5/v0.4.1 新增 9 方法后的全部签名）**完全相同**
  （`api-compat/public-api-v0.4.7.txt` 逐行一致）；协议 1.0、`PlanOutput`/`Capabilities`/门禁字段
  无变化，`Capabilities` 仍不含 SPRINT/SNEAK（UNSUPPORTED）。
- 本版收录 v0.4.6 tag 之后的修复：
  - PHASE-45：`EntityObservation` 构造拒绝负/无限 `errorRatePerTick`（NaN 仍为 UNKNOWN）；
    `PathVersionGate` 要求每个变化的 path chunk 被完整变更记录的 affected 区域覆盖，否则保守 STALE；
    `RecoverySession` 非计划 Output 携带当前 generation 与 requestId。
  - PHASE-46：`ActionMotionChecker` 构造拒绝非 WALK/SPRINT/SNEAK mode（IAE）；
    `MinecraftPlayerProfiles.fromStateForMode` 拒绝 null mode（IAE）；新增 8 项 SNEAK/SPRINT
    引擎侧边界测试（边缘保护、1.5 净空、速度因子/profile、重放拒绝与跳 boost 隔离）。
- 测试 **733/733**；`build.gradle` version 0.4.7，release workflow jar 名称同步 0.4.7。
- 制品与 release run 证据在发布后记录于本文 §1/§6；0.4.6 的 §7 内容仍保留（0.4.6 不包含
  PHASE-45/46；需要这些修复的调用方应升级到 0.4.7）。
- 制品（tag `v0.4.7`，commit `7f3d51b`，release run `52306883270` success；
  manifest `GeoPath3D-Protocol-Version: 1.0` / `Implementation-Version: 0.4.7`）：
  - `geopath3d-0.4.7.jar` 793049 B / 392 classes / 424 entries / SHA-256
    `54266cf489b0a6f93445b3394f821e3fbaf5bd74e51efc83ae0800a185f22499`
  - `geopath3d-0.4.7-sources.jar` 370722 B / 205 java / SHA-256
    `0624b0ed59b30581afacbe321e2b1f2d682b4a1b820c6b7a5d0637d8dbd099d0`
  - `SHA256SUMS` 下载后 `sha256sum -c` 通过，`tools/check_release_jar.py` 通过
  - 同 commit `7f3d51b` bootstrap 六条 workflow 全绿：build `52306873626`、api-compat
    `52306873546`、external-consumer `52306873543`、benchmark-stage8 `52306873520`、benchmark
    `52306873623`、benchmark-phase2 `52306873618`。

## 9. v0.5.0 增量（相对 v0.4.7）：SPRINT/SNEAK 能力表开启

- **公开 API 签名**：与 v0.4.7（以及 v0.4.6/v0.4.5）完全相同
  （`api-compat/public-api-v0.5.0.txt` 逐行一致）；协议仍 **1.0**，`PlanOutput`/门禁字段/schema 无变化。
- **唯一行为变化**：`GeoPath3D.CAPABILITIES.supportedMovementModes` 加入 `MovementMode.SPRINT`、
  `MovementMode.SNEAK`（`SWIM`/`CLIMB` 仍缺席）；`motionModel` 文案由
  `...WAIT); SPRINT/SNEAK/SWIM/CLIMB unsupported` 改为
  `...WAIT/SPRINT/SNEAK); SWIM/CLIMB unsupported`。`ProgramCompiler` 现在接受
  `ProgramNode.Move(SPRINT|SNEAK)`（仍拒绝 SWIM/CLIMB）；扩展合并逻辑不变（可继续声明
  WALK/SPRINT/SNEAK 之外的模式如 CLIMB 测试合并，或声明 SPRINT/SNEAK 与基础重合）。
- **开表依据**：mc-ai PR #125 merge `cd96dda` / head `1064cb6` / 探针 run `52340232591` job
  `161882076938`（artifact `18067843578`）真实客户端证据 2.1–2.9 全过、2.10 按管理员判定
  不阻塞；GeoPath3D 第二轮复核 `docs/0.5.0-REVIEW-R2-2026-12-28.md` 通过；双方确认记录写入
  `docs/INTEGRATION_CONTRACT.md` §18。
- **测试**：733/733（`CapabilitiesPlanOutputTest` 改为断言 SPRINT/SNEAK 已声明、SWIM/CLIMB 仍未
  声明、`motionModel` 0.5.0 文案；`PlanningExtensionTest` 用 CLIMB 验证扩展合并；`ProgramCompilerTest`/
  `Stage6ProgramInteractionChainTest` 改为 SPRINT/SNEAK 编译通过、SWIM/CLIMB 被拒绝）；
  `examples/extension-consumer` 断言同步（plain engine 0.5.0 声明 SNEAK，仍不声明 SWIM/CLIMB）。
- **制品**（tag `v0.5.0` → commit `ec8981c91b97db4c8d97e8137432638cd0626471`，release run
  `52348247242` success；manifest `GeoPath3D-Protocol-Version: 1.0` /
  `Implementation-Version: 0.5.0`）：
  - `geopath3d-0.5.0.jar` 793076 B / 392 classes / 424 entries / SHA-256
    `0b790f7c6b64faa4f5c3ac825770111d0f3df243b4b3c87ddfff5d8ca7ce7b44`
  - `geopath3d-0.5.0-sources.jar` 370727 B / 205 java / SHA-256
    `0645fddcc3c85323f92c8087dde4e8b7a9e2256fa3b99a7e4e74d67ec2224bb9`
  - `SHA256SUMS` 下载后 `sha256sum -c` 通过；`tools/check_release_jar.py` 通过；
    `examples/extension-consumer/run.sh` 用发布 jar 跑通 32 项检查（含 plain engine 声明 SNEAK、
    不声明 SWIM/CLIMB 的 0.5.0 断言）
  - 同 commit `ec8981c` 六条 bootstrap workflow 全绿：build `52348238350`、api-compat
    `52348238413`、external-consumer `52348238361`、benchmark-stage8 `52348238454`、benchmark
    `52348238362`、benchmark-phase2 `52348238486`。
