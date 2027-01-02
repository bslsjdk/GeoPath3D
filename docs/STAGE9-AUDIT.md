# Stage 9 GeoPath3D v0.6.0 后续审计报告

日期：2027-01-02 · 范围：v0.6.0 发布后审计（工作流 C）· 仓库：`bslsjdk/GeoPath3D`（B 唯一写入；未改 mc-ai）
基线：`bootstrap` `efcbaf5057f428cc66e49d9dddf8a1f887411017`（v0.6.0 tag → `bb6a740b`），open PR 0，
最近 6 个 push workflow 全 success（api-compat 53204508257 / external-consumer 53204508089 /
benchmark 53204508074 / benchmark-stage8 53204508046 / build 53204508043 / benchmark-phase2 53204508038）。
审计时 mc-ai：`mc-ai` `b651fccf40c4a30d60b941a3d5f517160307997e`，open PR 0，pin `libs/geopath3d-0.6.0.jar`
（SHA-256 `138f35fae5b0daaa52e5ff39a8f2aa417c567a3293caa9ca2ce181fcd5e9e805`，`.github/workflows/ci.yml` 多处
`sha256sum -c` 校验）；mc-ai 主分支 CI：Java CI 53273714515 / task-service-e2e 53273714543 success。

## 1. 审计方法

- 只读核对 GeoPath3D 发布 jar `geopath3d-0.6.0.jar`（798932 B）、sources、`SHA256SUMS`、`api-compat/public-api-v0.6.0.txt`、
  manifest、`jdeps` 与源码/测试/文档；只读核对 mc-ai 实际 pin 与 `io.geopath3d.*` 调用（未修改 mc-ai）。
- 本地全量 `./gradlew test --offline`（Java 21，-Xmx768m test / Gradle JVM 1.5g）。
- 用发布 jar 单独编译/运行 `examples/extension-consumer` 外部消费者（不加入源码/测试 classpath），
  并另写临时外部探针只依赖 release jar 验证 `CapabilityMatrix` 与 `PlannerRequestBuilder.mode` 拒绝语义
  （临时 probe 不入库；其断言已并入 `examples/extension-consumer` 的公开检查）。
- 复现优先：没有先改库代码；先跑测试/外部探针/读文档，把发现的文档与外部验证缺口记录后再修。

## 2. 结论摘要

1. **未发现 v0.6.0 库代码的已证实缺陷**：API/semantics 与文档矩阵一致；`CapabilityMatrix.engine()` 17 条
   （10 SUPPORTED / 0 UNVERIFIED / 7 UNSUPPORTED），supported movement 集合与 `Capabilities.supportedMovementModes`
   完全一致；request-mode 仅 `WALK/SPRINT/SNEAK`，`STEP_UP/STEP_DOWN/JUMP/FALL/WAIT/STOP/LOOK_AT` 是 action/
   执行原语，传入 `PlannerRequestBuilder.mode` 一律 `IllegalArgumentException: unsupported request movement mode`；
   SWIM/CLIMB/FLY/LAVA/`vehicle.boat/minecart/horse` 均为 UNSUPPORTED 且 reason 非空；未知 id 为 `Optional.empty()`。
2. **确认并修复了文档/外部消费者验证缺口（docs/examples-only，不改库 API/版本）**：
   - `docs/API.md` 缺 v0.6.0 能力矩阵/请求模式说明；`docs/EXTERNAL-CONSUMER-GUIDE.md` 仍写 0.4.2/31 项检查，
     外部消费者示例未调用 v0.6.0 新 API。
   - 多个活动/阶段文档过时声称 SPRINT/SNEAK 不支持：`docs/INTEGRATION_CONTRACT.md` §17、
     `docs/STAGE5-ENGINE-APIS.md`、`docs/STAGE6-PROGRAM-INTERACTION.md`、`docs/STAGE7-EXTENSION-API.md`；
     现已标注历史阶段语义与 0.5.0+ 现状，并说明扩展声明不进内置 `CapabilityMatrix`。
   - `docs/CAPABILITY-MATRIX.md` 测试数量仍写 "733+"，更新为 742 并链接本审计。
3. **mc-ai 调用契约匹配，但发现 3 个 mc-ai 侧改进点（归属 mc-ai，已反馈 A，不在本仓库修改）**：
   - `mc-ai-task/.../ObservationBroker.java:301` 硬编码 `geopath3dVersion="0.6.0"`（建议从 manifest
     `Implementation-Version` 或常量读取，避免 pin 升级后元数据漂移）。
   - `ObservationBroker.java:326-332` 的 `requestModeSupported` 只列 WALK/SPRINT/SNEAK/SWIM/CLIMB 五个键，
     未列出 STEP_UP/STEP_DOWN/JUMP/FALL/WAIT/STOP/LOOK_AT（建议遍历全部 `MovementMode.values()` 或明确文档说明，
     使“原语不是 request mode”对模型显式可见）。
   - `mc-ai-geopath/.../GeoPathNavigationSession.java:401` 用 `supportedMovementModes().contains(mode)` 作为
     非 WALK 门禁，而不是 `supportsRequestMode`；当前 `TaskProgramParser.parseMode` 只接受
     WALK/SPRINT/SNEAK（131-135 行），且 facade 构建有 try/catch，安全无崩溃；建议改用 v0.6.0
     `supportsRequestMode/CapabilityMatrix.requestModeSupported` 提前返回更清晰原因。
   其余核对：pin jar 与 release SHA 一致；`capabilitiesGet()` 调用 `CapabilityMatrix.entries()`/状态分类/
   `requestModeSupported()` 与 v0.6.0 签名匹配；mc-ai 三版本真机记录见其审计文档（本次不改 mc-ai）。

## 3. API/语义核对结果（v0.6.0 发布 jar）

| 核对项 | 结果 | 证据 |
|---|---|---|
| 发布资产/SHA/manifest | 通过 | jar 798932 B SHA-256 `138f35fa…e805`；sources 374260 B SHA-256 `7239769f…67d5`；`SHA256SUMS` 一致；`check_release_jar.py` OK；protocol 1.0 / impl 0.6.0 / entries 427 / sources 240；`jdeps -s` 仅 `java.base/java.management/jdk.management` |
| API 兼容 | 通过 | `check_api_compat.py check --baseline v0.4.1 --current release-jar --snapshot v0.6.0` 无破坏性变更、逐行一致 |
| CapabilityMatrix 一致性 | 通过 | `CapabilityMatrix.engine()` 17 条目；supported movement id 集合 == `Capabilities.supportedMovementModes`；引擎单测 `CapabilityMatrixTest` 4 项 |
| request-mode 边界 | 通过 | `supportsRequestMode`/`requestModeSupported` 仅 WALK/SPRINT/SNEAK；其他模式 `PlannerRequestBuilder.mode(...).build()` 均抛 IAE（`CapabilityMatrixTest.nonRequestModesAreRejectedExplicitlyAtBuild`） |
| 未支持能力显式拒绝 | 通过 | SWIM/CLIMB/FLY/LAVA/boat/minecart/horse UNSUPPORTED+reason；`GoalResolver`、`NavigationCoordinator`、`NavigationExecutionController`、`RecoverySession` 对 inWater/inLava/flying/swimming/passenger 显式拒绝（P1 测试 + 64 例随机 ineligible 状态，全绿） |
| 文档与代码一致 | 修复后一致 | 本 PR 更新 API/External guide/contract §17/STAGE5/6/7/Capability matrix；历史评审/PHASE 报告保留原日期与历史状态 |
| 扩展模式语义 | 已知边界（非缺陷） | 扩展声明的 `movementModes()` 合并进 `capabilities()`，但不会进入内置 `CapabilityMatrix.engine()`；扩展作者需自证，文档已明确 |

## 4. 未支持能力误报检查

- `Capabilities.supportedMovementModes` 不含 SWIM/CLIMB/载具（`MovementMode` 无载具枚举；`vehicle.*` 只在矩阵）；
  `motionModel` 仍写 `SWIM/CLIMB unsupported`。
- `GoalResolver`：ineligible player（水/熔岩/飞行/游泳/骑乘）→ `UNSUPPORTED`（含新增全标志回归测试）。
- `NavigationCoordinator.submit`：ineligible → `REJECTED`、`usable=false`。
- `NavigationExecutionController.tick`：ineligible → `FAILED`、`releaseInput=true`、零 forward/sideways/jump。
- `RecoverySession.tick`：ineligible → `FAILED` / `PLAYER_STATE_UNSUPPORTED`（`PLAYER_STATE_UNSTABLE`）、
  `releaseInput=true`、零控制。
- `PlannerRequestBuilder.mode`：`WALK/SPRINT/SNEAK` 以外的所有 `MovementMode` 都明确 IAE，不降级为 WALK。
- 载具：`PlayerState.passenger=true` 被所有入口拒绝；无隐藏 vehicle 支持路径。

## 5. 安全行为审计（未发现需修改库代码的问题）

- **未加载/未知区块**：`ChunkCoverage`/`ChunkState`（LOADED/UNLOADED/UPDATING）、`IncrementalSnapshotCollector`、
  `RegionVersion`、`PathVersionGate`、`ReplanTransaction`；未知不当空气，未加载/版本不可靠走显式 STALE/
  CHUNK_UNLOADED/CHUNK_VERSION_UNRELIABLE（F18/F19/F24/F29/F45 测试全绿）。
- **世界/维度变化**：`RegionVersion`（worldToken/dimension/chunk lifecycle）、`SessionIsolationGate`、
  `RecoverySession` 世界/维度失配失败、`PlanScheduleGate`；跨会话旧结果 STALE（Phase19/24/29/36）。
- **动态环境/不完整数据**：`EntityObservation` UNKNOWN/EXPIRED 保守处理；`DynamicCollisionDetector` 对旋转/
  未知运动/未知误差返回 UNSUPPORTED，不判安全；动态 revision 门禁与恢复重验证（Phase25/26/27/44 全绿）。
- **执行反馈/恢复**：`NavigationExecutionController` 每 tick 真实状态/版本/覆盖/接管门禁，ineligible/手工接管/
  区块 lifecycle/动态风险均显式停止并释放输入；`RecoverySession` 有界重试/版本发布校验；全量 742 测试通过。
- **真实客户端 vs 测试夹具语义差异**：GeoPath3D 夹具使用合成 BoxShape/Compound/地表属性，证明几何/门禁/
  状态机，不证明真实客户端地形/性能；真实客户端证据在 mc-ai 仓库（Pin/BridgeWorldStateSource/Stage7-8），
  本仓库不把夹具结果冒充真机。明确未覆盖：SWIM/CLIMB/载具、旋转动态体、Compound 动态碰撞、恒加速障碍 CCD 等
  （源码显式 UNSUPPORTED）。
- **重同步**：真实客户端断线/重连/迟到响应/观察 STALE 由 mc-ai Stage8 协议层负责；GeoPath3D `RegionVersion`
  与 `DynamicRevision` 提供版本/会话身份门禁，真实客户端 race STALE 未在 GeoPath3D 仓库单独复现（mc-ai fake-bridge
  覆盖，Stage8 真机 raceObs=OK 未强制）。

## 6. 性能基准可复现性与口径

- `benchmark-stage8` 在 `bootstrap` push 自动跑（run 53204508046 success），`Stage8BaselineBenchmark` 用
  `-Dstage8.reps=5 -Dstage8.rounds=12 -Dstage8.slice=512`；`ThreadMXBean` 线程分配量、`Runtime` heap（强制 GC）、
  `ThreadMXBean` 线程数、wall time P50/P95/最大/平均；CI 同时记录 runner CPU/JDK/Gradle/commit 到
  `reports/benchmark/stage8/environment.txt` 作为 artifact。
- **口径限制**：数字依赖 runner CPU 型号与 JVM 参数（历史文档已明确不同 CPU 不可直接比）；`System.gc()` 后
  heap 是近似 retained 指标，非精确堆测量；性能数据只在 CI artifact，不随 git 提交；`docs/STAGE8-PERFORMANCE-BASELINE.md`
  是 0.3.8 历史基线（含不同 commit/runner），不能当作 v0.6.0 当前数字；v0.6.0 无新基准承诺，库代码未变。
- 可复现命令：`./gradlew benchmarkStage8 -Pstage8Commit=<sha> -Pstage8Reps=5 -Pstage8Rounds=12 --no-daemon`；
  artifact 名 `geopath3d-benchmark-stage8`。

## 7. Java / Minecraft 版本兼容边界

- 核心 `src/main/java` 编译 `--release 21`，源码无 `net.minecraft`/`org.fabricmc`/`com.mojang` import；
  发布 jar `jdeps -s` 仅 JDK 模块；协议 1.0 manifest 字段一致。
- GeoPath3D 不含 Minecraft 版本代码/数据；它只消费标准化的 `WorldStateSource`/`PlayerState`/
  `EntityObservation`/`SurfaceProperties` 等，由 mc-ai 适配层负责 1.21.1/26.3/26.4.1 差异。故 GeoPath3D 版本兼容
  边界是“Java 21 + 协议 1.0 + 适配器实现语义”，不宣布某个 MC 版本由 GeoPath3D 自身验证。
- mc-ai pin 的 jar SHA 与本仓库 v0.6.0 release 一致；旧版 v0.4.1–v0.5.0 调用方兼容（additive API）。

## 8. 外部消费者验证证据

- 本地用发布 jar `/tmp/gp3rel06/geopath3d-0.6.0.jar` 运行 `examples/extension-consumer/run.sh`：
  **38 checks passed**（含本次新增的 6 项 v0.6.0 检查：17 条矩阵、SWIM/CLIMB/vehicle UNSUPPORTED+reason、
  request-mode 仅 3 值、action primitive 非请求模式、未知 id 缺失、自定义 UNVERIFIED 区分；原 32 项全部保留）。
- 临时独立探针（仅依赖 release jar、无源码树）：`CAPABILITY_MATRIX_EXTERNAL_PROBE_OK`（protocol 1.0，
  entries=17/supported=10/unverified=0/unsupported=7；未知 id 空；SWIM/CLIMB/STEP_UP/JUMP/WAIT 作为 mode 均 IAE）。
- 本次外部消费者示例改动为 examples-only（不加库 API/版本）；PR CI `external-consumer` 将运行同一脚本对
  build jar（从当前代码构建，等价 v0.6.0 库代码）执行 38 项检查；结果见 PR/运行记录，不预填。

## 9. 结论与后续

- **v0.6.0 库代码无需修改**；不发布新版本。已修文档准确性与外部消费者覆盖（docs/examples PR）。
- 仍需后续（不属 Stage9 本次库修复）：SWIM/CLIMB/载具/FLY/LAVA 需 0.7.0 契约（见 `docs/CAPABILITY-MATRIX.md` §3）；
  真实客户端三版本证据由 mc-ai 侧回归；mc-ai 上述 3 个调用侧改进建议由 A 决定是否纳入。
- 证据限制如实保留：GeoPath3D 仓库无 Minecraft 客户端/真实世界夹具；性能数字依赖 CI runner；内置矩阵无
  UNVERIFIED 项；扩展声明不进内置矩阵。

## 10. 最终集成与 CI 记录（2027-01-02）

- 审计 PR：**#3**（`stage9/audit` → `bootstrap`），合并提交 / `bootstrap` HEAD
  **`74af217fa4c3912a5475df684020357c9fb6118b`**，tree **`54e2f19bec377b7b78ef0bae441b786ca50d60b7`**；
  PR 合并后 open PR 0（后续 docs-only 记录提交由 PR #4 完成，库代码/发布资产不变）。
- PR #3 CI（commit `252d7587504458096e240ca30b8df5eb4fbbb6f5`）全部 success：
  - api-compat run `53296053638` / job `165051008867`
  - build run `53296053644` / jobs `165051008801`（plan）、`165051071992`（test）
  - external-consumer run `53296053666` / job `165051008698`（38 项检查）
- `bootstrap` push CI（commit `74af217f`）全部 success：
  - build run `53296369173` / jobs `165052023292`（plan）、`165052073010`（test）
  - api-compat run `53296369194` / job `165052023433`
  - external-consumer run `53296369276` / job `165052023649`
  - benchmark run `53296369297` / job `165052023928`
  - benchmark-stage8 run `53296369278` / job `165052023683`
  - benchmark-phase2 run `53296369330` / job `165052023898`
- 本地证据（与 PR 同代码树）：`./gradlew test --offline` 742/742（138 classes，0 fail/err/skip）；
  发布 jar `geopath3d-0.6.0.jar` 外部消费者 38 checks passed（`CAPABILITY_MATRIX_EXTERNAL_PROBE_OK` 临时探针
  同结论）；`check_release_jar.py` OK；`jdeps -s` 仅 JDK 模块；`check_api_compat.py` 无破坏性变更。
- 结论不变：**GeoPath3D v0.6.0 库代码无已证实缺陷，不发布新版本/不改发布资产**；本次只有 docs/examples
  审计与外部消费者验证；SWIM/CLIMB/载具/FLY/LAVA 维持 UNSUPPORTED；mc-ai 侧 3 条建议由 A 评估。
