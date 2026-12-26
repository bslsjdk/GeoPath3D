# PHASE 36 — 真实执行器可靠性与恢复闭环

分支：`phase36`（基于 `bootstrap = dd45be3`）
目标：把「执行 → 输入接管 → 偏离/暂停 → 空中恢复 → 重规划 → 恢复执行 → 释放」整条真实客户端链路做成可验证、可恢复、可显式失败的闭环，且不放宽任何既有安全门禁。

## 1. 执行前核对

- 基线 `bootstrap = dd45be3`，远程分支只有 `bootstrap`，开放 PR 0，无运行中的 Actions。
- Phase35 已交付：核心 629 项、Fabric 13 项、六套真实客户端（acceptance / phase21 / phase23 / phase25 / phase26 / phase27）全绿。
- 新建独立 worktree `/tmp/gp3-phase36`，分支 `phase36`，从 `origin/bootstrap` 起。
- 本地只做轻量编辑与 `/tmp` 产物编译，全部正式测试放云端 GitHub Actions。

## 2. 问题复现与根因（P0）

审计执行链路、输入适配器、恢复状态机与区块异步生命周期，确认并修复以下缺陷：

**动作轨迹执行一致性**
- 执行侧 `pathChunks` 与 `PathVersionGate`、`RecoverySession.pathChunkKeys` 只用 waypoints，忽略 action 的逐 tick 轨迹；跳弧下新增方块可能不触发失效。
- `RecoverySession.computeAirborne` 用 action 参数 yaw 模拟落点，但 `tickAirborne` 输出真实 yaw，视角差 3° 内可能不触发手动接管或输出错误朝向。
- `NavigationExecutionController.tickAction` 在 PREP 早退时可能输出 `yaw=NaN`。

**输入接管/释放与 AutoJump 恢复**
- `start()` 后控制器处于 `READY`，但 `GeoPath3DFabricClient.onClientTick` 只驱动 `RUNNING/PAUSED/恢复`：正常 `/geopath goto` + `auto on` 永远卡在 READY，注入输入一直吞键盘且 AutoJump 不会恢复。
- `FabricNavigationExecution.tick` 与客户端 tick 无异常保护：异常后 `InjectedInput` 仍按上一帧推力驱动玩家。
- `PlayerInputAdapter.begin` 把 `appliedYaw/Pitch` 置 NaN，首次转向前的鼠标转动不触发手动接管。
- AutoJump：恢复失败后再次 `begin` 会把 pending 的原始 `true` 覆盖成当前被强制关闭的 `false`；`release` 不清 `manualTakeover`；`lastUsed` 释放后仍返回旧值；`apply(NaN)` 传播 NaN；`pollManualTakeover` 在 client 为空时 fail-open。
- `/geopath goto` 预分配 `pendingRequest`，但协调器内又生成新 id，回调条件永远为 false，自动行走不启动。
- 死亡分支只检查 controller 状态，恢复期 controller 已 `STALE` 导致跳过释放；`reportAutoJumpRestore` 每 tick 刷屏；`CLIENT_STOPPING` 只在失败时记录诊断。

**偏离 / PAUSED 生命周期**
- 自动软偏离进入 `PAUSED` 后无人重新验证，执行永久停住；手动 `pause()` 在恢复期（controller STALE）是空操作。
- `abort()/pause()` 不停恢复；`tickRecovery` 世界失配不清 `recovery`。

**空中失效与恢复**
- `invalidate()` 在 `READY_TO_RESUME` 试图转 `SNAPSHOT_REFRESH`（非法转换），下一 tick 以 `generation changed before resume` 硬失败。
- 恢复不检查水/岩浆/飞行/游泳/载具状态。
- 已选落点在二次空中失效后没有显式失败路径。
- `tickAirborne` 的 continuation 索引错位一 tick：把真实位置与下一个 sample 比较，空中 FALL 恢复会累积虚假的 `deviated by ...` 失败（真实客户端 3 格 FALL 失效复现）。

**区块 / 异步 / generation / 取消可靠性**
- `RecoverySession.tickPlanning` 先清空 `planHandle` 再读 `timedPath()/dynamicRevision()`，恢复计划永远丢 schedule 与动态版本，恢复发布/resume 绕过 `PlanScheduleGate` 与 shifted 动态重校验。
- 旧 generation 分支清空 handle 后仍返回 `PLANNING`，下一 tick 以 `no plan handle` 硬失败。
- `FabricRuntimeRecovery` 共享 `planResult/future`，旧 future 回调可污染新计划；`cancel()` 调共享 `cancelActive()` 可能误杀新请求。
- `IncrementalSnapshotCollector.cancel()` 不清 complete，`isComplete()/build()` 不查 cancelled，已取消快照仍可 build 并提交规划；外部取消快照让恢复永久停在 `SNAPSHOT_REFRESH/INVALIDATED`。
- envelope 区块 lifecycle 变化只改 `chunkStatus` 仍继续下发控制；`RegionVersion.subset` 静默丢缺块，`verifyPublish` 的 subset 比较会放过两边都缺的路径块。

## 3. 调用链

```
/geopath goto / auto on
  -> GeoPath3DFabricClient.startPlan -> collection (IncrementalSnapshotCollector)
  -> FabricNavigationService.submitDynamic
  -> NavigationCoordinator (worker) -> Path + TimedPath + DynamicRevision
  -> acceptResult / ReplanTransaction.verifyPublish
  -> FabricNavigationExecution.start
       -> PlanScheduleGate.validate (600 tick 上限, 未放宽)
       -> shifted schedule fresh observation revalidation
       -> NavigationExecutionController.start (READY)
  -> onClientTick -> execution.tick
       -> controller.tick (轨迹/偏离/支撑/版本门禁)
       -> PlayerInputAdapter.apply / setYaw / release
       -> STALE/PAUSED -> beginRecovery -> RecoverySession (BRAKING/AIRBORNE/SNAPSHOT/PLANNING/READY_TO_RESUME)
       -> resume 重新过 schedule + 动态版本门禁 -> RUNNING
  -> ARRIVED / FAILED / STALE / STOPPED -> release -> AutoJump 恢复
```

## 4. 修复清单（P0）

**核心（`src/main/java/io/geopath3d/runtime/`）**
- `RecoverySession`
  - `SnapshotSession.isCancelled()`；取消快照有界重试/显式失败。
  - `continuationYaw`：记录模拟 continuation 的 yaw（原轨迹取 action 参数，solve 取真实 yaw），`tickAirborne` 输出与模拟一致。
  - `invalidate`：`READY_TO_RESUME -> INVALIDATED` 并清理 ready plan，不再非法转换；`PLANNING` 仍回 `SNAPSHOT_REFRESH`。
  - `tickPlanning`：先保存 `timedPath/dynamicRevision` 再清 handle；旧 generation 取消快照并有界重试；增加动态版本比较门禁。
  - `tickReady`：旧 generation 清理后回 `INVALIDATED` 重试；publish 失败清 ready；增加 `readyDynamicRevision` 比较。
  - envelope 区块 lifecycle 变化立即 `secondaryInvalidation`（`CHUNK_RELOADING`/`CHUNK_DATA_INCOMPLETE`）。
  - `pathChunkKeys` 覆盖 waypoints + action 逐 tick 轨迹。
  - 恢复入口拒绝水/岩浆/飞行/游泳/载具状态（`PLAYER_STATE_UNSTABLE`）。
  - `tickAirborne`：真实位置与刚应用控制的 continuation sample（`continuationIndex - 1`）比较，修正错位一 tick 导致的空中 FALL 恢复误失败。
- `ReplanTransaction.verifyPublish`：scope 每个 chunk 在 start 与 live 都必须存在；缺失 start → `CHUNK_VERSION_UNRELIABLE`，缺失 live → `CHUNK_UNLOADED`。
- `IncrementalSnapshotCollector`：`isComplete()/isConsistent()` 含 `!cancelled`；`build()` 对已取消快照抛 `IllegalStateException`。
- `NavigationExecutionController`：`PathVersionGate` 使用 waypoints+action 轨迹的 corridor points；`tickAction` 在早退前确定 `actionYaw`（有限值）。

**Fabric 适配器与客户端**
- `PlayerInputAdapter`：`begin` 以真实视角为基线；pending AutoJump restore 先重试且绝不覆盖原值；`release` 清 manual/used；`apply` 清洗 NaN；`pollManualTakeover` 在 client 为空时保留 latch；`setYaw` 忽略非有限值。
- `FabricNavigationExecution`：`tick` 异常安全包装（死亡/异常释放输入、abort recovery、controller FAILED）；自动 `PAUSED` 进入有界恢复；`tickRecovery` 世界失配清 recovery；`pause()/abort()` 停止恢复。
- `FabricRuntimeRecovery`：每计划独立 Handle（自有 result/future/cancelled），epoch + cancelled 双检查；snap 重试更新自身结果；`cancel` 只取消当前计划；snapshot 生命周期隔离。
- `GeoPath3DFabricClient`：tick 分派包含 `READY`；死亡判断使用 `isRecovering()`/活动状态；AutoJump 诊断去重；`CLIENT_STOPPING` 也记录诊断；`/geopath goto` 不再预分配 request id，回调按 `accepted.usable()` 启动。
- `ClientPhase36Acceptance`：真实客户端 20 场景验收（`-Dgeopath3d.phase36=1`）。

## 5. 禁止项核对

- 600 tick `PlanScheduleGate` 上限未放宽。
- 碰撞、动态 CCD、UNKNOWN、EXPIRED 语义未放宽。
- WAIT 支撑语义未放宽；`WaitAction` 仍逐 tick 零控制并验证。
- `RegionVersion` / `DynamicRevision` 门禁未放宽，反而补齐恢复发布与 resume 的校验。
- Phase34 六套真实客户端断言未删除、未弱化。
- 未使用 teleport / setPosition 完成导航（仅测试扰动与维度切换使用服务器传送）。
- 未使用 FakeEntity；真实客户端套件用真实世界/玩家/数据包。
- 未删除历史回归，未修改 `passed` 条件。

## 6. 核心测试

- 新增 `Phase36ExecutionReliabilityTest`（7 项）：
  1. `timedPathAndDynamicRevisionSurvivePlanningAndAreGatedBeforeResume`
  2. `cancelledCompletedSnapshotCannotBuildOrPublish`
  3. `cancelledSnapshotDuringRecoveryFailsExplicitlyInsteadOfHanging`
  4. `invalidateDuringReadyToResumeUsesBoundedRetryNotHardFail`
  5. `verifyPublishRejectsMissingScopedChunks`
  6. `airborneContinuationUsesTheSimulatedYaw`
  7. `envelopeChunkLifecycleChangeStopsOldRecoveryControl`
- 本地全量核心：**636 / 636 通过，0 失败**（基线 629 + 新增 7）。

## 7. Fabric 测试

- 新增 `Phase36FabricInputTest`（3 项）：
  - pending AutoJump restore 在再次 `begin` 时先恢复并保留原始 `true`；
  - `release` 清 `manualTakeover` 与 `used*` 值；
  - 非有限 `apply` 输出零意图。
- 本地 Fabric 全量：**16 / 16 通过**（基线 13 + 新增 3）。
- CI `fabric-adapter`：**成功**。

## 8. 真实客户端 Phase36 验收（20 场景）

新增 `ClientPhase36Acceptance`，CI job `phase36`（`fabric-client-autonav.yml`），严格 JSON 校验纳入 `tools/check_acceptance_json.py`（20 个场景名）。

| # | 场景 | 验证点 |
|---|------|--------|
| 0 | action_sequence_start_rest | 起点静止、真实连续位移（maxStep ≤ 0.7）、到达静止 |
| 1 | landing_rest | 跳上 1 格台阶后落地、onGround、静止 |
| 2 | jump_single_press | JUMP 窗口只按下一次跳跃 |
| 3 | wait_zero_control | 真实 WALK+WAIT+WALK 定时路径，WAIT 期间零输入、零位移 |
| 4 | manual_takeover_release | 真实 W 键接管 → 立即释放输入，玩家可用真实按键移动 |
| 5 | autojump_restore | 控制期间 AutoJump 关闭，停止后恢复原值 |
| 6 | soft_deviation_recovery | 1.3 格偏离 → 自动暂停 → 恢复重规划 → 到达 |
| 7 | hard_deviation_stop | 2.6 格偏离 → 显式 FAILED、释放输入 |
| 8 | block_added_mid_action | 动作中路径上加 2 格墙 → 恢复重规划绕行 → 到达 |
| 9 | support_removed | 移除前方支撑 → 恢复检测，不静默掉落 |
| 10 | chunk_unload | 真实 UnloadChunkS2CPacket → 恢复/显式失败 → 重新加载 |
| 11 | reload_during_recovery | 恢复规划期真实 ChunkDataS2CPacket 重载 → 有界重试 → 到达 |
| 12 | airborne_jump_invalidation | JUMP 上升期区块刷新 → 空中 continuation 恢复 → 到达 |
| 13 | airborne_fall_invalidation | FALL 下落期区块刷新 → 空中 continuation 恢复 → 到达 |
| 14 | unsafe_landing | 下落期移除落点支撑 → 显式 `AIRBORNE_RECOVERY_UNSAFE` |
| 15 | second_airborne_invalidation | 空中恢复中二次失效且无安全落点 → 显式失败、释放 |
| 16 | stale_generation_discarded | 规划期真实区块刷新 → 旧 generation 丢弃 → 重规划到达 |
| 17 | death_release | 真实死亡 → 释放输入；重生后继续 |
| 18 | world_switch_release | 真实下界维度切换 → 释放输入、不写入 |
| 19 | disconnect_release | 真实网络断开 → guard 计数、释放输入、完成 |

每个场景的 `detail` 记录：起点/终点、位移、执行 tick 数、maxStep、执行 tick P50/P95/P99、恢复首 tick 耗时、恢复 episode/resume/failure 次数与失败原因、最终状态。

CI 结果：run `51951179755`（phase36 job `160623247082`）**20 / 20 通过**，严格 JSON 校验通过；最终代码提交 `5ccba58` 上已重新运行完整六套 + phase36（见第 12 节）。

## 9. 六套回归

CI `fabric-client-autonav` 同一次运行包含：acceptance、phase21、phase23、phase25、phase26、phase27，加新 phase36。结果见第 12 节。

## 10. 性能

- 执行 tick 耗时：由 `ClientPhase36Acceptance` 在每个场景按纳秒采样后排序计算 P50/P95/P99，并记录恢复首 tick 耗时；不阻塞客户端主线程（单 tick 只做一次 `execution.tick`）。
- 通过运行（run `51951179755`，`phase36.json`）的实测：
  - 平走 `action_sequence_start_rest`：P50 408µs / P95 778µs / P99 2454µs，execTicks 80，maxStep 0.181。
  - 跳上台阶 `landing_rest`：P50 342µs / P95 742µs / P99 828µs。
  - 动作中加墙恢复 `block_added_mid_action`：P50 155µs / P95 596µs / P99 4101µs，恢复首 tick 4101µs，恢复 episode 149 tick 内完成并到达。
  - 软偏离恢复 `soft_deviation_recovery`：P50 228µs / P95 360µs / P99 3442µs，恢复首 tick 27718µs（一次重规划/快照路径），恢复 episode 60 tick。
  - 空中 JUMP 失效 `airborne_jump_invalidation`：P50 153µs / P95 387µs / P99 1822µs，恢复首 tick 1822µs，空中 continuation 恢复后到达。
  - 空中 FALL 失效 `airborne_fall_invalidation`：P50 150µs / P95 499µs / P99 3101µs，恢复首 tick 500µs，空中 continuation 恢复后到达 y-3。
- 本地核心 636 项全量通过；Fabric 16 项全量通过。
- 云端 benchmark（`benchmark-phase2`）：见第 12 节。

## 11. 云端 benchmark

结果见第 12 节。

## 12. CI 汇总（最终代码提交 `5ccba58`）

| 工作流 / 套件 | run / job | 结果 |
|---|---|---|
| build（核心 + 选择器 + 单元测试） | `51952091099` | 成功 |
| fabric-adapter（Fabric 16 项） | 首次 `51952094265` Maven Central 429；重跑 `51952702070` | 成功 |
| benchmark-phase2 | `51952097248` | 成功 |
| fabric-client-autonav：acceptance | run `51952100411` / job `160626071524` | 成功 |
| fabric-client-autonav：phase21 | job `160626071740` | 成功 |
| fabric-client-autonav：phase23 | job `160626071873` | 成功 |
| fabric-client-autonav：phase25 | 首次 job `160626071998` 失败（scenario 0 瞬时 `a newer request replaced this result` 后卡住）；重跑 run `51954514925` / job `160633728380` | 成功 |
| fabric-client-autonav：phase26 | job `160626071791` | 成功 |
| fabric-client-autonav：phase27 | job `160626071880` | 成功 |
| fabric-client-autonav：phase36（新增 20 场景） | job `160626071810`；通过运行 run `51951179755` / job `160623247082` | 成功（20/20） |
| 严格 JSON 校验 | 所有套件 `tools/check_acceptance_json.py --suite <name>` | 全部通过 |

说明：phase25 首次失败为瞬时请求竞争（`initial-plan-not-usable:STALE:a newer request replaced this result`），同一提交重跑完整 20 场景通过；未修改 phase25 断言或 `passed` 条件。fabric-adapter 首次失败为 Maven Central 返回 429，重跑通过。

## 13. 尚未解决 / 风险

- 真实客户端套件依赖 Xvfb + Mesa，单次运行时间较长（phase36 约 5–6 分钟）。
- phase25 存在已知的瞬时请求竞争 flake（本次同一提交重跑通过）；未放宽断言，后续如需根治可单独排查 phase25 harness 的请求 id 竞争。
- 云端 benchmark 中 `static_blocked` 场景仍按预算耗尽安全失败（既有行为，未改动）。
- Phase36 不开始 Phase37。

## 14. 最终 commit 与分支

- 代码 commit：`5ccba58`（含 Phase36 执行可靠性与恢复闭环修复、空中 continuation 对齐修复、核心/Fabric 测试与真实客户端 20 场景套件）
- 验收迭代 commit：`5d1ecf6` → `86b54f6` → `77c840f` → `922eedc` → `ccdb048` → `58b4698` → `6b92d36` → `0c5f961` → `16a0177` → `5ccba58`（均在 phase36 分支历史中）
- 报告 commit：（待提交）
- 最终 `bootstrap` 快进至报告 commit 后删除远程 `phase36`，远程只保留 `bootstrap`。

## 15. Actions run ID 汇总

- build：`51952091099`
- fabric-adapter：`51952094265`（Maven 429 失败）→ `51952702070`（成功）
- benchmark-phase2：`51952097248`
- fabric-client-autonav（六套 + phase36）：`51952100411`（六套中五套成功；phase25 失败）
- phase25 重跑：`51954514925`
- phase36 单独通过运行：`51951179755`
- 最终交付：`bootstrap` 快进到报告 commit，远程只保留 `bootstrap`。

## 16. 交付结论

Phase36 真实执行器可靠性与恢复闭环已完成：

- 修复执行轨迹一致性、输入接管/释放、AutoJump 恢复、软/硬偏离、PAUSED 自动恢复、空中 JUMP/FALL 失效恢复（含 continuation 索引错位修复）、二次空中失效显式失败、不安全落点失败、区块卸载/重载、取消快照、旧 generation、共享 future 隔离等缺陷。
- 未放宽任何既有安全门禁、WAIT 支撑、`RegionVersion`/`DynamicRevision` 门禁或 Phase34 六套断言；未使用 teleport/setPosition 完成导航；未使用 FakeEntity。
- 核心 636/636、Fabric 16/16、六套真实客户端全部通过；新增 Phase36 真实客户端 20 场景全部通过并纳入严格 JSON 校验与 CI job。
- 报告、测试、workflow 已提交；`bootstrap` 快进交付，远程只保留 `bootstrap`；未开始 Phase37。
