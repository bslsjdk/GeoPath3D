# GeoPath3D 第二十三阶段报告（运行时重规划状态机、安全恢复闭环、真实客户端验收与性能）

代码 HEAD：`6bc0897`（分支 `phase23`，已快进 `bootstrap` 触发全部 workflow；本报告文字提交 `f731f36` 同样在 `bootstrap` 上触发七 workflow 且全部 success：build `51416684144`、benchmark `51416684061`、benchmark-phase2 `51416684009`、mc-adapter `51416684173`、fabric-adapter `51416683993`、fabric-client-selftest `51416684165`、fabric-client-autonav `51416684030`，其中 phase23 job `158874425115`）。本报告区分“已实现/核心测试通过/独立差分通过/真实客户端校准/真实客户端验收/仅模拟/未验证/暂不支持”。

## 0. 结论速览

- 本地核心测试：**419 个测试，419 成功，0 失败**（Phase 22 的 392 个全部保留 + 新增 27 个：审计复现 11、恢复会话 12、独立差分 4）。
- Fabric：主适配器 + 客户端源码 `javac` 编译通过；Fabric 无客户端单元测试（含核心）430 个全绿（`AdapterContractTest`、`Phase22SafeFailTest`、`Phase22AutoJumpLifecycleTest` 与核心测试同 classpath）。
- 真实客户端（云端 1.21.1 Fabric 客户端 + Xvfb）：Phase 23 新验收 **14/14 通过**（run `51413930345` job `phase23`，artifact `17698235807`）；同 run 的 Phase 19/20/21/22 与 phase22cal、autonav、acceptance、execperf 全部 success（保留旧场景未删）。
- 七 workflow 在 `6bc0897` 全 success：build `51413930245`、benchmark `51413930447`、benchmark-phase2 `51413930419`、mc-adapter `51413930380`、fabric-adapter `51413930558`、fabric-client-selftest `51413930363`、fabric-client-autonav `51413930345`。
- 重规划前后逐 tick 预测误差（真实客户端，按代次分开统计）：原路径最大位置误差 1.0e-6 格，重规划后路径最大位置误差 1.11e-4 格（障碍绕行场景）、最大速度误差 9.0e-6；generation 过期丢弃计数 0（未出现晚到旧结果）。
- 性能（核心恢复基准，5 预热 + 30 正式，云端 artifact `17697890942`）：静止重规划 total P50 10.3ms / P95 13.2ms；运动中制动+重规划 P50 20.2ms / P95 71.5ms，制动 8 tick；P99 因正式样本 30 < 100 未报告（按规则）。

## 1. 审计与 P0 缺陷复现（先写失败测试）

审计报告 `docs/PHASE23-AUDIT.md`（提交 `19b60ee`）。四个 P0 缺口与复现测试 `src/test/java/io/geopath3d/regression/Phase23ReproTest.java`（11 个测试，最初 7 个失败）：

1. 运动中玩家被当作静止起点直接 RUNNING（`startWhileMovingMustNotRun`）——已修复：`NavigationExecutionController` 在路径首段 `actionTick==0` 且不静止时直接 `FAILED`（`PLAYER_STATE_UNSTABLE`），不再等待 20 tick 后用偏移后的位置执行旧动作。
2. STALE 后没有安全恢复闭环（制动、空中落地、新快照事务、generation、自动重规划）——由 `RecoverySession` 与 Fabric 绑定补齐。
3. 没有明确失败原因与有界重试——`ReplanFailureReason` + `ReplanRetryPolicy`。
4. 空中失效直接释放输入、不检查原落地轨迹——`AirborneRecovery`。

## 2. 核心重规划状态机与安全恢复（已实现，核心测试通过）

新增 `io.geopath3d.runtime`：

- `RecoveryState`：`RUNNING, INVALIDATED, BRAKING, AIRBORNE_RECOVERY, SNAPSHOT_REFRESH, PLANNING, READY_TO_RESUME, REPLAN_FAILED, FAILED`。
- `ReplanStateMachine`：严格转换表，非法转换返回 false 且状态不变；`fail(reason, detail)` 记录明确原因。
- `ReplanFailureReason`：`WORLD_VERSION_UNRELIABLE, CHANGE_HISTORY_INCOMPLETE, UNKNOWN_SURFACE_PROPERTIES, PLAYER_STATE_UNSTABLE, NO_SAFE_BRAKING_ROUTE, AIRBORNE_RECOVERY_UNSAFE, SNAPSHOT_CHANGED_DURING_PLANNING, PLAN_INVALID_AFTER_REVALIDATION, MANUAL_TAKEOVER, REPLAN_RETRY_EXHAUSTED`。
- `BrakePlanner`：从真实当前位置/速度/onGround，用新快照的物理参数逐 tick 零输入模拟制动；要求每 tick 有支撑、扫掠体积被 coverage 覆盖、已知材质（无表面属性直接 `UNKNOWN_SURFACE_PROPERTIES`）、停止后 onGround 且 |vx|,|vz|<0.003，并补一个零输入 tick 达到 vanilla 0.003 钳制后的精确静止状态；空间不足/离开平台/未停稳返回 `NO_SAFE_BRAKING_ROUTE`。绝不把运动状态伪装成静止起点。
- `AirborneRecovery`：空中失效时只用当前动作已验证的剩余落地轨迹，用新快照表面属性重放剩余控制（固定动作 yaw），检查完整扫掠范围、落点与计划落点偏差 ≤0.35、落点支撑、轨迹末端是真实静止；否则 `AIRBORNE_RECOVERY_UNSAFE` 或 `UNKNOWN_SURFACE_PROPERTIES`，不生成虚假落点。
- `ReplanTransaction`：单调 generation；`begin()`/`invalidate()`；`verifyPublish(token, live, scope)` 要求 generation 仍最新、版本可靠、`R_start == R_publish`（按路径区块子集比较），否则 `SNAPSHOT_CHANGED_DURING_PLANNING` / `PLAN_INVALID_AFTER_REVALIDATION` / `WORLD_VERSION_UNRELIABLE`。
- `ReplanRetryPolicy`：最大尝试次数、冷却/合并窗口、耗尽即 `REPLAN_RETRY_EXHAUSTED`，同一窗口内连续失效合并为一次。
- `RecoverySession`：Minecraft-free 驱动，端口（快照会话、异步规划句柄、本地快照、live 版本）由适配器提供；状态流转 `RUNNING→INVALIDATED→(BRAKING|AIRBORNE_RECOVERY|SNAPSHOT_REFRESH)→PLANNING→READY_TO_RESUME→RUNNING`；真实玩家移动/不静止/手动接管/世界切换/维度切换立即失败；规划期间再次失效使 generation 递增、取消在途规划并合并重试；发布门禁失败（版本变了）从新快照重试，耗尽则失败。

测试 `Phase23RecoveryTest`（12 个）：静止失效重规划并恢复、运动中制动后从真实静止点重规划、制动空间不足明确失败、手动接管取消在途规划、旧 generation 晚到结果丢弃、规划期间快照变化拒绝、重试耗尽、版本不可靠明确失败、空中安全落地继续、空中落点支撑被移除拒绝、世界切换失败无输入、READY_TO_RESUME 后世界变化重试并恢复。

## 3. 独立参考差分（独立差分通过）

`Phase23DifferentialTest`（4 个测试），使用既有 `IndependentJumpReference`（独立于 `JumpDynamics` 的零输入模拟）与独立版本比较模型，按 TP/FP/TN/FN/UNSUPPORTED/NUMERIC_UNCERTAIN/REFERENCE_FAILED 分类，测试要求 FP=FN=UNSUPPORTED=NUMERIC_UNCERTAIN=REFERENCE_FAILED=0：

- 制动安全性与停止终态：石/冰 × 6 种 vx × 5 种 vz 共 60 场景，TP=60，位置/速度误差 ≤1e-6；
- 制动撞墙/障碍 6 场景：TP=1（安全情形一致）+ TN=5（不安全情形一致）；
- 空中恢复接受/拒绝：与独立“落点仍支撑且静止”判定一致（TP/TN）；
- 版本一致性：6 种场景（不变、世界版本变、材质变、不可靠、generation 失效、两者都变）与独立比较一致（TP=1、TN=5）。

## 4. Fabric 运行时恢复闭环（已实现，真实客户端验收通过）

- `FabricRuntimeRecovery`：`RecoverySession` 的 Fabric 绑定；客户端线程读取真实玩家/世界、按 slice 采集本地快照与新区域快照（`FabricWorldSnapshotService`），规划只把不可变快照提交给 `FabricNavigationService.submitRequired`；提交门禁在客户端线程用 live `RegionVersion` 完成。
- `FabricNavigationExecution`：失效（STALE 且世界/维度未变、非手动接管）后立即释放原路径输入并启动恢复；恢复期间自行驱动制动/空中继续/规划；提交新路径前清空恢复会话，重新 `start()` 校验 path VALID、版本可靠、revision 匹配后从真实静止点执行新路径；失败记录 `lastRecoveryFailure` 与详情并释放输入；`release()/stop()/世界切换/断线` 中止恢复并递增 generation。
- `GeoPath3DFabricClient`：client tick 在恢复激活时驱动 `execution.tick`；`ClientLifecycleEvents` 与世界切换/死亡路径继续 release 并恢复 auto-jump。
- 真实客户端验收 harness `ClientPhase23Acceptance`（`-Dgeopath3d.phase23=1`，`build.gradle` 属性 `phase23`，workflow job `phase23`），14 个场景（真实服务端改方块、真实 `ChunkDataS2CPacket` 刷新、真实 `UnloadChunkS2CPacket`、真实 W 键、真实下界传送），全部通过（run `51413930345` job `158864966128`，artifact `17698235807`）：

| 场景 | 结果 | 观察 |
|---|---|---|
| stone_to_ice_replan | 通过 | ARRIVED，1 次恢复/1 次恢复执行，generation=1 |
| ice_to_stone_replan | 通过 | ARRIVED，1/1 |
| feet_material_change | 通过 | 脚下材质变，ARRIVED，1/1 |
| material_no_geometry_change | 通过 | 几何不变只改材质，ARRIVED，1/1，恢复 78 tick |
| obstacle_added_replan | 通过 | 2 格墙，绕行后 ARRIVED，1/1，恢复 114 tick |
| obstacle_removed_replan | 通过 | 台阶移除，ARRIVED，1/1 |
| outside_corridor_no_replan | 通过 | 走廊外变化不触发恢复（episodes=0），ARRIVED |
| refresh_during_planning | 通过 | 规划期间真实 chunk 刷新，旧结果被拒并重试后 ARRIVED |
| unload_during_planning | 通过 | 规划期间真实卸载，明确失败 `PLAYER_STATE_UNSTABLE`（player no longer at rest before resume），无输入 |
| continuous_changes_retry_exhausted | 通过 | 持续变化 3 次尝试后 `REPLAN_RETRY_EXHAUSTED`，无输入 |
| manual_takeover_no_resume | 通过 | 真实 W 键，`MANUAL_TAKEOVER`，无恢复执行 |
| world_switch_no_write | 通过 | 真实维度切换，`PLAN_INVALID_AFTER_REVALIDATION`（world gone or changed），无输入 |
| replan_arrive | 通过 | 正常重规划后 ARRIVED，1/1 |
| replan_fail_release | 通过 | 剩余路径被堵，`GOAL_BLOCKED` 重试耗尽 `REPLAN_RETRY_EXHAUSTED`，无输入 |

## 5. 逐 tick 校准（重规划前后分开统计，真实客户端通过）

harness 在真实客户端每 tick 把玩家真实位置/速度与当前正在执行动作的对应样本比较，按“是否已经过重规划恢复”分成两组，分别报告 pre/post 最大位置误差与最大速度误差（generation 号随详情输出）。真实客户端运行（run `51413930345`，artifact `17698235807`）：

- 原路径（pre）：最大位置误差 1.0e-6 格，最大速度误差 0（各场景 preTicks 4–34）。
- 重规划后（post）：最大位置误差 1.11e-4 格、最大速度误差 9.0e-6（`obstacle_added_replan`/`obstacle_removed_replan` 绕行场景）；其余重规划场景 ≤1.0e-6。
- 恢复后 generation 全部为 1；`staleGenerations=0`（没有出现需要丢弃的晚到旧结果；晚到旧结果的丢弃逻辑由核心测试 `lateResultFromOldGenerationIsDiscarded` 覆盖）。
- 说明：该逐 tick 误差为真实客户端运行观察值，不是正式 P50/P95/P99 统计。

## 6. 性能与稳定性（核心基准 5 预热 + 30 正式；真实客户端单次运行 tick 观察）

核心 `RecoveryBenchmark`（`./gradlew benchmarkPhase23`，workflow `benchmark-phase2` 新增步骤；云端 artifact `17697890942`）：

| 场景 | 恢复成功/失败 | total P50 | total P95 | 制动 tick P50 | 快照 P50 | 规划+校验 P50 | 恢复提交 P50 | generation 过期 |
|---|---|---|---|---|---|---|---|---|
| rest_replan | 35/0 | 10.32ms | 13.22ms | 0 | 0.000ms | 0.771ms | 0.055ms | 0 |
| moving_brake_replan | 35/0 | 20.22ms | 71.47ms | 8 | 0.293ms | 0.273ms | 0.028ms | 0 |
| snapshot_plan | 35/0 | 3.21ms | 6.96ms | 0 | 0.000ms | 0.155ms | 0.018ms | 0 |

- 事件→失效识别（invalidate 调用）P50 约 3.4–5.6µs；失效→输入释放为同一 tick（0 tick 延迟，输出 `releaseInput=true`）。
- 正式样本 30 < 100，按任务书规则**不报告 P99**。
- JVM（基准末）：maxHeap 1024MB，usedHeap 174.5MB，committedHeap 260MB，GC 16 次 338ms。
- 真实客户端 tick 耗时（单次运行观察，非正式统计）：14 场景 tick 平均 0.13–2.35ms，最大 55.5ms（首个恢复 tick 含快照采集）；重规划次数 1/场景，重试耗尽次数在 `continuous_changes_retry_exhausted` 为 1、`replan_fail_release` 为 1。

## 7. 未验证 / 暂不支持 / 已知限制

- 真实客户端未覆盖：空中失效后的落地恢复场景（核心有 `airborneInvalidation*` 测试与独立差分，真实客户端 14 场景均在执行地面动作时失效）；真正的客户端断线/重连（世界切换已覆盖）；多人服务器延迟/回滚；复杂地形与流体；疾跑跳、水、飞行、载具（沿用 Phase 22 不支持范围）；仅轴对齐盒。
- `unload_during_planning` 的失败原因是 `PLAYER_STATE_UNSTABLE`（恢复期间卸载导致玩家状态/静止检查失败）而非规划门禁拒绝；结果安全（输入释放、无新路径执行），但未单独验证卸载区块被重载后的重规划恢复。
- 真实客户端逐 tick 校准为运行观察值，非正式 P50/P95/P99；正式 P99 需 ≥100 样本，本阶段未收集。
- 重规划提交门禁按路径区块子集比较版本；与规划无关区块的变化不会拒绝结果（设计如此，由 `outside_corridor_no_replan` 与核心测试覆盖）。
- 恢复会话的 `SnapshotSession`/规划句柄为单控制器串行，未做多玩家/多控制器并发压测。
- 原 `Phase 22` 的动作规划开销、窄楼梯转角、冰面真实客户端校准等限制不变。

## 8. 复现命令

- 核心测试：`javac` 编译后 `java -jar /tmp/junit-console.jar execute --class-path /tmp/gp3-out:/tmp/gp3-testout --scan-class-path`（419 个）。
- 基准：`./gradlew benchmarkPhase23 --no-daemon`（5 预热 + 30 正式，输出 `reports/benchmark/phase23/recovery-benchmark.md`）。
- 真实客户端验收：workflow `fabric-client-autonav` 的 `phase23` job（`./gradlew -p fabric-adapter runClient -Pphase23=1 -PquickPlayWorld=world`）。
