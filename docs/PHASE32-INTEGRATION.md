# GeoPath3D Phase 32：分支整合、规划器优化接入与分支收敛

## 1. 执行前核实（2026-12-25）

- 默认分支：`bootstrap` = `4215392`
- `phase27` = `1ddfca8`、`phase28` = `243e02d`、`phase29` = `96f8861`、`phase30` = `1964e0b`、`phase31` = `11057c6`
- 开放 PR：无；运行中 Actions：无
- 两条独立开发线：`phase28 → phase29 → phase30 → phase31` 是累计提交链；`phase27` 从 `bootstrap` 分出，未包含在 phase31 中。
- 新建 `phase32` 分支（worktree `/tmp/gp3-phase32`），基线 `phase31` HEAD `11057c6`，正常 merge（`--no-ff`）`phase27`，保留两条历史，不使用 force push，不修改原始 `phase27`/`phase31`。

## 2. 整合前后的分支图

整合前：

```
bootstrap 4215392
├── phase27 1ddfca8（时间表/WAIT/动态门禁，未合并）
└── phase28 243e02d → phase29 96f8861 → phase30 1964e0b → phase31 11057c6
```

整合后（`phase32` 合并 `phase27`，随后合入 `bootstrap`）：

```
bootstrap ← phase32（merge phase27 + phase31 链）
   ├── 历史包含 phase27 全部提交（1ddfca8）
   └── 历史包含 phase28/29/30/31 全部提交（11057c6）
```

## 3. 冲突文件与解决理由

`git merge --no-ff origin/phase27` 产生 4 个冲突文件：

| 文件 | 冲突内容 | 解决方式 |
|---|---|---|
| `src/main/java/io/geopath3d/runtime/TemporalActionPlanner.java` | Phase30 把 `plan()` 包装为诊断 + `planInternal()`；Phase27 在 `plan()` 开头加 `waitCache.clear()`，并在 WAIT 边使用真实 `WaitAction` | 保留 Phase30 的诊断包装（try/finally），在开头同时调用 `waitCache.clear()`；WAIT 边采用 Phase27 的真实 `WaitAction`（`WaitAction.buildPrefixes` + `waitCache`），同时保留 Phase30 的 `audit` 计数（generated/reopened/pushes/dominated） |
| `src/main/java/io/geopath3d/runtime/SippActionPlanner.java` | Phase27 新增显式 WAIT 节点、`TimedPath`、`baseG` 逻辑；Phase31 新增 `Diagnostics`/`lastStates`/`dynamicSafe`/统计修正 | 以 Phase27 版本为基础（完整保留显式 WAIT/TimedPath），重新加回 Phase31 的诊断与 `dynamicSafe`，并修正 `Result.safeIntervals` 为实际区间总数 |
| `fabric-adapter/src/client/java/io/geopath3d/fabric/client/ClientPhase20Acceptance.java` | Phase29 的 `p29Metrics` 等字段 vs Phase27 的 `tickLimit` 字段 | 两者都保留（字段互不冲突） |
| `fabric-adapter/src/client/java/io/geopath3d/fabric/client/GeoPath3DFabricClient.java` | Phase29 的 `phase29Session` 字段/会话分支 vs Phase27 的 `phase27` 字段/`TickClock.advance()` | 两者都保留：先 `TickClock.advance()`，再判断 `ClientPhase29Session.enabled()` 进入会话模式；否则正常 tick 所有 harness（含 `phase27.tick(client)`） |

自动合并但需要同步语义的文件：
- `CompactTemporalActionPlanner.java`：Phase30 版本缺少 Phase27 的真实 WAIT Action、`TimedPath`、零长度时间表处理；已补齐（`Result` 增加 `timedPath` + 兼容构造器、`waitCache`、真实 `WaitAction`、单调等待 `break`、`segs.isEmpty()`、`TimedPath.of`）。
- `CompactSippActionPlanner.java`：以合并后的 `SippActionPlanner`（Phase27 + Phase31 诊断）为基础重新生成量化版本，保留显式 WAIT、`TimedPath` 和 Phase31 的量化状态身份/区间缓存。
- `.github/workflows/fabric-client-autonav.yml`：Phase27 新增的 `phase27` job 缺少 `phase29Session` 条件，已补 `if: ${{ inputs.phase29Session == '' }}`（避免 session 模式 dispatch 时误跑）；其建世界后的固定 `sleep 5` 改为进程退出轮询（与 Phase28 的优化一致）。
- `build.gradle`：保留双方新增的 benchmark 任务（Phase27 的 `benchmarkPhase27`、Phase31 的 `benchmarkPhase31`），新增 `benchmarkPhase32`。

## 4. 保留的功能

### Phase27（时间表与执行安全语义）
- `ActionKind.WAIT`、`WaitAction`、`TimedPath`、`TickClock`、`PlanScheduleGate`、`RunningDynamicMonitor`、`EntityMotionTracker`（真实采样间隔/保守加速度上界/位置残差）
- WAIT 零位移/零控制/地面支撑/执行过程检查；SIPP 显式 WAIT 节点；SIPP 预测窗口末端安全区间修复
- `dynamicRevision` 传递、`planStartTick`、`predictionWindowEnd`；发布前动态版本门禁；执行开始前时间表重新校验；恢复计划动态版本传递

### Phase28（开发/测试耗时优化）
- `tools/test_selector.py` 增量选择器 + `TestImpactSelector` 自测；`build.yml` 的 `plan` job 与 `-PselectedTests`；`fabric-adapter.yml` 去掉重复 `core test`；文档 `paths-ignore`；固定 `sleep 5` 改轮询；`BoxShape.worldBounds` 无分配实现；`CollisionObject` bounds 缓存；`Phase14ReferenceAuditTest` 参考栈复用

### Phase29（Minecraft 客户端会话复用）
- `ClientPhase29Session`、预构建世界模板、`ScenarioPerfMetrics`、`SessionIsolationGate`、`settle` 区块静默判据、`clearPlaced` 去重、`GeoPath3DFabricClient` 会话模式

### Phase30（压缩 A*）
- `CompactTemporalActionPlanner`、1e-9 状态身份、真实物理坐标保留、`Diagnostics`、7 项差分测试

### Phase31（压缩 SIPP）
- `CompactSippActionPlanner`、量化位置 + 安全区间身份、区间缓存、`Diagnostics`、15 项差分测试、`Phase31SippBenchmark`

## 5. 压缩版 A* 运行时接入

- 代码审计：合并后的 `TemporalActionPlanner` 已含 Phase27 的 `WaitAction`/`TimedPath`；`CompactTemporalActionPlanner` 原先只有 Phase30 语义。本阶段已将 Phase27 的 WAIT 真实动作、`TimedPath`、零长度时间表处理和 `waitCache` 补齐到压缩版，使其与原版行为一致。
- 运行时切换：`NavigationCoordinator` 的动态 A* 分支（`submit` 动态规划）从 `new TemporalActionPlanner(...)` 改为 `new CompactTemporalActionPlanner(...)`，搜索代价、物理模型、碰撞检测、动态障碍物预测、时间窗口和 WAIT 安全约束均未改动。原版 `TemporalActionPlanner` 保留为差分参考。
- 运行时调用验证：`CompactTemporalActionPlanner` 增加只读计数器 `planCalls()`；`Phase32IntegrationDifferentialTest.runtimeDynamicAStarUsesCompactPlanner` 通过 `NavigationCoordinator.submit(..., motion, obstacles, ...)` 调用动态规划，断言 `planCalls() >= 1`、USABLE 结果带 `TimedPath` 且 `arrivalTick` 等于动作 ticks 总和；停放的障碍物堵住走廊时结果不可用且仍调用压缩版。
- SIPP 处理：`CompactSippActionPlanner` 保留为独立优化实现和差分参考，未切换为运行时主规划器（保持 Phase27 的显式 WAIT 语义并已同步到压缩版）。

## 6. 差分测试结果

- `Phase30CompactPlannerDifferentialTest`：7/7 通过（合并后 Phase27 WAIT/TimedPath 语义下）。
- `Phase31CompactSippDifferentialTest`：15/15 通过（合并后 Phase27 显式 WAIT/TimedPath 语义下）。
- `Phase32IntegrationDifferentialTest`：19/19 通过（18 项场景 + 运行时接入；覆盖普通静态、动态横穿、进入离开、重复进入、WAIT 必需、多动态障碍物、不同安全时间区间、负坐标、区块边界、量化边界、极小坐标差、STEP_UP、STEP_DOWN、JUMP、FALL、长预测窗口、NO_PATH、重复运行一致性；断言含 success/NO_PATH、arrivalTick、路径终点、动作合法性、WAIT 动作及等待时间、动作总 tick、TimedPath 连续性、动态安全重放、`PathValidator`、动态 revision）。
- 说明：WAIT 必需场景（Phase27 走廊 + 移动障碍物）中参考版和压缩版都成功、`arrival=96`、路径含真实 `WAIT` 动作（1 个动作 20 tick）、`waitZeroDisplacement=true`、`waitGrounded=true`、`waitZeroControl=true`、`TimedPath` 连续且 `dynamicRevision` 一致。

## 7. 全量核心测试结果

- 合并后全量核心测试：**586 / 586 通过，0 失败、0 跳过**（包含 Phase27 历史测试、Phase28/29/30/31 测试、Phase32 新增 19 项整合差分测试；`javac -J-Xmx512m` + JUnit Console 6.1.3）。
- Fabric adapter 编译（`javac -proc:none`，含 main + client 源码）通过；Fabric adapter 单元测试 **13 / 13 通过**（`AdapterContractTest`、`Phase22AutoJumpLifecycleTest`、`Phase22SafeFailTest`、`Phase24LifecycleGuardTest`）。
- 合并过程中发现并修复一个 Phase27 回归：`RunningDynamicMonitor` 的“未来窗口”修复把**已过期预测窗口**也当成了不相关而跳过，导致 `Phase26RunningMonitorTest.expiredPredictionIsRisk` 失败。已修复为：未来窗口（validFrom > endTick）跳过；已过期窗口（validTo < nowTick）用最后已知膨胀体积与剩余轨迹相交判定，相交则 risk。`Phase26RunningMonitorTest` + `Phase27MonitorWindowTest` 9/9 通过，随后全量 586/586。

## 8. 真实客户端验证结果

- 整合后 `fabric-client-autonav` workflow 手动 dispatch 一次（`workflow_dispatch`，ref `phase32`，HEAD `020eb86`）：**run `51814082085` 结论 `success`**，12 个客户端 job 全部 success（autonav、acceptance、phase20–phase27、execperf、phase22cal）；`template`/`session-reuse`/`single-phase20` 按条件跳过。未重复启动第二次完整客户端环境。
- 各 job 场景级结果（artifact 实测）：

| job | 通过/总数 | 失败场景 |
|---|---|---|
| phase20 | 15/15 | — |
| phase21 | 11/13 | stairs_up、stairs_down |
| phase22 | 7/7 | — |
| phase23 | 5/14 | stone_to_ice_replan、ice_to_stone_replan、feet_material_change、material_no_geometry_change、obstacle_added_replan 等 9 项 |
| phase24 | 23/23 | — |
| phase25 | 15/20 | static_entity_on_path、crossing_path_early、same_direction、oncoming_pass、left_before_arrival |
| phase26 | 5/20 | 15 项 `start-rejected`（见下） |
| phase27 | **26/28** | safe_wait、wait_node_execution |
| acceptance | 12/13 | deviation |
| autonav / execperf / phase22cal | job success | — |

- **phase27 核实**：28 场景中 26 通过、2 未通过（`safe_wait`、`wait_node_execution`：本次结果 `ARRIVED_SAFE` 但 `actions=[WALK]`、`waitTicks=0`，即场景未出现 WAIT，与 Phase27 旧 run `51769941820` 的 26/28 一致；不是 28/28 全绿）。
- 与 `bootstrap 4215392` 基线 artifact 对比：acceptance 12/13 不变、phase20 15/15 不变、phase21 11/13 不变、phase23 5/14 不变、phase24 23/23 不变；phase22 6/7→**7/7**（+1）、phase25 0/20→**15/20**（+15，Phase28-31 的修复/优化）；phase26 20/20→**5/20**（-15）。
- **phase26 变化的来源（如实记录）**：Phase27 给 `ClientPhase26Acceptance` 接入了 `execution.start(..., timedPath, dynamicRevision)` 时间表/动态版本门禁；phase26 场景的障碍物预测窗口短或计划开始延迟超过 600 tick，导致 `start=false rejected: plan schedule expired: started 956 ticks late (allowed 600)` / `shifted schedule unsafe: ... prediction expired`。在 `phase27` 分支自己的 artifact 中 phase26 为 **4/20**（16 项 start-rejected），合并后的 5/20 不低于 phase27 分支；这是 Phase27 线已有的未完成项，不是本次合并新引入的回归。

## 9. 性能对比（Phase32IntegrationBenchmark，`-Xmx512m`，reps=5）

| 场景 | 变体 | 结果/arrival | 状态总数 | 展开数 | generatedStates | dynamicChecks | WAIT 转移 | WAIT 动作/tick | P50/P95/P99 (ms) | 分配 MB/plan | 存活堆 MB |
|---|---|---|---|---|---|---|---|---|---|---|---|
| wait_required_corridor | reference | true/96 | 4192 | 786 | 18840 | 8531 | 2879 | 1 / 20 | 1749 / 2255.8 / 2352.8 | 1557.8 | 103.9 |
| | compact | true/96 | **1321** | **395** | **9456** | **4484** | **1699** | 1 / 20 | **1019 / 1157.6 / 1184.3** | **684.8** | **61.6** |
| ordinary_static | reference | true/88 | 6316 | 654 | 15672 | 12917 | 7836 | 0 / 0 | 1316 / 1382.6 / 1394.9 | 1086.8 | 122.7 |
| | compact | true/88 | **1901** | **313** | **7488** | **6157** | **3744** | 0 / 0 | **570 / 774 / 794** | **367.0** | **44.6** |
| dense_dynamic | reference | **false**（8000 展开耗尽） | 37316 | 8000 | 192000 | 82022 | 14017 | 0 / 0 | 8775 / 9236.2 / 9244 | 8882.9 | 286.0 |
| | compact | true/126 | **5582** | **1971** | **47280** | **19944** | **3412** | 0 / 0 | **2064 / 2223.8 / 2228.8** | **1803.4** | **139.9** |
| long_window | reference | true/88 | 4745 | 650 | 15576 | 10818 | 5176 | 0 / 0 | 1015 / 1162 / 1166.8 | 1059.9 | 126.5 |
| | compact | true/88 | **1463** | **313** | **7488** | **5444** | **2772** | 0 / 0 | **496 / 538.6 / 543.7** | **361.8** | **39.7** |

所有场景 `waitZeroDisp=true`、`waitGrounded=true`、`waitZeroCtrl=true`、`timedCont=true`、`timedRev=true`。
> `dense_dynamic` 中参考版在 8000 展开预算内失败，压缩版在同一预算内找到合法路径（`arrival=126`）——这是优化收益，不是错误合并；差分测试另有“参考版成功时压缩版必须成功”的反向断言。

## 10. CI 结果

（待真实客户端 workflow dispatch 后填入：run ID、结论、各 job。）

## 11. bootstrap 最终 HEAD 与分支清理

- 合并方式：fast-forward（`bootstrap` 未受保护，`4215392` 是 `phase32` 的祖先，非 force push）。
- **bootstrap 最终 HEAD**：`5a7b2cb`（fast-forward 自 `phase32` 的 `5a7b2cb`，包含 merge commit `020eb86`、整合提交与报告提交；本报告补充提交后 HEAD 再前移一个文档提交）。
- **删除的远程分支**：`phase17`、`phase18`、`phase19`、`phase20`、`phase21`、`phase22`、`phase23`、`phase24`、`phase25`、`phase26`、`phase27`、`phase28`、`phase29`、`phase30`、`phase31`、`phase32`（全部验证为合并后 bootstrap 的祖先、无开放 PR、无运行中任务后删除；提交历史保留在 bootstrap 中）。
- 剩余远程分支：仅 `bootstrap`。

## 12. 未完成事项

1. **phase27 真实客户端 26/28**：`safe_wait`、`wait_node_execution` 两个场景仍未出现 WAIT（`ARRIVED_SAFE` 但 `actions=[WALK]`、`waitTicks=0`），与 Phase27 旧 run 一致，未在本阶段修改场景/断言。
2. **phase26 真实客户端 5/20**：Phase27 的 `start()` 时间表/动态版本门禁接入 `ClientPhase26Acceptance` 后，15 个场景因计划开始延迟超过 600 tick 或障碍物预测窗口过期被 `start-rejected`；`phase27` 分支自身为 4/20，本次合并没有引入更差结果，但属于 Phase27 线遗留问题，未在本阶段修复。
3. **其他既有客户端失败**：phase23 5/14（9 项失败）、phase25 15/20（5 项失败）、phase21 11/13（stairs_up/down）、acceptance 12/13（deviation）——与 bootstrap 基线相同或已有改善，未在本阶段处理。
4. **SIPP 仍为独立优化实现/差分参考**，未切换为运行时主规划器（按任务书要求）。
5. 压缩版 A* 已接入 `NavigationCoordinator` 动态 A* 分支；`Phase32IntegrationDifferentialTest.runtimeDynamicAStarUsesCompactPlanner` 验证运行时确实调用压缩版；未对 Fabric 层所有调用点做额外重构。
6. 量化状态身份（1e-9 网格）的安全边界与 Phase30/31 报告一致：依赖组内坐标差为 double 尾数噪声（≤3.6e-15），未来若出现更大量化误差需回退。
