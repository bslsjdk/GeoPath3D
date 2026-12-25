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

（待后台全量测试完成后填入：测试数量、通过/失败、耗时。）

## 8. 真实客户端验证结果

（待 dispatch 一次整合后的 `fabric-client-autonav` workflow 后填入：run ID、各 job 结果、phase27 28 个场景通过情况。）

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

（待合并与清理完成后填入。）

## 12. 未完成事项

（待补。）
