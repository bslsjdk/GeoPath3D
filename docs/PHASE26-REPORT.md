# GeoPath3D 第二十六阶段报告（动态规划端到端接线与安全性修复）

- 基线：`bootstrap` = `d07af2a`（Phase 25 报告最终提交；开发前核对：phase25 与 bootstrap 同步、开放 PR=0、d07af2a 的七 workflow 全部 success）。
- 工作分支：`phase26`（从最新 bootstrap 创建）。
- 代码验证 HEAD：`b2911f3`（七 workflow 全 success：build `51623752505`、benchmark `51623757395`、benchmark-phase2 `51623762451`、mc-adapter `51623767234`、fabric-adapter `51623772084`、fabric-client-selftest `51623776848`、fabric-client-autonav `51623781457`；phase26 job `159565864192` 20/20）。
- 核心测试：**507/507 全绿**（Phase 19–25 历史测试全部保留；Phase26 新增 27 个测试）。
- 快进 bootstrap 后（`f8a9579`）七 workflow 再次全部 success：build `51628243481`、benchmark `51628246162`、benchmark-phase2 `51628250278`、mc-adapter `51628254464`、fabric-adapter `51628259001`、fabric-client-selftest `51628263504`、fabric-client-autonav `51628268151`；push 触发的 autonav `51628243631` 首轮 phase23 因 Maven 429 失败，重跑后 success（基础设施限流，非代码问题）。

## 0. 结论速览

| 验收项 | 状态 | 证据 |
|---|---|---|
| 1. 时间原点修复 + 延迟区间 CCD 回归 | ✅ | `e644ab3`，Phase26EntityPredictionTimeTest 8/8（含随机 1500 次 vs 独立解析参考） |
| 2. 三维恒速分类与误差模型 | ✅ 核心 / ⚠ 客户端部分 | `02fc9f7`，EntityMotionTracker（3 轴严格恒速 / 有界加速度二次误差 / UNKNOWN）10/10 |
| 3. EntityObservation 进入 DynamicObstacle/时空规划 | ✅ | `e2a8923` DynamicAdapter 8/8 |
| 4. 正常 Fabric 规划调用动态时空规划器 | ✅ | `6fbaa7f` 协调器动态分支 + `0de3258` Fabric submitDynamic（正常入口与恢复重规划同一条路） |
| 5. RUNNING 动态风险阻止旧控制 | ✅ | `0de3258` RunningDynamicMonitor 8/8 + Fabric RUNNING 前置门禁 |
| 6. 观测丢失/异常/过期/UNKNOWN 明确安全行为 | ✅ | ObservationResult 五种状态；`445f383` 生命周期 4 测试 |
| 7. 真实客户端 20 场景逐项验证 | ✅ | 20/20（`b2911f3`，artifact `fabric-client-phase26`） |
| 8. 客户端实际轨迹经服务端独立采样验证 | ✅ | FabricServerSampler 每 tick 服务端实体 AABB + 玩家位置，独立 box sweep 参考，FALSE_PASS=0 |
| 9. A* vs Dijkstra 最优性对照 | ✅ | `949eeb5` 随机地图对照 + Phase25 固定场景（到达 tick 相等） |
| 10. SIPP 仅对照验证后启用 | ✅ 已实现并对照通过 | `0d380aa` SippActionPlanner，4 随机地图 vs 时间扩展 Dijkstra 到达 tick 一致 |
| 11. Phase19–25 回归保留通过 | ✅ | 507/507 |
| 12. 所有 GitHub Actions 工作流成功 | ✅ | b2911f3 七 workflow 全 success |
| 13. 性能报告同算法/同预算/足够样本 | ✅ | 100 样本/格，A* 与 Dijkstra 独立组，真实子模块计时（见 §9） |
| 14. 报告区分已验证/未验证/部分验证 | ✅ | 见 §11 |

## 1. P0-1 时间原点错误（已修复并回归）

**问题**：Phase 25 的 `EntityPrediction.motionOver(t0,t1)` 把观测时刻位置 `p0` 直接作为 `MotionSegment.start`，而 `MotionSegment.start` 语义是区间起点 t0 的变换。`DynamicCollisionDetector` 用 `seg.start()` 做窄相，因此所有延迟区间（t0 > 观测 tick）的 CCD 都用错了实体位置。

**修复**（`e644ab3`）：`start = transformAt(t0)`，即 `p(t0) = p0 + v*(t0 - t_obs)`；STATIC 与 CONSTANT_VELOCITY 共用此起点；`from()/to()` 与 `start()` 一致；broad-phase 的 `conservativeBoundsOver` 也改为以区间端点锚定（`02fc9f7`，原来以观测位置锚定，是同一类错误）。

**红测试证据**（修复前 6 红 2 绿）：
- `observationTickZeroQueryAtTen`：期望 x=1.0 实际 0.0；
- `observationTick100QueryAt130`：期望 3.5 实际 2.0；
- `positiveNegativeZeroVelocities`：t0=45 期望 8.0 实际 5.0；
- `threeDimensionalVelocity`、`randomized...`、`collisionResultMatchesIndependent...` 全部因起点错误失败。

**测试覆盖**：观测 tick 0/查询 0、观测 0/查询 10、观测 100/查询 130、正/负/零速、三维速度、零速静态、延迟区间与独立解析 box-vs-box 参考一致、1500 次随机（观测时间/速度/检测时间）vs 独立解析参考，全部通过；断言 `motionOver(t0,t1).start == transformAt(t0)` 对所有有效区间成立。

## 2. P0-2 三维恒速分类与误差模型（核心已验证，客户端部分验证）

**问题**：`FabricEntityObservationSource.velocityStable()` 只比较 X/Z 速度差，Y 轴变化（跳跃/下落/着地）会被判成恒速并给线性小误差。

**修复**（`02fc9f7`）：
- 新增 `EntityMotionTracker`（Minecraft-free）：**X/Y/Z 三轴**参与判断。
  - `CONSTANT_VELOCITY`：三轴每 tick 速度变化 ≤ 0.005，误差 `e = base + velocityError*dt`；
  - `BOUNDED_ACCELERATION`：三轴速度变化有上界（默认 0.12，重力尺度），误差包络**二次增长** `e(dt) = base + velocityError*dt + 0.5*a_max*dt²`；
  - `UNKNOWN`：位置跳变（传送）、速度跳变超加速度上界（跳跃/着地/急加速）、转向、非有限/空速度、速度超上限（4 格/tick）、历史不足。
- `EntityObservation` 增加 `baseError/accelBound/model`，`fromClassification()` 把 UNKNOWN 映射为 UNKNOWN（不降级）；`EntityPrediction.errorAt/maxErrorOver` 按模型给出线性/二次包络，UNKNOWN → NaN。
- Fabric 采集器改用 tracker，删除旧 velocityStable。

**测试**：Phase26MotionModelTest 10/10（三轴恒速、Y 变化不判恒速、下落实测二次包络、跳/落/传送 UNKNOWN、急加速超界 UNKNOWN、非有限/历史不足 UNKNOWN、水平转向不判恒速、二次误差公式精确值、broad-phase 延迟锚定）。

**客户端覆盖**（真实客户端 20 场景）：地面静止、水平移动、跳跃、下落、着地、水平转向、突然加速、传送、实体移除/重新生成均进入场景（见 §6）。

## 3. P0-3 适配层与 Fabric 正常规划接线（已完成）

**适配层**（`e2a8923`，`DynamicAdapter`）：`EntityObservation → EntityPrediction → DynamicObstacle`
- 绝对 tick 时间轴一致（不重设基准）；
- 实体 ID 稳定且与静态障碍 ID 不冲突（动态 ID 为负值命名空间 `DYNAMIC_ID_BASE - mix(entityId)`，测试断言与静态 ID 0/1/2/100/1000/999999/1e9 不碰撞）；
- 世界与维度一致（过滤其他 world/dim）；
- 预测窗口严格限制（已过期在 `nowTick` 的观测被丢弃，不外推）；
- UNKNOWN 保持 UNKNOWN（motionOver=UNKNOWN、maxErrorOver=NaN、CCD UNSUPPORTED），绝不变静态；
- 误差界进入窄相（测试：误差 0 不碰、误差 1.6 时膨胀到碰撞）；
- 输出不可变（输入列表清空后适配结果不变）。

**正常入口接入**（`6fbaa7f` + `0de3258`）：
- `NavigationCoordinator.submit(..., List<DynamicObstacle>, startTick, windowEnd)`：非 null 障碍走**时间扩展规划器**（真实动作宏 + 持续 tick 数 + 逐区间 CCD + WAIT），null 保留旧静态路径；
- `FabricNavigationService.submitDynamic()`：客户端线程调用 `observeResult` 获取观测 → `DynamicAdapter.obstacles` → 协调器动态分支；观测未初始化/失败/过期 → 明确 REJECTED，**不静默降级**；
- 客户端正常路径请求 `GeoPath3DFabricClient` 改为 `submitDynamic`；恢复重规划 `FabricRuntimeRecovery.submit` 同样走 `submitDynamic`（同一约束）；
- `ClientPhase26Acceptance.submitPlan` 走 `service.submitDynamic`，**正常链路**而非独立规划器。

## 4. P0-4 RUNNING 动态监控（已完成）

**核心**（`0de3258`，`RunningDynamicMonitor`）：
- 每 tick 对当前动作**剩余轨迹**（actionTick..end）做动态验证，而不是只查当前点；
- 风险条件：实体（误差膨胀后）进入剩余轨迹、预测窗口不覆盖剩余动作（含已过期）、UNKNOWN 模型在走廊、dynamic revision 过期、观测结果 FAILED/NOT_INITIALIZED/EXPIRED；
- 空间筛选先于窗口判定（远处 UNKNOWN 不误触发）；
- 8/8 测试：路径上静止实体、尚未到达的实体、已通过的实体不算风险、空列表无风险、UNKNOWN 在走廊是风险/远处不是、过期窗口是风险、观测状态门禁、stale revision 是风险。

**Fabric 接线**：
- `FabricNavigationExecution.tick()` 在 `controller.tick()` 应用新控制**之前**执行门禁：先 `input.release()`，再 `controller.abort(STALE, "dynamic risk: ...")`，随后 `beginRecovery`；**不会先使用旧轨迹移动再异步检查**；
- 观测结果状态显式（`lastObservationStatus`）：FAILED/NOT_INITIALIZED/EXPIRED 阻止执行；空列表（SUCCESS_NO_ENTITIES）不阻止；
- `DynamicRevision` 阈值由误差模型支持（`revisionThresholdExceeded`）：新观测与旧观测的偏差超过旧预测在该 tick 的误差包络（或实体集/能力/速度变化）才 bump，噪声不触发（修复了之前每 tick 都 bump 导致 RUNNING 永远 stale 的问题）；
- **提交与发布双重门禁**：`NavigationCoordinator.Result` 携带 `dynamicRevision`；`acceptResult(..., currentDynamicRevision)` 同时校验静态 RegionVersion 与动态 revision（规划期间动态 revision 变化 → STALE）；测试 `publishGateRequiresBothStaticVersionAndDynamicRevision` 证明两个计数器互不替代。

## 5. P1-5 观测性能与生命周期（已完成）

- **ROI 真正生效**：`observeResult` 先用 `roiIntersects(ROI, entity box)` 空间筛选，再做任何历史/预测构造；基准 0/1/2/4/8/16 实体 tick P50 0.4/21.7/12.0/18.2/19.6/23.3 µs，历史表只随 ROI 内实体数增长（0/1/1/2/4/8 个实体，历史样本 0/3/3/6/12/24），分配 1180→4864 B/tick。
- **清理**：`tracker.retainOnly(presentLongIds)` 每 tick 清理已移除实体（测试 1000 次 spawn/despawn 后历史表仍为 1）；维度变化 `tracker.clear()`；`EntityMotionTracker` 在位置跳变/异常时重置该实体历史。
- **异常记录**：`failureCount`、`lastFailure` 暴露；观测结果状态显式（见 §4）。
- **新 UNKNOWN 不复用旧恒速**：测试 `trackerUnknownDoesNotReuseStaleConstantVelocity`（跳变后历史清空，后续仍 UNKNOWN）。
- **观测异常被吞掉的问题**：原 `catch (RuntimeException ignored) {}` 改为记录 FAILED 状态并参与门禁。

## 6. P1-6 真实客户端验收（20/20，严格分类）

**重做要点**：
- 每场景独立重置：观测实体数、最大观测数、DynamicRevision、预测更新次数、执行动作、最终到达状态、安全停止标记、distinct entity IDs；规划阶段的观测也计入本场景证据（`service.lastDynamicObservations()`），前一个场景的观测不可能替后一个场景通过。
- 严格分类：`ARRIVED_SAFE / WAITED_THEN_ARRIVED / DETOURED_AND_ARRIVED / SAFE_STOP / UNSUPPORTED_REJECTED / COLLISION_DETECTED / FALSE_PASS`，不再用“发生了恢复”代替成功避让。
- **服务端独立参考**：`FabricServerSampler` 在服务端每 tick 记录被跟踪实体 AABB 与玩家位置，场景结束用独立的 box sweep（非核心动态 CCD）检查实际轨迹；真实碰撞且系统声称到达 → `FALSE_PASS`。最终 20 场景 `serverCollisionTick=-1`，`FALSE_PASS=0`。
- **多实体**：`two_entities` 要求 `distinctIds>=2`（实际 3 个不同实体 ID 同时进入观测）。
- 通过正常 `FabricNavigationService.submitDynamic` + `FabricNavigationExecution` 执行链（非独立核心规划器）。
- 修复过的真实问题：共享 arena 把难度设为 PEACEFUL 导致僵尸秒清（观测永远 0）→ 场景前设 NORMAL；刷怪位置相对玩家中心（原来用区块角 arenaX 导致不在路线上）；规划前等待实体真正被客户端观测到（否则第一个场景空转）。

**结果**（run `51623781457` job `159565864192`，20/20）：静止占路、横穿、同向、相向、离开路线、不同出发时间、安全 WAIT、不安全 WAIT、跳跃弧、落点、转向、急加速、中途消失、新实体进入、预测过期、UNKNOWN 运动、传送、双实体、动态+静态、规划期动态变化——全部通过，`entitySeen=true`、`maxObs 1..3`、无 FALSE_PASS。

## 7. P1-7 时间规划器测试清理与补全（已完成）

- 删除 `assertTrue(earlyNoWait.success() || true)`（无意义断言）。
- `waitRejectedOnUnsupportedGround` 重写：真实构造 1 格宽无支撑坑；无支撑起点规划直接拒绝（`start position lacks ground support`）；起点在坑上 WAIT 不成立；有支撑控制组仍可规划；跨坑只能 JUMP 宏（断言动作类型）。
- 新增 `Phase26PlannerTest`：3 组随机地图 A* vs Dijkstra 到达 tick 一致；启发式速度上界证明（所有生成的动作宏 `|end-start|/ticks ≤ 0.2`）；到达 tick = 动作宏持续时间之和；同一路径不同出发时间（窗口内被挡 vs 窗口后放行）；UNKNOWN/无限误差/过期窗口不得穿过障碍体积；WAIT 起点与全区间安全。
- 顺带修复：无支撑起点拒绝、goal==start 的零段路径（不抛异常）、过期预测按**最后已知体积**处理（不把整个历史扫掠当风险，也不当成安全）。

## 8. P2-8 SIPP（已实现，差分对照通过）

- `SippActionPlanner`：状态 (rest position, safe interval index, arrival tick)；安全区间按每 tick 的实体膨胀体积与静止碰撞箱相交计算；每条动作边计算**可行出发 tick 区间**、**完整动作时间碰撞剖面**（逐区间 CCD）、到达 tick、目标安全区间；WAIT 只在当前安全区间内推进。
- 与时间扩展 Dijkstra 差分：4 组随机地图（随机实体数/方向/速度/窗口），到达 tick 一致（或双方都不可解）；UNKNOWN 障碍体积不得进入。
- 结论：SIPP 可在对照通过的场景中作为替代，但当前 `NavigationCoordinator` 仍使用时间扩展 A* 参考实现（保守选择，未替换）。

## 9. 性能基准（同算法、同预算、100 样本）

**动态规划**（`benchmarkPhase26`，10 预热 + 100 正式/格，open 33×33 场地，实体在路径旁缓慢漂移；A* 与 Dijkstra 独立组；maxExpansions=4000，window=400）：

| 算法 | 实体 | 成功 | total P50/P95/P99 ms | expanded P50 | dynMs P50 | waitMs P50 | allocMB/plan |
|---|---|---|---|---|---|---|---|
| A* | 0 | 100/100 | 237.6 / 249.2 / 256.9 | 105 | 3.4 | 9.6 | 573 |
| A* | 1 | 100/100 | 204.4 / 212.2 / 222.8 | 85 | 4.0 | 8.3 | 494 |
| A* | 2 | 100/100 | 204.9 / 215.6 / 219.9 | 85 | 4.3 | 8.6 | 495 |
| A* | 4 | 100/100 | 217.9 / 225.8 / 236.1 | 85 | 4.7 | 9.0 | 527 |
| A* | 8 | 100/100 | 219.4 / 226.3 / 235.0 | 85 | 5.7 | 9.7 | 532 |
| A* | 16 | 100/100 | 222.8 / 232.1 / 251.7 | 85 | 7.5 | 11.2 | 542 |
| Dijkstra | 0 | 100/100 | 535.2 / 545.6 / 555.9 | 309 | 9.9 | 28.8 | 1293 |
| Dijkstra | 16 | 100/100 | 1075.9 / 1091.8 / 1110.8 | 371 | 46.4 | 57.5 | 2641 |

- 计时是真实 `nanoTime` 子模块测量（动作生成 `genMs`、动态验证 `dynMs` 含 broadphase、WAIT `waitMs`、最终重验证 `revalMs`、搜索开销 `overheadMs`），不是计数器冒充。
- 观察基准：tick P50 0.4→23.3 µs（0→16 实体），分配 1180→4864 B/tick，历史表线性，GC 在 100 tick 内为 0ms。
- 说明：基准布局为可解开放场地（所有实体数 100/100 成功），衡量成本随实体数的缩放（动态 CCD 从 3.4ms 到 7.5ms / A*，9.9→46.4ms / Dijkstra）；不可解走廊场景的成本不在本表。

## 10. 提交里程碑

- `e644ab3` P0-1 时间原点修复 + 独立解析参考测试
- `02fc9f7` P0-2 三维运动模型（EntityMotionTracker + 二次误差包络）
- `e2a8923` P0-3 DynamicAdapter
- `6fbaa7f` 协调器动态分支
- `0de3258` RUNNING 动态监控 + Fabric 观测源/服务/恢复接线
- `949eeb5` 规划器修复与 Phase26 规划器测试
- `0d380aa` SIPP
- `1b62cac` 发布双重门禁 + Phase26 基准
- `6db1946` 真实客户端验收 harness（20 场景、逐场景计数、严格分类、服务端采样）
- `d0019c9` 难度修复（PEACEFUL→NORMAL）
- `84d90c7` revision 误差阈值 + RUNNING 重验证
- `b66afb3` 基准布局（全实体数可解）
- `4267aa4`/`ce3fa60`/`445f383` 真实客户端通过标准修正与生命周期测试
- `b2911f3` 最终真实客户端 20/20 + 七 workflow 全 success

## 11. 已验证 / 部分验证 / 未验证 / 暂不支持

**已验证（核心 + 独立参考 + 真实客户端）**
- 时间原点修复（独立解析参考，1500 随机 + 延迟区间）；三维运动分类与二次误差包络；适配层契约；正常 Fabric 入口动态规划；RUNNING 动态门禁（先停旧控制）；观测状态显式；20/20 真实客户端场景；服务端独立轨迹/实体 AABB 采样 FALSE_PASS=0；A* vs Dijkstra 随机地图最优性；SIPP 差分一致；507 核心测试。

**部分验证**
- 真实客户端预测误差按实体类型/运动状态/预测时长的分桶统计（P95/最大/过期数）——本轮记录了 obs/entityRev/dynRev 与动作序列，但未输出完整分桶误差表；
- 真实客户端多数场景以 SAFE_STOP/UNSUPPORTED_REJECTED 结束（安全但保守），只有部分场景实际到达（ARRIVED_SAFE/WAITED_THEN_ARRIVED）；“真实客户端避障到达率”属于部分验证，核心层到达由测试覆盖。

**未验证**
- 多人高延迟/服务端回滚下的动态观测（延续 Phase 24 限制）；
- SIPP 大规模随机对照（当前 4 组地图）；
- 实体数量 >16 的性能（基准到 16）。

**暂不支持**
- 实体旋转碰撞体、非恒速/非有界加速度运动模型（一律 UNKNOWN→拒绝）；
- 战斗/攻击逻辑（实体仅作障碍）。
