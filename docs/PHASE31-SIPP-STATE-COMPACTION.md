# GeoPath3D Phase 31：SIPP 状态空间审计与安全压缩

- 基线：Phase 30 分支 `phase30`，HEAD `1964e0b`（`1964e0b794f6b39fe9a0e5aecada2fa240c53e55`）。
- 独立分支：`phase31`（worktree `/tmp/gp3-phase31`）。
- 执行前核实：默认分支 `bootstrap`=`4215392`；`phase27`=`1ddfca8`、`phase28`=`243e02d`、`phase29`=`96f8861`、`phase30`=`1964e0b`；无开放 PR；无运行中 Actions；最近失败为 phase27 旧提交的 `fabric-adapter`/`build`（与本次无关）。未修改 `bootstrap` 或其他阶段分支。
- 范围：只做 SIPP 状态身份/去重/安全区间缓存优化；未改碰撞检测精度、动态碰撞检测、UNKNOWN/过期障碍物处理、WAIT 语义、玩家物理模型、路径验证条件。原版 `SippActionPlanner` 保留为差分参考。

## 1. 原始问题

Phase 26 的 SIPP 差分测试（`Phase26SippTest`，4 个固定种子，窗口 180，`maxExp=15000`）显示 SIPP 状态数远大于真实几何位置数，规划耗时在 0.5–2.6 s/次。任务要求先查明状态膨胀根因、验证量化身份正确性，再做优化。

## 2. 第一阶段：SIPP 状态空间根因审计（P0）

### 2.1 统计口径

- `Result.expanded`：出队并展开的状态数；`Result.generated`：动作候选检查次数；`Result.waitTransitions`：WAIT 边候选数；`Result.safeIntervals`：原实现只填了**起始位置**的区间数（`intervalCount = startIntervals.size()`，后续 `intervalCount += 0` 从未累加）——这是**原有统计缺陷**，本阶段改为搜索结束时统计所有位置的区间总数（不影响搜索行为，单独记录）。
- 新增 `SippActionPlanner.Diagnostics`（只读统计，不参与决策）：`expandedStates`、`generatedStates`、`uniquePositionStates`（`best` 中精确 `Vector3` 去重数）、`uniqueIntervals`、`duplicateStates`（同 1e-9 量化位置+同 interval 的重复状态数）、`reopenedStates`、`queuePushes`、`queuePops`、`stalePops`、`dominatedStates`、`dynamicChecks`、`waitTransitions`、`positionStates`（`best.size()`）、`distinctTicks`、`quantizedPositions1e9`、`quantizedPositions1e3`、`duplicateStates1e9`、`duplicateStates1e3`、`safeIntervalComputations`、`safeIntervalTicks`、`intervalPositions`、`meanEndDeviation`、`maxEndDeviation`、`bestSize`、`intervalCount`。同时提供 `lastStates()` 快照用于审计。
- 任务书要求的 `waitTransitions` 在 `Diagnostics` 中记为 0：原因是**原版 SIPP 的 WAIT 边使用与当前状态相同的 `Key(pos, interval)`**（Key 不含 tick），`best` 已保存该 Key 的最小 g（= 最早到达 tick），而 WAIT 边产生的 `ng = cur.g + (t - cur.tick)` 更大，`ng < best - 1e-12` 永远不成立，所以显式 WAIT 边不会入队；等待语义实际通过动作边选择更晚出发 tick（`dep` 循环 + `(dep - cur.tick)` 代价）实现。`Result.waitTransitions` 记录的是 WAIT 候选尝试次数。本阶段未改这一行为（保留原 WAIT 语义），在诊断中如实记录。

### 2.2 审计数据（可复现：`Phase26SippTest` 的 `map(seed)`/`obstacles(seed, 1+seed%2, 180)`，`maxExp=15000`）

| seed | positionStates (`best.size`) | 精确 distinct pos | 1e-9 量化位置 | 同(q9,interval)重复状态 | 区间总数 | intervalPositions（精确 pos 的区间缓存条目） | safeIntervals 计算次数 | safeIntervalTicks 扫描 | expanded | queuePushes | dynamicChecks | reopened | stalePops | dominated | distinctTicks | arrival |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 2103 | 2100 | **640** | **1460** (69%) | 2965 | 2110 | 2109 | 381729 | 343 | 2113 | 2695 | 11 | 1 | 3226 | 60 | 92 |
| 2 | 1082 | 1082 | **320** | **762** (70%) | 1213 | 1082 | 1081 | 195661 | 172 | 1093 | 1335 | 12 | 0 | 1610 | 28 | 76 |
| 3 | 3647 | 3645 | **444** | **3201** (88%) | 5418 | 3645 | 3644 | 659564 | 635 | 3685 | 5096 | 39 | 1 | 6424 | 56 | 98 |
| 4 | 747 | 747 | **362** | **385** (52%) | 865 | 747 | 746 | 135026 | 111 | 747 | 846 | 1 | 0 | 978 | 42 | 74 |

`action.end()` 与理想网格目标偏差：均值 0.077–0.083，最大 0.32（台阶/跳跃场景）。

量化组内最大精确坐标差（1e-9 组）：seed1 2.83e-15、seed2 2.67e-15、seed3 3.55e-15、seed4 2.11e-15——全部是 double 尾数噪声。

### 2.3 任务书七个问题的回答

1. **状态数量口径**：`positionStates` = `best.size()`，即 `(rest position, safe interval index)` 状态数；`expanded` 是展开数；`uniquePositionStates` 是精确坐标去重数；`uniqueIntervals` 是所有位置区间总数。`Result.safeIntervals` 原口径有缺陷（只计起始区间数），已修正为实际区间总数。
2. **Key 是否使用精确 double**：是。`Key` = `(Vector3 pos, int interval)`，`equals` 用 `Vector3.equals`（精确 double 相等），`hashCode` 基于 `Vector3.hashCode`。
3. **浮点尾数重复**：存在且是主因。2100–3645 个精确坐标只对应 320–640 个真实几何位置；同 `(1e-9 量化位置, interval)` 的重复状态占 52%–88%；组内坐标差 ≤ 3.6e-15。
4. **同位置不同安全区间是否保留**：保留。`interval` 是 Key 的一部分；同一位置的不同区间（如障碍物离开后再进入）是不同状态。审计 `uniqueIntervals` 为 865–5418（平均 1.4 区间/精确位置）。
5. **同安全区间不同到达时间能否安全支配**：能。SIPP 的 `g` 与到达 tick 满足 `g = tick - startTick`；同一安全区间内等待是安全的（区间定义保证该位置在整个 tick 范围内无碰撞），从较早状态等待到较晚到达时刻的代价增量恰好等于 tick 差。因此同一 `(pos, interval)` 内保留最小 g（最早到达）是安全支配。原版 Key 不含 tick、用 `best` 保留最小 g 已经实现了该支配；优化版保持不变。
6. **状态膨胀来源**：① 浮点碎片（主因，重复状态 52–88%）；② 每个精确坐标副本各自计算一遍安全区间（`safeIntervalComputations` 746–3644 次，`safeIntervalTicks` 最高 659564 次逐 tick 障碍物检查），同一几何位置被重复计算 3.3–8.2 倍；③ 安全区间数本身（平均 1.4/位置）和时间状态（`distinctTicks` 28–60）是合法状态，不合并。
7. **动态障碍物进入/离开/重新进入**：`safeIntervals()` 逐 tick 按 `ob.validFrom()/validTo()` 扫描产生最大安全区间；过期障碍物用最后已知膨胀体积判定风险；`validateDynamic()` 对动作时间段内每个障碍物做窗口检查与 CCD，窗口外返回 `obstacle window`（拒绝），过期但轨迹不相交的障碍物跳过。审计中 `dynamicChecks` 846–5096、`safeIntervalTicks` 13.5万–66万，全部来自真实动态检查。差分测试覆盖进入、离开、重复进入、多障碍物、不同安全区间。

## 3. 第二阶段：量化状态身份正确性审查（P0）

Phase30 的 `CompactTemporalActionPlanner` 使用 `1e-9 量化位置 + 到达 tick`，SIPP 必须单独设计，因为状态身份涉及安全区间。

- **状态键**：`(1e-9 量化位置 QPos, 安全区间索引 interval)`。区间索引是 `intervals.get(QPos)` 列表下标。
- **安全区间缓存**：`Map<QPos, List<long[]>>`，按量化位置缓存；首次遇到某 QPos 时用该真实坐标计算 `safeIntervals`，之后同 QPos 的精确坐标副本共享同一区间列表（区间索引一致）。
- **真实物理坐标**：`Node` 保存真实 `Vector3 pos`（首次/最优到达的 `action.end()`）；动作生成 `target = cur.pos + (dx,dy,dz)`、`checker.check(cur.pos, target)`、`support.isSupported(action.end())`、`validateDynamic(action, dep, ...)`、路径重建 `via.end()`、`PathValidator` 全部使用真实坐标。规范化坐标只用于 Key 和区间缓存。
- **合并规则**：同 `(QPos, interval)` 只保留最小 g 状态（`ng < old - 1e-12`）；不同 interval、不同 tick 不合并；WAIT 边保持原逻辑。
- **正确性论证**：
  - 量化组内最大坐标差 3.6e-15（约 1–2 ulp），远小于项目数值容差（1e-7 量级）和碰撞几何尺度（方块 1 格、玩家 0.6×1.8）；不存在两个几何上不同却被 1e-9 合并的位置（审计显示 1e-2 量化下位置数不变）。
  - 同 interval 内更早到达支配更晚到达：等待在区间内安全且代价等于 tick 差，故 `g1 + (t2-t1) ≤ g2`；保留最小 g 不丢失可达性。
  - 共享区间列表：组内差异 3.6e-15 对逐 tick 碰撞判定的影响仅在极端边界可能翻转；已用差分测试覆盖量化边界（正/负/零附近/边界两侧/极小坐标差/区块边界），未发现不一致。若未来出现更大量化误差，该假设不成立，应回退到精确区间计算（已知限制）。
- **量化边界验证**：差分测试包含 `quantizationBoundaryDifferential`（0/5e-10/1e-9/1.5e-9/-5e-10 偏移）、`tinyCoordinateDifferenceDifferential`（1e-12 起点差）、`negativeCoordinatesDifferential`、`chunkBoundaryDifferential`。
- **反例尝试**：构造的边界/极小差/负坐标/区块边界/不同安全区间场景均未出现错误合并；`long_window` 大图场景参考版 8000 展开耗尽失败而优化版成功（6161 展开），是优化收益而非错误合并，且优化版路径通过 `PathValidator` 与动态安全重放。

## 4. 第三阶段：实现方案（P1）

新增 `CompactSippActionPlanner`（`src/main/java/io/geopath3d/runtime/CompactSippActionPlanner.java`），原版 `SippActionPlanner` 保留为差分参考并新增只读诊断（`Diagnostics`、`lastStates()`、`dynamicSafe()` 测试包装）。

- `Key`：`long qx, qy, qz; int interval`（1e-9 网格），`Node` 增加真实 `Vector3 pos`。
- `intervals`：`Map<QPos, List<long[]>>`（按量化位置缓存），`safeIntervals` 计算次数从 2109→约 640（seed1）、3644→约 444（seed3）。
- 搜索主循环、`validateDynamic`、WAIT 边、`intervalIndex`、`best` 更新规则（`ng < old - 1e-12`）、目标判定、路径重建与静态验证**全部保持原逻辑**，仅状态键/区间缓存键规范化。
- `Result.safeIntervals` 统计修正为实际区间总数（原版也同步修正，统计口径变化，不涉及搜索行为）。
- 原版/优化版均保留 `dynamicSafe()` 只读方法供差分测试重放动态安全检查。

## 5. 第四阶段：差分测试（P0）

测试类：`src/test/java/io/geopath3d/regression/Phase31CompactSippDifferentialTest.java`，**15 项全部通过**（约 122 s）：

| 测试 | 覆盖 |
|---|---|
| `staticMapDifferential` | 普通静态地图 |
| `dynamicObstacleCrossingCorridorDifferential` | 动态障碍物横穿走廊 |
| `dynamicObstacleEntersThenLeavesDifferential` | 动态障碍物进入后离开 |
| `dynamicObstacleReentersDifferential` | 动态障碍物重复进入 |
| `multipleDynamicObstaclesDifferential` | 多个动态障碍物（3 个） |
| `waitRequiredDifferential` | WAIT 需求（障碍物阻挡后离开） |
| `differentSafeIntervalsDifferential` | 不同安全时间区间 |
| `negativeCoordinatesDifferential` | 负坐标 |
| `chunkBoundaryDifferential` | 区块边界（-16.5） |
| `quantizationBoundaryDifferential` | 量化边界偏移 0/5e-10/1e-9/1.5e-9/-5e-10 |
| `tinyCoordinateDifferenceDifferential` | 极小坐标差 1e-12 |
| `longPredictionWindowDifferential` | 长预测窗口（window=400，小地图，双方都成功） |
| `noPathScenarioDifferential` | 无路径场景（封闭墙，双方都 NO_PATH） |
| `repeatedRunsAreDeterministic` | 重复运行一致性 |
| `budgetLimitedReferenceExhaustsCompactStillFindsValidPath` | 大图预算受限：参考版 8000 展开耗尽，优化版成功且路径合法（若参考版成功则要求优化版成功且 arrival 相同；绝不出现反向） |

断言内容（不是只验证 success）：
- success/NO_PATH 一致；若成功：`arrivalTick` 一致（最优代价）；两条路径都通过 `PathValidator`；终点一致且在目标容差内；每段动作非空、`ticks>0`；总动作 tick 一致；WAIT 时间（`arrivalTick - sum(action ticks)`）一致且非负；每条路径的每个动作用规划器自身 `dynamicSafe()` 重放，必须存在安全出发 tick。
- 允许不同的等价最优路径（状态合并改变 tie-breaking）：例如 Phase-26 seed4 参考版 `WALK:22 WALK:19 JUMP:16 FALL:17`，优化版 `WALK:19 JUMP:16 WALK:22 FALL:17`，两者 `arrival=74`、均通过静态验证与动态重放、总动作 tick 相同。

## 6. 第五阶段：性能测试（P1）

`src/benchmark/java/io/geopath3d/benchmark/Phase31SippBenchmark.java`（Gradle 任务 `benchmarkPhase31`），环境：本机 ARM64 8 核，JDK 21，`-Xmx512m`，每个场景 `reps=5`，同输入对照。

| 场景 | 变体 | 结果/arrival | positionStates | expanded | queuePushes | dynamicChecks | 耗时 P50/P95/P99 (ms) | 分配 MB/plan | 规划后存活堆 MB |
|---|---|---|---|---|---|---|---|---|---|
| ordinary（seed2，1 障碍，window 180） | ref | true/76 | 1082 | 172 | 1093 | 1335 | 801.0 / 1187.0 / 1230.2 | 950.1 | 81.8 |
| | compact | true/76 | **327 (-70%)** | **78 (-55%)** | **327 (-70%)** | **596 (-55%)** | **325.0 / 440.8 / 455.4** | **412.8 (-57%)** | **53.1** |
| large_state_space（seed3，2 障碍，window 180） | ref | true/98 | 3647 | 635 | 3685 | 5096 | 1980.0 / 2190.6 / 2209.3 | 2994.3 | 120.1 |
| | compact | true/98 | **438 (-88%)** | **163 (-74%)** | **450 (-88%)** | **1325 (-74%)** | **504.0 / 532.6 / 536.1** | **697.8 (-77%)** | **52.7** |
| dense_dynamic（seed7，3 障碍，window 180） | ref | true/92 | 2232 | 365 | 2246 | 2847 | 1556.0 / 1584.6 / 1589.7 | 2327.7 | 59.5 |
| | compact | true/92 | **515 (-77%)** | **137 (-62%)** | **526 (-77%)** | **1062 (-63%)** | **568.0 / 598.6 / 598.9** | **793.1 (-66%)** | **44.2** |
| long_window（openMap，1 障碍，window 400） | ref | true/88 | 1201 | 217 | 1207 | 2334 | 574.0 / 624.0 / 630.4 | 848.7 | 46.9 |
| | compact | true/88 | **220 (-82%)** | **79 (-64%)** | **219 (-82%)** | **648 (-72%)** | **209.0 / 241.6 / 245.1** | **257.3 (-70%)** | 66.4 |

> 长窗口场景的规划后存活堆测量优化版高于参考版（66.4 vs 46.9 MB），这是 GC 时机/内存回收差异；分配量（更稳定的指标）从 848.7→257.3 MB（-70%）。如实记录，不把它算作收益。
> 状态数减少 70–88%，展开数减少 55–74%，动态检查次数减少 55–74%——减少的是重复状态和重复安全区间计算，**没有减少任何真实动态碰撞检查**（每个保留状态仍执行完整 `validateDynamic`/安全区间检查）。

## 7. 第六阶段：集成与回归

- `TemporalActionPlanner`/`CompactTemporalActionPlanner` 未改动（Phase30 成果保留）；`SippActionPlanner` 仅新增诊断/统计修正与只读 `dynamicSafe()`，搜索逻辑未改；`CompactSippActionPlanner` 新增。
- 规划器选择逻辑（`NavigationCoordinator`/Fabric 层）未改：运行时仍使用时间扩展规划器；SIPP 作为差分参考，优化版可直接替换 `SippActionPlanner`（构造器/Config/Result 同形）。
- 核心回归：`Phase31CompactSippDifferentialTest` 15/15 通过；`Phase26SippTest` 等原有测试保持通过；全量核心测试在提交前运行确认（见交接核对）。
- 未运行任何 Minecraft 客户端回归（本次未改 Fabric/客户端行为）。

## 8. 已知限制与剩余瓶颈

1. **量化假设**：1e-9 量化合并依赖“同组坐标差为 double 尾数噪声（≤3.6e-15）”。若未来物理模拟在不同路径上产生 >1e-9 的真实坐标差异，则不能合并；当前审计与差分未发现此类情况。必要时可改用更小容差或按精确坐标回退。
2. **区间缓存共享**：同 QPos 共享首次计算的安全区间列表；若某精确坐标副本在碰撞边界上翻转判定（差 3.6e-15），理论上可能与单独计算不同，差分测试未复现；已知限制。
3. **SIPP 显式 WAIT 边不生效**：原版 Key 不含 tick，WAIT 边永不改善 `best`；等待通过动作出发 tick 选择实现。本阶段保留该行为（未改 WAIT 语义），但这是一个值得后续单独审查的原实现细节。
4. **安全区间逐 tick 扫描仍是主要开销**：`safeIntervals()` 对每个位置扫描 `windowEnd - startTick + 1` 个 tick、每个 tick 检查所有障碍物；优化版减少了计算次数（按 QPos 缓存），但单次仍是 O(window × obstacles)。后续可按障碍物有效窗口合并区间、或事件驱动计算。
5. **动作生成缓存**：`ActionMotionChecker` 的缓存 key 仍基于精确 `from` 坐标，同一 QPos 不同真实坐标仍会 miss；可在后续用规范化键做缓存（需证明动作等价）。
6. **时间支配以外的进一步压缩**：本阶段未合并不同 interval 或做跨区间支配；SIPP 状态数已降至 327–515（普通/密集场景），剩余状态主要是合法的时间/区间状态。

## 9. 交接核对

- 分支：`phase31`（worktree `/tmp/gp3-phase31`），提交 `52ed883`（`phase31: SIPP state-space audit + CompactSippActionPlanner ...`），已推送 `origin/phase31`。
- 本地全量核心测试：`537 / 537` 通过（522 个既有 + 15 个 Phase31 差分测试），0 失败、0 跳过（`javac -J-Xmx512m` + JUnit Console 6.1.3）。
- CI：未触发任何工作流（未运行 Minecraft 客户端回归）；未修改 `bootstrap`、`phase27`、`phase28`、`phase29`、`phase30`。
- 未完成事项：CI 运行结果待正常流程验证；SIPP 尚未接入运行时规划器选择逻辑（保持原选择逻辑不变，SIPP 仍作为差分参考/可替换实现）。
- 新增/修改文件：
  - `src/main/java/io/geopath3d/runtime/SippActionPlanner.java`（仅新增诊断 `Diagnostics`/`lastStates()`/`dynamicSafe()` 与 `Result.safeIntervals` 统计修正；搜索逻辑未改）
  - `src/main/java/io/geopath3d/runtime/CompactSippActionPlanner.java`（优化版 SIPP，量化状态身份 + 量化区间缓存）
  - `src/test/java/io/geopath3d/regression/Phase31CompactSippDifferentialTest.java`（15 项差分测试）
  - `src/benchmark/java/io/geopath3d/benchmark/Phase31SippBenchmark.java` + `build.gradle` `benchmarkPhase31` 任务
  - `docs/PHASE31-SIPP-STATE-COMPACTION.md`（本报告）
- 本地测试命令：`javac -J-Xmx512m --release 21` 编译 main/test 到 `/tmp/p31-out`、`/tmp/p31-testout`，`java -Xmx512m -jar /tmp/junit-console.jar execute --class-path ... --select-class ...`；基准：`java -Xmx512m -cp /tmp/p31-out:/tmp/p31-bench io.geopath3d.benchmark.Phase31SippBenchmark /tmp/p31-bench-out`。
- CI：未触发（本阶段不涉及 Minecraft 客户端；未推送触发重型 workflow 的改动）。未完成事项：CI 运行结果待正常流程验证；SIPP 尚未接入运行时选择逻辑（保持原选择逻辑不变）。
