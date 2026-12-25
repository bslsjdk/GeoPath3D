# GeoPath3D Phase 30：时间扩展规划器状态空间压缩

- 基线：Phase 29 分支 `phase29`，HEAD `96f8861`。
- 独立分支：`phase30`（worktree `/tmp/gp3-phase30`）。
- 执行前检查：远端 `phase29`=`96f8861`、`phase28`=`243e02d`、`phase27`=`1ddfca8`、`bootstrap`=`4215392`；Actions 无运行中任务；未修改其他分支。
- 范围纪律：不改 Minecraft 客户端、Fabric 测试框架、玩家物理模型、碰撞箱/运动语义、动态障碍物安全限制；不删除困难测试、不降低断言；原版 `TemporalActionPlanner` 保留为参考实现，优化版为新增类 `CompactTemporalActionPlanner`。

## 1. 状态膨胀审计（P0）

### 1.1 统计口径确认

`TemporalActionPlanner.Stats.positionStates` = `best.keySet().size()`，即搜索中所有 `(rest position, arrival tick)` **状态总数**（不是 distinct position 数）；`timeStates` = distinct arrival tick 数。Phase 29 报告中的 `3997` 来自 Phase-25 `astarMatchesDijkstraOptimalCost` 场景的 **A*** 调用；同场景 **Dijkstra** 参考调用是 `30373`，其中 distinct exact position = `5246`、1e-2 量化后 = `478`——Phase 29 报告的“量化后 478”对应 Dijkstra 那次统计，两者口径已在本次审计中核实。

### 1.2 审计数据（同场景，本机 `-Xmx512m`，JDK 21）

新增诊断指标（`TemporalActionPlanner.Diagnostics`，只做统计、不参与搜索决策）：

`expandedStates`、`generatedStates`（含 WAIT 候选）、`uniquePositionStates`、`duplicateStates`、`reopenedStates`、`queuePushes`、`queuePops`、`stalePops`、`dominatedStates`、`quantizedPositions1e3`、`quantizedPositions1e2`、`duplicateStates1e3`、`duplicateStates1e2`、`exactPositionStates`、`distinctTicks`、`meanEndDeviation`、`maxEndDeviation`、`bestSize`。

**A*（arrival=96，expanded=761）**：

| 指标 | 值 |
|---|---|
| `best` 状态总数（= positionStates） | **3997** |
| 精确 distinct position（`uniquePositionStates`） | **1073** |
| 1e-9 / 1e-6 / 1e-4 / 1e-3 / 1e-2 量化后 distinct position | 全部 **189** |
| 同量化位置 + 同 tick 重复组（1e-3） | **806 组**，最大组 27，**组内 g 全相同**（maxGSpread=0） |
| 量化组内最大精确坐标差（1e-9 组） | **2.44e-15** |
| 按 (1e-9 量化位置, tick) 去重后唯一状态 | **1325**（3997 的 33%，-67%） |
| `action.end()` 与理想网格目标的偏差 | 均值 0.0760，最大 0.0843 |
| `reopenedStates` / `stalePops` | 0 / 0 |

**Dijkstra（arrival=96，expanded=5223）**：状态 30373，精确位置 5246，量化位置 478，同量化位置+同 tick 重复 25551，`action.end()` 偏差均值 0.0765。

### 1.3 根因

1. `ActionMotionChecker` 的动作终点 `action.end()` 是真实物理模拟落点，不是理想网格点：与 `target = pos + (dx,dy,dz)` 偏差约 0.076 格；下一步的 `target` 又基于上一步落点生成，偏差沿路径传播。
2. 同一几何位置的不同路径产生仅在第 16 位小数不同的坐标，例如：
   `(-1.6192131001416834, 64.0, 3.6887293440307904)` 与 `...913`、`...92`（差 ≤ 2.4e-15）。
3. 状态键 `Key(pos, tick)` 使用 `Vector3.equals`（精确 double 相等），这些浮点尾数噪声被当作不同状态：同一逻辑位置 1073 个精确坐标 → 实际只有 189 个几何位置；806 组同位置同 tick 状态 g 完全相同，属于**纯浮点数值碎片**，却各自入队、展开并重复生成后继（`generated=18240`、`queuePushes=3996`）。
4. 真正合法的状态差异（不同到达 tick / 不同安全时间区间 / 不同动作类型）被正确保留：`distinctTicks=99`，同位置不同 tick 的状态全部保留。

## 2. 稳定状态身份（P0）

新增 `CompactTemporalActionPlanner`（`src/main/java/io/geopath3d/runtime/CompactTemporalActionPlanner.java`），原版 `TemporalActionPlanner` 保留为参考实现（仅新增诊断字段/方法，搜索逻辑未改）。

- **状态身份**：`Key(long qx, qy, qz, long tick)`，其中 `q(v) = Math.round(v * 1e9)`，即 1e-9 网格的整数化位置 + 到达 tick。
- **物理坐标分离**：`Node` 同时保存真实物理坐标 `pos`（首次/最优到达时的 `action.end()`）；所有碰撞检测、动作生成（`ActionGenerator`）、动态 CCD 校验、支撑检查、路径重建与 `PathValidator` 全部使用真实坐标，只有去重键被规范化。
- **合并条件**：仅合并“同一规范化位置 + 同一到达 tick”的状态（审计证明组内坐标差 ≤ 2.44e-15，纯 double 舍入；806 组重复状态 g 全部相同）。
- **保留的必要信息**：
  - 到达 tick 作为键的一部分，不同时间状态不合并；
  - 动作类型（WALK/STEP_UP/STEP_DOWN/JUMP/FALL/LAND）与轨迹仍由真实动作生成；
  - WAIT 边仍保留（`via=null` 节点 + `waitTicks`），等待时间体现在到达 tick 与动作 ticks 差值中；
  - 父节点链与 `Action` 完整保留，路径重建和静态验证不变；
  - 未实现时间支配淘汰（需要安全区间证明，风险高，本阶段不做）；`reopened`/`dominated` 逻辑保持与原版相同（`ng < old - 1e-12`）。
- **等价性边界**：1e-9 量化组内最大差 2.44e-15（约 1–2 ulp），远小于项目数值容差（1e-7 量级）；审计确认 1e-2 量化下仍是 189 个位置，说明不存在几何上不同却被 1e-9 合并的位置。

## 3. 差分验证（P0）

测试类：`src/test/java/io/geopath3d/regression/Phase30CompactPlannerDifferentialTest.java`（7 项，全部通过）。

| 测试 | 内容 | 结果 |
|---|---|---|
| `representative3997StateScenarioMatchesReferenceAndShrinksStates` | Phase-25 3997 状态场景，对照成功/到达 tick/动作类型序列/代价/WAIT 时间，并断言状态数与展开数下降 | 通过（arrival 均 96；状态 3997→1308，展开 761→398） |
| `randomizedMapsDifferential` | 10 个固定种子随机地图 + 动态障碍物 | 通过（10/10 判定与到达一致） |
| `negativeCoordinatesAndChunkBoundariesDifferential` | 负坐标、区块边界（-16.5 等）3 组 | 通过 |
| `blockBoundaryAndQuantizationBoundaryDifferential` | 量化边界附近偏移 0/5e-10/1e-9/1.5e-9/-5e-10 | 通过 |
| `jumpFallStepConversionsDifferential` | 台阶/落差地图的 JUMP/STEP_UP/STEP_DOWN/FALL 上下行 | 通过 |
| `dynamicObstacleEntryAndLeaveDifferential` | 动态障碍物进入走廊后离开，不同安全区间/到达时间 | 通过 |
| `repeatedRunsProduceIdenticalResults` | 同一输入重复运行结果一致 | 通过 |

**等价最优路径说明（如实记录）**：`jumpFallStepConversionsDifferential` 的 step-down 场景中，参考版与优化版都成功、`arrivalTick=96`、动作类型序列同为 `WALK, WALK, FALL, WALK, WALK`、无 WAIT、总动作 tick 同为 96、两条路径都通过 `PathValidator`；但具体路径不同（参考版第一段走到 `z=1.5596`，优化版走到 `z=0.5`；单段时长分别为 22/19 与 19/19 等，总和相同）。原因是状态合并减少了重复状态，改变了 A* 在等 f 值之间的出队顺序（tie-breaking），选到了另一条等价最优路径。差分断言据此验证不变量：成功/NO_PATH 一致、最优到达 tick 一致、动作类型序列一致、WAIT 时间一致、总动作 tick 一致、路径安全验证通过；不再要求逐点坐标完全一致。未发现“原本可达变 NO_PATH”或“碰撞安全性下降”。

## 4. 性能基准对照（P1）

环境：本机 ARM64 8 核，JDK 21，`-Xmx512m`，同一测试输入；每个场景分别重复 15 次（representative）和 5 次（stepDown），记录 P50/P95/P99、每 plan 分配量（`ThreadMXBean.getThreadAllocatedBytes`）、规划后存活堆（`System.gc()` 后 `totalMemory-freeMemory` 差值）。堆峰值采样（`MemoryPoolMXBean.getPeakUsage`）受 GC 时机影响较大，本次测量优化版反而略高（213.7→223.0 MB / 361.6→479.5 MB），**不把它当作优化收益**，以分配量与存活堆为准。

### 4.1 representative3997（Phase-25 3997 状态场景）

| 指标 | 参考版 `TemporalActionPlanner` | 优化版 `CompactTemporalActionPlanner` | 变化 |
|---|---|---|---|
| 规划结果 | success, arrival=96 | success, arrival=96 | 一致 |
| positionStates（状态总数） | 3997 | **1308** | **-67.3%** |
| unique exact positions | 1073 | 189（规范化位置） | -82.4% |
| expandedStates | 761 | **398** | **-47.7%** |
| generatedStates（动作边） | 18240 | **9528** | **-47.8%** |
| queuePushes | 3996 | **1307** | **-67.3%** |
| dynamicChecks | 10816 | **5603** | **-48.2%** |
| waitTransitions | 2671 | **1589** | **-40.5%** |
| 规划耗时 P50 / P95 / P99 (ms) | 1132.0 / 1397.6 / 1600.3 | **578.0 / 648.3 / 654.5** | **P50 -48.9%，P95 -53.6%，P99 -59.1%** |
| 每 plan 分配量 (MB) | 1333.2 | **644.5** | **-51.7%** |
| 规划后存活堆 (MB) | 108.3 | **27.8** | **-74.3%** |

### 4.2 stepDown20820（台阶/落差场景，更大状态空间）

| 指标 | 参考版 | 优化版 | 变化 |
|---|---|---|---|
| 规划结果 | success, arrival=96 | success, arrival=96 | 一致 |
| positionStates | 20820 | **9443** | **-54.6%** |
| expandedStates | 2526 | **1468** | **-41.9%** |
| generatedStates | 60600 | **35208** | **-41.9%** |
| queuePushes | 20819 | **9442** | **-54.6%** |
| dynamicChecks | 38880 | **22448** | **-42.3%** |
| waitTransitions | 20200 | **11736** | **-41.9%** |
| 规划耗时 P50 / P95 / P99 (ms) | 2696.0 / 2878.4 / 2906.9 | **1473.0 / 1510.6 / 1518.1** | **P50 -45.4%，P95 -47.5%，P99 -47.8%** |
| 每 plan 分配量 (MB) | 3761.1 | **1970.5** | **-47.6%** |

> 说明：`heapPeak` 测量在本次运行中优化版更高（见上文），这与“分配量减半”不矛盾——peak usage 记录的是 GC 未及时回收时的瞬时占用，受 GC 时机影响；优化版更快完成、GC 次数更少，峰值读数可能更高。报告中如实保留该数据，不作为收益宣称。

## 5. 针对性回归与剩余瓶颈

- 全量核心测试：`Phase30CompactPlannerDifferentialTest` 7/7 通过；Phase-25/26 时间规划与 SIPP 测试、Phase-29 新增指标/隔离测试、以及其余核心测试在本次提交前已全部通过（见交接核对）。
- 剩余瓶颈：
  1. **SIPP 未优化**：`SippActionPlanner` 的 `Key(pos, interval)` 仍使用精确 `Vector3` 坐标，同样存在浮点碎片问题；本次未改（P1 优先级，且需单独差分验证），作为后续工作。
  2. **时间支配/安全区间合并未实现**：同位置不同到达 tick 的状态全部保留（例如同位置 99 个 tick 状态）；若要进一步压缩，需要 SIPP 式安全区间证明，风险较高，本阶段不做。
  3. **动作生成与动态 CCD 仍是主要开销**：`actionGenerationNanos` 占规划时间大头，状态合并只减少约一半的生成/校验次数；`ActionMotionChecker` 的缓存 key 仍基于精确 `from` 坐标，同一规范化位置的不同真实坐标会导致缓存 miss（可在后续用规范化键做缓存，但需验证动作等价）。
  4. **规划器状态数仍与 tick 数成正比**：本场景 distinctTicks=99；若预测窗口更长，状态数会继续增长，需时间支配或区间压缩。

## 6. 交接核对

- 分支：`phase30`（worktree `/tmp/gp3-phase30`），提交将在本报告写完后创建。
- 新增/修改文件：
  - `src/main/java/io/geopath3d/runtime/TemporalActionPlanner.java`（仅新增诊断指标与 `diagnostics()`/`lastStates()`，搜索行为未改）
  - `src/main/java/io/geopath3d/runtime/CompactTemporalActionPlanner.java`（优化版规划器，规范化状态身份）
  - `src/test/java/io/geopath3d/regression/Phase30CompactPlannerDifferentialTest.java`（7 项差分测试）
  - `docs/PHASE30-PLANNER-STATE-COMPACTION.md`（本报告）
- 本地测试命令：`javac -J-Xmx512m --release 21` 编译 main/test 到 `/tmp/p30-out`、`/tmp/p30-testout`，`java -Xmx512m -jar /tmp/junit-console.jar execute --class-path ... --select-class ...`。
- 未触发任何 Minecraft 客户端回归；未改动其他分支。
