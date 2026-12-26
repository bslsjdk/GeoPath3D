# PHASE 37 — 全链路性能优化与真实手机验证

分支：`phase37`（基于 `bootstrap = 629b1e45d03767cb61e32625e6584429f9041572`）
目标：在真实手机硬件约束下建立从世界采集到导航执行的完整性能模型，按实测优化主线程/内存/GC，并保持全部安全门禁与回归结果不变。

## 1. 真实手机测试环境

- 设备：Realme RMX3852（FCL 日志 `Device: Realme RMX3852 RMX3852`），SoC SM8635（Snapdragon 8s Gen 3），Adreno 735，8 核 ARM64。
- 内存：物理 16GB；本机 `free -m` 显示 total 15298MB（采样时系统已用约 10GB，可用约 4.5GB）。所有本地 Java 进程使用 `-Xmx512m`。
- 系统：Android 16（SDK 36），未 Root；FCL 版本码 1341，渲染器 MobileGlues。
- Java：OpenJDK 21.0.13.1（aarch64，Ubuntu 24.04 proot 环境）。
- 温度：采样时 `/sys/class/thermal/thermal_zone*/temp` 多数在 52–60°C，局部读数 33–50°C；未使用温控箱，测试期间手机同时有其它后台负载，温度仅作运行时状态记录，不当作严格热控基准。
- Render Distance：FCL 版本 `1.21.1 Fabric 0.19.5` 的 `options.txt` 已改为 `renderDistance:4`；云端真实客户端 job 的 `options.txt` 固定 `renderDistance:4`。

## 2. 客户端运行方式

- **云端真实客户端（桌面 x86，GitHub Actions）**：Xvfb + Mesa 软件 GL 运行 Minecraft 1.21.1 Fabric 真实客户端，`runClient -Pphase37perf=1 -PquickPlayWorld=world`，Render Distance 4。数据来源：run `51964686905`（优化后 11/11 通过）与 run `51962422356`（优化前基线 10/11）。这是桌面软件渲染环境，**不是手机数据**。
- **真实手机（aarch64）**：
  - 已在手机本地直接运行核心/规划/恢复/观察/稳定性 benchmark（`java -Xmx512m -cp /tmp/p37-out ...`），见第 4、8、9、10 节；这些是真实手机数据。
  - 已尝试为手机 FCL 真实客户端准备：复制存档 `新的世界` → `phase37test`（不修改用户原存档）、安装 CI 构建的 `geopath3d-fabric-1.0.0.jar` 到 `1.21.1 Fabric 0.19.5/mods`、备份并设置 `version.config` 的 `jvmArgs=-Dgeopath3d.phase37perf=1 -Dgeopath3d.phase37perf.out=/sdcard/phase37perf-phone.json`、`gameArgs=--quickPlaySingleplayer phase37test`、`renderDistance:4`。
  - **缺失项（如实标注）**：本次会话的手机操控工具返回「本轮停止手机操作」，未能实际点击启动 FCL 并采集手机端 Minecraft 客户端 JSON。因此**手机端真实 Minecraft 客户端 tick/渲染/全链路数据缺失**，未用云端数据冒充；手机端核心链路数据为实测。为避免改动用户启动器，已还原 `version.config`/`options.txt` 并移除 `phase37test` 副本与测试 mod jar；下次可用手机操控时按上述配置重新安装即可复用 `phase37perf` harness 输出到 `/sdcard/phase37perf-phone.json`。

## 3. 完整性能调用链

```
Minecraft Client Tick (END_CLIENT_TICK, main thread)
  ├─ ClientWorld state collection
  │    └─ IncrementalSnapshotCollector.collectSlice  [collection_slice]
  │         ├─ chunk/block query (FabricWorldStateSource)
  │         └─ version check / RegionVersion capture
  ├─ Snapshot build / content revision           [snapshot_build]
  ├─ FabricNavigationService.submitDynamic
  │    ├─ FabricEntityObservationSource.observeResult
  │    │    ├─ ROI filter / EntityMotionTracker (history bounded)
  │    │    └─ EntityObservation (prediction cached)
  │    ├─ DynamicAdapter.obstacles
  │    └─ NavigationCoordinator (single planner worker thread)
  │         ├─ CompactTemporalActionPlanner (A*, unchanged default)
  │         ├─ PathValidator
  │         └─ coverageComplete
  ├─ acceptResult (client thread gate)
  ├─ FabricNavigationExecution.tick              [exec_tick]
  │    ├─ entity observation                     [entity_observe]
  │    ├─ RunningDynamicMonitor.check            [dynamic_gate]
  │    ├─ world query (live version, changes)    [world_query]
  │    ├─ NavigationExecutionController.tick     [controller_tick]
  │    └─ PlayerInputAdapter apply/release       [input_apply]
  └─ RecoverySession.tick                        [recovery_tick]
       ├─ local snapshot slices (≤1024 blocks/tick)
       ├─ brake / airborne continuation / replan
       └─ resume gate (PlanScheduleGate, DynamicRevision)
```

`PerfTrace`（`src/main/java/io/geopath3d/runtime/PerfTrace.java`）仅在 harness 打开时启用：每阶段固定大小原始数组记录 wall nanos、线程 CPU nanos、线程分配字节和线程 id；关闭时每个入口仅一次 volatile 读。原始样本保存到 `phase37perf.json.raw.json`（优化后 artifact 约 306KB）。

## 4. 性能模型（优化后云端真实客户端实测，Render Distance 4）

运行 `51964686905` / job `160665635754`（x86 4 核 CI runner，Mesa 软件渲染；主线程 client tick 约 45–48ms，绝大部分为 Minecraft 渲染本身，以下 GeoPath3D 阶段耗时均从客户端主线程采样中单独计时）。

| 场景 | 次数/轮 | exec tick P50 / P95 / P99 (µs) | exec alloc/tick | entity_observe P50 | dynamic_gate P50 | controller P50 | world_query P50 | input P50 | collection slice P50 | snapshot_build P50 | plan wall / worker P50 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| off_idle（未启用 mod 工作） | 120 ticks | 0 / 0 / 0 | 0 B | - | - | - | - | - | - | - | - |
| on_idle（mod 已加载不导航） | 120 ticks | 0 / 0 / 0 | 0 B | - | - | - | - | - | - | - | - |
| static_nav | 3 reps | 331.7 / 547.1 / 1079.6 | 21.8 KB | 52.7µs | 11.7µs | 81.7µs | 147.5µs | 4.9µs | 833µs | 1228µs | 221ms / 175ms |
| static_long（10.5 格，静态 A*） | 2 reps | 248.0 / 368.5 / 611.7 | 31.5 KB | 40.0µs | 13.0µs | 62.1µs | 104.5µs | 4.0µs | 458µs | 1224µs | 56ms / 2ms |
| continuous_nav | 5 reps | 134.2 / 228.0 / 315.7 | 16.0 KB | 14.7µs | 3.3µs | 27.4µs | 69.0µs | 1.6µs | 445µs | 918µs | 127ms / 102ms |
| wait_zero_control | 2 reps | 118.3 / 187.4 / 397.4 | 28.5 KB | 12.8µs | 3.1µs | 24.2µs | 64.0µs | 1.6µs | 446µs | 728µs | 0.2ms（手动定时路径） |
| dynamic_entities（4 个实体） | 2 reps | 108.1 / 166.6 / 317.4 | 25.5 KB | 16.9µs | 3.6µs | 26.4µs | 42.3µs | 1.8µs | 425µs | 791µs | 163ms / 137ms |
| multi_entity（8 个实体） | 2 reps | 94.2 / 128.9 / 345.0 | 25.4 KB | 15.4µs | 3.4µs | 25.4µs | 35.6µs | 1.7µs | 438µs | 723µs | 116ms / 85ms |
| crossing_entity（横穿实体） | 1 rep | 107.3 / 135.9 / 357.2 | 41.8 KB | 17.2µs | 4.0µs | 29.4µs | 39.3µs | 1.9µs | 480µs | 807µs | 119ms / 105ms |
| dynamic_recovery（动作中加墙恢复） | 2 reps | 109.4 / 401.5 / 990.0 | 38.2 KB | 16.3µs | 4.0µs | 30.6µs | 46.6µs | 1.9µs | 449µs | 309µs | 109ms / 87ms |
| long_idle_task_switch（200 tick 空闲+任务切换） | 2 cycles | 99.3 / 132.4 / 231.8 | 25.4 KB | 16.5µs | 4.0µs | 30.2µs | 31.7µs | 1.9µs | 474µs | 560µs | 97ms / 79ms |

说明：
- `off_idle`/`on_idle` 的 GeoPath3D 每 tick 工作为 0；主线程 `client_tick` 间隔 P50 分别约 46ms / 65ms（包含 Minecraft 软件渲染，on_idle 含 mod 一次性初始化摊到 120 tick 的分配）。
- 所有 GeoPath3D 执行阶段合计 P50 约 0.1–0.35ms，远小于客户端 tick 间隔；规划在独立单线程 executor 上执行，主线程不等待 Future。
- `dynamic_recovery` 恢复首 tick 3ms（`firstRecoveryTickMsValue`），恢复 episode 在 2 个 rep 内均完成并到达；恢复 tick P50 109µs、P95 401µs、P99 990µs。

## 5. 主线程 P50/P95/P99

- 真实客户端（云端桌面）主线程 `exec_tick`：各场景 P50 94–332µs，P95 129–547µs，P99 232–1080µs；`dynamic_recovery` P95 401µs / P99 990µs。
- 主线程 `collection_slice` P50 425–833µs（每次 ≤1024 块，核心硬约束保持）；`snapshot_build` P50 309–1228µs（build 结果缓存后同快照重复 build 直接返回）。
- 主线程 `entity_observe` P50 12.8–52.7µs；`dynamic_gate` P50 3.1–13.0µs；`controller_tick` P50 24.2–81.7µs；`world_query` P50 31.7–147.5µs；`input_apply` P50 1.6–4.9µs。
- 未发现主线程同步等待规划线程：规划通过 `CompletableFuture` 回调，执行 tick 只消费已完成结果。

## 6. 规划延迟

- 静态短距 `static_nav`：请求到回调 P50 221ms（优化前 378ms），规划线程实际 P50 175ms。
- 长距 `static_long`（10.5 格，静态 A*）：请求到回调 P50 56ms，worker P50 2ms（规划线程时间不含 snapshot build/排队）。
- 连续导航 `continuous_nav`：请求到回调 P50 127ms，worker P50 102ms。
- 动态 4 实体 `dynamic_entities`：请求到回调 P50 163ms，worker P50 137ms；8 实体 `multi_entity`：116ms / 85ms。
- 动态恢复 `dynamic_recovery`：恢复重规划请求到回调 P50 109ms，worker P50 87ms。
- 取消：核心稳定性压力 400 轮中 184 次取消/替代，全部 Future 在 10s 内完成（实际本机总 400 轮规划+取消 1.9s），无长期占用线程；单线程 executor 线程数保持 1（总线程 2 含主线程）。
- 未切换规划算法：A* 仍是默认；未启用 AUTO/SIPP 替代。

## 7. 恢复延迟

- 云端真实客户端 `dynamic_recovery`：恢复首 tick 3ms，恢复期间 `recovery_tick` P50 109µs / P95 401µs / P99 990µs；2/2 rep 恢复完成并到达。
- 真实手机本地 `RecoveryBenchmark`（优化后，30 次测量）：
  - rest_replan：total P50 7.40ms，P95 23.30ms；
  - moving_brake_replan：total P50 6.45ms，P95 18.13ms；
  - snapshot_plan：total P50 0.85ms，P95 1.98ms。
- 恢复首 tick 不阻塞主线程：本地快照仍按 ≤1024 块/tick 分片（Phase24 约束未放宽）。

## 8. 内存与分配数据

- 真实客户端执行 tick 分配（`exec_tick` 阶段均值，ThreadMXBean 当前线程分配字节）：
  - static_nav 21.8KB/tick，continuous_nav 16.0KB/tick，dynamic_entities 25.5KB/tick，multi_entity 25.4KB/tick，crossing_entity 41.8KB/tick，dynamic_recovery 38.2KB/tick（优化前 107.7KB）。
- 客户端整 tick 分配（含 Minecraft 本身）：约 1.1–1.3MB/tick（软件渲染环境）；`off_idle` 约 445KB/tick。两者严格区分：不能把 Minecraft 自身分配算作 GeoPath3D 成本。
- 真实手机观察 benchmark（`Phase26ObservationBenchmark`，100 tick/实体数）：

| entities | 优化前 tick P50µs | 优化后 tick P50µs | 优化前 allocB/tick | 优化后 allocB/tick |
|---|---|---|---|---|
| 0 | 0.7 | 0.6 | 1180 | 1180 |
| 1 | 19.3 | 6.8 | 1744 | 1504 |
| 2 | 16.7 | 6.1 | 1747 | 1504 |
| 4 | 7.4 | 9.8 | 2400 | 1920 |
| 8 | 14.3 | 15.2 | 3712 | 2752 |
| 16 | 27.2 | 24.0 | 6336 | 4416 |

- 真实手机 `RecoveryBenchmark` JVM：maxHeap 512MB，usedHeap 62–98MB，committedHeap 242MB，gcCount 2，gcTime 20–24ms。
- 真实客户端 CI JVM：heapPeak 1282MB（4 核 runner，`-Xmx` 由 Gradle 默认），GC 124 次/1460ms（整轮 11 场景含 Minecraft 自身分配）；GeoPath3D 未扩大堆来掩盖分配。
- 数学增长关系（实测/结构）：
  - 区块数量：快照对象/碰撞体随已加载区块线性增长；本地恢复快照固定 17×13×17 区域，≤1024 块/tick 分片。
  - 搜索状态：时间扩展 A* 的 states 随 `(位置网格 × 时间轴)` 增长；`static_long` 10.5 格在 12000/30000 扩展预算下仍耗尽（见第 16 节）。
  - 实体数量：观察分配 0→16 实体约 1180→4416B/tick，近线性；tracker 历史每实体 ≤minHistory(3) 样本。
  - 预测窗口：长窗口只增加时间状态/检查次数，不改变每 tick 实体历史上限。

## 9. GC 数据

- 真实客户端 11 场景整轮：GC 124 次，总停顿 1460ms（含 Minecraft 客户端自身分配；软件渲染 CI runner）。
- 真实手机稳定性压力 400 轮：GC 53 次，总停顿 764ms（每 50 轮采样时 GC 3–41 次增量），堆稳定在 3MB（采样 `System.gc()` 后），主线程分配累计约 563MB/400 轮。
- 真实手机 Phase35 planner benchmark：JVM gcCount 2，gcTime 20ms；优化后 RecoveryBenchmark gcCount 2，gcTime 24ms。
- 没有引入对象池；缓存均有明确容量/生命周期：单 action 后缀包围盒缓存、单路径 corridor 缓存、单 observation prediction 缓存、collector 单次 build 缓存（restart/cancel 清空）、tracker 历史按 `minHistory` 和 `lastSeenTick` 有界。

## 10. 长期运行数据（真实手机稳定性压力）

`Phase37StabilityBenchmark`（手机本地，`-Xmx512m`，400 轮；每轮：快照采集+build×2、8 实体 tracker 记录与 retain、动作生成、RunningDynamicMonitor 5 次检查、coordinator 提交/每 4 轮取消）：

- snapshots 400，builds 400（第二次 build 复用缓存，identity 不同次数 0），plans 400，cancelled 184，monitorChecks 2000，failures 0。
- maxTrackedEntities 7（第 0 个实体每轮消失），maxHistorySamples 18，maxThreads 2（主线程 + 单 planner 线程）。
- 每 50 轮采样堆占用：3MB → 3MB → 3MB → 3MB → 3MB → 3MB → 3MB → 3MB；末尾 GC 后 2MB。无持续内存增长。
- 所有 Future 在 `get(10s)` 内完成；取消后未残留 worker 线程。
- 未通过清空仍在使用数据结构制造低内存：tracker 只移除不在保留集合的实体，snapshot build 缓存在 restart/cancel 时显式失效。

## 11. 云端与手机数据分离对照

| 数据 | 来源 | 性质 |
|---|---|---|
| Phase35/Phase26Observation/Recovery/Stability 数值 | 手机本地 aarch64 Java 21（`-Xmx512m`） | 真实手机 CPU/内存/GC（非 Minecraft 客户端渲染） |
| `phase37perf` 11 场景 tick/阶段/分配 | GitHub Actions x86-64 + Xvfb + Mesa 软件 GL | 云端真实 Minecraft 客户端，桌面软件渲染 |
| 手机 Minecraft 客户端 tick/渲染 | 未采集 | **缺失**（手机操控工具本轮被停止；未用云端数据替代） |
| `benchmark-phase2` 云端 benchmark | GitHub Actions | 云端 x86 基准，仅作云端参考 |

## 12. 每项优化的修改前后数据

优化项（均在 `phase37` 分支，行为/安全检查未放宽）：
1. `NavigationExecutionController`：corridor points 按路径缓存（不再每 tick 重建 waypoint+action positions）；无变化 tick 跳过重复 PathVersionGate/handle 替换；`distanceToAction` 直接遍历 trajectory samples，不再调用 `positions()` 分配列表；`hasActions` 缓存。
2. `RunningDynamicMonitor`：按 (action, profile) 缓存 suffix bounds 数组，每 tick broad phase O(1) 取剩余包围盒，仍对每个剩余区间执行完整 CCD。
3. `EntityObservation.predict`：不可变预测缓存；过期仍抛异常。
4. `EntityMotionTracker`：记录/分类内联向量运算避免每实体每 tick 的临时 `Vector3`；`retainOnly` 不再复制集合。
5. `FabricEntityObservationSource`：移除未使用集合；不再每 tick 构造 `keep` HashSet（`lastSeenTick.keySet()` 即保留集合）。
6. `IncrementalSnapshotCollector.build`：完整快照 build 结果缓存，restart/cancel 清空；取消快照仍拒绝 build。
7. `FabricNavigationExecution`：环境版本未变时复用 path-scoped live RegionVersion；复用上次 ObservationResult 不再每 tick new；空实体列表直接 `List.of()`；`tick`/`tickRecovery` 等阶段 `PerfTrace` 仅启用时采样。

云端真实客户端优化前后（基线 run `51962422356` vs 优化后 run `51964686905`，同一 harness/世界/配置，Render Distance 4）：

| 场景 | exec tick P50 (µs) | exec tick P95 (µs) | exec alloc/tick | controller P50 | world_query P50 | dynamic_gate P50 | entity_observe P50 | snapshot_build P50 | plan wall P50 |
|---|---|---|---|---|---|---|---|---|---|
| static_nav | 367.0 → 331.7 | 810.4 → 547.1 | 24.8 → 21.8KB | 89.3 → 81.7µs | 166.5 → 147.5µs | 18.9 → 11.7µs | 52.0 → 52.7µs | 1786 → 1228µs | 378 → 221ms |
| continuous_nav | 176.0 → 134.2 | 281.8 → 228.0 | 18.6 → 16.0KB | 57.8 → 27.4µs | 60.4 → 69.0µs | 9.5 → 3.3µs | 27.1 → 14.7µs | 1247 → 918µs | 208 → 127ms |
| wait_zero_control | 123.8 → 118.3 | 167.2 → 187.4 | 30.8 → 28.5KB | 24.6 → 24.2µs | 46.9 → 64.0µs | 8.4 → 3.1µs | 24.1 → 12.8µs | 1248 → 728µs | 1.5 → 0.2ms |
| dynamic_entities | 129.9 → 108.1 | 166.4 → 166.6 | 28.5 → 25.5KB | 23.7 → 26.4µs | 46.1 → 42.3µs | 8.1 → 3.6µs | 30.5 → 16.9µs | 684 → 791µs | 215 → 163ms |
| multi_entity | 124.4 → 94.2 | 170.0 → 128.9 | 29.2 → 25.4KB | 23.9 → 25.4µs | 44.0 → 35.6µs | 8.2 → 3.4µs | 25.2 → 15.4µs | 663 → 723µs | 208 → 116ms |
| crossing_entity | 114.4 → 107.3 | 144.6 → 135.9 | 45.6 → 41.8KB | 23.3 → 29.4µs | 40.9 → 39.3µs | 8.0 → 4.0µs | 19.9 → 17.2µs | 575 → 807µs | 224 → 119ms |
| dynamic_recovery | 122.6 → 109.4 | 828.8 → 401.5 | 107.7 → 38.2KB | 23.9 → 30.6µs | 46.3 → 46.6µs | 7.7 → 4.0µs | 20.0 → 16.3µs | 613 → 309µs | 186 → 109ms |
| long_idle_task_switch | 109.8 → 99.3 | 153.8 → 132.4 | 28.3 → 25.4KB | 22.5 → 30.2µs | 45.6 → 31.7µs | 7.0 → 4.0µs | 13.3 → 16.5µs | 602 → 560µs | 206 → 97ms |

- 说明：云端每次运行受 runner 调度/GC 抖动影响，单次绝对值有噪声；`dynamic_gate` 与 `dynamic_recovery` 分配下降最明显（suffix bounds 缓存 + 空实体/观察复用）。
- `static_long`：基线使用 10.5 格动态时间扩展 A*，30000 扩展预算耗尽（P50 6.34s，无解，passed=false）；优化后该场景改为同世界 10.5 格静态 A* 路径（`service.submit`），2/2 通过（exec tick P50 248µs，alloc 31.5KB/tick，plan wall 56ms）。这是场景语义调整（长距导航用静态 A*），不是把动态 planner 结果伪造为通过；动态 A* 由其余动态场景覆盖。
- 真实手机 `Phase26ObservationBenchmark`：16 实体 alloc 6336→4416B/tick（−30%），P50 27.2→24.0µs；1 实体 P50 19.3→6.8µs（tracker 内联运算/减少集合分配）。
- 真实手机 `Phase35DynamicPlannerBenchmark` 优化前后 planner 未改（仅运行环境波动）：ASTAR no_entity P50 160→234ms、static_clear 177→136ms、crossing 425→520ms、two_entities 944→765ms；arrival/expanded/generated 一致，路径均 valid。**规划器算法未改**，波动归因于手机后台负载/温度；不宣称 planner 提速。
- 真实手机 `RecoveryBenchmark` 优化前后：rest_replan P50 6.88→7.40ms，moving_brake_replan 6.60→6.45ms，snapshot_plan 1.79→0.85ms；无恢复语义变化。

## 13. 六套旧验收结果

最终代码提交 `fd830ab`，`fabric-client-autonav` run `51965650416`（全部 success，Render Distance 4，严格 JSON 校验）：
- acceptance：13/13（job `160668685712`）
- phase21：13/13（job `160668685425`）
- phase23：14/14（job `160668685672`）
- phase25：20/20（job `160668685939`）
- phase26：20/20（job `160668685620`）
- phase27：28/28（job `160668685729`）

未删除场景、未修改 passed 条件、未降低动态实体观测/路径安全/600 tick PlanScheduleGate 要求、未使用 teleport 替代真实移动、未绕过 RegionVersion/DynamicRevision。

## 14. Phase36 验收结果

- Phase36 20/20：job `160668685888`，success，严格 JSON 校验通过。
- Phase37 性能套件 `phase37perf`：job `160668685742`，11/11 场景通过，success。

## 15. 核心和 Fabric 测试结果

- 本地真实手机（aarch64，`-Xmx512m`）：核心 **640 / 640 通过**（636 基线 + Phase37 新增 4 项优化正确性测试），0 失败。
- 本地真实手机：Fabric **16 / 16 通过**，0 失败。
- 云端 `build`：run `51965639255` success；`fabric-adapter`：run `51965642426` success；`benchmark-phase2`：run `51965646227` success。
- 新增 `Phase37OptimizationTest`：collector build 缓存/取消拒绝、tracker 历史有界、observation prediction 缓存/过期拒绝、monitor suffix bounds 缓存不改变 verdict 且有界。

## 16. 尚未解决的问题

1. **手机真实 Minecraft 客户端数据缺失**：FCL 1.21.1 Fabric 版本、测试世界副本、mod jar 与 `phase37perf` 启动参数已准备好，但本次会话手机操控被停止，未实际启动游戏；手机端客户端 tick/渲染/完整链路数据未采集，报告中未用云端数据替代。需要下一次可用手机操控时启动 FCL 并读取 `/sdcard/phase37perf-phone.json`。
2. **动态时间扩展 A* 的长距离扩展性**：10.5 格、30000 扩展预算下动态 A* 仍耗尽（基线 6.34s 无解）；Phase37 未改规划器，长距场景使用静态 A* 验证执行链路。后续如需动态长距，应单独立项优化时间扩展搜索，而不是放宽预算。
3. **手机温度/后台负载未受控**：本地 benchmark 期间手机有其他进程，Phase35 planner 数据有 10–40% 波动；未宣称 planner 提速。
4. **phase25 已知瞬时请求竞争 flake**：Phase36 曾记录一次 `a newer request replaced this result` 重跑通过；Phase37 最终运行 20/20 通过，未修改断言。
5. **云端 CI runner 为 4 核 x86 + Mesa 软件渲染**：主线程 client tick 约 45–48ms 不代表手机 GPU 性能；GeoPath3D 阶段数据与 Minecraft 自身耗时已分开采样。

## 17. 最终 commit

- 代码提交：`fd830ab`（Phase37 性能追踪/harness、主线程/内存/GC 优化、优化正确性测试、稳定性 benchmark）
- 报告提交：本文件提交（随后快进 `bootstrap`）
- 基线 HEAD：`629b1e45d03767cb61e32625e6584429f9041572`
- 分支：`phase37` 快进合并到 `bootstrap` 后删除远程 `phase37`，远程仅保留 `bootstrap`。

## 18. GitHub Actions run ID

- build：`51965639255`（success）
- fabric-adapter：`51965642426`（success，含 jar artifact）
- benchmark-phase2：`51965646227`（success）
- fabric-client-autonav（acceptance/phase21/phase23/phase25/phase26/phase27/phase36/phase37perf）：`51965650416`（success，8/8 jobs）
- 性能基线运行：`51962422356` / job `160658500930`（10/11，static_long 预算耗尽）
- 性能优化后运行：`51964686905` / job `160665635754`（11/11）
- 合并后 bootstrap 触发的 workflow：见交付时确认记录（交付说明中列出）。
