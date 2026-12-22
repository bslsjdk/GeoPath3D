# GeoPath3D 第十七阶段报告：安全空间覆盖、快照缓存与搜索性能优化

日期：2026-12-22。基线 `f90422d`（执行前核对：仓库 bslsjdk/GeoPath3D，默认分支 bootstrap，远端仅 bootstrap，无开放 PR，
Actions 全 success，HEAD=远端，工作区干净）。工作分支 `phase17`，完成后快进合并回 bootstrap。

原则：性能优化不降低安全性；缓存不牺牲正确性；没有实测的数据不写成性能结论；未在运行中 Fabric 客户端跑过的，
一律标为官方 API 夹具，不冒充游戏内集成测试。

## 1. 先看结论

| 问题 | 结论 |
|---|---|
| 未加载区块还会被当成空气吗？ | 不会。显式 `ChunkCoverage` 记录每个区块 LOADED/UNLOADED/UPDATING；未知区块在规划时加实心阻挡块；路径级扫掠覆盖检查二次确认。 |
| 玩家碰撞箱可能穿过未知区域吗？ | 不会。每条路径段按真实 0.6×1.8 碰撞箱扫掠，扫掠体积必须完全落在已扫描且已加载区域；`usable()` 要求几何有效与覆盖完整同时成立。 |
| 同一快照还会反复构建支撑面吗？ | 不会。支撑面列表与空间索引在不可变 `EnvironmentSnapshot` 上构建一次；统计显示每个场景 `supportBuilds=1`。 |
| 改一个区块还会重扫全部区块吗？ | 不会。按区块版本失效；单区块改动只重扫该区块（测试直接断言扫描计数=1）。无可靠版本的数据源保守回退全区重扫。 |
| 扩大高度扫描范围会漏旧缓存吗？ | 不会。缓存记录每个区块的扫描 Y 范围，扩大范围会补扫新增区间并合并；缩小范围时快照按请求过滤，覆盖记录实际扫描范围。 |
| 墙绕行提升有真实 ARM64 实测吗？ | 有。12031 ms → 579 ms（P50，约 20.8 倍），同设备同场景同网格同预算。 |
| 24 个 MC API 测试进 CI 了吗？ | 进了。新增 `mc-adapter` workflow：拉取官方 1.21.1 server、固定 SHA 校验、tiny-remapper 重映射、跑真实 API 测试。之前 Phase 16 的三个 workflow 没有跑它们，现已修正。 |

## 2. P0 未知空间覆盖模型

### 2.1 `ChunkCoverage`（新增）
- 记录请求区域四至、实际扫描 Y 范围（含空区间）、每个区块的 `LOADED/UNLOADED/UPDATING` 状态、
  已加载/未知列数、未知区块列表。
- `stateAt(x,z)` 区分 LOADED / UNLOADED / UPDATING / OUTSIDE_REQUEST。
- `covers(AABB)`：整个体积必须落在请求区域、扫描 Y 范围、且覆盖的区块全部 LOADED；未知区块返回 false。
- `coversSwept(from, to)`：对移动体取两框并集后判断。

### 2.2 路径级覆盖检查
`MinecraftNavigationLoop.plan()` 在独立 `PathValidator` 之后做 `checkCoverage`：
按玩家真实碰撞体 `profile.collisionShape()` 对每条路径段算起点/终点世界 AABB，取扫掠并集，
要求 `coverage.coversSwept` 为真。几何无碰撞（`geometricValid`）、空间覆盖完整（`coverageComplete`）、
最终可安全使用（`usable()`）三个概念分开保存，不合并成一个布尔值。
`fullyLoaded()` 只是区域整体状态信息，不替代路径级检查。

### 2.3 未知区块作为规划阻挡
快照本身只包含已知形状；若不加处理，未知区块会被规划器当成空地。`withUnknownBlockers` 为每个
UNLOADED/UPDATING 区块列（与请求区域求交）加一个覆盖扫描 Y 范围的实心阻挡盒。这样：
- 直线穿未知区不可能；存在已加载绕行路线时可以绕行；不存在时明确失败（NO_PATH/GOAL_BLOCKED）。
- 覆盖检查仍独立执行，不依赖阻挡块。

### 2.4 失败测试（`Phase17CoverageTest`，8 个全过）
- 已加载 A、C 中间 B 未加载 → 拒绝穿 B。
- 存在已加载绕行走廊 → 绕行成功且可用。
- 狭长未知通道 → 拒绝。
- 扫描 Y 范围不足 → 玩家盒超出范围不覆盖。
- 路径生成后中途区块卸载 → 重验证 `coverageComplete=false`、`safe=false`。
- 玩家中心在已加载列但盒边缘进入未知 → 不覆盖。
- 起点/目标区块已加载但不在请求快照范围内 → 不可用。
- 三态覆盖区分。

## 3. P1 快照缓存正确性

`MinecraftWorldSnapshotProvider`（重写）：
- **高度范围**：每个区块缓存记录 `minY/maxY`。扩大请求范围时补扫新增区间并合并（内容未变时保留旧条目）；
  缩小范围时只过滤快照，`ChunkCoverage` 记录实际扫描范围。
- **按区块版本失效**：`WorldStateSource` 新增 `chunkVersion(x,z)` 与 `reliableChunkVersions()`。
  可靠时只重扫版本变化/脏/状态变化/范围不足的区块；不可靠时回退到全局版本变化重扫全部缓存区块（保守，不保留过期缓存）。
- **全局版本与快照 revision 分离**：`environmentVersion()` 仅用于不可靠回退；快照 revision 由完整内容哈希决定。
- **完整内容哈希**：请求四至、扫描 Y 范围、已加载/未知列数、每个区块状态、每个 CollisionObject 的
  BoxShape 全 6 边界；CompoundShape 递归全部子盒；未知形状用本地边界。不再只依赖部分字段。
- 统计：`chunkScanCount/chunkRebuildCount/buildCount`，`resetCounters()`。

测试 `Phase17CacheTest`（5 个全过）：高度范围扩展/缩小、单区块变化只重扫 1 个区块（断言扫描计数=1）、
三态转换、不可靠版本回退全区重扫（断言 2）、内容哈希区分同外包不同子几何。

### 3.1 夹具修正
`RealMinecraftWorldFixture` 的 `chunkVersion` 只对连接类方块（栅栏/墙/楼梯/门/活板门）或区块边界方块
提升 3×3 邻域版本；普通石头在区块中部只提升本区块版本。6 个面邻居的形状缓存也会失效。

## 4. P1 SupportModel 索引优化

- `EnvironmentSnapshot` 新增快照级懒加载缓存：`supportSurfaces(...)`、`supportIndex(...)`（不可变快照上只构建一次）。
- 新增 `SupportSurfaceIndex`：4.0 单元空间桶，查询返回与区域相交的保守超集；超过 64 格的表面进入 large 集合单独判断。
- `SupportModel`：默认 provider 只在快照上构建一次表面列表/索引；每次 `isSupported` 只查局部候选。
  保留 `isSupportedReference()`（原全量扫描、每次重建）仅用于差分。
- 非 BoxShape/CompoundShape 不再伪造支撑面：默认推导只对可证明有水平顶面的 Box 及其复合展开；
  Sphere 等返回 0 个默认支撑面，需要显式 `SurfaceProvider`。
- 统计：`surfaceListBuilds / supportQueries / candidatesExamined / indexQueries`。

测试 `Phase17SupportIndexTest`（5 个全过）：每快照只构建 1 次（100 次查询仍=1）、Sphere 不产生虚构支撑、
显式 provider 仍支持斜面、确定性形状差分 0 不一致、随机 200 场景×20 查询差分 0 不一致。

实测统计（phase17 results.csv）：每个场景 `supportBuilds=1`；wall_detour 19073 次支撑查询共检查 306137 候选（约 16/次），
不再每次遍历全部表面。

## 5. P1 墙绕行性能优化（同设备同场景同网格同预算）

基准目录 `reports/benchmark/phase17/`，环境 `environment.txt`。场景、网格 0.5、玩家 0.6×1.8、预算与 Phase 16 相同。

| 场景 | Phase 16 P50 | Phase 17 P50 | 变化 |
|---|---|---|---|
| flat_open | 82.350 ms | 9.572 ms | 8.6× |
| wall_detour | 12031.240 ms | 579.180 ms | 20.8× |
| stairs_slabs | 722.367 ms | 50.740 ms | 14.2× |
| fence_line | 980.350 ms | 47.957 ms | 20.4× |

P95/P99：flat 28.7/37.9 ms，wall 631.9/634.0 ms，stairs 67.6/69.7 ms，fence 65.5/75.9 ms。
全部 `usable=15/15`，路径仍通过独立验证与覆盖检查。目标 wall P50 ≤2400 ms 已达到（579 ms）。

搜索统计（wall_detour）：expanded=513，discovered=605，edges=11440，collisionChecks=62265，losChecks=513，
frontierPeak=140。主要收益来自消除重复支撑面构建与全量线性扫描（SupportModel 索引），其余算法/网格/启发式未改，
启发式仍为可采纳欧氏距离（未改）。没有通过缩小场景、放宽约束或扩大预算取得。

**未做/仍可优化**：没有新增更有效的邻居生成/分层搜索/Theta*；没有用更粗网格；未测峰值内存；
未在运行中的 Fabric 客户端测主线程阻塞与渲染距离 4 游戏内性能。

## 6. P1 真实 Minecraft 夹具修正

`RealMinecraftWorldFixture`：
- 新增 `MultiBlockLevel`（多方块 `BlockGetter`），邻居查询返回真实 `BlockState`，不再默认空气；`FluidState` 取真实状态。
- bootstrap 时绑定最小官方方块标签（FENCES/WOODEN_FENCES/WALLS/STAIRS/WOODEN_STAIRS），否则裸 Bootstrap 下
  栅栏/墙连接判定失效。
- `set()` 触发真实 `BlockState.updateShape` 与 `Block.updateFromNeighbourShapes`，连接方块获得真实邻接状态；
  门/活板门保留显式状态。
- 仍是官方 API 夹具，不是运行中的 Fabric 客户端。

测试 `Phase17NeighborShapeTest`（6 个全过）：相连栅栏臂、墙按方向延伸、楼梯内角 3 盒、门开关、活板门开关、
方块替换改变形状。

## 7. P1 CI 覆盖

- `build.yml` push 分支加入 `bootstrap`。
- 新增 `mc-adapter.yml`：在 `bootstrap` push 自动运行，拉取官方 1.21.1 server（SHA-1 固定）、官方 mappings（SHA-1 固定）、
  tiny-remapper 0.10.4 fat jar（SHA-256 固定）、97 个官方库，重映射后 `./gradlew -p mc-adapter test`。
- `mc-adapter/build.gradle` 测试要求 `mcJar` 存在，缺失时直接失败（不再静默跳过）。
- 不提交受许可限制的 MC jar。1.21.1 只是现有 API 测试基准，不代表已确认最终 Fabric 运行目标版本。

## 8. 测试结果

- 核心测试：234/234（Phase 1–16 全保留 + 新增 5 个 SupportModel 索引/差分测试）。
- MC 适配层测试：43/43（本地真实 1.21.1 API，含新增 8 覆盖 + 5 缓存 + 6 邻接）。
- 原有 Phase 15/16 测试全部保留，未删断言。

## 9. 未完成 / 已知限制

- 未在运行中的 Fabric 客户端执行；渲染距离 4 游戏内性能与主线程阻塞未测。
- 未做更激进的搜索算法优化（邻居生成/分层/Theta*）；墙绕行 579 ms 是当前实测值。
- 未测峰值内存。
- MC 版本未由仓库锁定，1.21.1 是 API 测试基准。
- 跳跃/游泳/飞行/模组斜面未实现（沿用 Phase 16 限制）。

## 10. 交付

- 里程碑 commit：`438aa3b`（覆盖+缓存）、`cfa6182`（缓存测试）、`cdbfc73`（支撑索引）、
  `d6f2fdb`（基准）、`6ed0864`（CI）、`57a3a47`（夹具+邻接测试）；最终 HEAD 见汇报。

## 11. 最终 CI（最终 HEAD 98688d0）

| workflow | run id | 结果 |
|---|---|---|
| build | 51001637561 | success |
| benchmark | 51001637323 | success |
| benchmark-phase2 | 51001637592 | success |
| mc-adapter | 51001637696 | success |

mc-adapter 日志实测：`MC API tests: total=43 failures=0 errors=0 skipped=0`（云端真实执行）。
首个 mc-adapter run 51000837758 失败，原因是 `-p mc-adapter` 缺少独立 `settings.gradle`；
已补 `mc-adapter/settings.gradle` 修复，随后 51001321794 / 51001637696 均成功。
