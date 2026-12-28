# 阶段 8 · 引擎侧性能基线（2026-12-27）

版本 0.3.8（commit `eb4cd61`），纯 Java 引擎基准，不涉及 Minecraft 客户端；真实客户端合计内存
目标由 mc-ai 侧联调数据补充。基准源码：`src/benchmark/java/io/geopath3d/benchmark/Stage8BaselineBenchmark.java`，
Gradle 任务 `benchmarkStage8`，CI workflow `benchmark-stage8.yml`。

## 1. 云端基准环境与运行

- 运行：GitHub Actions run `52121435483`（workflow `benchmark-stage8`，commit `eb4cd61`，success）。
- 环境：Linux x86_64，4 核，AMD EPYC 9V45，OpenJDK 21.0.13.1，`-Xmx1g -XX:+UseG1GC`。
- 参数：`reps=5 rounds=12 slice=512`；采集区域 33×3×33 块（9 个区块列，y=63..65），合成平地世界
  （`WorldStateSource` 带版本与变更记录）。
- 报告 artifact：`geopath3d-benchmark-stage8/stage8-baseline.txt` 与 `environment.txt`。

## 2. 基线数字（云端桌面 x86）

| 场景 | 次数 | P50 | P95 | 最大 | 平均 | 线程分配总量 | 每次分配 |
|---|---|---|---|---|---|---|---|
| 快照采集+构建（分片 512 块/tick，7 片） | 5 | 6.19 ms | 7.12 ms | 7.18 ms | 5.62 ms | 8.95 MB | 1.79 MB |
| 静态规划 `planOutput`（A*，8 格目标） | 5 | 1.33 ms | 1.95 ms | 2.10 ms | 1.32 ms | 0.85 MB | 0.17 MB |
| 动态规划（CompactTemporal，空障碍） | 5 | 112.4 ms | 334.4 ms | 389.6 ms | 158.3 ms | 928.2 MB | 185.6 MB |
| 动态规划（CompactTemporal，1 个静止障碍） | 5 | 484.5 ms | 720.8 ms | 772.6 ms | 516.6 ms | 6621.2 MB | 1324.2 MB |
| 执行控制 tick（带 RegionVersion/ChangeRange 门禁） | 20 | 0.007 ms | 0.057 ms | 0.459 ms | 0.032 ms | 0.13 MB | 6.5 KB |
| 长稳轮次（采集+静态+动态规划+一次世界变更） | 12 | 77.3 ms | 100.3 ms | 102.8 ms | 81.3 ms | 2561.4 MB | 213.4 MB |

长稳循环（12 轮，每轮含 1 次采集、1 次静态规划、1 次动态规划、1 次世界变更）：
- 强制 GC 后 retained heap 稳定在 **10.8–11.2 MB**（每 2 轮采样），无泄漏迹象；
- GC 共 41 次、累计 127 ms（G1，约 3 ms/次）；线程数稳定 6；
- 总分配 2561 MB / 12 轮 ≈ 213 MB/轮，与动态规划单次分配量一致。

## 3. 发现与阶段 8 优化方向

1. **动态规划分配是绝对大头**：空障碍单次 ~186 MB，1 个障碍 ~1.32 GB（5 次采样），是 GC 压力的
   主要来源。来源是每步 24 个候选 × 动作生成（`JumpDynamics.step` 每 tick 新建 `StepResult`/
   `Vector3`/`Sample`）+ 每个候选的动态 CCD sweep 分配。阶段 8 优化重点：动作生成/验证的临时对象
   复用（逐 tick 可变状态、样本复用），目标是把单次动态规划分配降到 ~10 MB 量级。
2. **动态规划耗时**：空障碍 P50 112 ms / 1 障碍 P50 485 ms（8 格路径、12000 扩展上限）。真实客户端
   在后台线程规划，可接受但 1 障碍时已接近 0.5 s；优化分配的同时可减少每边 CCD 的重复分配。
3. **静态链路很快**：采集 6 ms/7 片、静态规划 1.3 ms、controller tick 7 µs——单次主线程开销可忽略。
4. **长稳无泄漏**：retained heap ~11 MB 稳定，线程数不变；后续需要的是更长轮次（如 200 轮）在真实
   客户端与 mc-ai 一起测合计内存（目标 ~1 GB）。

## 4. 复现

```bash
./gradlew benchmarkStage8 --no-daemon          # 默认 reps=5 rounds=12 slice=512
# 或本地：javac -Xmx512m -d /tmp/main @main-sources
#        javac -Xmx512m -cp /tmp/main -d /tmp/bench src/benchmark/.../Stage8BaselineBenchmark.java
#        java -Xmx512m -cp /tmp/main:/tmp/bench io.geopath3d.benchmark.Stage8BaselineBenchmark out
```

## 5. 优化进展（2026-12-27）

- **Step 1（`b215a6d`）**：`ActionGenerator` 增加按位置缓存的支撑查询（start/target support 是
  不可变快照+profile 的纯函数，同一位置被相邻状态反复查询）；本地小规模基准实测动态规划分配
  下降约 1–6%（`-Xmx512m` 下噪声较大），693/693 测试通过，语义不变。
- **下一步（真正的大头）**：动态规划分配主要来自动作生成/验证的逐 tick 临时对象
  （`JumpDynamics.step` 每 tick 新建 `State`/`StepResult`/多个 `Vector3`/`AABB`/列表，
  20 处调用方）；需要零分配 scratch 改造（复用可变缓冲 + Sample 构造时拷贝值），目标把单次
  动态规划分配从 ~186 MB（空障碍）降到 ~10 MB 量级，改造后重跑同一基准对比。

### 优化对比（云端 `benchmark-stage8`，`-Xmx1g -XX:+UseG1GC`，reps=5 rounds=12）

| 指标 | 基线 `eb4cd61` / run `52121435483`（EPYC 9V45） | step1+2 `28e9d64` / run `52123790019`（EPYC 9V74） | 变化 |
|---|---|---|---|
| 快照采集 P50 | 6.19 ms | 11.07 ms | 不可比（CPU 不同） |
| 静态规划 P50 | 1.33 ms | 1.55 ms | 不可比 |
| 动态规划空障碍 P50 / 分配 | 112.4 ms / 928.2 MB | 177.5 ms / 903.6 MB | 分配 -2.6% |
| 动态规划 1 障碍 P50 / 分配 | 484.5 ms / 6621.2 MB | 654.8 ms / 6498.3 MB | 分配 -1.9% |
| controller tick P50 | 0.007 ms | 0.010 ms | 不可比 |
| 长稳 12 轮分配 | 2561.4 MB | 2474.6 MB | -3.4% |
| retained heap | 10.8–11.2 MB | 10.9–11.3 MB | 不变（无泄漏） |

结论：step1（`ActionGenerator` 支撑查询缓存）+ step2（`JumpDynamics` 内联输入速度与自动上台阶列表复用、
`SnapshotMotionQuery` 单条目缓存、`ActionTrajectoryVerifier` 列表复用）只把动态规划分配降了约 2–3%，
远未达到 10 MB 量级的目标；耗时两轮 runner CPU 型号不同（9V45 vs 9V74），不可直接比较。
数值语义不变（693/693 测试通过）。真正要降一个数量级，需要更彻底的零分配改造（可变盒/状态缓冲、
Sample 缓冲、避免每 tick 的 `Surface`/`Vector3`/`AABB` 分配），留待下一轮。

## 6. 零分配改造方案（下一轮，设计已定）

动态规划分配的大头按来源拆（8 格空障碍约 186 MB / 次）：

1. `JumpDynamics.step` 每 tick 的临时对象：`box = localBox.translate(pos)`、`box.stretch(...)`、
   `resolve` 内的 AABB/Vector3/`stepColliders`/`stepHeights`/`Double` 装箱、`State`/`StepResult`/
   速度与位移 `Vector3`、`SnapshotMotionQuery` 的 `Surface`（已加单条目缓存）。
2. `collectColliders`：每次调用创建捕获 lambda（`forEach(query, id -> ...)`）并对每个相交碰撞体
   通过 `appendBoxes` 分配一个世界 AABB（translation-only 变换也会 `translate` 新建）。
3. 输出本身：每个成功候选动作构造 `Sample`（位置/速度 `Vector3` + `Control`）约 20 个/tick，
   且 `ActionTrajectoryVerifier` 会重放一遍轨迹。**这部分是必须保留的输出**，不能算进"可省"。

改造方案：
- `resolve`/`resolveAxes`/`clipAxis` 增加 double 盒（6 double）与 double[3] 输出重载，`step` 内部走
  无分配版本；旧 public `resolve(...)` 保留（测试比较 fast/ref 用）。数值运算顺序与现有实现逐行一致。
- `collectColliders` 改为不捕获的迭代（SpatialIndex 暴露可复用 id 缓冲/LongConsumer 对象）+
  translation-only 世界 AABB 按碰撞对象缓存（快照不可变，缓存按 snapshot revision 失效）。
- `ActionGenerator`/`ActionTrajectoryVerifier` 的逐步模拟用 double 缓冲记录状态，成功时再构造
  `Sample`/`State`；`StepResult` 的 requested/adjusted 只在调试/测试用（外部无调用方），可改为不填充。
- `Surface` 保留单条目位置缓存；`Sample` 的 Vector3 必须值拷贝。

现实目标：把**临时对象**降到接近零，分配只剩输出轨迹（每成功动作约 20 个 `Sample`）。按 8 格路径
约 3.8k 状态、每状态 ~12 个成功候选估算，动态规划分配可望从 ~186 MB 降到 ~60–100 MB（-50~70%）；
降到 10 MB 量级不现实，除非改变"为每个候选生成完整轨迹"的算法。改造后需 693 测试全过、同一
`benchmarkStage8` 基准对比，并尽量在同一 CPU 型号的 runner 上比较耗时。

## 7. 零分配改造进展（2026-12-27）

- **Step 3a（`2d687d5`）**：`JumpDynamics` 增加 double 盒版本的 `resolveFast`/`resolveAxesFast`/
  `clipAxisFast` 与每线程 scratch 缓冲，`step` 改用它；旧 public `resolve(...)` 原样保留作对拍参考。
  新增 `ResolveFastEquivalenceTest`：5000 组随机输入下 `adjusted` 三个分量逐位相等、`steppedUp`
  一致。694/694 测试通过。
- 本地小规模基准实测：动态规划分配**没有明显下降**（仍 ~180–200 MB/次 空障碍）。原因：axis
  resolution 只是每 tick 分配的一部分，剩余的大头是每次 `step` 的 query `AABB.of(...)`、
  `State` + velocity `Vector3`、`afterMove`、`requested`/`adjusted`（`StepResult` 字段）以及
  `SnapshotMotionQuery` 的 `Surface`。
- **下一步（step 3b）**：把 `step` 改成写入每线程可变缓冲（`double[]` 状态/速度/位移），只在
  `ActionGenerator`/`ActionTrajectoryVerifier` 需要时构造 `State`/`StepResult`/`Sample`；`collectColliders`
  的 query 改用 double 六元组（避免 `AABB.of`）；`Surface` 用缓存。做完再跑同一 `benchmarkStage8`
  基准对比（注明 CPU 型号）。

### Step 3b（2026-12-27）：零分配 step / 验证器 / 规划器热路径

改动（未发新版本，0.3.8 的 API/协议/门禁/语义不变；仅新增向后兼容的 default/重载方法）：

1. **`JumpDynamics`**：新增 `FastStep`（每线程可变结果缓冲）与 `ColliderBuffer`（扁平 double
   碰撞盒缓冲，6 double/盒）。`stepFast(...)` 以原始类型进出、零分配；public `step(...)` 改为
   委托同一核心 `stepCore` 并在边界构造 `State`/`StepResult`。旧实现冻结为包内
   `stepReference(...)` 仅供对拍测试。`resolveFast`/`resolveAxesFast`/`clipAxisFast`/
   `collectStepHeightsFast` 全部改操作扁平 double 碰撞盒；自动上台阶候选列表/高度表用每线程
   缓冲（无 `AABB`/`Double` 装箱）。
2. **`collectCollidersFast`**：`SpatialIndex` 增加 default `forEachBox(double×6, LongConsumer)`
   （`UniformGridSpatialIndex`/`BruteForceSpatialIndex` 覆盖），查询不再构造 `AABB`；消费者是
   每线程 `BoxCollector` 对象（无捕获 lambda）；网格单元改用原始 long 键开放寻址表 + 数组值
   （无 `CellKey`/`Long` 装箱、无 `HashSet` 迭代器分配）；世界盒直接写 double（translation-only
   变换与旧 `AABB.translate` 运算一致，旋转/非盒仍 UNSUPPORTED）。
3. **`EnvironmentMotionQuery`**：新增 `atFeet(double,double,double)` /
   `velocityMultiplierAt(double,double,double)` default 重载；`SnapshotMotionQuery` 覆盖为
   1024 槽直接映射块坐标缓存（`Surface` 只在块坐标首次出现时创建），`constant(p)` 直接返回
   同一 `Surface`。
4. **`ActionGenerator`**：`walk`/`jump` 用 `stepFast` + 每生成器 `double[]` 轨迹缓冲记录
   `(px,py,pz,vx,vy,vz,forward,sideways,jumping,onGround)`，只在候选成功进入 `finish` 时物化
   `Sample`/`Control`（被拒候选不再分配任何 Sample）；`computeTargetSupport` 的 5×5×3 到达网格
   探测改原始坐标（无逐点 `Vector3`/数组）。
5. **`ActionTrajectoryVerifier`**：回放改用 `stepFast`；整动作宽相位碰撞盒用 `ColliderBuffer`
   扁平 double；逐样本身体重叠判定、逐 tick 位移 sweep 改用 `ContinuousCollisionDetector.
   sweepAabbFast(...)`（与 `sweepAabb` 同一套 slab/穿透区间/初始接触分类数学，返回
   NO_HIT/HIT_NOT_COLLISION/COLLIDES/UNSUPPORTED 代码 + tContact，零分配）。
6. **`SupportModel`/`SupportSurfaceIndex`**：`isSupported` 的 BoxShape 足迹直接用本地盒
   （不构造 `AABB`），索引查询改 `anyMatch(double×6, Predicate)` + 原始 long 键单元表；用每线程
   `SupportProbe` 替代捕获 lambda；新增 public `isSupported(profile, double x, double y, double z)`
   重载。
7. **`CompactTemporalActionPlanner`**：`validateDynamic` 在无动态障碍时跳过整条轨迹宽相位
   （窗口判定语义不变）；轨迹宽相位/障碍相交判定用 double 与 `DynamicObstacle.boundsOverBox`
   （`ConstantVelocityObstacle` 覆盖为无分配实现，保留与 `boundsOver` 相同的非法时间/非有限
   误差抛错语义）；WAIT 改为每位置一次 `WaitAction.validTicks`（同样的最长等待模拟+验证）+
   仅在等待边真正进入 open 集时 `WaitAction.buildPrefix` 物化该时长动作（旧 `buildPrefixes`
   每位置物化 0..maxWaitTicks 全部前缀，O(maxWaitTicks²) 个 Sample）。

**正确性证据**：

- 测试 697/697 通过（694 + 新增 `StepFastEquivalenceTest`（2 项，2400 组随机 step 输入与
  `stepReference` 逐位对拍：位置/速度/requested/adjusted/标志/原因）+
  `ActionGeneratorEquivalenceTest`（1 项：63 个接受动作、>500 tick 用 `stepReference` 重放
  逐位对拍，覆盖 WALK/JUMP/STEP_UP/FALL 与 167 个被拒候选））。
- **新旧版本逐位对拍**：用 `dec2bf8`（step 3a）编译旧构建、与本次新构建在同一场景集上导出
  动作/TimedPath 文本（动作类型/ticks/cost/start/end/初始与终端速度/params/每个 Sample 的
  位置·速度·onGround·control 的 double 位模式；63 个接受动作 + 167 个拒绝 + 空障碍动态规划
  TimedPath + 移动障碍预算耗尽规划），两版输出 1317 行完全一致（`diff` 无差异）。

**本地基准（同一台 aarch64 手机，`-Xmx512m`，reps=5，`Stage8BaselineBenchmark`）**：

| 指标 | 旧 `dec2bf8` | step 3b | 变化 |
|---|---|---|---|
| 动态规划空障碍 分配 | 851.5 MB / 5 次（170.3 MB/次） | 98.1 MB / 5 次（19.6 MB/次） | **-88.5%** |
| 动态规划 1 障碍 分配 | 6403.8 MB / 5 次（1280.8 MB/次） | 557.3 MB / 5 次（111.5 MB/次） | **-91.3%** |
| 静态规划 分配 | 0.85 MB / 5 次 | 0.79 MB / 5 次 | -7% |
| 快照采集 分配 | 8.95 MB / 5 次 | 8.41 MB / 5 次 | -6% |
| 动态规划空障碍 P50 | 565.4 ms | 473.4 ms | 约 -16%（同机可比，噪声大） |
| 动态规划 1 障碍 P50 | 3191.5 ms | 1779.9 ms | 约 -44%（同机可比，噪声大） |
| retained heap（长稳） | 10.5–11.2 MB | 10.5–10.8 MB，6 轮稳定 | 无泄漏 |

剩余分配主要是**输出本身**（每个接受动作的 `Sample`/`Vector3`/`Control`/`Action`/params 与
规划器节点/Key/Map 条目），临时对象已基本归零（微探针：`stepFast` 0.0 B/tick、
`collectCollidersFast` 0.0 B/次、`SupportModel.isSupported` 48 B/次来自快照支撑索引 supplier
lambda）。云端 `benchmark-stage8` 结果见 §8。

## 8. 云端基准对比（step 3b，`-Xmx1g -XX:+UseG1GC`，reps=5 rounds=12）

run `52131629641`，commit `46211be`，runner CPU：`INTEL(R) XEON(R) PLATINUM 8573C`（4 核），
JDK 21.0.13.1；artifact `geopath3d-benchmark-stage8`（`environment.txt` +
`stage8-baseline.txt`）。同 commit 的 `build`/`benchmark`/`benchmark-phase2` 工作流均 success。

| 指标（reps=5 合计） | 基线 `eb4cd61` / run `52121435483`（EPYC 9V45） | step1+2 `28e9d64` / run `52123790019`（EPYC 9V74） | step 3b `46211be` / run `52131629641`（XEON 8573C） | 分配变化（vs 基线） |
|---|---|---|---|---|
| 快照采集 P50 / 分配 | 6.19 ms / — | 11.07 ms / — | 6.490 ms / 8.41 MB | — |
| 静态规划 P50 / 分配 | 1.33 ms / 0.17 MB | 1.55 ms / — | 1.658 ms / 0.79 MB | 每 op 0.158 MB，与基线同量级 |
| 动态规划空障碍 P50 / 分配 | 112.4 ms / 928.2 MB | 177.5 ms / 903.6 MB | 131.131 ms / **97.88 MB** | **-89.5%**（-89.2% vs step1+2） |
| 动态规划 1 障碍 P50 / 分配 | 484.5 ms / 6621.2 MB | 654.8 ms / 6498.3 MB | 434.932 ms / **557.61 MB** | **-91.6%**（-91.4% vs step1+2） |
| controller tick P50 / 分配 | 0.007 ms / 6.5 KB | 0.010 ms / — | 0.014 ms / 0.13 MB | — |
| 长稳 12 轮 分配 | 2561.4 MB | 2474.6 MB | **246.18 MB** | **-90.4%** |
| retained heap | 10.8–11.2 MB | 10.9–11.3 MB | 10.6 MB（12 轮稳定，线程 6，GC 22 次 136 ms） | 无泄漏 |

说明：
- 分配按 `reps=5` 合计报告（`alloc=` 列）；折合每次：空障碍 19.58 MB/次（基线 185.6 MB/次）、
  1 障碍 111.5 MB/次（基线 1324.2 MB/次），与本地手机基准的 19.6 / 111.5 MB/次一致。
- 耗时不可跨 run 比较（三次 runner 的 CPU 型号不同：EPYC 9V45 → EPYC 9V74 → XEON 8573C）；
  同机本地对比见 §7（空障碍 P50 565→473 ms，1 障碍 3191→1780 ms）。
- 剩余分配主要是输出与搜索状态本身：每个接受动作的 `Sample`/`Vector3`/`Control`/`Action`/
  `params`，规划器的 `Node`/`Key`/`HashMap` 条目/`Vector3` 候选，以及 checker 的
  `EdgeKey`/`MoveCheck`/失败原因字符串；临时对象已基本归零。
- 协议 1.0 / 门禁 / 语义不变（仅新增向后兼容的 default/重载方法）。为让 mc-ai 侧能用含 step 3b
  的 jar 跑 `geopath-*` 探针回归，已发 **v0.3.9**（tag `v0.3.9`，commit `e7f1864`，release run
  `52132540974` success）：`geopath3d-0.3.9.jar` SHA-256
  `6a878cd279b4af03e8abbceeb933422c955b21b123d84c16c723e2f17bbed8bd`（781632 字节，391 classes，
  manifest `Implementation-Version: 0.3.9`、`GeoPath3D-Protocol-Version: 1.0`）；sources SHA-256
  `c951e43facf818f27f8c17e5764a6aa029bb115cd11678e969476d036968cc59`；`SHA256SUMS` 用
  `sha256sum -c` 验证通过。mc-ai 确认探针回归前 0.3.8 pin 继续不动。

## 9. 200 轮长稳验证（2026-12-27）

`benchmark-stage8` 工作流加了 `workflow_dispatch` 输入 `reps`/`rounds`（默认仍 5/12，提交
`c9a6c1d`），云端 dispatch 跑 `reps=5 rounds=200`：run `52135790316`，commit `c9a6c1d`，
CPU `AMD EPYC 9V74`（4 核），`-Xmx1g -XX:+UseG1GC`，artifact
`geopath3d-benchmark-stage8`（id `17986408850`）。

- 长稳 200 轮（每轮：快照采集+构建、静态 A*、动态规划空障碍、一次世界变更）：P50 **49.613 ms**，
  P95 59.488 ms，max 67.764 ms，mean 51.055 ms；合计分配 **4077.97 MB**（20.39 MB/轮）。
- retained heap（每 33 轮强制 GC 后采样）：11.0 → 10.7 → 10.7 → 10.7 → 10.7 → 10.7 MB，
  200 轮无增长；线程数始终 6；GC 66 次共 245 ms（G1 约 3.7 ms/次，与轮次线性，无堆积）。
- 同 run 其他项（EPYC 9V74）：快照采集 6.763 ms / 8.41 MB（5 次）；静态规划 1.242 ms /
  0.79 MB；动态规划空障碍 82.684 ms / 97.85 MB；1 障碍 384.291 ms / 554.68 MB；
  controller tick 0.007 ms / 0.13 MB（20 次）。
- 结论：引擎侧在 200 轮长跑下内存/线程/GC 稳定，无泄漏；剩余待办只有 mc-ai 客户端侧真实长跑
  内存数据，用于对照 mc-ai + MC + 引擎合计 ~1 GB 预算。

## 10. 联合结论：真实客户端长跑 + ~1 GB 预算（2026-12-28）

mc-ai 侧用真实原版 1.21.1 客户端（Xvfb + Mesa LLVMpipe 软渲染、`--memory 512`、GeoPath3D
0.3.9 agent）+ 专用超平面服务器跑了 20 分钟高强度探针长跑（`tools/run_client_memory_longrun.sh`、
CI job `client-memory-longrun`，run `52142808890`，commit `834b90b`，job `161235937282` success；
记录见 mc-ai `docs/STAGE5-GEOPATH-ADAPTER.md` §9，提交 `5f7f5e6`）：

- **106 轮全部成功**（nav 62、task 22、program 22，0 失败），客户端 tick 24280。
- RSS：首轮 1137.6 MB → 峰值 1222.9 MB（第 23 轮，LLVMpipe GL 缓冲）→ 稳定约 1195 MB；
  首 10 轮均值 1141.2 MB，末 10 轮均值 1195.7 MB（+54 MB 后走平）。
- used 堆 219.6–481.6 MB（512 MB 堆上限正常回收），线程 43–46 稳定；
  retained heap（强制 GC 后）baseline 244.8 MB → 结束 233.0 MB（-11.6 MB，**无泄漏**）。
- 首次长跑（run `52138012529`）暴露的是 mc-ai Bridge IPC 重连 bug（旧 writer 误判新 socket），
  已修（`8d4c3a7`），非引擎问题。

**三块对账（~1 GB 预算）**：

| 组成 | 实测 | 备注 |
|---|---|---|
| 客户端 JVM used 堆 | ≤ 481.6 MB（`--memory 512`） | 含 MC 客户端 + Bridge agent（同 JVM）+ GeoPath3D |
| Metaspace | ~96 MB | 同上 |
| 引擎 retained | 10.7 MB（本库 200 轮长稳）/ ~11 MB 客户端实测 | 分配已压到空障碍 19.58 MB/次、1 障碍 111.5 MB/次 |
| 软件渲染 GL 缓冲 | RSS 高出约 700 MB 的主要来源 | `LIBGL_ALWAYS_SOFTWARE=1` 的 Mesa LLVMpipe，硬件渲染下应明显下降 |
| 独立服务器 JVM | 1 GB 上限，实际 used ~230–400 MB | 属于测试环境，不计入单客户端预算 |

结论：客户端侧 20 分钟 106 轮高强度探针无泄漏、无线程/GC 堆积；软件渲染下 RSS 1195 MB 略超
1 GB 目标，主要是 Mesa LLVMpipe 缓冲而非 Java 堆/引擎。硬件渲染下的客户端 RSS 数据待补，
才能对无画面模式给出严格的 ~1 GB 验收结论。引擎侧（分配、长稳、逐位一致、探针回归）已全部完成。

## 11. Step 4：WAIT 路径分配优化（2026-12-28）

Step 3b 后，空障碍动态规划分配已降到 19.6 MB/次（只剩输出与搜索状态），但 1 障碍动态规划仍是
111.5 MB/次：`allowWait=false` 时同场景只要 19.0 MB/次，多出的 ~90 MB 几乎全部来自 WAIT 边。
定位到两个热点并优化（只改 `WaitAction` 的实现，语义/门禁/协议不变）：

1. `WaitAction.validTicks`：原来每个静止位置都要物化最长等待的 `Sample` 列表并完整跑一遍
   `ActionTrajectoryVerifier`（每位置 ~10.6 KB）。改为：支撑+静态身体重叠+快照环境查询（已知且
   速度乘子=1.0）一次检查，再做不动点模拟（位置/速度逐位等于静止值即 `fastRest`）；只有出现漂移
   或非常量环境时才回退到原来的「物化样本 + buildFrom 验证」路径，所以接受规则与
   `buildPrefixes` 完全等价（每位置 10.6 KB → **0.5 KB**）。
2. `WaitAction.buildPrefix`：等待轨迹每个 tick 的位置/速度都是同一个静止值，改为在值逐位相等时
   共享 `position`/`rest` 的 `Vector3` 记录（原来 60 tick 等待分配 120 个 `Vector3`，现在 0 个，
   只剩 `Sample` 记录）；30 tick 前缀 4.7 KB → **2.3 KB**。

验证：
- 测试 **699/699** 通过，新增 `WaitActionEquivalenceTest`（2 项）：8 个位置（平地/墙边/墙内/
  半砖上/悬空/地面边缘/高处/角落）× 60 tick 下 `validTicks` 与 `buildPrefixes` 接受时长逐项相等；
  `buildPrefix` 与 `buildPrefixes` 的每个前缀动作字段和每 tick 位置/速度逐位一致；另测
  `requiresGroundSupport=false` 的所有位置。
- 用 `dec2bf8` 旧构建与 `40958c1` 新构建对拍 WAIT 场景（走廊 + 移动僵尸，`CompactTemporal`
  与参考 `TemporalActionPlanner` 各跑一次：`arrival=1091, steps=5, wait=15`），导出 TimedPath/
  每 Sample 位模式，206 行 diff 完全一致。
- 云端 `benchmark-stage8` run `52263723914`（commit `40958c1`，CPU **EPYC 7763**，-Xmx1g，
  reps=5 rounds=12；同 commit 的 build/benchmark/benchmark-phase2 均 success）：

| 指标（reps=5 合计） | step 3b `46211be`（XEON 8573C） | step 4 `40958c1`（EPYC 7763） | 分配变化 |
|---|---|---|---|
| 动态规划空障碍 分配 | 97.88 MB（19.58/次） | 97.75 MB（19.55/次） | 持平 |
| 动态规划 1 障碍 分配 | 557.61 MB（111.5/次） | **448.91 MB（89.78/次）** | **-19.5%** |
| 长稳 12 轮 分配 | 246.18 MB | 246.38 MB | 持平 |
| retained heap | 10.6 MB | 10.7 MB（12 轮稳定，线程 6） | 无泄漏 |
| 快照 / 静态 / controller 分配 | 8.41 / 0.79 / 0.13 MB | 8.41 / 0.79 / 0.13 MB | 持平 |

本地手机同机对比（reps=5）：1 障碍 557.26 → 428.15 MB/5 次（**-23.2%**），空障碍 19.6 → 19.2 MB/次。
1 障碍剩余分配主要是搜索状态与 checker/WAIT 动作对象本身；空障碍已接近输出下限。

## 12. Step 5：边缓存原始 long 键化（2026-12-28）

Step 4 后空障碍 19.55 MB/次、1 障碍 89.78 MB/次。继续看剩余分配：动态规划每轮 24 次候选检查 ×
4k–10k 扩张，checker 缓存命中 ~24 万次（空障碍 ~5 万次），每次命中都 `new EdgeKey(...)` record
（6 个 double）+ 可能 `ConcurrentHashMap` 查询；这是剩余里最大的一块。

改动（`ActionMotionChecker` 内部实现，公共 API 不变）：
- 把 `Map<EdgeKey, Action>` + `Map<EdgeKey, String>` 两个 `ConcurrentHashMap` 换成单一
  `EdgeStore`：键为 6 个 double 的位模式（`doubleToLongBits`）存在 `long[cap*6]`，开放寻址线性
  探测，值是 `Action`（成功）或失败原因 `String`；命中/写入都不再分配键对象；容量按 0.75 负载
  因子 grow；`from.equals(to)` 的零长度分支、失败缓存开关 `ActionOptimization.failureCacheEnabled()`、
  `actionFor`/`checkAction` 语义均保留。checker 持有非线程安全的 `ActionGenerator`，本身单线程使用。
- 命中路径从 `EdgeKey`(64B) + `MoveCheck`(40B) ≈ 105 B/次 降到只剩 `MoveCheck` ≈ **41 B/次**；
  冷检查 8.0 → 4.5 KB/次。

验证：
- 测试 **699/699** 通过（无新增测试，现有 133 个容器全绿）。
- 新旧构建对拍（`dec2bf8` 旧构建 vs `e070317` 新构建）：动作/拒绝 1316 行输出 + WAIT 场景
  （走廊+移动僵尸，CMP/REF，206 行）diff 完全一致。
- 本地手机同机（reps=5）：空障碍 19.2 → 15.4 MB/次，1 障碍 85.6 → 71.0 MB/次。
- 云端 `benchmark-stage8` run **`52266875903`**（commit `e070317`，CPU **Xeon 6975P-C**，
  `-Xmx1g`，reps=5 rounds=12；build 已 success，benchmark success，phase2 在跑）：

| 指标（reps=5 合计） | step 4 `40958c1`（EPYC 7763） | step 5 `e070317`（Xeon 6975P-C） | 分配变化 |
|---|---|---|---|
| 动态规划空障碍 分配 | 97.75 MB（19.55/次） | **80.95 MB（16.19/次）** | **-17.2%** |
| 动态规划 1 障碍 分配 | 448.91 MB（89.78/次） | **362.77 MB（72.55/次）** | **-19.2%** |
| 长稳 12 轮 分配 | 246.38 MB | **206.15 MB** | **-16.3%** |
| retained heap | 10.7 MB | 10.5–11.0 MB（12 轮稳定，线程 6） | 无泄漏 |
| 快照 / 静态 / controller 分配 | 8.41 / 0.79 / 0.13 MB | 8.41 / 0.79 / 0.13 MB | 持平 |

相对最初基线（`eb4cd61`/run `52121435483`，928.2 / 6621.2 / 2561.4 MB）：空障碍 **-91.3%**、
1 障碍 **-94.5%**、长稳 **-92.0%**。剩余分配为输出轨迹/搜索节点/checker `MoveCheck` 与 WAIT
动作对象本身，临时对象已基本归零。

## 13. Step 6（0.4.2）：扩展 API 外部可用性与性能回归

本轮目标不是优化而是验证：新增 `PlanningExtension.plan(planKind, request)` 钩子与
`GeoPath3D.planOutput(planKind, ...)` 入口（仅扩展路径），以及外部消费者示例/CI。核心规划热路径
未改动，性能用于确认没有回归。

**验证范围**：提交 `d19a6aa`（功能 + 示例 + 文档）、`b3bedff`（修复误截断的 build.gradle /
release.yml）。CI（`b3bedff`）：
- `external-consumer` run **`52280647283`** success：`./gradlew jar` 后仅把发布 jar 放到 classpath，
  用公开 API 编译并运行 `examples/extension-consumer`（26 项检查通过；导入白名单检查；`jdeps -s`
  仅 java.base/java.management/jdk.management，无 Minecraft/Fabric/模组加载器依赖）。
- `build` run `52280647146` success（含 714/714 测试，新增 `PlanningExtensionPlanKindTest` 5 项 +
  null ctx 回归）；`benchmark` `52280647284`、`benchmark-phase2` `52280647123` success。
- `benchmark-stage8` run **`52280647140`** success（CPU EPYC 7763，-Xmx1g，reps=5 rounds=12）。

**云端 Stage8 基准（分配是 `ThreadMXBean` 字节口径；RSS 不在本基准内，客户端 RSS 见 §10，不混报）**：

| 指标（reps=5 合计） | step 5 `e070317` | 0.4.1 `66c7d6f` | 0.4.2 `b3bedff` | 结论 |
|---|---|---|---|---|
| 动态规划空障碍 分配 | 80.95 MB（16.19/次） | 80.32 MB（16.06/次） | 80.48 MB（16.10/次） | 持平（噪声内） |
| 动态规划 1 障碍 分配 | 362.77 MB（72.55/次） | 358.68 MB（71.74/次） | 356.23 MB（71.25/次） | 持平/略降 |
| 长稳 12 轮 分配 | 206.15 MB | 206.61 MB | 207.06 MB | 持平 |
| retained heap（12 轮） | 10.5–11.0 MB | 10.5–10.9 MB | 10.5–10.9 MB（线程 6） | 无泄漏/无增长 |
| 快照 / 静态 / controller 分配 | 8.41 / 0.79 / 0.13 MB | 8.41 / 0.79 / 0.13 MB | 8.41 / 0.79 / 0.13 MB | 持平 |
| 静态规划 P50 | 1.195 ms | 2.891 ms* | 1.914 ms | CPU 型号不同，时钟用同机对比 |

\* 0.4.1 那轮为 Xeon 6975P-C，与 step 5 同机；0.4.2 为 EPYC 7763，时钟不可跨 CPU 直接比较，
分配/保留堆口径与 CPU 无关（分配字节近乎恒定）。

本地手机同机（aarch64，-Xmx512m，reps=5 rounds=12）：空障碍 78.85 MB/5（15.77/次）vs step 5
76.85/5（15.37/次，轮间噪声约 ±3%）；1 障碍 359.89 MB/5（71.98/次）vs 355.18/5（71.04/次）；
长稳 12 轮 207.12 MB；retained heap 10.4 MB 稳定，线程 6。

结论：扩展 API 变更不影响核心规划分配、缓存与长稳；`retained heap` 与 `allocation` 分开记录，
RSS 仍由 mc-ai 客户端侧单独测量。

**0.4.3（`PlannerRequestBuilder.mode`）复测**：commit `cae26f9`，run `52282549944`（Xeon 8573C）：
空障碍 79.25 MB/5（15.85/次）、1 障碍 358.26 MB/5（71.65/次）、长稳 12 轮 207.39 MB、retained
heap 10.5–10.9 MB（线程 6）、快照 8.41 / 静态 0.79 / controller 0.13 MB——与 0.4.2 分配持平；
旧构建对拍动作 1316 行 + WAIT 206 行逐位一致。

## 14. Step 7（0.4.4）：时间不变障碍跳过 WAIT 展开

benchmark `dynamic_plan_1obstacle` 的场景是**零速度、零误差、有效期内静止**的障碍物（位于离
路径 5.5 格远处），但规划器仅凭 `!obstacles.isEmpty()` 就生成 WAIT 转移，时间维把状态/分配放大
约 4.3×：`expanded 2337→10066`、`generated 56064→241560`、`waitTransitions 120780`、单次分配
70.95 MB（空障碍 15.6 MB）。静止障碍的占用在时间上不变，等待只会推迟到达并缩短剩余有效期，
不可能改善可行性 → WAIT 转移可安全跳过。

改动（`0.4.4`，向后兼容）：
- `DynamicObstacle` 新增 default 方法 `isTimeInvariant(double t0, double t1)`，默认 `false`
  （未知/自定义障碍保持时间扩展搜索，保守）；`ConstantVelocityObstacle` 仅在 **速度为零、
  `errorRate==0`、且 [t0,t1] 完全位于有效期内** 时返回 true（误差包络不增长）。
- `CompactTemporalActionPlanner` 与参考 `TemporalActionPlanner`：规划开始前对全部障碍检查
  `isTimeInvariant(startTick, predictionWindowEnd)`，全部满足时跳过 WAIT 边（与空障碍同一路径）；
  有任一移动/未知障碍时行为不变。
- 测试 `TimeInvariantWaitSkipTest`（3 项）：`isTimeInvariant` 语义（静止 true；移动、误差增长、
  有效期外、反区间、NaN、自定义默认 false）；静止障碍下 Compact 与参考规划器 `waitTransitions=0`、
  arrival/expanded 与 `allowWait=false` 相同、`waitTicks=0`；移动障碍仍保留 WAIT 转移。
- 全量 **720/720** 测试；与旧构建对拍：动作/拒绝 1316 行 + WAIT 场景（走廊+移动僵尸，CMP/REF
  206 行）逐位一致（移动障碍路径完全不变）。

**本地手机同机**（aarch64，-Xmx512m，reps=5 rounds=12）：
- `dynamic_plan_1obstacle`：分配 **359.89 → 74.61 MB/5 次（71.98 → 14.92 MB/次，-79.3%）**；
  P50 **590.6 → 161.7 ms（-72.6%）**；`expanded 10066→2337`。
- `dynamic_plan_empty`：78.66 MB/5（15.73/次，持平）；长稳 12 轮 205.88 MB、retained heap
  10.4–10.8 MB（持平）；快照 8.41 / 静态 0.79 / controller 0.11 MB。

**云端 `benchmark-stage8` run `52286637385`**（commit `89e190d`，CPU EPYC 7763，-Xmx1g，
reps=5 rounds=12；同 commit build `52286637386`、external-consumer `52286637309`、benchmark
`52286637367`、phase2 `52286637362` 全绿）：
- 动态规划 1 障碍：**358.26 → 77.75 MB/5 次（71.65 → 15.55 MB/次，-78.3%）**；P50 414.5 → 101.0 ms
  （不同 CPU 轮次仅参考）。
- 动态规划空障碍 80.10 MB/5（16.02/次，持平）；长稳 12 轮 208.65 MB（持平）；retained heap
  10.5–10.9 MB（线程 6）；快照 8.41 / 静态 0.79 / controller 0.13 MB。
- 相对最初基线（928.2 / 6621.2 / 2561.4 MB）：空障碍 **-91.4%**、1 障碍 **-98.8%**、长稳 **-91.9%**。
  剩余 1 障碍与空障碍分配几乎相同（15.55 vs 16.02 MB/次），WAIT 时间维放大已消除。
- 制品 v0.4.4：tag `v0.4.4`（commit `ededa40`，release run `52287143557` success）；
  `geopath3d-0.4.4.jar` 792168 字节 / 392 classes / SHA-256
  `6d202c67199b00f9e0c74f0c15b4ba044b88227dec0f628ff49f63431d38c13a`；sources SHA-256
  `9dda1aafcf207edd9caf49a41289cc7f78201191cf522214a5a91937a297ee14`；用发布 jar 跑
  `examples/extension-consumer` 31 项检查通过。

## 15. Step 8（0.4.5）：动作物化/支撑查询的剩余分配优化

Step 7 后 1 障碍（静态）与空障碍分配几乎相同（~15.5 MB/次），剩余大头是冷边动作物化与支撑检查：
probe 测得单条冷接受边 `ActionGenerator.generate` 4455 B + `verify` 1128 B，计划内约 920 条接受边。

改动（`0.4.5`，无 API 签名/语义变化，输出逐位不变）：
- `ActionGenerator.finish`：同一动作内连续相同的控制输入（forward/sideways/jumping）复用同一个
  `ActionTrajectory.Control` 记录；params 直接构造不可变 `Map.of`，`Action` 的 `Map.copyOf`
  返回同一实例，去掉每动作一次 LinkedHashMap + 拷贝。
- `WaitAction.paramsFor` 同样改用不可变 `Map.of`。
- `SupportModel`：默认 provider 的 `supportSurfaces`/`supportIndex` 构建用 supplier 在构造时
  创建一次（捕获不可变 snapshot），每次支撑查询不再分配捕获 lambda（快照本身仍懒构建 1 次）。
- 本地 probe：`generate` 4455→3545 B/call（-20%），`verify` 1128→1034 B/call；单次 1 障碍规划
  分配 15.87→15.15 MB（-4.5%）。

验证：全量 **720/720** 测试通过；与旧构建对拍动作/拒绝 1316 行 + WAIT 场景 206 行逐位一致
（`params` 打印用排序 TreeMap，值完全一致）。

**本地手机同机**（aarch64，-Xmx512m，reps=5 rounds=12）：空障碍 **78.66→76.87 MB/5**
（15.73→15.37/次）、1 障碍 **74.61→73.44 MB/5**（14.92→14.69/次）、长稳 12 轮
**205.88→193.84 MB**（-5.8%）；快照 8.41 / 静态 0.79 / controller 0.11 MB 持平；retained heap
保持稳定（约 10.4–10.8 MB，见云端时间线）。

**云端 `benchmark-stage8` run `52291124731`**（commit `e2fa545`，CPU EPYC 7763，-Xmx1g，
reps=5 rounds=12；build `52291124848`、external-consumer `52291124735`、benchmark `52291124837`、
phase2 `52291124718` 全绿）：
- 动态规划空障碍 **80.10 → 76.39 MB/5 次（16.02 → 15.28 MB/次，-4.6%）**；
- 动态规划 1 障碍 **77.75 → 74.40 MB/5 次（15.55 → 14.88 MB/次，-4.3%）**；
- 长稳 12 轮 **208.65 → 197.29 MB（-5.4%）**；retained heap 10.1–10.4 MB（线程 6，稳定无增长）；
- 快照 8.41 / 静态 0.79 / controller 0.13 MB 持平。
相对最初基线（928.2 / 6621.2 / 2561.4 MB）：空障碍 **-91.8%**、1 障碍 **-98.9%**、长稳 **-92.3%**。

## 16. PHASE-44 修复后复测（`3242171`，API 兼容门禁 + 动态预测/恢复修复）

本次改动只有两处运行时行为修复（`EntityPrediction` UNKNOWN 保守包络按 `(hi - observedTick)`
计算最坏位移；`RecoverySession` 动态风险回调始终检查），不改变 `ConstantVelocityObstacle`
与 stage 8 基准走的静态障碍规划路径。

**云端 `benchmark-stage8` run `52297988181`**（commit `3242171`，CPU AMD EPYC 9V45 96-Core，
-Xmx1g，reps=5 rounds=12；同 commit api-compat `52297988171`、build `52297988192`、
external-consumer `52297988381`、benchmark `52297988241`、phase2 `52297988150` 全绿）：
- 动态规划空障碍 77.10 MB/5 次（15.42/次）、动态规划 1 障碍 77.40 MB/5 次（15.48/次）；
- 长稳 12 轮 196.75 MB；retained heap 10.1–10.5 MB（线程 6，稳定无增长）；
- 快照 8.41 / 静态 0.79 / controller 0.13 MB 持平；
- 与 0.4.5 run `52291124731`（EPYC 7763：76.39 / 74.40 / 197.29 MB）相比在 ±4% 内，属于
  CPU/运行轮次波动（本次基准路径未改动）；相对最初基线（928.2 / 6621.2 / 2561.4 MB）仍为
  空障碍约 -91.7%、1 障碍约 -98.8%、长稳约 -92.3%。
- 本地全量测试 **722/722**（原 720 + PHASE-44 新增 2 项：先红后修，红测日志见提交
  `2618453` 与修复 `92266f9`）。
