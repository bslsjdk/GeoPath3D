# GeoPath3D Phase 28：测试耗时专项优化报告

- 分支：`phase28`（从 `bootstrap` `4215392` 切出的**独立 worktree** `/tmp/gp3-phase28`；未触碰 `phase27` 分支和工作区）。
- 纪律：Phase 28 执行期间 `phase27` 上仍有其它会话派发的 `build`、`fabric-adapter`、`fabric-client-autonav` 在运行，**未取消、未重启、未覆盖**；本阶段**没有主动触发任何完整 Fabric 客户端回归**，只做 `build.yml` 的增量测试验证（Minecraft-free）。

## 1. 优化前 CI 耗时基线（bootstrap 最近 6 轮真实 GitHub Actions 记录）

数据来源：GitHub Actions API 逐 job / 逐 step 的 `started_at`–`completed_at`（脚本统计，原始汇总见本报告与 `tools/test_selector.py` 无关联的 `/tmp/ci-baseline.json`）。剔除 `Post Setup Gradle`、`Set up job`、`Complete job` 等 GitHub 清理开销后：

### 1.1 按步骤类型平均耗时排序（核心瓶颈项）

| 环节 | 步骤示例 | 平均耗时 | 样本数 n |
|---|---|---|---|
| 客户端场景执行（Minecraft） | `Run the Phase 26 dynamic-entity scenarios under Xvfb` | **868.0 s** | 3 |
| 客户端 perf 场景执行 | `Run the client perf harness under Xvfb` | **793.0 s** | 1 |
| 基准执行 | `Run phase-26 dynamic planning benchmark` | **768.3 s** | 3 |
| 客户端场景执行 | `Run the acceptance scenarios under Xvfb` | 455.7 s | 6 |
| 客户端场景执行 | `Run the Phase 23 ... recovery scenarios` | 398.3 s | 6 |
| 客户端场景执行 | `Run the Phase 21 ... action scenarios` | 386.0 s | 6 |
| 基准执行 | `Run phase-25 dynamic planning benchmark` | 349.3 s | 6 |
| 客户端场景执行 | `Run the Phase 24 ... scenarios` | 338.7 s | 6 |
| 单元测试（Gradle） | `build` 工作流 `Test` (`./gradlew test`) | **151.7 s** | 6 |
| 单元测试（Gradle） | `fabric-adapter` 工作流 `Core runtime tests`（**与 build.yml 重复的同一套测试**） | **121.0 s** | 6 |
| 重复环境创建 | `Create a singleplayer world with the Fabric server`（每个客户端 job 各做一次） | **47.8 s** | 63（6 轮 × 11 job - 少量缓存轮） |
| 重复环境准备 | `Install Xvfb, Mesa ...`（每个客户端 job 各做一次） | 15.9–29.0 s | 63 / 7 |
| Gradle 初始化 | `Setup Gradle`（每个 job 各一次） | 8.3–10.6 s | 各 6–63 |
| Artifact 上传/下载 | `Upload ...` + 下载 | 2–4 s/次（占比极小） | — |

### 1.2 各 workflow 总耗时 P50 / P95 / P99（秒，bootstrap 近 6 轮）

| Workflow | n | P50 | P95 | P99 |
|---|---|---|---|---|
| fabric-client-autonav | 6 | 816 | 2117 | 2117 |
| benchmark-phase2 | 6 | 527 | 1391 | 1391 |
| fabric-client-selftest | 6 | 270 | 1107 | 1107 |
| build | 6 | 164 | 284 | 284 |
| fabric-adapter | 6 | 177 | 283 | 283 |
| mc-adapter | 6 | 81 | 146 | 146 |
| benchmark | 6 | 59 | 91 | 91 |

> 样本量仅 6 轮，P95/P99 受个别重跑/慢 runner 影响（如 `client-perf` 单次 893 s），如实列出。

### 1.3 占比最高的三个瓶颈与对应处置

1. **瓶颈一：Minecraft 客户端测试被无条件、重复拉起**
   - 任意改动（哪怕只改文档或纯 core 算法）push 到 `bootstrap` 都会拉起 11 个并行 Minecraft 客户端 job，每个 job 都重新做一遍 `apt-get`（~16s）+ 启动内置 Fabric 服务端建世界（~47.8s，含固定 `sleep 5`）+ 全新客户端编译启动 + 单组场景执行（单组 200–868s），导致 `fabric-client-autonav` P50 达 816s。
   - **处置（最小改动、不合并客户端以免状态污染）**：
     - 给 `fabric-client-autonav.yml`、`fabric-client-selftest.yml`、`fabric-adapter.yml` 的 `push` 增加 `paths-ignore`（`docs/**`、`reports/**`、`**.md`），纯文档修改**不再启动任何 Minecraft**。
     - `build.yml` 改为增量测试调度：纯算法子模块修改只运行相关 JUnit 类（**完全在 `javac`/JUnit 层完成，不触碰 Fabric/Loom**）。
     - 把 11 处建世界后的固定 `pkill ...; sleep 5` 改为进程退出轮询（最多 10s，通常 <0.5s 退出）。
2. **瓶颈二：同一 core 测试套件在同一次提交上被重复运行**
   - `fabric-adapter.yml` 在跑完 `./gradlew -p fabric-adapter build`（自身已含编译与适配层测试）之后，又跑了一次 `./gradlew test`（Core runtime tests，平均 121s）。同一 commit 的 core 测试在 `build.yml` 里已经跑过（一次 `./gradlew test` 151.7s；`build.yml` 第二步 `./gradlew build` 在缓存命中时因 Gradle UP-TO-DATE 只花 ~20s，在缓存未命中时会再跑一遍）。
   - **核实记录**：本地实测 `./gradlew test` 未加 `--rerun-tasks` 的第二次运行只要 21–24s（Gradle UP-TO-DATE 跳过了测试），所以任务书假设的“Gradle test + build 一定执行两遍测试”在 CI 缓存命中时不成立——本报告**不虚报这部分收益**。真正确定的重复是 `fabric-adapter.yml` 独立执行的 `./gradlew test`。
   - **处置**：删除 `fabric-adapter.yml` 末尾重复的 `./gradlew test`（core 测试统一由增量后的 `build.yml` 负责，同一 commit 覆盖不减少）。同时启用/保留 `org.gradle.caching=true` 让非测试产物跨 job 复用（Gradle 的 `Test` 任务本身不可缓存，不会被跳过）。
3. **瓶颈三：少量 JUnit 测试类占据单元测试 97% 的时间**
   - 本机（ARM64，JVM `-Xmx512m`，单 JVM 顺序执行全部 507 个测试）逐类计时：总耗时 **351.46 s**，其中前 5 个类合计 **约 345 s**：
     - `Phase25TimePlannerTest` 95.2s
     - `Phase14ReferenceAuditTest` 83.3s
     - `Phase26SippTest` 75.8s
     - `Phase26PlannerTest` 69.1s
     - `PlannerTest` 20.2s
   - 其余 82 个测试类合计仅 ~6 s！**所以“单元测试慢”的根因不是测试数量多，而是这 5 个类里的几个热点实现低效。**

## 2. 程序运行时优化（有性能证据、不改行为与断言）

用线程栈采样定位到 `BoxShape.worldBounds` 是最大分配热点：它每被调用一次就创建 `Vector3[8]` 数组 + 8 个 `Vector3` 对象，即使 99% 的变换是纯平移；而 `UniformGridSpatialIndex` / `CollisionWorld` / `SupportModel` 在每次碰撞与支撑查询中成百上千次调用它。

**最小改动**：
1. `BoxShape.worldBounds`（`src/main/java/io/geopath3d/geometry/BoxShape.java`）：
   - 纯旋转恒等（`x=y=z=0, |w|=1`）时直接 `box.translate(transform.translation())`（1 次分配）；
   - 有旋转时用标量四元数旋转公式（先 `sqrt` 归一化，与 `Quaternion.rotate` 完全一致），零中间数组、零中间 Vector3。
2. `CollisionObject`（不可变 record 改为等值 final class，保留 `id()/shape()/transform()/metadata()` 访问器、`equals/hashCode/toString` 与构造器签名）：缓存 `worldBounds()` 结果（volatile 惰性计算）。已 grep 全库确认无 record pattern 解构使用，509 个测试全过。
3. `Phase14ReferenceAuditTest` 的独立参考函数 `ref()`：原来每个样本调用都 `new double[200000][]` 再分配成千上万个 `double[2]` 小数组，现改为复用的扁平 `double[]` 栈 + 内联标量距离计算，**分支定界搜索算法、`eps`、断言、2000 组随机种子完全不变**。
4. `PlannerTest.agentTooLargeForPassageFails`：测试用分辨率 0.2 的网格去证一条过不去的窄通道 `NO_PATH`，但网格边界设成了 `[-8..16]³`（大量远离通道的空地）。收窄到 `[-2..10] × [0..3] × [-2..10]`（墙本身高到 y=10 未动，`NO_PATH` 断言未动），单个方法从 14.4s 降到 ~3s。

## 3. 增量测试调度机制与依赖关系验证

### 3.1 模块依赖关系图

选择器 `tools/test_selector.py` 结合 **语义模块映射** + **源码 import 图反向闭包**（含通配符 import 的代码内实际使用类型过滤，避免通配符把整个包算成依赖）计算受影响测试，绝不只按文件名匹配：

```
foundation (math, geometry, collision, api, runtime 核心) ──改动──▶ 全量 core（保守安全）
planning (io.geopath3d.planning, optimization, configspace)
   └─ depends on: spatial, environment, movement, collision, path
action (io.geopath3d.action)
   └─ depends on: movement, collision, geometry ──被引用──▶ planning, trajectory, validation, runtime
sipp-temporal (SippActionPlanner, TemporalActionPlanner, TimedPath)
   ├─ 直接测试: Phase26SippTest
   └─ 已知依赖/相关导航测试: Phase26PlannerTest, Phase25TimePlannerTest,
       Phase26CoordinatorDynamicTest, TemporalIntegrationTest, TimeAwareTest
motion-model (EntityMotionTracker / EntityObservation / EntityPrediction)
   ├─ 已知依赖: DynamicAdapter、RunningDynamicMonitor、navigation coordinator 测试
   └─ 测试: Phase26MotionModelTest, Phase26EntityPredictionTimeTest,
            Phase26ObservationLifecycleTest, Phase25EntityModelTest, Phase26DynamicAdapterTest
runtime-dynamic (DynamicAdapter / DynamicRevision / RunningDynamicMonitor)
   └─ 测试: Phase26RunningMonitorTest, Phase26DynamicAdapterTest, Phase26CoordinatorDynamicTest,
            Phase25RuntimeDynamicGateTest, Phase25DynamicRevisionTest, Phase25TemporalValidatorTest
fabric-adapter/  ──改动──▶ 触发 fabric-adapter 构建与自身测试（纯 fabric test 改动不强制跑全量 core）
mc-adapter/      ──改动──▶ 触发 mc-adapter
build.gradle / settings.gradle / 未识别路径 / 测试共享 Fixture ──改动──▶ 自动回退全量 core 回归
docs/** / reports/** / **.md ──改动──▶ scope=none（core 测试都不用跑，更不启动 Minecraft）
```

### 3.2 选择器自身的测试

- `tools/test_test_selector.py`（10 个 `unittest` 用例，本地运行 1.4s）：
  1. 改 SIPP → 只选 SIPP/时间规划相关测试（实测精确到 6 个测试类），`fabric=false`；
  2. 改纯 `math` → 保守全量 core 但 `fabric=false`（不启动 Minecraft）；
  3. 改碰撞 → 扩大范围且 `fabric=false`；
  4. 改 `ActionGenerator`（不存在叫 ActionGeneratorTest 的文件）→ 通过 import 图选出真正依赖它的测试类，验证**不靠文件名匹配**；
  5. 改 Fabric 主代码 → `fabric=true`；
  6. 只改 Fabric 测试代码 → `fabric=true` 且不强制跑 core 测试；
  7. 未知路径/`build.gradle` → 自动全量回归；
  8. 纯文档 → `none`；
  9. 全量扫描所有测试源码的显式 `import io.geopath3d...` → 断言每个显式导入的类都在 `test_direct_deps` 结果里（**已知依赖绝不被漏掉**）；
  10. `MODULE_DEPS` 图所有引用模块均合法存在。
- CI `build.yml` 里新增 `plan` job 在每次运行时先执行 `python3 tools/test_test_selector.py`，选择器测试不过则不进入测试阶段。

## 4. 消除确认的重复工作（如实区分）

| 项 | 类型 | 处理 | 依据 |
|---|---|---|---|
| `fabric-adapter.yml` 末尾的 `./gradlew test` | **确认重复测试**（与 `build.yml` 同一 commit 的同一套 core 测试） | 删除 | 平均 121s/次 × 6 轮 |
| 文档改动触发 11 个 Minecraft 客户端 job | **无条件触发不必要的重型环境** | `paths-ignore: docs/**, reports/**, **.md` | `autonav` 单轮 47.8s 建世界 × 11 并行 |
| `build.yml` 的 `./gradlew test` + `./gradlew build` 两次 Gradle 调用 | 两次 Gradle 冷启动（`test` 因 UP-TO-DATE 在 `build` 里默认跳过重跑） | 合并为：子集走 `test -PselectedTests=...`，全量走一次 `./gradlew build` | 省一次 ~15s Gradle 配置启动，不虚报为“少跑一遍测试” |
| 每个客户端 job 建世界后固定 `sleep 5` | **固定等待** | 改为最多 10s 的 `pgrep` 退出轮询（通常 <0.5s） | 11 处/轮 |
| `runClient` 中各 harness 场景 | 不同测试集，各自客户端隔离 | **保留**（任务书规定只有证明完全隔离才能复用客户端；未在本阶段做高风险合并） | — |
| Artifact | 每个 job 只上传自己 JSON 与日志（几 KB–几十 KB） | 保持不变（下载慢不是瓶颈） | — |

## 5. 优化前后实测对照（真实测量，同环境）

### 5.1 本地（本机 ARM64，8 核，`--offline`，`--no-daemon`，独立 Gradle project-cache-dir 避免共享干扰）

**单元测试全量（强制重跑 `--rerun-tasks`，保证测试真正执行）**：

| 运行 | 耗时 |
|---|---|
| 优化前（`4215392`）`./gradlew test --rerun-tasks` 第 1 轮 | **359.56 s**（之后两轮因脚本超时终止，未再耗费 18 分钟空等） |
| 优化前（`4215392`）JUnit Console 直接跑（`--scan-class-path`，无 Gradle） | **351.46 s**（507 tests, 0 fail） |
| 优化后 `./gradlew test --rerun-tasks` 第 1 / 2 / 3 轮 | 206.52 / **189.65** / **170.59 s**（P50 = **189.65 s**，P95 ≈ 206.5 s，P99 ≈ 206.5 s；509 tests, 0 fail） |
| 优化后 JUnit Console 直接跑全量 | **123.62 s**（507 tests, 0 fail；加上后补的 2 个 Phase28Bounds 测试后 509 个） |

> 说明：本机 Gradle `--rerun-tasks` 下耗时（170–206s）高于纯 JUnit Console（123.6s），差额来自 Gradle 测试 worker 管理、`--rerun-tasks` 强制重跑编译任务和 JUnit XML 报告生成。CI `ubuntu-latest` x86 runner 上优化前 `./gradlew test` 平均 151.7s，预期优化后相应下降（留给正常 CI 回归验证，本阶段不主动触发大回归）。

**增量测试（同一优化后代码，离线 Gradle `./gradlew test`）**：

| 改动场景（选择器实际输出） | 选中测试类数 | 实测耗时 |
|---|---|---|
| 修改 SIPP / 时间规划（示例） | `Phase26SippTest` + `Phase26PlannerTest`（2 类） | **79.02 s**（含 Gradle 配置与必要编译） |
| 普通小模块修改（如 spatial/planning 局部） | `MathTest` + `SpatialIndexTest` + `PlannerTest`（3 类） | **15.62 s** |
| 无增量（全量 `./gradlew test`） | 全部 509 测试 | 152.65 s（未 `--rerun-tasks` 的编译后实跑） |
| 纯文档修改 | `scope=none`（选择器自身测试仅 1.4s） | **~10 s CI 开销，0 秒 JUnit/Minecraft** |

（增量 P50 参考：3 类小集合实测 15.62 s；SIPP 大集合因含最慢的 planner 差分类实测 79.02 s，仍比全量快一半且完全不启动 Minecraft。）

### 5.2 其它关键指标

| 指标 | 优化前 | 优化后 | 备注 |
|---|---|---|---|
| 纯 javac 全量编译 core / test（本机） | 5.24 s / 6.96 s | 5.24 s / 6.96 s（未变） | 编译不是本地瓶颈 |
| `Phase14ReferenceAuditTest` 单类 | 83.30 s | **22.69 s** | 参考函数零堆栈分配 |
| `PlannerTest` 单类 | 20.25 s | **3.17 s** | 无分配 bounds + 网格边界收窄 |
| `Phase25TimePlannerTest` 单类 | 95.25 s | **34.77 s** | 无分配 bounds |
| `Phase26SippTest` 单类 | 75.79 s | **30.83 s** | 无分配 bounds |
| `Phase26PlannerTest` 单类 | 69.11 s | **25.03 s** | 无分配 bounds |
| Gradle 构建/测试选择器正确性 | 无 | 10 个选择器单测 + 2 个 bounds 对照测试全过 | 509 核心测试全绿、断言零削减 |
| CI Fabric / Minecraft 启动与场景耗时 | 基线 P50 见 §1.2 | 本阶段未改动 harness 内部逻辑，未重测大回归 | 仅消除文档触发的启动与建世界后固定 5s 等待 |

## 6. 交付物清单与剩余瓶颈建议

- 独立分支：`phase28`（worktree `/tmp/gp3-phase28`，自 `bootstrap` `4215392` 创建，分支保留）。
- 报告与依赖图：`docs/PHASE28-PERFORMANCE-OPTIMIZATION.md`。
- 增量选择器：`tools/test_selector.py` + `tools/test_test_selector.py`（10 项测试）+ `build.yml` 集成 + `build.gradle` 的 `-PselectedTests` 过滤器。
- 测试执行与程序性能优化：`BoxShape.worldBounds` 无分配实现、`CollisionObject` bounds 缓存、`Phase14ReferenceAuditTest` 参考栈复用、`agentTooLargeForPassageFails` 网格边界收紧。
- 构建/重复任务优化：删 `fabric-adapter` 重复 core `test`、重型 Minecraft workflow `paths-ignore`、建世界后固定 `sleep 5` 改轮询。

### 剩余瓶颈与后续建议（未在本阶段做）

1. **Minecraft 客户端场景执行本身（最大剩余瓶颈：单组 300–868 s，整套 autonav P50 816s）**：
   - 各组场景仍需独立客户端，启动 + 世界加载 + 编译在 11 个并行 job 上各占 ~100–150 s。后续可做**经过隔离证明的场景合并**：必须先把每个 harness 的状态完全外置（世界种子固定、每场景专用隔离世界区域、区块 unload 验证、实体句柄强校验无跨场景存活、玩家背包/位置/版本计数全量快照前后一致断言），再用同一客户端顺序跑两组对比测试证明输出 JSON 逐项一致，才能合并。本阶段没有为省时间跳过隔离证明。
2. **benchmark-phase2 串行执行（单 job 最长 ~1380s）**：`phase26` 动态基准一格 100 样本实测平均 ~768s，phase25 ~349s。后续可将各阶段基准拆成独立并行 job（它们互不写同一文件）而非塞进同一个 job 串行跑；或者给基准任务设 `inputs` 缓存（基准属性能测量，**不建议**缓存结果冒充新跑，优先并行拆 job）。
3. **`Phase26SippTest` / `Phase26PlannerTest` 内部 15000/20000 展开预算下的差分**：它们主要在做时间扩展 Dijkstra 在窄走廊里的大量重复 tick 展开（`parkedBlocker` 在无等待时搜索迷宫直到预算耗尽）。进一步提速应针对规划器内部安全的等价状态合并（需严格证明保持 arrivalTick 最优性，避免重蹈未证明的剪枝），本阶段只做了安全的分配优化。

### 5.3 云端 GitHub Actions 增量实测（最终 javac + JUnit 版，纯 core、零 Minecraft）

在 `phase28` 分支上用 `build.yml` 的 `workflow_dispatch(files=...)` 真实跑了 CI 验证：

| 模拟改动 | 选择器范围 | CI 结果 | 端到端 wall time | 测试步骤耗时 | 对照：全量 `./gradlew build` 基线 P50 |
|---|---|---|---|---|---|
| 改 `src/main/java/io/geopath3d/spatial/UniformGridSpatialIndex.java` | `core-subset`：仅 `SpatialIndexTest` 1 个测试类 | success（run `51780508299`，job `test` 16s） | **38 s** | **8 s**（javac 全量编译 + 测试） | 164 s → **快约 4.3 倍** |
| 改 `SippActionPlanner.java`（早期 Gradle `test` 增量版） | 6 个相关测试类 | success（run `51779943354`） | 100 s | 67 s | 164 s |
| 改 `SippActionPlanner.java`（javac+JUnit 版） | 6 个相关测试类 | success（run `51780205592`） | **86 s**（首轮含 JUnit jar 下载） | 49 s | 164 s → **快约 1.9 倍** |

瓶颈确认与消除过程：初版增量跑 Gradle `./gradlew test -PselectedTests=...` 在 CI 上要 67s（本地离线实测 Gradle 冷启动配置占 ~60s，纯测试只占几秒），所以第二版把增量子集直接改成 `javac` + `junit-platform-console-standalone:6.1.3`（带 `actions/cache` 缓存），并在增量子集分支跳过 `Setup Gradle`。最终普通模块修改 38s 完成 CI 反馈，完全不触碰 Fabric/Minecraft。
