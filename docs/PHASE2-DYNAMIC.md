# 第二阶段：动态环境与局部重规划报告

> 项目：GeoPath3D（Java 21，三维寻路引擎）
> 范围：仅分析/验证，不修改任何源码。实测程序写在 `/tmp/DynamicReplanExperiment.java`，编译产物在 `/tmp/gp3-out`，全程 `-Xmx512m`，未启动 Gradle daemon。
> 验证环境：JVM `21.0.13.1`，`-Xmx512m`，JUnit Platform Console Standalone（`/tmp/junit-console.jar`）。
> 状态图例：**已验证** / **部分验证** / **未验证** / **已发现问题** / **暂定结论**。

---

## 1. 结论摘要（先看这个）

| 能力 | 结论 | 验证状态 |
|---|---|---|
| 障碍新增 / 移除 / 批量更新 / 全量替换 | 全部具备：`put` / `remove` / `apply` / `replaceAll`，原子发布不可变快照，每次调用 `revision + 1` | **已验证**（源码 + 单元测试 + 实测） |
| 障碍「移动」 | 无独立 `move(id, newTransform)` API；通过 `put(同 id + 新 transform)` 覆盖或 `apply(upsert, removals)` 实现，语义等价 | **已验证**（实测 `put` 同 id 覆盖） |
| 路径失效检测 | 具备：`PathValidator.validate()` 第 48 行与 `GeoPath3D.validate()` 第 43 行均先做 `path.environmentRevision() != snapshot.revision()` 比对，不一致即 `false`；若 revision 对齐则继续做起点/终点/逐段 CCD 扫掠与地面支撑校验 | **已验证**（源码 + 实测） |
| **真正的局部重规划算法** | **未实现**。全仓 `src/main/java` 搜索 `replan` / `localPlan` / `repair` 无命中；`PathResult.partialPath` 明确注释「绝不可当作已验证的可执行路径」；`Path.withEnvironmentRevision()` 仅改整数、不重验几何 | **已验证（未实现）** |
| 替代方案：从当前位置调用完整规划 | 可行，且本次场景 4/4 成功；但它是完整 A* 网格搜索，不是增量/局部修复 | **已验证**（实测） |

**一句话**：动态世界的「发布变化 + 失效检测」已经成立，但「局部重规划」这块核心里是空的。当前只能把 agent 当前位置当作新起点，重新跑一遍完整规划。

---

## 2. 现有能力逐项核查

### 2.1 `DynamicWorld`（`src/main/java/io/geopath3d/dynamic/DynamicWorld.java`）

`AtomicReference<EnvironmentSnapshot> current` + `synchronized (writeLock)` 保证写串行、读无锁；读者通过 `current()` 拿到完整不可变快照，进行中的规划器保留自己的引用。

| 方法 | 行号 | 行为 | revision |
|---|---|---|---|
| 构造 | 23-28 | 初始快照 `revision = 1` | 1 |
| `apply(upserts, removals)` | 33-45 | 先拷贝旧对象表 → 执行 removals → 执行 upserts → 构造并 `current.set(fresh)`；一次批量只发布一个新快照 | +1 |
| `put(CollisionObject o)` | 47 | `apply(Map.of(o.id(), o), List.of())`；同 id 覆盖即「移动」 | +1 |
| `remove(long id)` | 48 | `apply(Map.of(), List.of(id))` | +1 |
| `replaceAll(Collection)` | 50-57 | 全量替换对象表，直接发布新快照 | +1 |

`EnvironmentSnapshot`（`environment/EnvironmentSnapshot.java`）构造时按 `id` 去重并一次性建好 `UniformGridSpatialIndex(8.0)`（第 34-36 行），之后只读。`CollisionWorld` 是快照上的只读视图，宽相 `queryAabb` 过滤候选，窄相 `testCollision` 逐个跑 `CollisionDetector`（第 37-69 行）。

**状态：已验证**。数据来源：源码逐行核对；`DynamicWorldTest` 3 个用例全部通过（JUnit Console 实测 `3 tests successful, 0 failed`）；实测程序覆盖 `put` / `remove` / `apply` / `replaceAll` / 同 id 移动。

### 2.2 路径失效检测

两条入口：

1. `GeoPath3D.validate(Path path, EnvironmentSnapshot snapshot)`（`api/GeoPath3D.java:42-46`）：
   ```java
   if (path.environmentRevision() != snapshot.revision()) return false;
   PathValidator validator = new PathValidator(new CollisionWorld(snapshot), new ContinuousCollisionDetector(), policy);
   return validator.validate(path).valid();
   ```
2. `PathValidator.validate(Path path)`（`validation/PathValidator.java:44-100`）：第 48-50 行先比对 revision 并记入 failures；随后检查 movementProfile、waypoints、start/goal 是否 free、waypoint 是否在 worldBounds、segment 数是否匹配，逐段做 `segmentAllowed`（运动约束）、`checkFree`（段末点碰撞）、`sweepAgainstEnvironment`（CCD 连续扫掠）和 `hasGroundSupport`（若 profile 需要地面支撑）。

`Path` 本身带 `environmentRevision` 与 `validationStatus`（`UNVALIDATED / VALID / INVALID`），`PathResult.success()` 只返回经 `PathValidator` 验证过的 `path`，`partialPath` 是搜索副产品。

**状态：已验证**。数据来源：源码 + 实测（见 §3）。

### 2.3 局部重规划：明确未实现

全仓检索 `src/main/java/**/*.java` 中 `replan|localPlan|repair|partialPath|withEnvironmentRevision|dynamic` 的命中只有：
- `planning/PathResult.java:8,14,40`：`partialPath` 的注释明确写着「partialPath is a search by-product and must never be treated as a validated executable path」。
- `path/Path.java:79`：`withEnvironmentRevision(long revision)` 仅构造一个新 `Path`，保留原 `waypoints / segments / validationStatus / validationFailures`，**不做任何几何重验**。
- `dynamic/DynamicWorld.java`：只有环境快照管理，没有任何路径对象或重规划入口。

公开 API `GeoPath3D` 只有 `request()` / `direct()` / `plan()` / `validate()` / `policy()` 五个方法；没有 `replan()`、`repair()`、`from(Path, Vector3 currentPos)` 之类入口。规划器 `GridSearchPlanner.plan()` 每次都从 `start` 建虚拟起点、清空 `nodes` 与 `open` 重新搜索，没有复用旧搜索树/旧路径的机制。

**状态：已验证（未实现）**。数据来源：`src/main/java` 全量 grep + `GeoPath3D` / `GridSearchPlanner` / `PathResult` / `Path` 源码核对。

---

## 3. 临时实测：构造路径 → 加障碍 → 失效检测 → 重规划

### 3.1 实验设置

实验文件：`/tmp/DynamicReplanExperiment.java`（仅 `/tmp`，不改仓库）。
编译：`javac -proc:none -Xlint:none -cp /tmp/gp3-out -d /tmp/gp3-out /tmp/DynamicReplanExperiment.java`。
运行：`java -Xmx512m -cp /tmp/gp3-out DynamicReplanExperiment`。

- 世界范围 `AABB[-10,-10,-10, 10,10,10]`；网格 `GridSpec.uniform(origin=(0,0,0), resolution=1.0, bounds=WORLD)`。
- 起点 `(-8,0,0)`，终点 `(8,0,0)`；agent 是 half-extent 0.2 的立方体，`maxHorizontalStep=1.0`，`maxUpStep=maxDownStep=0`，`safetyClearance=0`，`requiresGroundSupport=false`。
- 规划算法 `AUTO`（实际直接路径不可行时走 `GridSearchPlanner` 的 A* 分支），`ContactPolicy.ALLOW_TOUCHING`。
- 新增障碍 `id=100`：`BoxShape(AABB[0,-3,-3, 1,3,3])`，横跨直线路径 x∈[0,1]，agent 必须绕到 |z|≥3.2 才能通过。

### 3.2 实测输出（原样摘录关键行）

```
初始快照 revision=1 objects=0
  初始规划(空环境) status=SUCCESS success=true rev=1 expanded=0 discovered=0 edges=0 collisionChecks=18 los=0 timeMs=12.495
旧路径在 rev=1 下有效=true segmentsChecked=1
加墙后快照 revision=2 objects=1 (旧快照 revision=1 objects=0)

--- 失效检测 ---
  [revision校验] GeoPath3D.validate=false PathValidator.valid=false 平均延迟=19.530 us/次 (N=20000)
  revision失败原因: path environmentRevision 1 != snapshot 2
  [几何校验, revision已对齐] valid=false 平均延迟=8.183 us/次 (N=20000) 失败条数=1
    - segment 0 collides (t=0.4875, initial=false)

--- 完整重规划 vs 从当前位置重规划（新环境 rev=2）---
  完整重规划(起点=-8) status=SUCCESS success=true rev=2 expanded=64 discovered=98 edges=1456 collisionChecks=811 los=64 timeMs=61.616
  完整重规划路径复核 valid=true waypoints=10 length=18.60
  从当前位置 x=-8 status=SUCCESS success=true rev=2 expanded=64 discovered=98 edges=1456 collisionChecks=811 los=64 timeMs=11.697
  从当前位置 x=-6 status=SUCCESS success=true rev=2 expanded=46 discovered=76 edges=1054 collisionChecks=558 los=46 timeMs=4.518
  从当前位置 x=-4 status=SUCCESS success=true rev=2 expanded=28 discovered=52 edges=649 collisionChecks=330 los=28 timeMs=2.101
  从当前位置 x=-1 status=SUCCESS success=true rev=2 expanded=16 discovered=36 edges=379 collisionChecks=192 los=16 timeMs=0.986
  局部重规划替代(从当前位置调用完整规划)成功率=4/4
```

### 3.3 量化结果

**(a) 失效检测延迟（N=20000 次调用均值）**

| 检测方式 | 结果 | 平均延迟 | 说明 |
|---|---|---|---|
| `GeoPath3D.validate(oldPath, s2)` | `false` | 19.530 µs/次 | 每次新建 `CollisionWorld` + `PathValidator` + `UniformGridSpatialIndex`，revision 短路 |
| `PathValidator.validate(oldPath)`（复用实例） | `false` | 19.530 µs/次（同口径，revision 失败） | 失败原因 `path environmentRevision 1 != snapshot 2` |
| `PathValidator.validate(patched)`（把 revision 对齐到 2，强制走几何） | `false` | 8.183 µs/次 | 失败原因 `segment 0 collides (t=0.4875, initial=false)`，命中 1 条 |

注：19.530 µs 是「每次调用都重建 validator / 空间索引」的口径；一旦复用 `PathValidator` 实例，revision 比对本身是 O(1) 整数比较，实际开销远低于此。几何校验 8.183 µs 是复用 `v2` 实例的 20000 次均值。

**关键机制**：失效检测在 revision 层是 O(1) 短路——哪怕环境变化发生在路径完全不经过的区域，只要 `revision` 变了，旧路径一律判 `false`。这保证了「不漏检」，但代价是「误报多」，任何无关障碍变化都会让所有在飞路径失效，必须整条重规划或手工做几何复核。

**(b) 完整重规划 vs 从当前位置重规划成本（新环境 rev=2）**

| 起点 | 状态 | 扩展节点 | 发现节点 | 生成边 | 碰撞检查 | LOS 检查 | 墙上时间 |
|---|---|---|---|---|---|---|---|
| `-8`（完整重规划） | SUCCESS | 64 | 98 | 1456 | 811 | 64 | 61.616 ms |
| `-8`（当前位置替代） | SUCCESS | 64 | 98 | 1456 | 811 | 64 | 11.697 ms |
| `-6` | SUCCESS | 46 | 76 | 1054 | 558 | 46 | 4.518 ms |
| `-4` | SUCCESS | 28 | 52 | 649 | 330 | 28 | 2.101 ms |
| `-1` | SUCCESS | 16 | 36 | 379 | 192 | 16 | 0.986 ms |

- **成功率**：4/4（100%），覆盖从原始起点到逼近障碍前 1 个单位的 4 个当前位置。
- **规划结果**：完整重规划 `waypoints=10`，`totalLength=18.60`（原直线长度 16.00，绕墙增加 2.60，约 +16.25%）；复核 `valid=true`。
- **成本趋势**：节点/碰撞数随当前位置靠近终点单调下降（`expanded` 64→16，`collisionChecks` 811→192，约降 76%）。这**不是**增量算法带来的节省，而是「剩余待搜索空间变小」的自然结果。
- **时间测量注意**：`起点=-8` 的两行参数完全相同（节点/边/碰撞数逐项一致），墙上时间却是 61.616 ms vs 11.697 ms，说明首次网格搜索含 JIT 预热/GC 影响，本场景下时间数字不可用来论证「局部替代比完整规划快 X 倍」。确定性成本指标应看 `expandedNodes` / `collisionChecks`。空环境首次规划 12.495 ms、移除墙后 0.247 ms 同理。

**状态：已验证（单场景）**。数据来源：`/tmp/DynamicReplanExperiment.java` 在 `-Xmx512m` 下的实际运行输出。单场景（1 面墙、1 个移动体、1 条直线路径），**不能外推为一般性能结论**。

---

## 4. revision 语义验证

实测序列（同一 `DynamicWorld` 实例）：

| 操作 | revision | objects | 观测 |
|---|---|---|---|
| 构造（空） | 1 | 0 | 初始快照 |
| `put(wall100)` | 2 | 1 | 旧快照 `s1` 仍为 rev=1 / 0 个对象，未被污染 |
| `remove(100)` | 3 | 0 | `s3.object(100) == null`；重规划回到直达（expanded=0, collisionChecks=18, 0.247 ms） |
| `replaceAll([wall200])` | 4 | 1 | `obj200=true, obj100=false` |
| `apply(upsert=300, remove=200)` | 5 | 1 | `obj200=false, obj300=true`；一次批量只 +1 |
| `put(同 id=300, 新位置 x=5)` | 6 | 1 | 对象数不变，`worldBounds` 从 `AABB[0,-3,-3]→[1,3,3]` 变为 `AABB[5,-3,-3]→[6,3,3]`，即「移动」 |

语义要点：
1. **单调递增，严格 +1**：所有写操作（含空的 `apply`）都会产生新 revision 和新快照对象；`DynamicWorldTest.snapshotRevisionImmutable` 与 `replaceAllBumpsRevision` 已覆盖。
2. **快照不可变**：旧快照 revision、objectCount、对象内容均保持不变；`DynamicWorldTest.concurrentReadersSeeConsistentSnapshots` 在 200 次写 / 2000 次读并发下无撕裂（实测通过）。
3. **revision 是全局世界版本号，不是细粒度变更集**：不记录「哪个 id 变了 / 变在哪里」，因此无法支撑增量式局部重规划。
4. **在飞规划器的一致性**：规划器持有请求时的 `EnvironmentSnapshot` 引用，规划期间世界变化不会打断它；但产出的 `Path.environmentRevision` 是旧值，交付前用最新快照 `validate()` 会被 revision 短路拒绝。

**状态：已验证**。数据来源：源码 + `DynamicWorldTest`（3/3 通过）+ 实测序列。

---

## 5. 真正的「局部重规划」：未实现，及替代方案局限

### 5.1 现状判定

核心**没有**任何局部重规划算法：既没有增量搜索（如 D* / D* Lite / LPA* / 排斥场修复），也没有「从旧路径中保留未受影响后缀 + 仅修补被障碍切断的前缀」的路径拼接逻辑，也没有基于局部窗口的重新搜索。

容易误认为是局部重规划、但实际不是的两个东西：
- `PathResult.partialPath()`：预算耗尽或取消时的搜索副产品，源码注释明确禁止当作可执行路径（没有通过 `PathValidator`）。
- `Path.withEnvironmentRevision(long)`：仅把路径上的版本整数改成新值，`validationStatus` 与几何不变。用它"刷新"路径可以让 revision 检查通过，但**不会**让被挡住的路径变得可走（见 §5.3 风险）。

**状态：已验证（未实现）**。

### 5.2 可行替代：从当前位置调用完整规划

调用方式（本次实验用法）：
```java
EnvironmentSnapshot latest = world.current();
if (!geo.validate(oldPath, latest)) {
    Vector3 current = agentPosition();          // 当前实际位置，需在 latest 下 free
    PlannerRequest req = geo.request()
            .start(current).goal(oldPath.goal())
            .profile(oldPath.movementProfile())
            .environment(latest).build();
    PathResult r = geo.plan(req);
    if (r.success()) { /* r.path() 已通过 PathValidator */ }
}
```
本质是「从当前位置的一次完整 `GeoPath3D.plan()`」，只是把起点从原始起点换成了当前位置。实测 4/4 成功，生成的路径经 `PathValidator` 复核 `valid=true`。

### 5.3 替代方案的局限（明确列出）

1. **仍是全量搜索**：每次从零重建 `nodes` / `open` / `SearchContext`，不复用旧路径、旧启发式或旧搜索树。障碍离 agent 很远、旧路径大部分仍有效时，也要重搜整段剩余空间。
2. **无路径稳定性**：不保证新路径与旧路径未被影响的部分一致 agent 可能出现突然改道/抖动（本次实验绕行方向由网格 tie-break 决定，无连续性约束）。
3. **无时间一致性 / 平滑衔接**：新路径从 `current` 出发为直线虚拟起点连接，不检查与上一帧速度/朝向的连续性；`MovementProfile` 只校验单步平移约束，不做动力学平滑。
4. **需要当前位置在新快照下无碰撞**：若障碍恰好生成在 agent 身上，`GridSearchPlanner` 第 71-75 行直接返回 `START_BLOCKED`，无"先脱困"逻辑。
5. **revision 短路造成过度失效**：无关区域的一次 `put` 也会让所有路径 `validate()==false`；如果调用方不打算整条重规划，必须自己在同快照上做几何复核（如 §3.3 的 `patched` 做法），但要注意 `withEnvironmentRevision()` 会绕过护栏。
6. **无并发/多 agent 协调**：`DynamicWorld` 只管静态障碍集合，没有动态体轨迹预测、时变占用或 agent 间避让。

**状态：部分验证**（替代方案在 1 个场景中 4 个起点实测成功；局限 1-5 由源码语义与实测机制直接支撑，局限 6 属源码范围确认，未做多 agent 实验）。

### 5.4 已发现的问题 / 风险

| 编号 | 问题 | 证据 | 状态 |
|---|---|---|---|
| R1 | `Path.withEnvironmentRevision(long)` 允许任意改写 revision 而不重验几何，可绕过 `GeoPath3D.validate()` 与 `PathValidator.validate()` 的失效护栏 | `path/Path.java:79-81`；实验把 rev 1 改成 2 后 `validator` 立即转入几何分支（若障碍不在路径上即返回 `valid=true`） | **已发现问题**（API 护栏可被误用） |
| R2 | `PathValidator.sweepAgainstEnvironment(EnvironmentSnapshot env, ...)` 接收 `env` 参数却忽略它，内部用 `world.queryAabb(swept)`（`validation/PathValidator.java:129-139`）；若传入与 `world.snapshot()` 不同的 env，结果不一致 | 源码第 133 行 | **已发现问题**（次要，当前调用方均传同一 env，无实际触发） |
| R3 | `apply()` 即使 `upserts`/`removals` 都为空也会 `revision + 1` 并重建空间索引 | `dynamic/DynamicWorld.java:33-45` | **已发现问题**（次要，任何空写都会使全部在飞路径失效） |
| R4 | 失效检测按全局 revision 粗粒度短路，无增量变更集 | `GeoPath3D.java:43`、`PathValidator.java:48` | **已发现问题**（设计限制，非实现 bug） |

---

## 6. 验证状态与数据来源汇总

| 项目 | 状态 | 数据来源 |
|---|---|---|
| `DynamicWorld` 增删移/批量/全量替换 API | **已验证** | 源码 `dynamic/DynamicWorld.java`；`DynamicWorldTest` 3/3 通过（JUnit Console `-Xmx512m`）；`/tmp/DynamicReplanExperiment.java` |
| `EnvironmentSnapshot` 不可变 + 空间索引一次构建 | **已验证** | 源码 `environment/EnvironmentSnapshot.java`；`DynamicWorldTest.concurrentReadersSeeConsistentSnapshots` |
| `CollisionWorld` 宽相 + 窄相碰撞 | **已验证** | 源码 `environment/CollisionWorld.java`；实验中间接验证（加墙后直达路径被判碰撞） |
| `PathValidator` + revision 失效检测 | **已验证** | 源码 `validation/PathValidator.java:44-100`、`api/GeoPath3D.java:42-46`；N=20000 实测 |
| revision 单调递增 / 快照隔离 / 移动语义 | **已验证** | 实测 6 步 revision 序列 + `DynamicWorldTest` |
| 局部重规划算法存在性 | **已验证（确认未实现）** | `src/main/java` 全量 grep + `GeoPath3D` / `GridSearchPlanner` / `PathResult` / `Path` 源码 |
| 从当前位置调用完整规划的成功率与成本 | **部分验证**（单场景 4/4） | `/tmp/DynamicReplanExperiment.java` 输出 |
| 一般规模下的性能 / 压力 / 并发重规划 | **未验证** | 未执行：受「本地最多 3G、禁止长编译/Gradle daemon」约束，且任务仅限单文件报告；未构造大规模随机障碍/多 agent 场景 |
| JUnit 全量测试套件 | **未执行** | 与本任务范围（动态环境核查）无直接必要；仅执行 `DynamicWorldTest` 3 个用例 |
| 时间优势结论（局部 vs 完整） | **暂定结论 / 不采信** | 同起点两次运行结果 61.616 ms vs 11.697 ms、节点数完全一致，表明 JIT 预热主导；仅节点/碰撞数可作确定性比较 |
| 多 agent / 时变障碍 / 连续轨迹预测 | **未验证（源码确认无实现）** | `DynamicWorld` 仅存 `CollisionObject` 静态集合，无时间维与 agent 状态 |

---

## 7. 复现命令（不涉及仓库改动）

```bash
cd /root/workspace/GeoPath3D
find src/main/java -name '*.java' > /tmp/gp3-sources.txt
javac -proc:none -Xlint:none -d /tmp/gp3-out @/tmp/gp3-sources.txt
javac -proc:none -Xlint:none -cp /tmp/gp3-out -d /tmp/gp3-out /tmp/DynamicReplanExperiment.java
java -Xmx512m -cp /tmp/gp3-out DynamicReplanExperiment

find src/test/java -name '*.java' > /tmp/gp3-test-sources.txt
javac -proc:none -Xlint:none -cp /tmp/gp3-out:/tmp/junit-console.jar -d /tmp/gp3-testout @/tmp/gp3-test-sources.txt
java -Xmx512m -jar /tmp/junit-console.jar execute --class-path /tmp/gp3-out:/tmp/gp3-testout \
  --select-class io.geopath3d.dynamic.DynamicWorldTest --details=tree
```
