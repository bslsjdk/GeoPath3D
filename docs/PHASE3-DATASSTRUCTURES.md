# 第三阶段：算法与数据结构验证报告

本报告只验证**搜索数据结构状态、启发函数、跨查询状态、路径有效性、分辨率行为**五项，不重复第二阶段的算法对照与性能基准（见 `PHASE2-ALGORITHMS.md`、`PHASE2-AUDIT.md`）。不改源码、不推 git。

数值来自三个可追溯来源：

1. **源码静态审查**：`src/main/java/io/geopath3d/planning/{GridSearchPlanner,Heuristics,SearchContext,SearchBudget,PathResult,GridSpec}.java`、`SearchStatistics.java`、`CancellationToken.java`、`api/{GeoPath3D,PlannerRequest,PlannerRequestBuilder}.java`、`dynamic/DynamicWorld.java`、`environment/*`、`validation/*`、`path/Path.java`。
2. **现有测试**：`src/test/java/io/geopath3d/planning/PlannerTest.java`（11 项，本次实跑 11/11 通过）。
3. **本次 /tmp 实验**：临时 Java 源写在 `/tmp/gp3exp/`，编译到 `/tmp/gp3exp/mycls`（从当前源码快照 `javac -proc:none -Xlint:none -J-Xmx512m` 独立编译，避开其他 agent 对共享 `/tmp/gp3-out` 的重编译）；入队统计用 JDK 内置 ASM 写的 javaagent `/tmp/gp3exp/enqagent.jar` 插桩 `GridSearchPlanner.plan` 中 `PriorityQueue.add(Node)` 调用。全部运行 `-Xmx512m`，无 Gradle daemon。

验证状态标记：`[已验证]` / `[部分验证]` / `[已发现问题]` / `[未验证]`。运行日期：2026-12-21；JDK 21.0.13.1。

> 复现命令（本机，低堆，无 Gradle daemon）：
> ```
> cd /root/workspace/GeoPath3D
> mkdir -p /tmp/gp3exp/mycls && find src/main/java -name '*.java' > /tmp/gp3exp/mysrc.txt
> javac -proc:none -Xlint:none -J-Xmx512m -d /tmp/gp3exp/mycls @/tmp/gp3exp/mysrc.txt
> javac -proc:none -Xlint:none -J-Xmx512m -cp /tmp/gp3exp/mycls -d /tmp/gp3exp/recheck /tmp/gp3exp/*.java
> java -Xmx512m -cp /tmp/gp3exp/mycls:/tmp/gp3exp/recheck DsCheck          # 启发式/上下文/有效性/分辨率
> java -Xmx512m -cp /tmp/gp3exp/mycls:/tmp/gp3exp/recheck OptCheck2        # A*/Dijkstra 最优性对照
> java -Xmx512m -javaagent:/tmp/gp3exp/enqagent.jar \
>      --add-exports java.base/jdk.internal.org.objectweb.asm=ALL-UNNAMED \
>      -cp /tmp/gp3exp/mycls:/tmp/gp3exp/recheck:/tmp/gp3exp/enqagent.jar EnqDriver  # 入队次数
> java -Xmx512m -jar /tmp/junit-console.jar execute \
>      -cp /tmp/gp3-out:/tmp/gp3-test-out --select-class io.geopath3d.planning.PlannerTest --details=summary
> ```
>
> 说明：实验源在 `/tmp/gp3exp/`，非仓库文件。仓库 `git status` 中的其它改动（ContinuousCollisionDetector、PathValidator、replan/ 等）来自并行 agent，本报告未触碰。

---

## 1. OPEN/CLOSED 状态一致性

### 1.1 源码结构 `[已验证]`（来源：GridSearchPlanner.java 107–165、224–269 行）

- `open = new PriorityQueue<Node>(comparator)`（137–140 行）：比较键为 `g + h(n, goal)`，相等时按 `seq` 单调递增破平。
- `inOpen = new HashMap<Node, Boolean>`（143–144 行）：入队时 `put(true)`，出队时 `remove(current)`（164 行）。**它并不阻止重复入队**——唯一用途是 259 行的 `if (!inOpen.containsKey(neighbor) && neighbor.g == +∞)`，即仅当节点首次发现时才向 `ctx.tryDiscover()` 记一次预算，重复入队（g 已有限）不重复计费。它是预算记账结构，不是去重结构。
- `closed` 是 `Node` 上的 `boolean` 字段（47 行），出队时 `if (current.closed) continue;`（165 行）做惰性删除；扩展后 `current.closed = true`（191 行）。生成邻居时 `if (neighbor.closed) continue;`（228 行），**已关闭节点不再重开**。
- 节点身份键 `key()`（53–55 行）：格点用 `"i,j,k"`，虚拟起终点用 `"V"+pos`。`nodes` HashMap（107 行）按此键复用同一 `Node` 对象。

### 1.2 重复入队实测 `[已验证]`（来源：本次 ASM 插桩实验 EnqDriver，单障碍场景 res=0.5）

| 算法 / 场景 | 成功 | 展开节点 | 入队调用数 | 不同节点数 | 重复入队节点数 | 单节点最大入队次数 |
|---|---|---:|---:|---:|---:|---:|
| A* / 单障碍 | SUCCESS | 129 | 447 | 304 | 119 (39%) | 3 |
| Dijkstra / 单障碍 | SUCCESS | 6801 | 10739 | 9269 | 1467 (16%) | 3 |
| Theta* / 单障碍 | SUCCESS | 131 | 476 | 329 | 121 (37%) | 4 |
| Lazy Theta* / 单障碍 | SUCCESS | 134 | 487 | 329 | 131 (40%) | 4 |
| A* / 双障碍 | SUCCESS | 320 | 1320 | 642 | 422 (66%) | 5 |
| Lazy Theta* / 双障碍 | SUCCESS | 283 | 1009 | 619 | 265 (43%) | 6 |

- 结论：同一节点因路径改进（`gCandidate < neighbor.g`）被**多次入队**，重复率 16%–66%，单节点最多 6 次。这是标准"惰性删除 + 无 decrease-key"设计，靠 `closed` 跳过过期条目，**不会重复扩展同一格点**（展开数 < 不同节点数）。状态一致性（不会把 closed 节点当 open 处理）由 `closed` 标志保证，`[已验证]`。
- 过期记录（stale entries）：存在（入队调用数 > 不同节点数），由 `if (current.closed) continue` 正确丢弃，`[已验证]`。

### 1.3 已发现问题：可变键对象直接放进 PriorityQueue `[已发现问题]`（来源：源码 137–140、258–267 行 + 1.2 插桩数据）

- `open` 存的不是优先级快照，而是**可变 `Node` 对象本身**。比较器在比较时现算 `a.g + h(a)`；而 262–265 行在节点仍留在堆里时就原地改 `neighbor.g`、`neighbor.parent`、`neighbor.seq`，再把**同一对象**重新 `add`。Java `PriorityQueue` 不保证对象字段修改后仍满足堆序——旧条目和新条目指向同一对象、算出同一个（新的、更小的）键，堆的局部有序性被破坏。这是经典的"修改堆内元素键"误用。
- 实证影响分级：
  - 欧氏启发式下 120 组随机障碍对照中 A* 均未劣于 Dijkstra（见 §4.3），即该隐患**未在本次样本中表现为错误答案**；但它是潜在风险，不是"正确"。
  - 八方向/octile 下出现的次优（§2.4）另有明确主因（启发式对目标直连边不可采纳），不宜全部归因于此堆问题。
- 结论：重复入队是设计取舍（可接受），但"可变键在堆内"是实现缺陷，应改用工是不可变优先队列条目（见 §6），`[已发现问题]`。

---

## 2. 启发函数一致性与可采纳性

### 2.1 图与边权的定义 `[已验证]`（来源：GridSpec.java、GridNeighborGenerator.java、ProfileMotionChecker.java、GridSearchPlanner.java 312–315 行）

搜索图节点 = 26 邻居格点 + 虚拟起终点；每条边权 = 两端参考点的**欧氏直线长度**（`MoveCheck.cost() = delta.length()`，ProfileMotionChecker 86 行），含虚拟起终点到相邻格点的连接。h 的调用点见 312–315 行：Dijkstra 恒 0；否则 `useOctile ? Heuristics.octile(...) : Heuristics.euclidean(...)`。

### 2.2 欧氏距离 `[已验证]`（来源：Heuristics.java 9 行 + 本次实验）

- 可采纳 + 一致：对任意边 `(n,m)`，边权 `c(n,m)=‖n−m‖`，由三角不等式 `h(n)=‖n−goal‖ ≤ ‖n−m‖+‖m−goal‖ = c(n,m)+h(m)`。对**各向异性**网格同样成立，因为边权本身按真实欧氏距离计，与网格分辨率无关。
- 实验：各向异性网格 `(0.5,1.0,2.0)` 上随机 20000 条网格边，`h(n) ≤ c+h(m)` 成立 20000/20000。来源：DsCheck.heuristics。

### 2.3 八方向 octile（各向同性网格）`[已验证]`（来源：Heuristics.java 12–27 行 + 本次实验）

- 公式：`d1·res + d2·√2·res + d3·√3·res`，其中 `d1≥d2≥d3≥0` 为按升序排序后的三轴格步差分量（`d3=d[0]`, `d2=d[1]−d[0]`, `d1=d[2]−d[1]`）。这正是 26 邻接、逐轴步长为 res 的边权为欧氏长度时，从一点到另一点的**离散最短路精确值**：每步最多同时消掉三轴各 1 格，最少步数组合为 √3、√2、√1 各若干次。
- 实验：res=0.5、各轴偏移 −6..6 共 2197 个向量，用独立的"偏移量立方体上的 Dijkstra DP"算离散精确距离，octile 与之相等 **2197/2197 (100%)**；octile ≥ 欧氏（对**网格路径**成本可采纳）**2197/2197**；一致性 `h(n) ≤ c+h(m)`（对 26 邻居）**2197/2197**，最坏松弛 ≈ −8.9e−16（数值零）。长距离随机点对 20000/20000 满足 octile ≥ 欧氏。来源：DsCheck.heuristics。

### 2.4 各向异性回退欧氏 `[已验证]`（来源：Heuristics.java 24–26 行 + 本次实验）

- 源码：`if (|rx−ry|>1e−12 || |ry−rz|>1e−12) return a.distance(b);`。两条件覆盖全部非均匀组合（传递性），只有 `rx==ry==rz` 时才用 octile 公式。回退到欧氏是**可采纳且一致**的（§2.2）。
- 实验：各向异性 `(0.5,1.0,2.0)` 与 `(0.5,0.5,1.0)` 各 20000 个随机点对，octile 返回值与欧氏距离完全相等 **20000/20000**。来源：DsCheck.heuristics。
- 数学评价：各向异性下正确做法本应是按分辨率加权的八方向距离（把 `d_i·res_i` 组合），但加权后的网格最优步数组合不再是简单的 √3/√2/√1 模式，当前选择"回退欧氏"是**保守且正确**的（不会高估），代价是启发式变弱、展开更多节点。不是缺陷。

### 2.5 已发现问题：octile 破坏"最优停止"的可采纳性前提 `[已发现问题]`（来源：GridSearchPlanner.java 155–162 行注释 + 本次随机对照）

- 停止规则（158–162 行）：`if (bestGoal != null) { peek = open.peek(); if (peek.g + h(peek) >= bestGoalCost − 1e−12) break; }`。源码注释明确写："h is a lower bound on the remaining direct goal edge cost (the edge is a straight line of Euclidean length)"。
- 矛盾：目标直连边是**直线欧氏长度**，而 octile ≥ 欧氏（§2.3）。所以 octile **不是**这条直连边成本的下界，而是上界/高估。用它做停止判据会导致提前终止。
- 对照实验（300 组随机障碍场，8×4×8 网格，各向同性 res=1.0，起终点随机；分别用 `useOctile=false/true`）：

| 启发式 | 双算法均成功组数 | A* 长于 Dijkstra 组数 |
|---|---:|---:|
| 欧氏 (`useOctile=false`) | 120 | **0** |
| octile (`useOctile=true`) | 120 | **4** |

- 最坏一例（t=109，start=(1,0,5)，goal=(7,0,2)，9 个障碍）：A* 长 **8.269369996**，Dijkstra 长 **8.213591932**，差 **0.0558**；最大差 0.2085（t=206 等）。两例的 A* 路径仍通过独立 Validator（安全），只是**非最优**。
- 该例经公共 API 独立复现（DsCheck 之外的 `/tmp/gp3exp/ApiRepro.java`，`Random(777L)` 同一生成序列，`GeoPath3D.plan()` 默认 `useOctile=true`）：`A*oct=8.269369996, expanded=10` vs `Dijkstra=8.213591932, expanded=248`。A* 仅展开 10 个节点即因 `fMin >= bestGoalCost` 提前退出，而 Dijkstra 展开 248 个后找到更短路径——直接印证"octile 高估导致过早停止"。障碍为 t=109 生成的 9 个 box（AABB 列表见 §2.5 原始实验输出，可用复现命令重算）。
- 注意：`PlannerRequestBuilder` 默认 `useOctile = true`（第 19 行），即公共 API 默认路径受影响；`PlannerTest` 全部用 `useOctile=false`（`run()` 第 54 行硬编码 false），因此现有测试**覆盖不到**该缺陷。
- 结论：octile 对**网格边**可采纳且一致（§2.3），但对**目标直连边**不可采纳；当前停止规则的注释假设只对欧氏成立。这是 `[已发现问题]`，建议：octile 模式下停止规则改用欧氏下界（`‖peek−goal‖`），或对目标连接单独用欧氏计算 fMin。来源：本次实验 + 源码注释。

---

## 3. 动态环境更新后的搜索状态

### 3.1 每查询独立的证据 `[已验证]`（来源：源码）

- `SearchContext`（SearchContext.java 16–39 行）：所有可变字段（`budgetExceeded`、`budgetReason`、`collisionChecks`、`discovered`、`frontier`、`stats`、`startNanos`）都是实例字段，构造时新建；`stats = new SearchStatistics()` 为每查询独占（20 行）。`finish()` 只写自身 stats（110–112 行）。
- `GeoPath3D`（api/GeoPath3D.java 19–49 行）：只持有不可变 `policy`；`plan()`/`direct()` 每次调用 `request.newContext()`（29、36 行）。
- `PlannerRequest`（api/PlannerRequest.java 19–62 行）：全是不可变字段；`newContext()`（59–61 行）每次 new 一个 `SearchContext` 和一个 `GridNeighborGenerator`。注意它**共享** `checker` 与 `validator` 实例，但这两者只包装一个基于不可变 `EnvironmentSnapshot` 的只读 `CollisionWorld`，内部无可变搜索状态（`CollisionDetector`/`ContinuousCollisionDetector` 均标注无状态）。
- `GridSearchPlanner`（GridSearchPlanner.java 30–40 行）：只持有 `algorithm`、`grid`、`useOctile` 三个不可变字段；`nodes`/`open`/`inOpen`/`closed` 全部是 `plan()` 的局部变量，方法可重入。
- `EnvironmentSnapshot`（environment/EnvironmentSnapshot.java 16–54 行）不可变；`DynamicWorld`（dynamic/DynamicWorld.java 17–58 行）用 `AtomicReference` 原子发布新版本，进行中的 planner 持有自己的 snapshot 引用；`PathResult` 携带 `environmentRevision`。
- 结论：无跨查询共享可变状态。`[已验证]`。

### 3.2 动态更新实验 `[已验证]`（来源：DsCheck.context，经 GeoPath3D 公共 API）

| 检查 | 结果 |
|---|---|
| 同一快照、两次全新 context | 均 SUCCESS，长度 6.0000，展开 0，rev 均 1（命中直连快路径） |
| 同一 `PlannerRequest` 复用两次 `api.plan()` | 均 SUCCESS，长度 6.0000，各自 stats 独立 |
| `DynamicWorld.put()` 后 rev 1→2 | 旧路径 rev=1 在旧快照下仍 SUCCESS；新查询 rev=2，新障碍下长度 6.0000（绕行） |
| 共享 `CancellationToken` | 第一次 SUCCESS，`token.cancel()` 后第二次 CANCELLED（**预期的共享取消信号**，非状态污染） |
| 同一 `GeoPath3D` 实例双线程并发 | 两线程均 SUCCESS，长度同为 8.2426，无串扰 |

- 结论：每查询独立；跨查询共享的只有显式传入的 `CancellationToken`（设计如此）。动态更新通过"不可变快照 + 版本号"隔离，旧路径不会被新环境静默改写。`[已验证]`。

---

## 4. 路径长度与碰撞安全性

### 4.1 四种算法均通过独立 Validator `[已验证]`（来源：DsCheck.validity + PlannerTest）

场景：两障碍 `box(3,0,−2..5,3,2)`、`box(6,0,4..8,3,8)`，start=(0.25,0,0.25)，goal=(10.25,0,6.25)，res=0.5，各算法均 `useOctile=false`。用**新建的** `CollisionWorld` + `PathValidator`（与 planner 内部实例无关）复验：

| 算法 | 状态 | 长度 | 段数 | 独立 Validator | 端点保持 |
|---|---|---:|---:|---|---|
| A* | SUCCESS | 12.8322 | 15 | VALID | start/goal 精确 |
| Dijkstra | SUCCESS | 12.8322 | 15 | VALID | start/goal 精确 |
| Theta* | SUCCESS | 12.5243 | 4 | VALID | start/goal 精确 |
| Lazy Theta* | SUCCESS | 12.5830 | 4 | VALID | start/goal 精确 |

- negative control：把一条路径的中间 waypoint 移进障碍后，独立 Validator 正确返回 `valid=false`，失败原因含 `segment 7 end is blocked (PENETRATING)` 与 `collides (t=0.08...)`。证明 Validator 不是橡皮图章。`[已验证]`。
- 现有测试佐证：`thetaAndLazyThetaProduceValidPaths`、`singleObstacleProducesValidDetour`、`astarMatchesDijkstraOnSameGridGraph`、`emptySpaceDirectPathSucceeds`、`nonGridEndpointsPreserved` 等 11/11 通过。上下文隔离见 §3.2。

### 4.2 安全性 vs 最优性要分开说 `[已验证]`（来源：§2.5 实验）

octile 模式下 A* 偶发非最优（§2.5），但返回的每条路径都仍是 VALID（碰撞安全）。**"安全"与"最短"是两个独立属性**：本实现从未出现"声称成功但路径穿模/无效"的情况（与 PHASE2-AUDIT 中基准 PASS 判据缺陷不同）。次优只是长度问题，不影响安全性。`[已验证]`。

### 4.3 A*/Dijkstra 同图一致性（欧氏）`[已验证]`（来源：§2.5 实验 + PlannerTest）

欧氏启发式下 120 组随机障碍场 A* 均未劣于 Dijkstra；`astarMatchesDijkstraOnSameGridGraph` 断言两者长度 1e−9 相等。octile 下的 4 例劣化已在 §2.5 单独归因，不推翻欧氏结论。

---

## 5. 不同空间分辨率（0.25 / 0.5 / 1.0）的行为

### 5.1 单障碍绕行场景 `[已验证]`（来源：DsCheck.resolution；障碍 `box(2,0,−1..4,3,3)`，start=(0.5,0,0.5)，goal=(6.5,0,0.5)，`useOctile=false`，`budget` 足够大）

| 分辨率 | 算法 | 状态 | 路径长度 | waypoint 数 | 展开节点 | 发现节点 | 碰撞检查 | LOS 检查 | 峰值 OPEN | 时间(ms) |
|---:|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.25 | A* | SUCCESS | 8.0282 | 20 | 665 | 1141 | 10768 | 665 | 712 | 186 |
| 0.25 | Dijkstra | SUCCESS | 8.0282 | 20 | 48902 | 57924 | 908952 | 48902 | 10150 | 2954 |
| 0.25 | Theta* | SUCCESS | 7.8254 | 14 | 694 | 1202 | 24469 | 9356 | 656 | 79 |
| 0.25 | Lazy Theta* | SUCCESS | 7.8254 | 14 | 695 | 1212 | 12381 | 1413 | 673 | 41 |
| 0.50 | A* | SUCCESS | 8.2426 | 12 | 129 | 304 | 2243 | 129 | 243 | 7 |
| 0.50 | Dijkstra | SUCCESS | 8.2426 | 12 | 6801 | 9269 | 129825 | 6801 | 3136 | 393 |
| 0.50 | Theta* | SUCCESS | 8.0052 | 10 | 131 | 329 | 4573 | 1540 | 278 | 12 |
| 0.50 | Lazy Theta* | SUCCESS | 8.0276 | 10 | 134 | 329 | 2575 | 287 | 288 | 8 |
| 1.00 | A* | SUCCESS | 8.6569 | 7 | 21 | 88 | 602 | 21 | 87 | 1 |
| 1.00 | Dijkstra | SUCCESS | 8.6569 | 7 | 1048 | 1767 | 27935 | 1048 | 893 | 69 |
| 1.00 | Theta* | SUCCESS | 8.3006 | 6 | 21 | 93 | 891 | 141 | 91 | 1 |
| 1.00 | Lazy Theta* | SUCCESS | 8.3006 | 6 | 23 | 105 | 703 | 39 | 102 | 1 |

趋势（该场景成功率均 100%）：

- **分辨率越细 → 路径越短、越接近连续下界**（A* 8.0282 → 8.2426 → 8.6569；Theta* 7.8254 → 8.0052 → 8.3006），因为折点更密、更贴合障碍角。
- **分辨率越细 → 节点/边/碰撞检查急剧上升**（A* 碰撞检查 10768 → 2243 → 602，约 4×/2 档；Dijkstra 908952 → 129825 → 27935），时间同比例放大。这是分辨率与成本的典型权衡。
- any-angle 算法（Theta*/Lazy）在所有分辨率下都比同分辨率 A* 短 2%–3%，且 waypoint 更少；Lazy 的 LOS 检查显著少于 Theta*（0.25 档 1413 vs 9356）。
- 时间为单次冷启动量级参考（含 JIT 未预热），不作稳定性能结论。

### 5.2 窄通道场景：非单调分辨率 `[已验证]`（来源：DsCheck.resolution + NarrowDebug）

场景取自 `PlannerTest.narrowPassageByResolution`：墙在 x∈[3,4]，两块障碍 z≤1.0 与 z≥1.8，通道宽 0.8、agent 宽 0.6；start=(1.5,0,0.5)，goal=(6.5,0,0.5)。

几何诊断（独立 `ProfileMotionChecker.check`）：直穿 z=1.40 可行（`allowed=true`），z=1.25/1.30/1.50/1.55/1.75 均被挡（端点阻塞或扫掠碰撞）。即**只有 z≈1.4 附近很窄一条带可通行**。

| 分辨率 | 网格 z 值（靠近通道） | A* 结果 | 长度 | 展开节点 | 碰撞检查 |
|---:|---|---|---:|---:|---:|
| 0.20 | 1.4 恰为格点 | SUCCESS | 5.5174 | 183 | — |
| 0.25 | 最近 1.25 / 1.50，均不可行 | NO_PATH | — | 137676 | 2785460 |
| 0.50 | 最近 1.50，不可行 | NO_PATH | — | 18326 | 364788 |
| 1.00 | 最近 1.00 / 2.00，不可行 | NO_PATH | — | 2475 | 61876 |

- **非单调**：res=0.2 成功而 res=0.25/0.5 失败。 finer 不保证更可达——成败取决于是否有格点恰好落在窄可行带内；res=0.25 失败前耗尽 137676 次展开才返回 NO_PATH。
- 这是**已知设计限制**（离散网格采样遗漏连续窄通道），`PlannerTest.narrowPassageByResolution` 已记录（0.2 能过、1.0 可能不过），不是 bug。状态 `[已验证]`。
- 所有 NO_PATH 均返回明确的 `PathStatus.NO_PATH`，没有"声称成功但路径无效"。`[已验证]`。

---

## 6. 若发现更合适的数据结构：复杂度分析与证据

### 6.1 建议：用不可变优先队列条目替换 `PriorityQueue<Node>` `[已发现问题 → 建议]`（来源：§1.3 源码与插桩数据）

- 当前：`PriorityQueue<Node>`，键在比较时现算，节点对象在堆内被原地改 `g`/`seq` 后重复入队（§1.2 实测最多 6 次）。Java `PriorityQueue` 无 decrease-key，且**不支持键变更**；堆序不变量在修改后失效。
- 建议结构：`PriorityQueue<OpenEntry>`，`OpenEntry` 为不可变记录 `(double f, long seq, Node node)`（或 `(double g, double f, long seq, Node node)`）。改进 `g` 时 push 一个新条目；出队时若 `entry.g > node.g`（陈旧）或 `node.closed` 则丢弃。这样每个堆条目携带**入队时的优先级快照**，堆序不变量始终成立。
- 复杂度分析（不变，只是修正正确性）：
  - 插入 O(log n)、poll O(log n)、peek O(1)，n 为堆内条目数（≤ 入队调用数，实测为不同节点数的 1.2–3 倍）。
  - 空间 O(E) 条目（E 为被改进的次数），与当前相同——当前也是每次改进 add 一次，只是复用对象。
  - 收益：消除键变更导致的堆序破坏；陈旧判定由 `entry.g > node.g` 精确化，不再依赖"共享对象的当前 g"。
- 证据：§1.2 的重复入队统计（最多 6 次/节点）+ §2.5 欧氏/octile 次优对照（说明停止规则对 h 的可采纳性敏感，堆序正确性是前提）。**本报告未实现该改动**，仅给分析与建议，不臆测性能收益。

### 6.2 不建议改动的结构 `[部分验证]`（来源：源码）

- `nodes = HashMap<String,Node>`（108 行附近）：按格点键 O(1) 复用节点，合理，无需改。
- `inOpen = HashMap<Node,Boolean>`（143 行）：当前只作首次发现的预算记账（§1.1）。若只为此用途，可用 `Node.discovered` 布尔字段或 `Set<String>` 替代以省一次哈希查找；但这是微优化，无正确性收益，且会改变预算计费口径，需谨慎。不建议仅为"更像标准 A*"而改。
- `closed` 标志：与惰性删除配合正确；若改为独立 `HashSet<Node>` 语义等价，无实质收益。

---

## 7. 验证状态汇总

| 结论 | 状态 | 数据来源 |
|---|---|---|
| OPEN/CLOSED 用 closed 惰性删除，不会重复扩展 | [已验证] | 源码 137–165、224–269 行 + 1.2 插桩 |
| 同一节点重复入队（16%–66%，最多 6 次） | [已验证] | 1.2 ASM 插桩 EnqDriver |
| 过期记录由 closed 正确丢弃 | [已验证] | 源码 165 行 + 1.2 数据（入队数 > 节点数但展开数 < 节点数） |
| 可变 Node 直接进 PriorityQueue，堆序不变量被破坏 | [已发现问题] | 源码 137–140、262–265 行 + 1.2 数据 |
| 欧氏启发式可采纳且一致（含各向异性网格） | [已验证] | §2.2 数学推导 + 20000/20000 实验 |
| octile 在各向同性网格 = 26 邻接离散精确最短路 | [已验证] | §2.3 2197/2197 与 DP 对照 |
| octile 对网格边一致、可采纳 | [已验证] | §2.3 2197/2197（最坏松弛 −8.9e−16） |
| 各向异性回退欧氏正确且保守 | [已验证] | §2.4 源码 + 20000/20000 实验 |
| octile 高估目标直连边，破坏最优停止 → A* 偶发次优 | [已发现问题] | §2.5 欧氏 0/120 vs octile 4/120 劣化 |
| 公共 API 默认 useOctile=true，现有测试均 false 覆盖不到 | [已发现问题] | PlannerRequestBuilder 19 行 + PlannerTest 54 行 + §2.5 |
| SearchContext 每查询独立，无跨查询共享可变状态 | [已验证] | §3.1 源码 + §3.2 并发/动态实验 |
| 动态更新用不可变快照+版本号隔离，旧路径不被静默改写 | [已验证] | §3.2 DynamicWorld rev 1→2 实验 |
| 四算法 SUCCESS 路径均通过独立 Validator；negative control 正确拒绝 | [已验证] | §4.1 四算法 VALID + 篡改 waypoint 被拒 |
| PlannerTest 11 项全通过 | [已验证] | 本次 javac+junit 实跑 11/11 |
| 分辨率越细路径越短但成本越高；窄通道可达性非单调 | [已验证] | §5.1/§5.2 实验数据 |
| 连续空间全局最优 | [未验证] | 仓库无连续最优解算器；仅特定几何下界（见 PHASE2-ALGORITHMS §3） |

---

## 8. 未执行项与原因

- **大尺度随机场统计（mean/P95 延迟、吞吐）**：未执行。属 `PHASE2-PERFORMANCE.md`/`PHASE2-AUDIT.md` 范围，且本机 ≤3G 内存、禁 daemon，不适合稳定性能测量。
- **连续空间全局最优解算**：未执行。仓库无 visibility graph / 精确几何最短路能力，仅用解析几何下界（见 PHASE2-ALGORITHMS §3）。
- **八方向各向异性加权距离替代回退欧氏**：未执行。需重推加权步数组合公式；当前回退欧氏保守正确，非缺陷。
- **修复 octile 停止规则 / 不可变优先队列条目：本报告只给建议与证据，未改源码**（任务限定只写本报告）。

---

## 9. 结论摘要

1. **OPEN/CLOSED 状态一致性**：`closed` 惰性删除正确，不会重复扩展；但同一节点重复入队 16%–66%（最多 6 次），且**可变 Node 直接放进 PriorityQueue 会破坏堆序**——这是实现缺陷，建议改用不可变优先队列条目（§1、§6.1）。
2. **启发函数**：欧氏可采纳且一致（各向同性/异性均成立）；octile 在各向同性网格等于 26 邻接离散精确最短路、对网格边一致可采纳，各向异性正确回退欧氏。**但 octile 高估"目标直连边"成本，使最优停止规则提前终止**：随机对照中 octile 下 A* 有 4/120 比 Dijkstra 长（最差 +0.2085），欧氏下 0/120；公共 API 默认 `useOctile=true` 而现有测试全用 false，覆盖不到（§2）。
3. **动态更新**：每查询独立 `SearchContext` + 不可变环境快照 + 版本号，无跨查询共享可变状态；唯一共享的是显式传入的 `CancellationToken`（设计如此）；并发与动态更新实验均通过（§3）。
4. **路径有效性**：A*/Dijkstra/Theta*/Lazy 的 SUCCESS 路径全部通过独立 `PathValidator`，负对照正确拒绝；octile 次优只影响长度不影响碰撞安全（§4）。
5. **分辨率与数据结构**：0.25/0.5/1.0 下细网格路径更短但成本激增（A* 碰撞检查 10768→2243→602）；窄通道可达性**非单调**（0.2 成功、0.25/0.5 失败），属已知设计限制（§5）；建议用不可变 `OpenEntry` 修正堆序问题（§6）。
