# 第七阶段：真实代码架构审计报告（沿调用链 + 数学模型 + 实测）

> 范围声明：本文只审计当前工作副本的真实源码行为，且只写本文件；不改源码、不改其它文件、不推 git。
> 基线：`d115e438844a1bf8216caa45f9e20433857cbecf`（已核对，`git rev-parse HEAD` 一致；工作副本唯一未跟踪项是 `src/test/java/io/geopath3d/regression/RandomDifferentialTest.java`，与本审计无关）。
> 环境：JDK 21.0.13.1，手机 proot ≤3G 内存，禁止 Gradle daemon；复用已编译主类 `/tmp/gp3-out`（类文件时间戳 21:50:53，晚于全部 `src/main/java` 源文件，确认是当前版本；编译命令：`find src/main/java -name '*.java' > /tmp/s.txt && javac -proc:none -Xlint:none -d /tmp/gp3-out @/tmp/s.txt`）。所有实验程序与输出写在 `/tmp/gp7-audit/`，`java -Xmx512m`，未触碰项目源码。
> 状态标记：`[已验证]`（源码逐行可核或本报告内实测）/ `[实测]`（/tmp 探针驱动真实项目类得到，附数据）/ `[部分验证]`（有证据但覆盖不全）/ `[未实测+原因]` / `[已发现问题]` / `[与P6文档不一致]`。
> 数据来源缩写：
> - **S1** = 指定源码逐行阅读：`planning/{GridSearchPlanner,GridSpec,PathResult,SearchContext,SearchStatistics,Heuristics,GridNeighborGenerator,SearchBudget,SearchAlgorithm}.java`、`trajectory/{TimeAwarePlanner,TrajectoryGenerator,VelocityProfile,Trajectory,TrajectoryPoint}.java`、`movement/{MovementProfile,PlanningState}.java`、`api/GeoPath3D.java`；旁证 `api/{PlannerRequest,PlannerRequestBuilder}.java`、`validation/{ProfileMotionChecker,PathValidator,MoveCheck}.java`、`environment/{EnvironmentSnapshot,CollisionWorld}.java`、`benchmark/Scenario.java`。
> - **S2** = 第六阶段文档：`PHASE6-REPORT.md`、`PHASE6-STATE-SPACE.md`、`PHASE6-ALGORITHMS.md`、`PHASE6-ARCHITECTURE-AUDIT.md`、`PHASE6-CORRECTNESS-REVIEW.md`、`PHASE6-TRAJECTORY.md`。
> - **S3** = `/tmp/gp7-audit/` 下 4 个探针（驱动真实项目类，非模拟）：`ArchAuditProbe.java`、`MemProbe.java`、`TimeConsistencyProbe.java`、`TimeConsistency2.java`；输出见本文对应小节。
> - **S4** = `git status --short` / `git ls-files` / `stat` 时区分支核对。

---

## 1. 当前实现的数学模型（逐项：状态数量来源 / 每状态内存 / 每状态后继数 / 重复状态比例 / CCD 调用次数 / OPEN 最大规模 / 终止时剩余状态数）

### 1.1 状态数量来源 `[已验证]` + `[实测]`

当前主规划器 `GridSearchPlanner` 的状态 = **格点 cell 三维坐标 + 2 个虚拟节点**（S1 `GridSearchPlanner.java:42-56,124-131`；`key()` 在 `:53-55` 只对 cell 三维坐标编码）。状态空间上界由 `GridSpec`（origin + 各轴分辨率 + bounds）决定，`GridSpec.toCell` 用 `round((p-origin)/res)`，`GridSpec.inBounds` 用 `bounds.contains(toWorld(i))`（S1 `GridSpec.java:32-46`）。

- **理论上界**（按 `Scenario.nodeDims()`/`nodeCount()` 的闭区间公式 `floor((max-min)/res)+1`，S1 `Scenario.java:57-64`）在 S3 SEC1 实测：世界 `AABB(0,-2,0,32,16,32)` 下：

| 分辨率 | 格点维数 | 格点总数 | 加 2 虚拟节点 |
|---|---|---|---|
| res=1.0 | 33×19×33 | 20,691 | 20,693 |
| res=0.5 | 65×37×65 | 156,325 | 156,327 |
| res=0.4 | 81×46×81 | 301,806 | 301,808 |
| res=0.2 | 161×91×161 | 2,358,811 | 2,358,813 |

- **实际探索状态数**由 `SearchStatistics.discoveredNodes()` 给出（每 `tryDiscover()` 成功 +1，S1 `SearchContext.java:67-73`）。S3 SEC3 实测（60 随机障碍 + 6 横墙，res=0.5，ASTAR，起终点 `(1.5,0,1.5)→(29.5,0,29.5)`）：**discovered=2230**，仅占格点上界 156,325 的 **1.43%**。更大场景 S3 MemProbe（150 障碍，res=0.5，40×12×40 世界）：**discovered=6294**。
- 注意：TimeAwarePlanner 是**另一套状态定义**：`(cell, heading∈0..7)`（S1 `TimeAwarePlanner.java:28,55`），格点数 ×8；但它是独立原型，不是主规划器状态（见 §2.11）。

### 1.2 每状态内存 `[实测：粗略堆增量]` + `[未实测+原因：精确对象大小]`

- **静态字段核算** `[已验证]`：S1 `GridSearchPlanner.java:42-56` 的 `Node` 含 `pos:Vector3`（12B 对象头 + 3×8B double = 36→40B 对齐）、`cell:int[]`（16B 头 + 12B = 28→32B 对齐）、`g:double`（8B）、`parent:Node` 引用（压缩 oop 4B）、`closed/virtual:boolean`（各 1B）、`seq:long`（8B）。`OpenEntry`（`:63-73`）含 `node` 引用 + f/g/seq，约 40B。`nodes` 是 `HashMap<String,Node>`，key 为 `"x,y,z"` 字符串（约 40-48B）+ HashMap.Entry（约 32B）。**估算下界约 190B/状态**（Node + Vector3 + cell 数组 + key + entry），OpenEntry 再计约 40B。这是字段核算，非堆转储。
- **堆增量实测** `[实测]`（S3 MemProbe，`-Xmx512m`，warmup 后 `System.gc()`，测 `totalMemory()-freeMemory()` 差值，150 障碍 res=0.5 场景）：expanded=3236、discovered=6294、frontierPeak=7654 时，**堆增量 26,624 KB ≈ 26 MB，折合 ~4,332 B/状态**。该数字**包含所有瞬时对象**（`OpenEntry`、邻居列表、`MoveCheck`、碰撞查询临时对象、字符串 key、被替换的旧 g 条目等），**不是**"每状态常驻内存"，也不是堆转储。
- **精确每状态常驻字节数 `[未实测+原因]`**：JDK 21 无内建 `Instrumentation.getObjectSize`，本环境未引入 JOL/堆转储工具（不能为审计改项目依赖）；`Node`/`OpenEntry`/`inOpen` 是 `plan()` 私有局部变量（S1 `:124-166`），无公开钩子可按状态分类对象图。故只给字段核算下界与含瞬时对象的粗堆增量，二者不混用。

### 1.3 每状态后继数 `[已验证]` + `[实测]`

- **理论**：主循环对每状态枚举 26 邻居（`dx,dy,dz ∈ {-1,0,1}` 排除 0，S1 `GridSearchPlanner.java:237-245`），边界外由 `grid.inBounds` 剪掉；每个合法邻居先 `ctx.checkMove` 再 `incGeneratedEdges()`（`:249-252`）。抽象 `GridNeighborGenerator.generate` 同样 26 邻域（可经 `includeVertical/includeDiagonals` 关闭，S1 `GridNeighborGenerator.java:33-49`）。
- **实测**（S3 SEC3）：expanded=827 时 `generatedEdges=13889`，**平均生成边 = 13889/827 ≈ 16.8 条/扩展状态**（含被 `!edge.allowed()` 拒绝的；边界与障碍已剪掉）。每扩展状态实际 `checkMove` 次数另见 §1.5。
- 虚拟起点有 `nearbyGridPoints(start,1)` 即 27 个邻近格点（含自身，S1 `:136` / `GridNeighborGenerator.java:52-60`），逐条 `checkMove` 建初始边；虚拟终点边在扩展时 on-the-fly 检测（`:214-229`）。

### 1.4 重复状态比例 `[实测：代理指标]` + `[未实测+原因：精确重复率]`

- **代理指标** `[实测]`（S3 SEC4）：`generatedEdges=13889`、`discovered=2230`，比值 **6.23 条生成边 / 唯一发现状态**。即同一 cell 被不同前驱重复到达约 6.23 次（含 26 邻域对称边、被 `gCandidate < neighbor.g` 拒绝的重复 relax）。这反映"重复到达比例很高"，但**不是**"重复状态占全部状态的百分比"。
- **精确重复状态比例 `[未实测+原因]`**：`nodes` / `inOpen` / `OpenEntry.isStale()` 的判定状态都是 `plan()` 私有局部变量（S1 `GridSearchPlanner.java:124-166,277-288`），公开 API 只暴露 `generatedEdges`/`discovered` 计数，无"某 cell 被重访次数"统计。要精确测需改源码加计数或反射私有局部（后者 Java 不可能），本阶段禁止改源码，故不给虚构百分比。

### 1.5 CCD 调用次数 `[实测]`

- 路径：每次 `ctx.checkMove` → `SearchContext.checkMove` → `countCollisionCheck(r.collisionChecks())`（S1 `SearchContext.java:92-97`）→ `ProfileMotionChecker.check`（`validation/ProfileMotionChecker.java:43-87`）逐 chunk：`world.testCollision` 1 次 + 对 `world.queryAabb(swept)` 内每个障碍 `ccd.sweep` 1 次（`:70-82`）。`MoveCheck.collisionChecks` 累积这些原始计数。统计落在 `SearchStatistics.collisionChecks`（`addCollisionChecks`，S1 `SearchStatistics.java:15`）。
- **实测**（S3 SEC3）：`collisionChecks=18996`（对 expanded=827、generatedEdges=13889）。**实测**（S3 MemProbe）：`cc=80946`（对 expanded=3236、genEdges=49764）。
- 独立的 `losChecks`（`incLosChecks`）统计 Lazy Theta* 父边校验与终点直连检测：S3 SEC3 ASTAR 的 `losChecks=827`，恰等于 expanded（每次扩展做一次 `current→goal` 检测，S1 `:215-217`）。

### 1.6 OPEN 最大规模 `[实测]`

- `SearchStatistics.observeFrontier(open.size())` 在每轮循环开头（`:170`）与每次 relax 入队后（`:287`）采样，`frontierPeak` 取最大（S1 `SearchStatistics.java:18`）。`SearchContext.observeFrontier` 同时做 `maxFrontierEntries` 预算守卫（S1 `SearchContext.java:75-80`）。
- **实测**（S3 SEC3）：`frontierPeak=2607`。**实测**（S3 MemProbe）：`frontierPeak=7654`。这是 PriorityQueue 条目数（含陈旧条目，因为 `isStale()` 惰性删除，S1 `:63-73,181`），非唯一状态数。

### 1.7 搜索终止时剩余状态数 `[实测：上界]` + `[未实测+原因：精确值]`

- 主循环终止有三种出口：`open` 空 / 最优停止 `fMin >= bestGoalCost`（`:175-179`）/ 预算或取消 `aborted`（`:169-171,248,290-292`）。
- **精确 OPEN 剩余条目数 `[未实测+原因]`**：`open` 是 `plan()` 局部变量（S1 `:154`），无公开钩子读取终止瞬间大小；`frontierPeak` 只是峰值，不是终值。
- **上界代理** `[实测]`：`discovered - expanded`。S3 SEC3：`2230 - 827 = 1403`。该值把"被更优 g 替换的旧发现"也计入，是终止时未扩展状态数的**上界**，不是 OPEN 精确条目数（陈旧条目仍占位）。

### 1.8 数学模型小结表（每条标状态 + 数据来源）

| 量 | 值/公式 | 状态 | 数据来源 |
|---|---|---|---|
| 状态数量来源 | 格点 cell 三维坐标 + 2 虚拟节点；上界 `∏(⌊Lᵢ/δᵢ⌋+1)` | `[已验证]` | S1 `GridSearchPlanner.java:42-55,124-131`、`GridSpec.java:32-46`、`Scenario.java:57-64` |
| 状态空间上界（给定世界） | res=0.5 → 156,325 格点；res=0.2 → 2,358,811 | `[实测]` | S3 SEC1 |
| 每状态内存 | 字段核算 ~190B 下界；粗堆增量 ~4,332B/状态（含瞬时对象） | `[已验证]`+`[实测]` | S1 `:42-73`、S3 MemProbe |
| 精确常驻字节 | 未实测 | `[未实测+原因]` | 无 JOL/堆转储；私有局部变量无钩子 |
| 每状态后继数 | 理论 ≤26；实测生成边 16.8/扩展状态 | `[已验证]`+`[实测]` | S1 `:237-252`、S3 SEC3 |
| 重复状态比例 | 生成边/发现状态 = 6.23；精确重复率未实测 | `[实测:代理]`+`[未实测+原因]` | S3 SEC4、S1 `:124-166` |
| CCD 调用次数 | 18,996（小场景）/ 80,946（大场景） | `[实测]` | S1 `SearchContext.java:92-97`、`ProfileMotionChecker.java:43-87`、S3 SEC3/MemProbe |
| OPEN 最大规模 | 2,607 / 7,654 条目（含陈旧） | `[实测]` | S1 `:170,287`、`SearchStatistics.java:18`、S3 SEC3/MemProbe |
| 终止时剩余状态数 | 上界 1,403（= discovered−expanded）；精确 OPEN 未实测 | `[实测:上界]`+`[未实测+原因]` | S3 SEC3、S1 `:154` |

---

## 2. 沿调用链逐环节结论（与第六阶段文档描述是否一致）

主链：`Planner → State representation → Neighbor generation → Transition validation → Cost → Heuristic → OPEN queue → Duplicate detection → Dominance/pruning → Goal termination → Path reconstruction → Trajectory validation`。

### 2.1 Planner（入口）`[已验证]` `[与P6文档一致]`
`GeoPath3D.plan(request)` 每查询 `request.newContext()` 新建 `SearchContext`，再 `new GridSearchPlanner(algorithm, grid, useOctile).plan(ctx, start, goal, validator)`（S1 `GeoPath3D.java:35-39`、`PlannerRequest.java:59-61`）。`GeoPath3D` 实例仅持有 `policy`，可重入（S1 `:19-23`）。与 S2 `PHASE6-ARCHITECTURE-AUDIT §1.1` 一致。

### 2.2 State representation `[已验证]` `[与P6文档一致]`
`Node` 仅存 `pos/cell/g/parent/closed/virtual/seq`，无速度/时间/朝向/相位（S1 `:42-56`）；抽象 `PlanningState` 只有 `position`（S1 `PlanningState.java:6`）。与 S2 `PHASE6-ARCHITECTURE-AUDIT Q1` 完全一致。

### 2.3 Neighbor generation `[已验证]` `[与P6文档一致]`
主循环内联 26 邻域（S1 `:237-245`）；`GridNeighborGenerator` 同样 26 邻域且可开关垂直/对角（S1 `GridNeighborGenerator.java:33-49`）；虚拟起点 27 邻近格点（`:52-60`）。与 S2 `PHASE6-ARCHITECTURE-AUDIT §1.1` 一致。

### 2.4 Transition validation `[已验证]` `[一致，但补一处P6未点明的细节]`
`ctx.checkMove` → `ProfileMotionChecker.check`：逐 chunk 做 profile 约束（水平/上下步、坡度）+ 端点 free + 扫掠 CCD（S1 `ProfileMotionChecker.java:43-87`）。**地面支撑不在搜索期检查**，只在 `PathValidator.validate` 搜索后查（S1 `PathValidator.java:105-110`）——与 S2 `PHASE6-ARCHITECTURE-AUDIT Q2` 一致。补充：Theta*/Lazy Theta* 的 parent shortcut 也经 `checkMove`（S1 `:258,195`），不是绕过 CCD。

### 2.5 Cost `[已验证]` `[与P6文档一致]`
边权 `gCandidate = current.g + edge.cost()`，`edge.cost()` = `delta.length()` 欧氏（S1 `ProfileMotionChecker.java:86`、`MoveCheck.java:5`、`GridSearchPlanner.java:275,284`）。Theta* 用 shortcuts 的欧氏长度，Lazy Theta* 在无 LOS 时用 `parent.pos.distance(neighbor.pos)` 作暂定 g（S1 `:255-273`）。与 S2 `PHASE6-STATE-SPACE §1` "边权为欧氏"一致。

### 2.6 Heuristic `[已验证]` `[与P6文档一致，但 P6 文档已过时需更新]`
`h()`（S1 `GridSearchPlanner.java:337-345`）：Dijkstra 恒 0；其余直接 `Heuristics.euclidean(n.pos, goal)`，**忽略 `useOctile` 参数**。欧氏可采纳且一致（三角不等式 + 边权欧氏）。S2 `PHASE6-ARCHITECTURE-AUDIT Q4` 已记录"useOctile 被忽略、默认 true 语义脱节"，与源码一致。**但需注意**：S2 `PHASE6-ARCHITECTURE-AUDIT` 开头（第 8 行）称 trajectory 包为"未跟踪目录"，而本基线 `d115e43` 下 `git ls-files` 确认 trajectory 5 个文件**已跟踪入版本库**（S4），这是 P6 文档相对当前基线的事实变化。

### 2.7 OPEN queue `[已验证]` `[与P6文档一致]`
`PriorityQueue<OpenEntry>` 按 `(f, seq)` 排序（S1 `:154-157`）；`OpenEntry` 入队快照不可变，`isStale()` 判 `node.g!=g || node.seq!=seq`（`:63-73,181`）——这是 P6 提到的"不可变 entry 保护堆不变式"实测代码。预算 `observeFrontier` 同时守卫峰值（S1 `SearchContext.java:75-80`）。一致。

### 2.8 Duplicate detection `[已验证]` `[一致]`
`nodes` 以 `String key()` 为唯一键（S1 `:53-55,124,141,243`）；`computeIfAbsent` 复用同 cell 节点；`gCandidate < neighbor.g` 才更新（`:277-288`）；`inOpen` 映射避免重复 `tryDiscover`（`:278`）。与 S2 `PHASE6-ARCHITECTURE-AUDIT Q6`（"按 cell 合并"）一致。

### 2.9 Dominance / pruning `[已验证]` `[一致]`
A* 的支配 = "同 cell 保留最小 g"；`closed` 后不再入队（`:247`）；陈旧条目惰性丢弃（`:181`）；Dijkstra 用 h=0 退化（`:338`）。无多目标/Pareto（S2 `PHASE6-REPORT §5` 明确暂缓），与源码一致。

### 2.10 Goal termination `[已验证]` `[一致，但有 P6 未记录的死代码/丢弃问题]`
最优停止 `fMin >= bestGoalCost - 1e-12`（S1 `:172-179`）；目标直连边在扩展时检测并更新 `bestGoalCost`（`:214-229`），**不在第一次连接时立即停**。与 S2 `PHASE6-ALGORITHMS §3` 一致。补充两点 P6 未记录：
1. `if (current == goalNode) break;`（`:231`）是**死代码**——`goalNode` 的虚拟节点从未被任何边作为邻居创建（邻居只由 `cell!=null` 的格点生成，`:233-245`），该分支永不命中。
2. `abort()` 接收 `bestGoal` 参数却忽略它（`:349-354`），预算/取消时 `partialPath` 恒为 null——即便已找到 `bestGoal` 也丢弃，不返回部分路径。

### 2.11 Path reconstruction + Trajectory validation `[已验证]` `[与P6文档一致]`
回溯 `bestGoal.parent` 链 → 去重 → 端点重锚 start/goal（S1 `:298-312`）→ `Path.of` → `validator.validate(raw)` 搜索后复验 → `PathResult.success`（`:313-322`）。`TrajectoryGenerator` 生成后也 `validator.validate(generated, true)`，失败回退到原路径 30% 速度并标 `validated=false`（S1 `TrajectoryGenerator.java:73-87`）。与 S2 `PHASE6-TRAJECTORY §2/§3` 一致。S3 SEC6 实测：空场景直线路径生成轨迹 `validated=true`、`points=2`、`duration=3.17s`。

---

## 3. 特别核查：TimeAwarePlanner 终止条件 `peek.f >= bestGoalTime` 与 h 的一致性

这是任务书点名项，逐层核查（S1 `TimeAwarePlanner.java:86-121,137`）：

### 3.1 代码事实 `[已验证]`
- 代价：`c = dist/vmax + turnWeight·|Δθ|/ωmax`（边在 `:110-113`，转向惩罚在 `g` 内）。
- 启发式：`h(p) = dist(p,goal)/vmax`（`:137`），不含转向惩罚。
- 终止判据：`open.peek().f >= bestGoalTime - 1e-12`（`:90`），其中 `f = g + h(入队时快照)`（`:58,78,118`）。
- 目标边时间：`bestGoalTime = st.g + dist(cur,goal)/vmax`（`:99-103`）——**不含目标边的转向惩罚**（`dTheta` 未计算）。

### 3.2 一致性分析 `[已验证 数学]` + `[实测]`
1. **h 可采纳性**：h 忽略转向（≥0）且用 vmax（实际 v≤vmax），故对"从当前节点到 goal 的完整代价"是下界，与 S2 `PHASE6-ALGORITHMS §2` 证明一致。因此用 h 作 OPEN 排序的 f 是标准 A*，终止判据 `fMin >= bestGoalTime` 要求 h 是"剩余到目标边成本"的下界——这里 `h(cur') = dist(cur',goal)/vmax` 确实是任意节点到 goal 的直连边时间（无转向）的下界，故**判据本身安全，不会因 h 高估而提前停**。
2. **报告时间与 f 不完全同源** `[已发现问题]`：进入 `g` 的转向惩罚是"离散 heading 间的 Δθ"（`:111-112`），而目标边 `bestGoalTime` 只加 `dist/vmax`，**未加"最后一段 heading → goal 方向"的转向惩罚**。同时 `curH` 的计算有退化处理：`start==goal` 时 `curH=0`，否则 `curH=entry.h·(2π/8)`（`:96`）——它把 heading 当成**绝对朝向角**用于转向差。
   - S3 SEC5 实测：`turnWeight=0` 时 3 个场景 `time == 可采纳下界`（gap=0.0000）；`turnWeight=5` 开空间 `time=5.3740 == LB`（因直线无转向）。
   - S3 TimeConsistency2 实测（L 型墙场景，`s=(2,0,10)→g=(16,0,10)`）：`turnWeight=1` 时报告 `time=5.7712`，最后一段 heading `-45°` 而 goal 方向 `55°`，`dTheta=100°`，按同公式**应另计 `omittedGoalTurn = 1×100°/(180°/s) ≈ 0.5556s`，但报告时间未含它**。即 `bestGoalTime`（及 Result.time）系统性少算目标末尾转向成本；`turnWeight=5/20` 时该场景连路径都验证失败（原型限制，S2 `PHASE6-ALGORITHMS §4` "候选验证失败"）。
3. **结论**：终止判据 `peek.f >= bestGoalTime` 与 h **在"h 可采纳"层面是一致的、安全的**；但 `bestGoalTime` 与目标边代价模型**不完全一致**（少算最后一段转向惩罚），导致 `Result.time()` 在转弯到达场景下是**低估的时间**，尽管它仍 ≥ 纯距离下界（S3 SEC5 全部 `gap≥0`）。S2 `PHASE6-ALGORITHMS §2` 声称"总代价 J*=Σ(t_i+turn_i)"——报告时间与这个 J* 定义在最后一段有偏差，P6 文档**未记录该偏差**。

### 3.3 其他 TimeAwarePlanner 核查 `[已验证]`
- 状态键 `Key(ix,iy,iz,h)`（`:55`）确实把 heading 入状态，与主规划器 position-only 不同——与 S2 `PHASE6-STATE-SPACE §1.2` 的"状态(cell,heading8)"一致。
- 只在 8 个水平方向扩展、同 cell 高度（`:104-107`），无垂直移动、无虚拟起终点；`start==goal` 命中后因 `h=0`、`g=0` 且首轮 `checker.check(cur,goal)` 为同点 → `bestGoalTime=0`，S3 实测 `time=0.0, success=true`。
- 终止还受 `expanded < maxExpansions` 约束（`:86`），撞预算返回失败而非部分路径（`:123`）。

---

## 4. 架构问题根因 + 修改建议（不虚构）

### A. 终止时丢弃已找到的最优目标 `[已发现问题]`
- 根因：最优停止 break 后 `bestGoal` 非空，但 `abort()`（`:349-354`）忽略 `bestGoal` 参数，`partialPath` 恒 null；`abort` 只在预算/取消时调用，正常 break 走 `:293-322` 用 `bestGoal` 重建路径，这条是好的。**真正问题**是 `:137` 的早期 abort 传 null、`:292` 的 aborted 分支即便有 `bestGoal` 也不重建，用户体验上"已找到路径却返回 BUDGET_EXCEEDED"。
- 建议：在 aborted 分支若 `bestGoal != null`，走与 `:298-322` 相同的重建+复验流程返回 `NO_PATH` 或新状态 `PARTIAL`，并在 `PathResult.diagnostics` 标注"partial from bestGoal"；不要静默丢。

### B. `goalNode` 虚拟节点是死代码 `[已发现问题]`
- 根因：`nodes.put(goalNode.key(), ...)`（`:129-131`）与 `if (current == goalNode) break;`（`:231`）从未被边触及（邻居只从 `cell!=null` 生成，`:233-245`）。目标连接完全靠 `current→goal` 的 on-the-fly edge（`:214-229`）。
- 建议：删除 `goalNode` 创建与 `:231` 分支，或在文档明确"虚拟终点只是占位，不参与搜索"，避免误导维护者以为存在终点扩展语义。

### C. 统计接口不足以观测终止态 `[已发现问题 / 可观测性]`
- 根因：`SearchStatistics` 无"终止时 OPEN 大小""重复 relax 次数""唯一 cell 重访直方图"字段；这些量是 `plan()` 私有局部（S1 `:124-166`）。本审计只能给代理指标（§1.4/§1.7）。
- 建议：在 `SearchStatistics` 增 `remainingOpen` / `duplicateRelaxCount` / `staleEntryCount`，在 break 前与 relax 时各采样一次；这是纯统计 additive，不改搜索语义，能让后续阶段精确量化而非用 `generatedEdges/discovered` 代理。

### D. TimeAwarePlanner 目标边少算转向惩罚 `[已发现问题]`
- 根因：`bestGoalTime = st.g + dist(cur,goal)/vmax`（`:102`）未计"last heading → goal 方向"的 Δθ 惩罚（与边代价 `:110-113` 的公式不一致）。S3 TimeConsistency2 实测 `tw=1` 时漏算约 0.5556s。
- 建议：目标边也按同公式计费——用 `curH`（或 `e.key.h()`）算 `goalDir=atan2(goal−cur)` 的离散 heading，`dTheta`，加 `turnWeight·dTheta/ωmax`；同时把 `h()` 相应保持为距离下界即可（忽略目标转向仍可采纳）。改后需补回归：验证 `Result.time()` 等于逐段复算的 J*。

### E. `useOctile` 接受却忽略 + 默认 true 语义脱节 `[已发现问题，P6 已记录，本阶段确认仍存在]`
- 根因：`h()` 硬编码欧氏（`:337-345`），`PlannerRequestBuilder` 默认 `useOctile=true`（S1 `PlannerRequestBuilder.java:19`），公共 API 默认语义与实现脱节；历史上 octile 因高估目标直连边导致 4/120 次优（S2 `PHASE6-ARCHITECTURE-AUDIT B`）。
- 建议：二选一——① 废弃 `useOctile`，builder 默认改 false；② 保留但停止判据改用独立的欧氏距离下界 `‖peek.pos−goal‖`，与 h 解耦。补一条 `useOctile=true` 的公共 API 回归（现 `PlannerTest` 全 false）。

### F. 地面支撑搜索期缺失 → 搜索成功但整体验证 INTERNAL_ERROR `[已发现问题，P6 已记录，本阶段确认仍存在]`
- 根因：`SearchContext.checkMove` 只委托 `ProfileMotionChecker.check`（无支撑判定），支撑只在 `PathValidator.validate` 搜索后查（S1 `ProfileMotionChecker.java:43-87`、`PathValidator.java:105-110`），失败触发 `INTERNAL_ERROR`（`:315-319`）。
- 建议：把 `SupportModel.unsupportedFraction` 以可选策略注入搜索期 checker，或把"搜索后支撑失败"从 `INTERNAL_ERROR` 降级为明确 `NO_PATH` 原因；保持单一约束定义源。

### G. 每状态内存与精确重复率无法从公开接口测量 `[可观测性限制]`
- 根因：见 §1.2/§1.4；无 JOL/堆转储、私有局部无钩子。
- 建议：若第七阶段后续需要精确模型，允许加一个编译期可选 `-Dgp3.deepStats` 统计钩子（不改默认行为），或离线用 JOL 一次（不进项目依赖）。在拿到前，所有"每状态常驻字节/精确重复率"必须标未实测，不得用含瞬时对象的堆增量冒充。

---

## 5. 与第六阶段文档一致性总表

| 环节 | 本阶段结论 | 与 P6 文档 | 数据来源 |
|---|---|---|---|
| Planner 入口/每查询独立 Context | 一致 | 一致 | S1 `GeoPath3D.java:35-39`、`PlannerRequest.java:59-61`；S2 ARCH-AUDIT §1.1 |
| State = 位置-only（+2 虚拟） | 一致 | 一致 | S1 `:42-56`；S2 Q1 |
| Neighbor = 26 邻域 | 一致（实测 16.8 边/扩展） | 一致 | S1 `:237-252`；S3 SEC3 |
| Transition = profile+CCD，支撑仅搜索后 | 一致 | 一致 | S1 `ProfileMotionChecker.java:43-87`；S2 Q2 |
| Cost = 欧氏长度 | 一致 | 一致 | S1 `:275,284`；S2 STATE-SPACE §1 |
| h = 欧氏、useOctile 忽略 | 一致（问题仍在） | 一致（P6 已记录） | S1 `:337-345`；S2 Q4 |
| OPEN = 不可变 entry + seq 惰性删除 | 一致 | 一致 | S1 `:63-73,154-157`；S2 §1.1 |
| Duplicate = cell key + 最小 g | 一致（代理比 6.23） | 一致 | S1 `:53-55,277-288`；S2 Q6 |
| Dominance/pruning = 最小 g + closed + 惰性陈旧 | 一致 | 一致 | S1 `:181,247,277`；S2 §1 |
| Goal termination = 最优停止 | 一致；新增发现死代码+丢弃 bestGoal | **部分不一致**（P6 未记录） | S1 `:172-179,231,349-354`；S2 ALGORITHMS §3 |
| Path reconstruction + 端点重锚 | 一致 | 一致 | S1 `:298-312`；S2 §1.1 |
| Trajectory 生成+复验+回退 | 一致（实测 validated=true） | 一致 | S1 `TrajectoryGenerator.java:73-87`；S3 SEC6；S2 TRAJECTORY §2 |
| TimeAware 终止判据 vs h | 判据安全；但目标边少算转向 | **不一致**（P6 证明未覆盖末尾转向） | S1 `TimeAwarePlanner.java:90,102,137`；S3 SEC5/TC2；S2 ALGORITHMS §2 |
| trajectory 包跟踪状态 | 当前基线已跟踪（5 文件） | **事实变化**（P6 称未跟踪） | S4 `git ls-files`；S2 ARCH-AUDIT 第 8/18 行 |

---

## 6. 状态与数据真实性声明

- 本文所有标 `[实测]` 的数字均来自 S3 四个 `/tmp` 探针的真实运行（驱动 `/tmp/gp3-out` 中当前基线编译的项目类），命令：`javac -proc:none -Xlint:none -cp /tmp/gp3-out -d /tmp/gp7-audit <Probe>.java && java -Xmx512m -cp /tmp/gp3-out:/tmp/gp7-audit <Probe>`。探针不改变项目源码、不写项目目录。
- 标 `[未实测+原因]` 的项（精确每状态常驻字节、精确重复状态比例、终止时 OPEN 精确条目数）已给出不能测的具体原因，未用估算冒充实测。
- 估算值（~190B/状态字段核算）与含瞬时对象的粗堆增量（~4,332B/状态）明确标注为估算/噪声值，不作为精确模型。
- 未运行完整测试套件（本阶段聚焦架构审计，且禁止改源码；99/99 是 S2 P6 的既有结论，本阶段未复跑，故不写为本阶段实测）。
- 未推 git、未改其它文件；`git status` 保持与任务开始时一致（仅原有未跟踪测试文件）。
