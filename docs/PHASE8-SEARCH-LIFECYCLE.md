# 第八阶段：搜索生命周期审计报告

> 范围声明：本文只审计当前工作副本的真实源码行为，且只写本文件；不改源码、不改其它文件、不推 git。
> 基线：`c4fcacd`（任务开始时 `git rev-parse --short HEAD` 一致）。本文的源码行号**全部指该基线的已提交源码**（即 `git show HEAD:<file>` 的内容；已与 `read` 结果逐行核对一致）。
> 环境：JDK 21.0.13.1，手机 proot ≤3G 内存，禁止 Gradle daemon；复用已编译主类 `/tmp/gp3-out`（`GridSearchPlanner.class` 时间戳晚于全部 `src/main/java`，确认已编译）。所有实验程序与输出写在 `/tmp/gp8-lifecycle/`，`java -Xmx512m`，未触碰项目源码。
> 状态标记：`[已验证]`（源码逐行可核）/ `[实测]`（/tmp 探针驱动真实项目类得到，附数据）/ `[未执行+原因]` / `[已发现问题]` / `[与并行修改不一致]`。
> 数据来源缩写：
> - **S1** = 指定源码逐行阅读：`planning/{GridSearchPlanner,SearchContext,SearchBudget,PathResult,PathStatus,CancellationToken,SearchStatistics,DirectPathPlanner,PlannerRequest}.java`、`trajectory/TimeAwarePlanner.java`、`api/GeoPath3D.java`、`validation/{PathValidator,MoveCheck,MotionChecker,ValidationResult}.java`。
> - **S2** = 参考文档：`docs/PHASE7-REPORT.md`、`docs/PHASE7-ARCHITECTURE-AUDIT.md`。
> - **S3** = `/tmp/gp8-lifecycle/AbortProbe.java` 探针（驱动 `/tmp/gp3-out` 中真实项目类）。见 §0 基线漂移说明。

---

## 0. 基线漂移说明（重要，影响证据可复现性）`[已验证]`

审计过程中（写完探针并编译时）发现**工作副本已被并行任务修改**，与任务给定的基线 `c4fcacd` 不一致：

| 文件 | 基线 c4fcacd | 当前工作副本（并行修改） |
|---|---|---|
| `PathStatus.java` | 8 个枚举值，无 `PARTIAL`（S1 `PathStatus.java:4-13`） | 新增 `PARTIAL`（+注释） |
| `PathResult.java` | 6 字段，无 `partial()` 工厂、无 terminate/optimal 字段（S1 `PathResult.java:11-45`） | 新增 `partial()`、`terminationReason`、`solutionValidated`、`searchCompleted`、`optimalityProven`，`success()` 改为 `SUCCESS||PARTIAL` |
| `GridSearchPlanner.java` | `abort(...5参数)` 忽略 bestGoal；无 `reconstruct()` 方法（S1 `:349-354`） | `abort(...7参数)` 接收 start/goal/profile/validator，新增 `reconstruct()`，`PathResult.partial(...)` |

`/tmp/gp3-out` 中的 `.class` 时间戳晚于这些修改，因此 **S3 探针实际跑的是并行修改后的类，不是基线类**。这一点在 §2 特别核查中如实标注：基线结论以 S1 源码为准，S3 只作为"该问题已被并行任务修复"的旁证，不作为基线行为的实测。本文不采信并行修改内容作为基线事实。

---

## 1. 沿链路逐环节审计 + 任务书 3.1 的 8 个问题

主链：`Planner(GeoPath3D) → Context(SearchContext) → Budget → OPEN → Goal → bestGoal → Abort → Reconstruct → Validator → PathResult`。逐环节标状态与源码行号依据（均指基线 c4fcacd）。

### 1.0 链路骨架 `[已验证]`

- **Planner**：`GeoPath3D.plan(request)` 每查询 `request.newContext()` 新建 `SearchContext`，再 `new GridSearchPlanner(...).plan(ctx, start, goal, validator)`（S1 `GeoPath3D.java:35-39`；`PlannerRequest.java:59-61`）。`GeoPath3D` 实例仅持 `policy`，可重入（`:19-23`）。
- **Context**：所有预算计数、取消标志、统计均在 `SearchContext`（S1 `SearchContext.java:16-113`）；`checkMove` 先 `checkStop()` 再委托 checker（`:92-97`）。
- **Budget**：5 个硬上限 `maxElapsedNanos/maxExpandedNodes/maxCollisionChecks/maxDiscoveredNodes/maxFrontierEntries`（S1 `SearchBudget.java:5-22`）；`unlimited()` 用 `Long.MAX_VALUE/4` 与 `Integer.MAX_VALUE`（`:24-26`）。
- **OPEN**：`PriorityQueue<OpenEntry>` 按 `(f, seq)` 排序（S1 `GridSearchPlanner.java:154-157`）；不可变 entry 入队快照，`isStale()` 判 `node.g!=g || node.seq!=seq`（`:63-73,181`）。
- **Goal / bestGoal**：目标直连边在扩展时 on-the-fly 检测，命中则更新 `bestGoalCost/bestGoal`（S1 `:214-229`）；`bestGoal` 是"目前见到最好的完整候选"的唯一持有者（`:163-164,220-223`）。
- **Abort**：任何 stop 信号走 `abort()`（S1 `:137,292,349-354`）。
- **Reconstruct**：回溯 `bestGoal.parent` → 去重 → 端点重锚 → `Path.of`（S1 `:298-313`）。
- **Validator**：`validator.validate(raw)` 搜索后复验（S1 `:314`；`PathValidator.java:47-114`）。
- **PathResult**：`success()` 只由复验通过路径调用（`:322`）；`failure()` 承载失败态与诊断（`:84,91,96,102,117,151,295,317,352`）。

### 1.1 问题1：首次"发现"目标发生在哪里？`[已验证]`

- 代码中不存在独立的"首次发现目标"事件。目标不是被"发现"为 OPEN 节点，而是在每次扩展一个非虚拟节点时，通过 `ctx.checkMove(current.pos, goal)` 尝试直连边（S1 `:215-218`）。这条边在**扩展阶段**才求值（虚拟终点 `goalNode` 从不入队，见 §2.3）。
- 第一次直连成功即设置 `bestGoal = current`（S1 `:220-223`），但它**不触发停止**——源码注释明说 "Do NOT stop on first goal connection"（`:224-226`）。
- 结论：首次"发现目标"= 首次扩展出可直连 goal 的格点；首次完整路径候选 = 该时刻的 `bestGoal`。

### 1.2 问题2：首次"完整路径"何时形成？`[已验证]`

- 完整路径不是 `bestGoal` 本身，而是回溯 `bestGoal.parent` 链 + 重锚 start/goal 后的 `clean` 列表（S1 `:298-312`）。在搜索过程中只维护 `bestGoal` 节点指针与 `bestGoalCost`（`:220-223`），**不构造完整 Path 对象**。
- 首次完整 Path 对象在循环结束后 `:313` 才 `Path.of(clean, ...)` 形成；零长/直达快路径例外（`:99,108`）。
- 因此"首次找到完整候选"在内存中发生在 `:220-223`（节点链闭合），但"可验证的完整路径"只在终止后重建时出现。

### 1.3 问题3：何时停止？`[已验证]`

主循环 `:169-291` 有三种正常/异常出口：

1. **OPEN 空**：`while(!open.isEmpty())` 自然结束（`:169`）。
2. **最优停止**：`bestGoal != null` 且 `fMin = open.peek().f >= bestGoalCost - 1e-12` 时 `break`（`:172-179`）——不再扩展，走 `:293-322` 重建复验。
3. **中止（abort）**：由以下任一置 `aborted=true` 并 `break`：
   - `observeFrontier` 超限（`:170`、`:287` → `SearchContext.java:75-79`）
   - `checkStop()` 真（`:171`、`:248` → 取消或预算，见 §1.5）
   - `tryExpand()` 假（`:209` → `SearchContext.java:61-65`）
   - `tryDiscover()` 假（`:279` → `SearchContext.java:67-73`）
   - 内层 for 结束后 `if(aborted) break`（`:290`）
   - 早段虚拟起点连接循环：`if(ctx.checkStop()) return abort(..., null)`（`:137`）

最优停止判据的正确性依赖 `h` 是目标直连边成本的下界：欧氏 `h`（`:337-345`）满足；`useOctile` 被忽略正是为避免高估导致提前停（`:340-344` 与 S2 `PHASE7-ARCHITECTURE-AUDIT §2.6`）。

### 1.4 问题4：预算耗尽如何表现？`[已验证]`

- `SearchContext.checkStop()`：取消优先，其次 `budgetExceeded` 标志，其次 `elapsedNanos() > maxElapsedNanos`（S1 `SearchContext.java:54-59`）。
- `exceed(reason)` 只记录首次越限原因（`:106-108`）；`tryExpand/tryDiscover/observeFrontier/countCollisionCheck` 各自在对应上限触发（`:61-90`）。
- **关键行为**：`checkMove` 在 stop 状态下返回 `MoveCheck.reject(..., 0)`（`:92-93`），不抛异常，搜索以 `aborted` 路径退出，最终由 `abort()` 返回 `PathStatus.BUDGET_EXCEEDED`（`:351-352`）。预算检查优先于起终点合法性（`:81-85` 注释）。
- 结论：预算耗尽是一个**显式失败状态**，不是 NO_PATH；`diagnostics` 携带 `budgetReason`（`:352-353`）。

### 1.5 问题5：取消如何表现？`[已验证]`

- `CancellationToken` 是 `AtomicBoolean` 的协作式标志（S1 `CancellationToken.java:6-10`）。
- `checkStop()` 第一优先级是 `cancellation.isCancelled()`（S1 `SearchContext.java:55`）。`abort()` 用 `ctx.cancelled() ? CANCELLED : BUDGET_EXCEEDED` 区分（`:351`），早段 `:84` 同样区分。
- 结论：取消返回 `PathStatus.CANCELLED`；与预算共用中止通道但状态分离正确。

### 1.6 问题6：验证失败时是否尝试其他候选？`[已验证]` — 否

- **搜索期**：`bestGoal` 的选择只看 `total = current.g + toGoal.cost()` 是否更小（S1 `:219-223`）；`toGoal.allowed()` 已通过 CCD（`:217`），但**不做 PathValidator 的支撑/最终复验**。所以"验证失败的候选"不会在搜索期被识别，自然也没有"换下一个候选"的逻辑。
- **终止后唯一一次复验**：`:314` 对重建路径 `validator.validate(raw)`，**若失败直接返回 `INTERNAL_ERROR`（`:315-319`），不回溯任何次优 `bestGoal` 候选**（没有"候选列表"，只有一个 `bestGoal`）。
- **直达快路径**：`:106-113` 直达边 `direct.allowed()` 后做一次 `validator.validate(p)`，失败就落入网格搜索（不是"尝试其他候选"，而是换算法）；`DIRECT` 算法下直接 NO_PATH（`:115-118`）。
- **TimeAwarePlanner 旁证**：`validate(raw,true)` 失败直接 `Result(...,false,"generated path failed validation")`（S1 `TimeAwarePlanner.java:138-140`），同样不尝试其他候选。
- 结论：**基线代码在验证失败时不尝试其他候选**。这是 P7-F/S2 §4-F 记录的"支撑只在搜索后验证 → 成功搜索落 INTERNAL_ERROR"问题的根因：支撑约束未进入搜索期 checker（S1 `ProfileMotionChecker.check`），最佳候选本身可能在最终复验时失败。

### 1.7 问题7：搜索未结束时是否返回路径？`[已验证]` — 否（基线）

- 所有 `abort()` 调用点都返回 `PathResult.failure(status, null, ...)`（S1 `:137,292,349-354`），`partialPath` 参数恒为 `null`；正常成功返回 `:322` 只在循环**非 aborted 退出**后发生。
- 因此基线中"搜索未结束（预算/取消中止）"与"返回路径"互斥：要么完整结束 + SUCCESS，要么中止 + 无路径（CANCELLED/BUDGET_EXCEEDED）。即便中止时 `bestGoal != null`（已找到完整候选）也被丢弃，见 §2.1。

### 1.8 问题8：找到路径但未证明最优时如何表达？`[已验证]` — 基线无法表达

- 基线的 `PathStatus`（S1 `:4-13`）只有 `SUCCESS, NO_PATH, START_BLOCKED, GOAL_BLOCKED, INVALID_INPUT, CANCELLED, BUDGET_EXCEEDED, INTERNAL_ERROR`，**没有 PARTIAL**；`PathResult`（`:11-45`）也没有"是否最优/是否搜索完成"字段。
- 基线唯一返回路径的 `success()`（`:29-31`）同时被用于"直达快路径"（未做最优性证明，`:106-113`）和"最优停止的 A* 结果"（`:175-179`），二者都标 SUCCESS——**语义上把"未证明最优的可行路径"和"证明最优的路径"混为一谈**。
- 结论：基线没有表达"找到路径但最优性未证明"的结构；这是任务书 3.2/3.3 要新增 `PARTIAL` 与状态语义的根因（见 §3）。

---

## 2. 特别核查

### 2.1 abort() 的真实调用链与 bestGoal 是否真被丢弃 `[已验证]`

真实调用链（基线）：

| 调用点 | 触发条件 | 传入 bestGoal | 返回 |
|---|---|---|---|
| S1 `:137` | 虚拟起点连接循环里 `checkStop()` | `null`（显式） | `abort()` → CANCELLED/BUDGET_EXCEEDED，`partialPath=null` |
| S1 `:292` | 主循环置 `aborted=true` 后 | 当前 `bestGoal`（可能非空） | `abort()` → CANCELLED/BUDGET_EXCEEDED，`partialPath=null` |

`abort()` 本体（S1 `:349-354`）：
```
349: private PathResult abort(... , Node bestGoal) {
350:     ctx.finish();
351:     PathStatus status = ctx.cancelled() ? CANCELLED : BUDGET_EXCEEDED;
352:     return PathResult.failure(status, null, stats, revision, ...);
353: }
```
- **确认**：`bestGoal` 形参在函数体内**完全未使用**（`:349-354` 无任何引用）；`failure()` 的第二参数（partialPath）硬编码为 `null`。所以**基线中 bestGoal 确确实实被丢弃**。
- 影响：中断发生时，即使 `:220-223` 已经记录了可到达 goal 的完整节点链，用户仍只得到 `BUDGET_EXCEEDED/CANCELLED` 且 `partialPath=null`——与 S2 `PHASE7-REPORT §2.1`、`PHASE7-ARCHITECTURE-AUDIT §4-A` 的发现一致。
- **旁证（非基线）**：S3 探针在并行修改后类上运行，注入"第一次 goal 直连成功即 cancel"的 checker，得到 `status=PARTIAL, path=<non-null>, partialPath=null, expanded=33, reason=[cancelled; path validated but optimality not proven]`（`/tmp/gp8-lifecycle/AbortProbe.java`，运行日志见 §6）。这说明并行任务已把"abort 丢弃 bestGoal"修复为"重建+复验后返回 PARTIAL"；但该行为**不属于基线 c4fcacd**，按 §0 仅作旁证。

### 2.2 首解验证失败时是否尝试其他候选 `[已验证]` — 否

见 §1.6。补一条反证路径：基线 `bestGoal` 只有一个指针（S1 `:163`），没有候选集合；`goalClosed` 布尔（`:165,227`）只被写、从未被读，即使逻辑上想"换候选"也没有第二候选可换。`INTERNAL_ERROR`（`:317`）是死胡同，不重试。

### 2.3 goalNode 死代码是否属实 `[已验证]` — 属实

- `goalNode` 在 S1 `:129-131` 创建为虚拟节点并 `nodes.put(goalNode.key(), goalNode)`。
- 邻居生成只在 `current.cell != null` 时展开 26 个格点（S1 `:233-245`）；`goalNode.cell == null`（`:129-130`），永远不会被当作邻居生成；起点连接也只连 `nearbyGridPoints(start,1)` 的格点（`:136-147`）。
- `if (current == goalNode) break;`（S1 `:231`）位于"目标直连检测"之后、"邻居展开"之前。由于 `goalNode` 从未入过 OPEN，也从未被 `computeIfAbsent` 以同一对象返回（即使 `key()` 碰巧相同，`computeIfAbsent` 返回的是已存的虚拟对象，而 OpenEntry 的 `node` 来自格点 `computeIfAbsent`，`:243`，两者不会相等），**该分支永不命中**。
- 结论：审计说"`if(current==goalNode)break` 不可达"**属实**；目标终止完全靠 `bestGoal` + 最优停止（`:172-179,214-229`），`goalNode` 只是占位死代码。与 S2 `PHASE7-ARCHITECTURE-AUDIT §2.10/§4-B` 一致。

---

## 3. 统一结果状态语义 + 最小必要结果结构字段

> 以下为**建议规范**（任务书 3.2/3.4），不是基线现状。基线 Gap 已在 §1.8 说明。

### 3.1 状态语义表（建议）

| 状态 | 含义 | path() | partialPath() | 搜索完成? | 最优性已证明? |
|---|---|---|---|---|---|
| `SUCCESS` | 搜索按最优停止/OPEN 耗尽正常结束，且复验通过；路径为最优（在所用启发式与代价模型下） | 已验证路径 | null | 是 | 是 |
| `PARTIAL` | 找到一个**已通过完整复验**的路径，但搜索因预算/取消中止或未走到最优停止；最优性未证明 | 已验证路径 | null（或保留供诊断） | 否 | 否 |
| `NO_PATH` | 搜索在空间/预算独立意义上穷尽且未找到任何可到 goal 的完整候选；或直达/零长路径验证失败 | null | 可放失败候选供诊断 | 是（空间穷尽） | 不适用 |
| `BUDGET_EXCEEDED` | 因任一 `SearchBudget` 上限中止；如果有已验证候选，应优先用 `PARTIAL` 表达 | null | 可放未验证候选 | 否 | 否 |
| `CANCELLED` | 用户取消中止；如果有已验证候选，应优先用 `PARTIAL` 表达 | null | 可放未验证候选 | 否 | 否 |
| `INVALID_INPUT` | 请求字段非法/起终点越界等（基线由 `PlannerRequest` 构造异常/`START_BLOCKED`/`GOAL_BLOCKED` 分担，见 §3.3） | null | null | 不适用 | 不适用 |
| `START_BLOCKED` / `GOAL_BLOCKED` | 起/终点在碰撞或边界上不合法（S1 `:88-97`） | null | null | 不适用 | 不适用 |
| `INTERNAL_ERROR` | 规划出的路径搜索后复验失败（基线 `:315-319`）；语义上更接近"搜索器产出错误"而非"无路" | 可放失败原始路径 | — | 否 | 否 |

建议的判定优先级（与 S1 `:81-85` 的"取消/预算优先于分类"一致）：`CANCELLED > BUDGET_EXCEEDED > PARTIAL(有已验证候选) > SUCCESS > NO_PATH > 输入类 > INTERNAL_ERROR`。

### 3.2 最小必要结果结构字段（不加无意义字段）

基线 `PathResult` 已有 6 字段（S1 `PathResult.java:12-17`）：`status, path, partialPath, statistics, environmentRevision, diagnostics`——这套字段**足够**，不必膨胀。为区分 §1.8 的语义混淆，最小增量建议**只加 2 个布尔 + 1 个枚举字符串**：

| 字段 | 类型 | 必要性 | 说明 |
|---|---|---|---|
| `searchCompleted` | boolean | 必要 | 区分"搜索正常结束"与"中止"；SUCCESS=true，PARTIAL=false |
| `optimalityProven` | boolean | 必要 | 区分"已证最优"与"仅可行"；只有 SUCCESS 才 true |
| `terminationReason` | String/enum | 必要（低优先） | 记录具体终止出口（OPEN 空 / 最优停止 / maxExpanded / cancel / CCD 上限），当前只能从 `diagnostics` 文本推断 |

不新增的字段（避免无意义膨胀）：`bestGoalCost`（对调用者无决策价值，且只在 SUCCESS 时有意义，可放 diagnostics）、`elapsedNanos`（已在 `statistics()`）、`expandedNodes`（同上）、`candidateCount`（基线无候选集合，造出来是假数据）、`isOptimalPath` 之类重复布尔（与 `optimalityProven` 冗余）。
`partialPath` 字段在基线已存在但恒为 null（仅 `:102,317` 放过失败原始路径）；建议语义固定为"未通过验证的失败候选"，**不承载 PARTIAL 的主路径**（PARTIAL 主路径放 `path()`，因为它是已验证可执行的）。

> 并行修改对照：§0 中并行任务给 `PathResult` 加了 `solutionValidated/searchCompleted/optimalityProven/terminationReason` 四个字段并把 `success()` 扩为 `SUCCESS||PARTIAL`。其中 `searchCompleted/optimalityProven/terminationReason` 与本节最小建议吻合；`solutionValidated` 可省（PARTIAL/SUCCESS 的 `path()` 按定义即已验证，失败态无 path），属于"多加的字段"，但无害。`success()` 扩为含 PARTIAL 值得商榷：会让"PARTIAL 是否被当作可执行成功"的语义再次模糊，建议改为显式 `path()!=null && status 属于{SUCCESS,PARTIAL}` 由调用方判断，或保留 `success()` 仅 SUCCESS。

### 3.3 INVALID_INPUT 的现状 `[已验证]`

基线没有真正返回 `INVALID_INPUT` 的代码路径（全仓 `grep` 仅枚举声明，S1 `PathStatus.java:9`）。非法字段在 `PlannerRequest` 构造时抛 `IllegalArgumentException`（`PlannerRequest.java:35-38`），起终点非法归类为 `START_BLOCKED/GOAL_BLOCKED`（`GridSearchPlanner.java:88-97`）。建议保留该枚举供未来统一入口校验，但**不要为填充而强行在已有分支里虚构调用**。

---

## 4. PARTIAL 返回规则的严格条件

只有同时满足全部条件才允许返回 PARTIAL（任务书 3.4）：

1. **存在已验证路径**：必须有一条完整重建路径，且 `validator.validate(raw).valid()==true`（对应 S1 `:314` 的复验；支撑、CCD、边界、revision 全部通过）。未验证候选不得放进 `path()`。
2. **搜索未走完最优性证明**：即未命中最优停止 `fMin >= bestGoalCost - 1e-12`（S1 `:175-179`）；或中止发生（`aborted==true`，`:169-171,248,279,287,290`）而 `bestGoal != null`（`:220-223` 已设置）。
3. **中止原因确定**：`CANCELLED`（token）或 `BUDGET_EXCEEDED`（任一预算上限），由 `SearchContext` 的标志判定（S1 `SearchContext.java:54-59,106-108`），`terminationReason` 记录具体哪一项。
4. **状态与字段一致**：`status=PARTIAL`、`path()!=null`、`partialPath()==null`（主路径已验证）、`searchCompleted=false`、`optimalityProven=false`、`diagnostics` 注明 "partial" 与终止原因（参照并行修改的 `reason` 文本）。
5. **不覆盖 SUCCESS/NO_PATH**：如果实际走到了最优停止或 OPEN 空且复验通过，用 SUCCESS；若没有 bestGoal 且空间穷尽/直达失败，用 NO_PATH（S1 `:293-297,102`）。

反例（不得返回 PARTIAL）：`abort` 早段（S1 `:137`，`bestGoal` 尚未创建）→ 只能是 CANCELLED/BUDGET_EXCEEDED；复验失败（`:315-319`）→ INTERNAL_ERROR；目标不可达（`:293-297`）→ NO_PATH。

---

## 5. "搜索完成" vs "最优性证明"是否混淆 `[已验证]` — 基线混淆

- **区别**：搜索完成 = 算法按终止条件退出（OPEN 空或最优停止），仍可能有次优解；最优性证明 = 另有充分条件保证 `bestGoalCost` 不小于任何后继可达的完整路径代价。基线的充分条件是"欧氏 h 为可采纳下界 + `fMin >= bestGoalCost - 1e-12`"（S1 `:172-179,337-345`），只有这条 break 才构成证明；OPEN 自然空只是"无更多节点可扩"，在无界空间里等价于无路，不构成"找到的路径最优"的独立证明。
- **混淆证据**：
  1. 基线把"直达快路径"（`:106-113`，只做一次 `checkMove` + 复验，**没有任何搜索和最优性证明**）与"最优停止 A*"（`:175-179`）都塞进同一个 `PathResult.success(...)`（`:112` 与 `:322`），用同一个 `SUCCESS` 状态（S1 `PathStatus.java:5`）。调用方从返回值无法区分二者。
  2. 基线 `PathResult` 没有 `optimalityProven/searchCompleted` 字段（`:11-17`），无法在结构上表达差异。
  3. 中止时 `bestGoal` 被丢弃（§2.1），使"已找到可行路径但搜索未完成"这种情况在 API 上彻底消失。
- **TimeAwarePlanner 同类问题**：`Result.success=true` 同样混用（S1 `TimeAwarePlanner.java:39-53,130-141`）——"OPEN 因 `maxExpansions` 耗尽但有 bestGoal"仍标 success；且 P7 发现其 `bestGoalTime` 少算目标段转向（`:102-108`），使"报告时间"不等于真正 J*，属于"完成度声明与代价模型不一致"的另一种混淆（S2 `PHASE7-ARCHITECTURE-AUDIT §3`）。
- **结论**：基线确实混淆两者。修复方向见 §3（SUCCESS 保留给"证明最优"，PARTIAL 表达"有已验证路径但未证明最优"）。

---

## 6. 实测探针与未执行项

### 6.1 S3 探针（驱动真实类，但注意 §0 漂移）`[实测]`

- 命令：`javac -proc:none -Xlint:none -cp /tmp/gp3-out -d /tmp/gp8-lifecycle AbortProbe.java && java -Xmx512m -cp /tmp/gp3-out:/tmp/gp8-lifecycle AbortProbe`
- 设计：障碍墙强制走网格搜索；包装 checker，在第一次 `current→goal` 直连成功时调用 `token.cancel()`，制造"已有 bestGoal 但被中止"的现场。
- 输出（原文）：`CASE B status=PARTIAL path=io.geopath3d.path.Path@6404f418 partialPath=null expanded=33 reason=[cancelled; path validated but optimality not proven]`
- 解读：这是**并行修改后**的类的行为，说明 §2.1 的丢弃问题已被并行任务修复为 PARTIAL 返回；不把它当作基线行为。
- 探针未改项目源码、未写项目目录；输出只在 `/tmp/gp8-lifecycle/`。

### 6.2 未执行项 `[未执行+原因]`

- **基线 abort 丢弃 bestGoal 的动态实测**：未执行。原因：任务开始时 `/tmp/gp3-out` 中的类已被并行修改覆盖，基线 `.class` 不可得；且本阶段禁止改源码/重编基线到项目路径。基线结论以 S1 源码逐行证据为准（§2.1 表格），充分且可核。
- **完整 JUnit 测试套件**：未执行。原因：本阶段聚焦生命周期审计、禁止改源码，且工作副本已有并行修改，跑测试无法代表基线；`PlannerTest.java:134-145` 中 `budgetAndCancellation` 对 BUDGET_EXCEEDED/CANCELLED 的断言在基线 S1 路径下成立（源码可核），但本阶段不把它记为本阶段实测。
- **精确堆内存 / 百万节点压测 / OPEN 终止精确条目数**：未执行。原因：与本次审计的 8 问题无关，且 `open` 是 `plan()` 私有局部无公开钩子（S2 `PHASE7-ARCHITECTURE-AUDIT §1.7`）；需要改源码加统计钩子，本阶段禁止。

---

## 7. 结论汇总

| 任务书问题 / 核查项 | 结论 | 状态 | 依据 |
|---|---|---|---|
| Q1 首次发现目标 | 扩展时 `checkMove(current,goal)`，首次直连成功设 bestGoal，不停 | `[已验证]` | S1 `:215-226` |
| Q2 首次完整路径 | 搜索期只存 bestGoal 指针；完整 Path 在循环后重建 | `[已验证]` | S1 `:163,220-223,298-313` |
| Q3 何时停止 | OPEN 空 / 最优停止 / abort 三类 | `[已验证]` | S1 `:169-179,209,292` |
| Q4 预算耗尽 | CANCELLED 优先；越限走 BUDGET_EXCEEDED 失败态 | `[已验证]` | S1 `SearchContext.java:54-90`、`GridSearchPlanner.java:84,351` |
| Q5 取消 | 协作式标志，CANCELLED 与预算分离正确 | `[已验证]` | S1 `CancellationToken.java:6-10`、`SearchContext.java:55` |
| Q6 验证失败换候选 | 不换；只有一个 bestGoal，复验失败直接 INTERNAL_ERROR | `[已验证]` | S1 `:163,219-223,314-319` |
| Q7 未结束返回路径 | 基线否；abort 恒 `partialPath=null` | `[已验证]` | S1 `:137,292,349-354` |
| Q8 找到路径未证最优的表达 | 基线无字段/状态，与 SUCCESS 混淆 | `[已验证]` | S1 `PathStatus.java:4-13`、`PathResult.java:11-45,112,322` |
| 特别：abort 调用链/bestGoal 丢弃 | 属实丢弃；两调用点均走 abort，形参未用 | `[已验证]` | S1 `:137,292,349-354` |
| 特别：goalNode 死代码 | 属实不可达 | `[已验证]` | S1 `:129-131,231,233-245` |
| 特别：首解验证失败换候选 | 否（同 Q6） | `[已验证]` | S1 `:314-319` |
| 状态语义 + 最小字段 | 见 §3；最小增量 = searchCompleted + optimalityProven + terminationReason | `[已验证]`+建议 | §3 |
| PARTIAL 严格条件 | 见 §4 五条同时满足 | `[已验证]`+建议 | §4 |
| 搜索完成 vs 最优性证明 | 基线混淆（直达与 A* 同为 SUCCESS） | `[已验证]` | §5 |
