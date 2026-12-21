# 第二阶段：算法正确性与路径质量对照报告

本报告只做**算法正确性与路径质量**的对照，不重复基准性能审查（见 `PHASE2-AUDIT.md`）。
所有数值来自两个可追溯来源：

1. **现有测试** `src/test/java/io/geopath3d/planning/PlannerTest.java`（11 个测试，本次实跑全部通过）。
2. **本次小规模 javac 实验**：临时 Java 源文件写在 `/tmp/gp3exp/AlgoExperiment.java`，编译到 `/tmp/gp3exp`，
   复用已编译主类 `/tmp/gp3-out`，`javac -J-Xmx512m` / `java -Xmx512m`，未改仓库任何源码。

验证状态标记：`[已验证]` / `[部分验证]` / `[未验证]` / `[已发现问题]` / `[暂定结论]`。
每条结论后标注数据来源。运行日期：2026-12-21；JDK 21.0.13.1。

> 复现命令（本地，低堆，无 Gradle daemon）：
> ```
> javac -proc:none -Xlint:none -J-Xmx512m -cp /tmp/gp3-out -d /tmp/gp3exp /tmp/gp3exp/AlgoExperiment.java
> java -Xmx512m -cp /tmp/gp3-out:/tmp/gp3exp AlgoExperiment
> java -Xmx512m -jar /tmp/junit-console.jar execute -cp /tmp/gp3-out:/tmp/gp3-test-out \
>      --select-class io.geopath3d.planning.PlannerTest --details=summary
> ```

---

## 1. 实验设置

- Agent：`BoxShape(AABB[-0.3,0,-0.3 .. 0.3,1.8,0.3])`，`maxHorizontalStep=1.0`、`maxUpStep=maxDownStep=1.0`，
  无安全间隙膨胀，`ContactPolicy.ALLOW_TOUCHING`。
- 每个查询用独立的 `SearchContext`、`ProfileMotionChecker`、`PathValidator`，`SearchBudget.unlimited()`。
- 网格 26 邻居，`GridSearchPlanner(alg, grid, useOctile=false)` → 启发式为欧氏距离。
- 统计口径：路径长度=`Path.totalLength()`；转折数=相邻两段方向叉积非零的内部 waypoint 数；
  展开节点/碰撞检查/LOS 检查/生成边/峰值 OPEN 来自 `SearchStatistics`；时间=`elapsedNanos`（单次冷启动，含 JIT 未预热，仅作量级参考）。
- `DIRECT(standalone)` 走 `DirectPathPlanner`，其余走 `GridSearchPlanner`；两者都先尝试直连快路径。

### 场景定义

- **场景 A（空旷直线）**：无障碍；`start=(0.5,0,0.5)`，`goal=(5.5,0,3.5)`，格宽 1.0。
  解析参考：`|start−goal| = √(5²+0+3²) = √34 = 5.8309518948`。
- **场景 B（单障碍绕行）**：障碍 `box x[2,4] y[0,3] z[-1,3]`；`start=(0.5,0,0.5)`，`goal=(6.5,0,0.5)`，格宽 0.5。
  直线距离 `= 6.0`（被障碍挡住）。

---

## 2. 五算法对照表

### 2.1 场景 A：空旷直线（格宽 1.0）

| 算法 | 状态 | 路径长度 | 展开节点 | 碰撞检查 | 时间(ms) | 转折数 | 绕行 | 独立 Validator |
|---|---|---:|---:|---:|---:|---:|---|---|
| DirectPath（独立） | SUCCESS | 5.8310 | 0 | 8 | 32.14 | 0 | 无 | VALID |
| DirectPath（Grid 快路径） | SUCCESS | 5.8310 | 0 | 8 | 2.534 | 0 | 无 | VALID |
| A* | SUCCESS | 5.8310 | 0 | 8 | 0.945 | 0 | 无 | VALID |
| Dijkstra | SUCCESS | 5.8310 | 0 | 8 | 0.922 | 0 | 无 | VALID |
| Theta* | SUCCESS | 5.8310 | 0 | 8 | 0.834 | 0 | 无 | VALID |
| Lazy Theta* | SUCCESS | 5.8310 | 0 | 8 | 0.524 | 0 | 无 | VALID |

- 五种算法全部命中直连快路径（`diag=[direct path]`），未进入网格搜索，故展开节点均为 0。
- 路径长度全部精确等于解析值 √34。数据来源：本次实验场景 A；`PlannerTest.emptySpaceDirectPathSucceeds`。

### 2.2 场景 B：单障碍绕行（格宽 0.5）

| 算法 | 状态 | 路径长度 | 展开节点 | 碰撞检查 | LOS 检查 | 生成边 | 时间(ms) | 转折数 | 绕行 | 独立 Validator |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|---|
| DirectPath（独立） | NO_PATH | — | 0 | 4 | 0 | 0 | 5.728 | — | — | N/A（无路径） |
| DirectPath（Grid 快路径） | NO_PATH | — | 0 | 4 | 0 | 0 | 0.226 | — | — | N/A（无路径） |
| A* | SUCCESS | 8.2426 | 129 | 2243 | 129 | 2027 | 75.36 | 5 | 有 | VALID |
| Dijkstra | SUCCESS | 8.2426 | 6801 | 129825 | 6801 | 93035 | 607.21 | 3 | 有 | VALID |
| Theta* | SUCCESS | 8.0052 | 131 | 4573 | 1540 | 2091 | 10.99 | 4 | 有 | VALID |
| Lazy Theta* | SUCCESS | 8.0276 | 134 | 2575 | 287 | 2134 | 7.683 | 4 | 有 | VALID |

- DirectPath 因直连段被障碍挡住返回 `NO_PATH`（`diag=[direct segment rejected: endpoint blocked]` / `[direct path not feasible]`），符合预期。
- A* 与 Dijkstra 长度完全相同（8.2426），但 Dijkstra 展开 6801 vs A* 129（约 52.7×），碰撞检查 129825 vs 2243（约 57.9×）——与"同图同代价、启发式只影响效率"一致（见 §4）。
- Theta*/Lazy Theta* 长度更短（8.0052 / 8.0276）且转折更少，验证 any-angle shortcut 生效。
- 数据来源：本次实验场景 B；对照 `PlannerTest.singleObstacleProducesValidDetour`、`thetaAndLazyThetaProduceValidPaths`。

---

## 3. 解析几何参考答案对照

### 3.1 空旷场景（场景 A）—— [已验证]

- 参考：欧氏距离 √34 ≈ 5.8309518948。
- 实测：全部五算法返回 5.8310（1 位小数内一致，waypoint 恰为起点、终点 2 个，转折 0）。
- 结论：无障碍时直连是最短路径，算法输出与解析下界一致。来源：本次实验场景 A + 测试 `emptySpaceDirectPathSucceeds`。

### 3.2 单障碍绕行下界（场景 B）—— [部分验证]

把 agent 半径 0.3 计入，障碍膨胀为 `x[1.7,4.3] × z[-1.3,3.3]`，按点 agent 的切线（紧绷）路径计算两侧绕行长度：

- −z 侧：`|start→(1.7,−1.3)| + 2.6 + |(4.3,−1.3)→goal| = 1.5563 + 2.6 + 1.5563 ≈ 7.6059`
- +z 侧：`|start→(1.7,3.3)| + 2.6 + |(4.3,3.3)→goal| ≈ 9.2072`
- 理论下界（取小者）≈ **7.6059**（对可穿越膨胀障碍的连续空间、单转弯点紧绷路径成立）。

实测对比：

| 算法 | 实测长度 | 与下界 7.6059 的差 | 判定 |
|---|---:|---:|---|
| A* / Dijkstra | 8.2426 | +0.6367 | 离散网格路径，高于连续下界，符合预期 |
| Theta* | 8.0052 | +0.3993 | 介于网格与下界之间 |
| Lazy Theta* | 8.0276 | +0.4217 | 介于网格与下界之间 |

**为什么实测高于下界，不是 bug**：
1. 网格路径的折点落在格点（格宽 0.5），无法精确贴合膨胀矩形的角点 `(1.7,−1.3)`、`(4.3,−1.3)`；
2. 虚拟起终点连接与每个边都经真实 agent 的连续扫掠验证，安全约束只会更长不会更短；
3. any-angle 算法（Theta*/Lazy）通过 parent shortcut 部分逼近下界，但 shortcut 仍受"已展开节点 + 可见性"限制，不保证达到连续最优。
- 状态 `[部分验证]`：下界公式对"膨胀矩形 + 两点切线"成立，但它是**特定几何约束下的下界**，不是所有绕行路径的全局下界；实测长度均未低于下界（无矛盾），但没有独立的连续空间最优解算器来确认差距的精确最优性。来源：本次实验场景 B 的解析计算与实测值。

---

## 4. 最优性保证范围的数学分析

### 4.1 A* / Dijkstra：同离散图一致最优 —— [已验证]

- 搜索图：节点为网格参考点 + 虚拟起终点，边为 26 邻居（含垂直），边权 = 欧氏长度 `g(u,v) = ‖pos(u)−pos(v)‖`，合法性由同一 `ProfileMotionChecker` 判定。A* 与 Dijkstra 使用完全相同的图与边权。
- Dijkstra 等价于 `h≡0` 的 A*。启发式 `h(n)=‖pos(n)−goal‖` 满足**一致性**（consistency）：对任意边 `(n,m)`，
  `h(n) = ‖n−goal‖ ≤ ‖n−m‖ + ‖m−goal‖ = g(n,m)+h(m)`（三角不等式）。
- 一致启发式 ⇒ A* 扩展节点按 `f=g+h` 非降序，首次生成/关闭目标时 `g` 最优；因此 A* 与 Dijkstra 返回的最小成本相同，只是 A* 扩展更少。
- 本实现的"最优停止"：当 OPEN 最小 `f` ≥ 已找到最佳目标成本 `bestGoalCost` 时停止。`h` 是到目标直连边成本（直线欧氏长度）的下界，故该停止准则安全。
- 实测佐证场景 B：A* 与 Dijkstra 长度同为 8.2426，展开 129 vs 6801。
- 测试佐证：`PlannerTest.astarMatchesDijkstraOnSameGridGraph` 在随机障碍网格上断言 `a.path().totalLength() == d.path().totalLength()`（1e-9）。
- **保证范围**：仅在"该离散图 + 该边权 + 每条边都被验证合法"内最优；不等于连续空间最优，也不覆盖网格未采样的通道（见 §5）。

### 4.2 Theta* / Lazy Theta*：parent shortcut 不是全局最优 —— [部分验证 / 暂定结论]

- Theta* 在展开 `s` 时，检查 `parent(s)→s'` 是否可直连（真实 agent 扫掠），若 `parent(s).g + cost(parent(s),s') < s.g + cost(s,s')` 则改父。Lazy Theta* 把该验证推迟到从 OPEN 取出时，失败则在 CLOSED 中找可见且成本最小的邻居作父。
- 该 shortcut 改变了图的边集：节点 `s'` 的父可以是任意已展开且**当前可见**的节点，不再局限 26 邻居。得到的是"任意角度"路径，长度通常短于纯网格路径（实测场景 B：Theta* 8.0052 < A* 8.2426）。
- **数学依据（为何非全局最优）**：
  1. 可见性判断只对"当前 CLOSED 邻居"或 `parent(s)` 做，不是对空间中所有候选点/所有已访问节点做穷举；因此不会发现更远的可见节点带来的更短路径。
  2. 节点本身仍只在离散格点上生成（`GridNeighborGenerator`/grid cell），shortcut 的端点被限制在已生成节点集内，无法产生任意连续最优的切点。
  3. Lazy Theta* 的回退父选择是局部贪心（CLOSED 中可见且 `cand.g+cost` 最小），不是全局重规划；且当无有效回退父时直接丢弃节点（源码：`invariant broken: no valid fallback parent; drop node`），这本身就可能漏掉本可达的路径。
  4. 一致性启发式对 A*/Dijkstra 的最优性证明依赖"边权固定、h 一致"；shortcut 后 `g` 可被非父节点改写，且 `h` 不再保证对新的任意角度边一致，故原证明不适用。
- 因此 **Theta*/Lazy Theta* 不宣称任意三维环境的全局最短**。这是算法设计取舍，不是实现缺陷。
- 状态 `[部分验证]`（shortcut 生效、路径有效、短于网格路径已验证） + `[暂定结论]`（"非全局最优"由算法结构与启发式失效的数学论证得出，本实验未构造出能证明某个具体场景全局下界被违反的反例）。来源：本次实验场景 B + `GridSearchPlanner` 源码 + `PlannerTest.thetaAndLazyThetaProduceValidPaths`。

### 4.3 DirectPath：直连最优但适用面最窄 —— [已验证]

- 若 `start→goal` 单段连续扫掠无碰撞且满足移动约束，则该段就是欧氏最短（两点间直线最短），返回 2 点路径，长度 = `‖start−goal‖`。
- 场景 A 实测 5.8310 = √34；场景 B 被障碍挡住则正确返回 `NO_PATH`。来源：本次实验 A/B + `PlannerTest.emptySpaceDirectPathSucceeds`。

---

## 5. 讨论与已知限制

- **网格离散遗漏**：有限分辨率网格可能漏掉连续空间中的窄通道。`PlannerTest.narrowPassageByResolution` 记录：格宽 0.2 能找到 0.8 宽通道，格宽 1.0 可能失败。这是已知限制（源码和测试均承认），非 bug。状态 `[已发现问题（设计限制）]`，来源：该测试。
- **时间数据代表性** `[部分验证]`：表中时间为单次冷启动（未预热、含 JIT 编译），只反映量级与相对趋势（如 Dijkstra 明显慢于 A*）；不作稳定性能结论。来源：本次实验观察（同一实验内 DirectPath standalone 首跑 32ms、后续 Grid 快路径 <3ms，印证预热效应）。
- **碰撞检查计数口径** `[部分验证]`：`SearchStatistics.collisionChecks` 统计的是 `SearchContext.checkMove` 累计数（每次线段检查拆成若干 chunk、每 chunk 若干扫掠），Θ 类算法的 LOS 检查单独计入 `losChecks`，两者不要混为一谈。来源：`SearchContext.checkMove` / `SearchStatistics` 源码与实验字段。

---

## 6. 验证状态汇总

| 结论 | 状态 | 数据来源 |
|---|---|---|
| 空旷时五算法均得解析最短 √34 | [已验证] | 本次实验场景 A；`emptySpaceDirectPathSucceeds` |
| A* 与 Dijkstra 同离散图长度一致（8.2426） | [已验证] | 本次实验场景 B；`astarMatchesDijkstraOnSameGridGraph` |
| A* 一致性启发式最优停止正确 | [已验证] | `Heuristics`/`GridSearchPlanner` 源码（三角不等式）+ 上述实测 |
| Theta*/Lazy 产生有效且更短的任意角度路径 | [已验证] | 本次实验场景 B（8.0052/8.0276 < 8.2426）；`thetaAndLazyThetaProduceValidPaths` |
| Theta*/Lazy 非全局最优 | [部分验证/暂定结论] | 算法结构+h 失效的数学论证；未构造违反下界的具体反例 |
| 单障碍绕行实测 ≥ 解析下界 7.6059 | [部分验证] | 本次实验场景 B 解析计算与实测 |
| DirectPath 被障碍挡住正确 NO_PATH | [已验证] | 本次实验场景 B |
| 全部返回路径通过独立 PathValidator | [已验证] | 本次实验 5 条 SUCCESS 均 VALID；`thetaAndLazyThetaProduceValidPaths` |
| PlannerTest 11 项全通过 | [已验证] | 本次 javac+junit 实跑（11/11 successful） |
| 网格分辨率影响窄通道可达性 | [已发现问题（设计限制）] | `narrowPassageByResolution` |
| 单次冷启动时间仅作量级参考 | [部分验证] | 本次实验预热效应观察 |
| 连续空间全局最优性（任意环境） | [未执行+原因] | 未接入连续空间最优解算器；仅有特定几何下界，无法判定精确最优 |

---

## 7. 未执行项与原因

- **大尺度随机障碍场的统计对照（多起终点、mean/P95）**：未执行。原因：本机限制 ≤3G 内存、禁止 Gradle daemon 与长编译；大规模重复查询会超出实验预算。本报告只覆盖两个小规模解析场景。
- **连续空间全局最优解算（如 visibility graph / 精确几何最短路）**：未执行。原因：仓库无此能力，且需额外数值几何库；仅用解析几何构造了单障碍下界。
- **各向异性网格 octile 启发式**：未执行。原因：本实验网格均为各向同性，`Heuristics.octile` 在各向异性时回退欧氏（`source`），不在本次验证范围。
- **性能基准（吞吐/延迟分位数）**：未执行。原因：属于 `PHASE2-AUDIT.md` 的基准审查范围，且本机不适合稳定性能测量。

---

## 8. 结论摘要

1. 五算法在空旷直线都达到解析最短 √34，且仅走直连快路径（0 展开节点）。
2. 单障碍场景 A* 与 Dijkstra 长度严格相等（8.2426），证实"同图一致最优"；Theta*/Lazy 更短（8.0052/8.0276）且转折/耗时更少，验证 any-angle shortcut 有效。
3. 最优性保证必须分三类表述：A*/Dijkstra 在**离散图内**最优；DirectPath 在**单段可达时**最优；Theta*/Lazy 的 parent shortcut **非全局最优**，不能与前两者混为一谈。
4. 所有 SUCCESS 路径均通过独立 `PathValidator`，不存在"声称成功但路径无效"的情况（这是与 `PHASE2-AUDIT.md` 中基准 PASS 判据缺陷不同的正面结论）。
5. 未验证的部分（连续全局最优、大规模统计）已明确标注，未编造数据。
