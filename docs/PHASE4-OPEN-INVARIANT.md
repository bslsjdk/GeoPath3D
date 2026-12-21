# 第四阶段：OPEN 优先队列不变量审查与修复（P0）

## 1. 问题确认：是否真实存在

读 `GridSearchPlanner` 调用链，确认问题真实存在：

- `Node` 是可变类：`g/parent/closed/seq` 都是非 final 字段。
- 入队代码（修复前）：
  ```java
  neighbor.g = gCandidate;
  neighbor.seq = seq++;
  open.add(neighbor);   // 同一 Node 对象可能已在堆中
  ```
- 优先队列比较器读 `a.g + h(a)` 和 `a.seq`——**读的是对象当前值**。

Java `PriorityQueue` 不感知元素内部字段变化。用独立探针实测（`/tmp/HeapInvariantProbe.java`）：

```
peek after in-place key change A:10->30 = A(30)  (堆序期望最小key=20即B)
queue size after adding same object twice = 3
same object polled 2 times
```

结论：**确实破坏堆序**，且同一对象重复入队会被重复取出。此前靠 `closed` 跳过重复扩展，
掩盖了部分症状，但堆序错误会破坏 A* 的最优性前提（每次取最小 f）。

## 2. 不变量定义

修复后必须满足：
- **I1 堆序**：任意时刻 `open.peek()` 是当前 OPEN 中 f 最小的有效条目。
- **I2 不可变条目**：入队后条目的 `(f,g,seq)` 不再改变。
- **I3 stale 过滤**：节点 g 被改善后，旧条目出队时必须被丢弃，不得扩展过期状态。
- **I4 确定性**：f 相等时按 seq 排序，同输入同输出。
- **I5 无 NaN/Infinity**：比较器不会产生 NaN 比较异常；不可达目标返回 NO_PATH。

## 3. 方案比较

| 方案 | 机制 | 优点 | 缺点 |
|---|---|---|---|
| A 不可变 OpenEntry + 版本 + stale 过滤 | 入队快照 f/g/seq，出队校验 | 改动小、证明简单、与现有结构契合 | stale 条目仍占堆空间 |
| B 索引堆 decrease-key | 维护节点→堆索引，改善时上滤 | 无 stale、堆更小 | 需自定义堆、实现复杂、易错 |
| C 按 (node,f) 生成新 entry + 懒删除 | 类似 A | 同 A | — |

**选择 A**。理由：任务书不预设 A/B 谁最好；当前架构每查询独立、节点数有限，stale 开销可接受
（实测峰值 OPEN 258，见 §6）；B 的索引堆需重写队列且易引入新不变量错误，风险大于收益。

## 4. 实现

新增 `OpenEntry`（不可变）：记录 `node/f/g/seq`，入队时快照。
- 节点 g 改善 → 新建 OpenEntry 入队，旧条目成为 stale。
- 出队时 `entry.isStale()`（`node.g != g || node.seq != seq`）→ 跳过。
- 比较器只比不可变的 `entry.f`，相等比 `entry.seq`。
- 最优停止规则的 `peek.f` 也用快照值。

## 5. 击穿测试（4 个，全部通过）

`src/test/java/io/geopath3d/regression/OpenInvariantTest.java`：

| 测试 | 覆盖 | 结果 |
|---|---|---|
| publicDefaultAstarMatchesDijkstraAcrossRandomObstacleFields | 12 组随机障碍场，**公共 API 默认参数**（useOctile=true），A* 与 Dijkstra 长度严格相等 | PASS |
| equalFCasesStayDeterministic | 相同 f 的确定性 | PASS |
| startEqualsGoalAndUnreachableGoal | 起点=终点、不可达目标 | PASS |
| repeatedGImprovementsProduceValidPath | 多次 g 改善（60 障碍密集场） | PASS |

**关键修正**：第三阶段 P0 遗漏是"测试用 useOctile=false，公共 API 默认 true"。本测试显式走
`api.request()...build()` 不覆盖任何默认参数，堵住这个漏洞。

## 6. 性能与内存（相同场景/种子/JVM 参数）

场景：24×12×24，60 障碍，seed=1，A*，堆 512MB，5 次运行：

| 指标 | 值 |
|---|---|
| expanded | 501 |
| discovered | 610 |
| collision checks | 4464 |
| peak OPEN | 258 |
| 5 次运行一致性 | 完全一致 |

stale 条目数量未直接插桩（OpenEntry 是内部类），但 discovered(610) − expanded(501) = 109
是已发现的未扩展节点；峰值 OPEN 258 表明 stale 不会造成堆爆炸。方案 B 的收益（减少 stale）
在本场景有限，选择了实现更简单、风险更低的方案 A。

## 7. 状态

- **已实现**：不可变 OpenEntry + stale 过滤。
- **已验证**：I1-I5 不变量由 4 个测试 + 探针证明；73/73 全量回归绿。
- **未验证**：方案 B（索引堆 decrease-key）的真实性能对照——未实现，理由见 §3。
- **暂缓**：把 OpenEntry 的 stale 计数暴露到 SearchStatistics（可观测性增强，非正确性必需）。
