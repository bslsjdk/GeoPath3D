# 规划算法

## DirectPath

空旷时优先：检查起点/终点 → 用真实 agent 形状做连续扫掠 → 检查移动约束 → 直接返回。
成功就不跑 A*。

## A* / Dijkstra

在 26 邻居参考点网格搜索。每条边都经 ProfileMotionChecker 做分段 + 连续碰撞验证，
不是只查端点。A* 与 Dijkstra 用同一个 GridNeighborGenerator 与同一合法性规则，
在一致启发式下离散图最优成本一致（PlannerTest.astarMatchesDijkstraOnSameGridGraph 验证）。

启发式：欧氏距离；规则各向同性网格用 3D octile：
设格数差降序 d1≥d2≥d3，`h=(d1-d2)+√2(d2-d3)+√3 d3` 再乘分辨率。
各向异性网格回退欧氏。

最优停止：当 OPEN 中最小 f = g+h 达到已找到的最佳目标成本，停止（h 是到目标直连边的下界）。

## Theta* / Lazy Theta*

- Theta*：展开时检查 parent(s)→s' 是否可直连（用真实 agent 扫掠），可选更优父节点。
- Lazy Theta*：延迟验证 parent→s，节点从 OPEN 取出扩展时才验证；失败则在 CLOSED 中找
  可见且成本最小的邻居作为父节点；找不到有效回退父节点视为不变量破坏，丢弃该节点。

两者都不宣称任意三维环境全局最短。LOS 必须是真实扫掠而非点射线。

## 虚拟起终点

用户起终点不强制落在网格节点。虚拟节点连接附近可达网格单元，连接段经连续碰撞与移动约束验证。
输出 Path 的首尾严格保留用户原始坐标。

## 网格分辨率

不写 `resolution ≤ agentSize/2` 这种伪定理。真正影响可行性的是最小可通行通道宽度、
障碍物最小几何特征、网格原点、agent 形状、连续边检测、离散化遗漏。
narrowPassageByResolution 测试记录：细网格能找到 0.8 宽通道，粗网格可能失败——有限网格
可能遗漏连续空间的窄通道，这是已知限制，不是 bug。

## 预算与取消

SearchBudget 含 maxElapsedNanos/maxExpandedNodes/maxCollisionChecks/maxDiscoveredNodes/maxFrontierEntries，
任一耗尽返回 BUDGET_EXCEEDED。CancellationToken 在搜索循环与高成本操作边界检查。
取消优先于 START_BLOCKED 分类。
