# 第七阶段：正确性验证

## 1. 与 Dijkstra 对照（已验证）

100 组固定 seed=20261221 小规模场景（`RandomDifferentialTest.astarMatchesDijkstraOn100RandomScenes`）：
- 可达性一致：A* SUCCESS ⟺ Dijkstra SUCCESS。
- 代价一致：成功场景路径长度差 < 1e-6。
- 所有 A* 路径通过独立 PathValidator。
测试通过（100 场景全绿）。

## 2. 随机差分测试（已验证）

`RandomDifferentialTest.timeAwareNeverReturnsInvalidPathOn100Scenes`：
- 100 组固定 seed 场景，TimeAware 成功时路径必 VALID、时间 ≥ 下界 dist/vmax、失败时 path=null。
- 几何 A* 成功的场景 TimeAware 也成功。
测试通过。

## 3. OPEN 与终止条件（已验证）

`OpenTerminationTest`（4 个）：
- h=dist/vmax 满足一致性（三角不等式）。
- start==goal 至多扩展 1 次即终止（原型未特判，多 1 次扩展，诚实标注）。
- 密集障碍场景 stale entry 不影响下界、不提前终止。
- 几何 A* 在第七阶段后仍与 Dijkstra 一致。

`peek.f >= bestGoalTime` 终止条件审查：
- OPEN 按不可变 Entry.f 排序（Phase4 已修堆序 bug）。
- h 可采纳（Phase6 证明）。
- 边代价非负（dist/vmax ≥0、转向罚 ≥0）。
- 起点==终点多 1 次扩展但结果正确。
- 浮点容差 1e-12 在测试量级下未发现提前终止。

## 4. 反例测试（已验证 / 部分验证）

| 反例 | 数据来源 | 结论 |
|---|---|---|
| 低代价但无法及时停止 | /tmp/DominanceCounter 解析式 d=v²/(2a) | A(v=8)停止距8m>目标6m无法停；B(v=2)距0.5m能停 → g(A)<g(B)删B不安全 |
| 高代价但未来更易到达 | PHASE7-STATE-DOMINANCE | 见支配报告 |
| 同位置不同垂直速度 | PHASE6-STATE-SPACE S2 实跑 | v_y=0落地 vs v_y=5仍升，不能合并 |
| 相近速度但方向相反 | PHASE7-STATE-DOMINANCE | 见支配报告 |
| 不同环境 revision | /tmp/DynamicReuse 实测 | strict_valid=false、geometry_valid 区分版本/几何失效 |
| 不同朝向导致后继不同 | PHASE7-STATE-SPACE | 8 邻域朝向后继不同 |
| 离散化后误合并不可达 | PHASE7-DISCRETIZATION N_θ别名 | N=16/32 方向别名到同一邻格，纯重复边 |

注意：制动距离反例是解析式，不是 MotionStateMachine 水平运动模拟（当前模型无摩擦，
水平速度不衰减），已如实标注。

## 5. 动态环境复用（已验证）

`/tmp/DynamicReuse`：
- 路径在通道暂关后：strict_valid=false、geometry_valid=false（区分版本失效与几何失效）。
- PathReplanner 局部重规划成功、路径 VALID。
- 无关 revision 变化（rev3）：geometry_valid=true（几何不受影响）。
结论：复用节点必须按 revision + 几何双重失效判定，不能只看版本号。

## 6. 状态

- **已验证**：100 组差分、OPEN 终止、动态复用、制动反例（解析）、朝向别名。
- **部分验证**：制动反例非完整物理模拟、浮点容差仅测试量级。
- **未验证**：百万节点压测下浮点边界、非均匀离散化后最优停止重证。
