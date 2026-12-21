# 第七阶段：性能与内存实测

环境：本机 ARM64，JDK21，`-Xmx512m`，无 Gradle daemon。
原始数据：`reports/benchmark/phase7/{scenarios.csv,results.csv,comparison.md,run.log}`。
固定 seed=20261221，分辨率 1.0，10 次预热 + 100 次正式测量。
云端 x86_64 数据本阶段未采集（标未验证，不与 ARM64 混合）。

## 1. 几何 A* 实测（10 场景）

| 场景 | 状态 | 路径长 | expanded | generated | collision | OPEN峰值 | P50ms | P95ms | max ms |
|---|---|---|---|---|---|---|---|---|---|
| 1 open | SUCCESS | 17.00 | 0 | 0 | 19 | 0 | 0.222 | 0.403 | 6.013 |
| 2 dense | SUCCESS | 25.21 | 42 | 96 | 672 | 79 | 3.236 | 7.173 | 13.127 |
| 3 narrow | SUCCESS | 17.00 | 0 | 0 | 19 | 0 | 0.030 | 0.079 | 0.208 |
| 4 layers | SUCCESS | 31.13 | 284 | 299 | 3222 | 140 | 10.622 | 22.533 | 36.540 |
| 5 sharp | SUCCESS | 22.63 | 0 | 0 | 25 | 0 | 0.124 | 0.196 | 2.402 |
| 6 stopgoal | SUCCESS | 16.95 | 56 | 88 | 732 | 40 | 2.889 | 6.960 | 36.101 |
| 7 blocked | NO_PATH | - | 210 | 210 | 2706 | 88 | 7.094 | 13.853 | 35.941 |
| 8 multiroute | SUCCESS | 17.00 | 0 | 0 | 19 | 0 | 0.024 | 0.035 | 0.252 |
| 9 dynamic | SUCCESS | 18.64 | 40 | 67 | 493 | 34 | 1.336 | 1.546 | 14.863 |
| 10 samepos | SUCCESS | 19.80 | 0 | 0 | 23 | 0 | 0.028 | 0.033 | 0.186 |

观察：
- DirectPath 短路场景（1/3/5/8/10）expanded=0，碰撞检测 19~25 次（仅端点验证）。
- 最重场景 4 layers：284 展开、3222 碰撞、P95 22.5ms。
- blocked 场景搜满 210 节点判定不可达，碰撞 2706 次。
- 内存粗测（GC 前后堆差）在 results.csv 的 alloc_kb 列，非精确分配量，仅作数量级参考。

## 2. 状态存储开销（引用离散化报告实测）

见 `PHASE7-DISCRETIZATION.md`：每节点实际内存、HashMap/PQ 开销、GC 分配量。
理论估算与 JVM 实测分开记录，不混用。

## 3. Weighted A* 性能（引用算法报告实测）

见 `PHASE7-ALGORITHM-COMPARISON.md`：multiObs 首解展开 50→13（约 10~32× 加速），
首解次优 0.89%，但最终解需 160~384 展开。w·opt 理论界 25→126 极松，实测 25.33。
Anytime 是"用可控次优换首次响应时间"，非最优规划。

## 4. 状态压缩实测结论

见 `PHASE7-DISCRETIZATION.md`。H=4 朝向压缩实测更差（展开 169>92、路径 27.81>25.11），
不建议做正式替代。方向数增加不一定改善质量。

## 5. 未实测项

- 云端 x86_64 场景数据（本阶段聚焦 ARM64）。
- 精确内存分配字节数（未用 JFR/allocation profiler）。
- ARA* / OPEN 峰值内存（SearchContext 不可复用，原型未接 frontier 计数）。
- 动态稳定性/摩擦参数的性能影响（相关功能未实现）。

## 6. 状态

- **已实测**：10 场景 A* 全部指标、Weighted A* 首解、状态压缩对照。
- **未验证**：云端 x86、精确内存、ARA* 内存。
- **暂缓**：完整 Kinodynamic/Hybrid A* 性能（算法前提不成立，见算法报告）。
