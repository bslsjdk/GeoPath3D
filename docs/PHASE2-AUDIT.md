# 第二阶段：现有基准审查报告

审查对象：`AStarBenchmark.java`（commit dbbab68）与云端报告（commit b4aa745，run 50824476804）。
原始产物已归档至 `reports/benchmark/archive/`，**未修改、未覆盖**。
状态标记：[已验证] / [已发现问题] / [部分验证] / [未验证] / [暂定结论]。

---

## 1. 逐项审查结论

### 1.1 实际网格尺寸与报告描述 —— [已发现问题 P0]

报告写 `scenario: 64x64x64 grid`，但代码实际是：

```java
snapshot = new EnvironmentSnapshot(1, objects, AABB.of(0, -4, 0, GRID, 20, GRID));
grid = GridSpec.uniform(Vector3.ZERO, 1.0, snapshot.worldBounds());
```

- `GridSpec.toWorld(i) = origin + i*resolution`，`inBounds` 用闭区间 `bounds.contains`。
- x: 0..64 → ix=0..64 → **65 个**节点
- y: -4..20 → iy=-4..20 → **25 个**节点
- z: 0..64 → iz=0..64 → **65 个**节点
- 实际节点数 `65×25×65 = 105625`，不是 `64³ = 262144`。
- 报告描述的 64×64×64 与实现差 2.48 倍。

**数学依据**：闭区间边界节点数 = (max-min)/resolution + 1。y 轴范围只有 24 个单位，不是 64。

### 1.2 三维障碍分布 —— [已发现问题 P0]

```java
int y = 0;  // 所有障碍
objects.add(... AABB.of(ox, y, oz, ox+1, y+3, oz+1) ...);
```

- 100 个障碍**全部**在 y=0..3，同一水平带。
- 任务书明确要求"障碍物应覆盖不同高度和空间位置，避免所有障碍集中在同一水平面"。
- 更严重：`MovementProfile` 未设 `requiresGroundSupport(true)`，无重力、无地面，agent 可在 y=-4..20 任意高度自由移动。障碍高 3，agent 只需升到 y=4 即可从上方"飞过"。
- 因此这个基准实际测的是**无重力自由飞行体在稀疏单层障碍场**的性能，不是三维地面寻路。334 节点展开、100/100 成功正是因为"飞过"几乎无障碍。
- 随机放置未做重叠检测，实际唯一障碍数可能 <100（未验证具体数量）。

### 1.3 成功率是否参与 PASS —— [已发现问题 P1]

```java
"target P95 < 200 ms: %s", p95 < 200 ? "PASS" : "FAIL"
```

- PASS 仅看 P95，successes=100/100 只是打印，不进判定。
- 后果：若大量查询快速返回 `NO_PATH`/`BUDGET_EXCEEDED`（路径无效但快），P95 会很低从而误判 PASS。
- 修正：PASS 必须同时满足 `successes == MEASURED` 且所有返回路径通过独立验证器。

### 1.4 搜索统计单次 vs 多次 —— [已发现问题 P1]

```java
"expanded nodes (last): %d", expanded[MEASURED - 1]
```

- 展开节点/碰撞次数/峰值 OPEN 取的是**第 100 次单次数据**，不是 100 次的统计。
- 单次受起终点固定、场景固定影响，恰好每次相同（确定性场景），所以"last"等于"每次"——但报告未说明这一点，且一旦场景随机化就会误导。
- 修正：统计这些量的 mean/min/max，并注明样本量。

### 1.5 P50/P95 计算方法 —— [部分验证]

```java
double p50 = sorted[(int)(0.50*(MEASURED-1))] / 1e6;  // sorted[49]
double p95 = sorted[(int)(0.95*(MEASURED-1))] / 1e6;  // sorted[94]
```

- 这是 nearest-rank 变体（取序位索引）。样本 100 时 index 94 对应第 95 个数，恰好覆盖 95%，作为 nearest-rank 可接受。
- 但未在报告注明方法；严格的 P95 也可采用线性插值（index 94.05）。两者在小样本下差异小。
- 修正：报告注明"nearest-rank，n=100"，并同时给出插值法对照（可选）。

### 1.6 预热与正式测量隔离 —— [已验证，正确]

- `for WARMUP runOnce()` 结果不进 `times[]`，`for MEASURED runOnce()` 单独采样，隔离正确。
- 但两阶段之间无 GC，堆统计在最后一次性取，见 1.7。

### 1.7 堆内存统计代表性 —— [已发现问题 P1]

```java
long heapUsedMiB = (rt.totalMemory() - rt.freeMemory()) / (1024*1024);
long heapMaxMiB  = rt.maxMemory() / (1024*1024);
```

- 取的是 100 次跑完后的**瞬时 used**，未做 `System.gc()`，未记录峰值。
- `max=1024` 是 JVM `-Xmx1g` 参数值，不是实测峰值，写成"max 1024"易被误读为实测。
- 修正：GC 后测 used；用 `ThreadMXBean`/采样记录峰值；明确标注 max 是堆上限配置。

---

## 2. 原始实测数据（保留，不覆盖）

| 项 | 云端 Xeon 6975P-C x86_64 | 手机 aarch64 |
|---|---|---|
| JDK | OpenJDK 21.0.13.1 | 同 |
| 预热/测量 | 20/100 | 20/100 |
| successes | 100/100 | 100/100 |
| avg | 14.276 ms | 31.891 ms |
| P50 | 13.515 ms | 31.868 ms |
| P95 | 19.154 ms | 38.262 ms |
| max | 21.595 ms | 43.964 ms |
| expanded(last) | 334 | 334 |
| collisions(last) | 9251 | 9251 |
| peak OPEN(last) | 2110 | 2110 |
| heap used | 43 MiB | 90 MiB |
| 原 PASS 判定 | P95<200 | P95<200 |

数据来源：`reports/benchmark/archive/astar-64-100_ORIGINAL.txt` 与第一阶段 BENCHMARK.md。

---

## 3. 修正方向（第二阶段执行）

1. 基准报告写真实网格：节点维度 `(65,25,65)`、搜索空间包围盒、分辨率分别列出，不再写"64³"。
2. 重建障碍生成器：障碍 y 覆盖多层（如 0..12），区分"墙/柱/台阶/悬空块"，并做重叠去重。
3. 增加 `requiresGroundSupport` 开关：默认地面行走 agent（避免飞过），与自由飞行体分开测。
4. PASS 判定加入成功率与独立验证。
5. 统计 expanded/collisions/frontier 的 mean/min/max，注明样本量。
6. 堆统计 GC 后取 used，max 标注为配置值。
7. 原始报告归档保留，修正报告另存 `astar-64-100_FIXED.txt`。

## 4. 待研究问题

- [未验证] 随机障碍重叠的实际数量。
- [未验证] 场景随机化后各统计量的分布（当前确定性场景每次相同）。
- [未验证] "飞过"与"地面行走"两种模式的性能差异。
