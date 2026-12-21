# 基准与性能

## 统计规范

每个场景：≥20 次预热（不计入统计），≥100 次正式测量。
记录 P50/P95/最大值、节点展开数、碰撞检测次数、峰值 OPEN、内存占用。
P95 用排序后正式测量数据计算并注明样本量。不同设备不混合统计。

## 目标场景

网格 64×64×64，100 个 AABB，A*，P95 目标 < 200ms（目标，不是未测保证）。

## 实测结果（2026-12-21）

### 云端 GitHub Actions（x86_64，正式基准）

| 项 | 值 |
|---|---|
| runner | Linux x86_64, 4 cores |
| CPU | Intel Xeon 6975P-C |
| JDK | OpenJDK 21.0.13.1 LTS |
| Gradle | 9.9.4 |
| commit | dbbab68 |
| 场景 | 64×64×64 网格 + 100 AABB，A*，seed 20261221 |
| 预热 / 测量 | 20 / 100 |
| 成功 | 100/100 |
| avg | 14.276 ms |
| P50 | 13.515 ms |
| P95 | **19.154 ms** |
| max | 21.595 ms |
| 展开节点 | 334 |
| 碰撞检测 | 9251 |
| 峰值 OPEN | 2110 |
| 堆使用 | 43 MiB（max 1024） |
| 目标 P95<200ms | **PASS** |

原始报告：`reports/benchmark/cloud/astar-64-100.txt`、`environment.txt`（artifact 下载）。

### 本地手机 proot（aarch64，冒烟对照）

同场景同 seed，堆限 512MB：avg 31.891 / P50 31.868 / **P95 38.262** / max 43.964 ms，
成功 100/100，堆用 90 MiB，目标 PASS。仅作对照，不与云端混合统计。

## 复现

```bash
./gradlew benchmark --no-daemon   # 云端 CI 同款：20 预热 + 100 测量
```
输出写入 `reports/benchmark/astar-64-100.txt`。GitHub Actions `benchmark.yml` 在 push 到
bootstrap 或手动 workflow_dispatch 时运行，环境信息与报告作为 artifact `geopath3d-benchmark` 上传。

## 结论

目标场景 P95 19.2ms（云端）/38.3ms（手机），远低于 200ms 目标。碰撞检测次数（9251）与
峰值 OPEN（2110）是主要成本来源；若后续场景扩大，优先优化网格 primitive 存储、
OPEN 优先队列与临时碰撞对象分配。仍需注意：本基准是单一确定性场景，不代表所有障碍布局；
窄通道/大范围寻路的性能未覆盖。
