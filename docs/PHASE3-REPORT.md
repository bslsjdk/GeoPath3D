# GeoPath3D 第三阶段总报告：支撑约束移动与增量路径规划

日期：2026-12-21。分支 `bootstrap`。
原则：任务书和现有代码都可能错；先建定义、再找反例、用测试判定，不强行套知名算法。
状态：已验证 / 部分验证 / 未验证 / 已发现问题 / 暂定结论。

## 1. 交付清单

| 成果 | 文件 |
|---|---|
| 完整第三阶段报告 | 本文 |
| 支撑模型设计与测试 | `docs/PHASE3-SUPPORT.md`、`movement/SupportModel.java`、`SupportModelTest.java` |
| 动态重规划实现 | `docs/PHASE3-REPLAN.md`、`replan/PathReplanner.java`、`ReplanResult.java`、`ReplannerTest.java` |
| 性能问题分析与优化 | `docs/PHASE3-PERFORMANCE.md` |
| 连续轨迹验证 | `docs/PHASE3-CONTINUOUS.md` |
| 算法数据结构验证 | `docs/PHASE3-DATASSTRUCTURES.md` |
| 回归测试 | 69/69 通过（javac -Xmx512m + junit-console，无 Gradle daemon） |
| 云端 CI | 见末尾（推送后触发） |
| 基准数据 | `reports/benchmark/`（阶段二数据 + 本阶段前后对照记录） |

## 2. 阶段性成果

### 2.1 支撑模型 [已验证，按反例修改]

先定义几何语义（接触高度/足迹/探测体/顶面约束），再用反例证明旧判定确有错误：
- 长段两端有地面、中间 4 单位空隙 → 旧判定通过（错）。
- agent 宽 4 跨两柱 → 硬编码 ±0.3 探测报无支撑（错）。

实现 `SupportModel`：探测范围随 agent 尺寸、顶面约束防头顶物体误算、chunk 级连续检查。
`PathValidator` 接入。7 个边界测试 + 全量回归 69/69 绿。
未覆盖：斜面法线、动态支撑面、跳跃状态机（标未验证）。

### 2.2 连续轨迹 [已验证 + 已发现问题]

节点合法≠整段安全：盒/复合/OBB 穿墙切角均被 CCD 拦下（tContact 0.125~0.485）。
球/盒/复合三形状、窄通道宽度阈值、转弯安全均实测符合几何预期。

**发现并修复 P0 回归 bug**：第二阶段修切向滑行时，把真实穿透也压成 NaN，
导致球穿过墙（起终点都合法、中点 PENETRATING）被漏检。重写 conservative advancement：
gap≤0 时用 static 状态区分穿透/相切；穿透给有限 tPenetration，相切给 NaN。
实测：穿透 tContact=0.375、tPen=0.375、ALLOW 判碰撞=true；切向滑行 noHit。
新增回归测试 `sphereBoxFullPenetrationIsDetected`。

### 2.3 动态重规划 [已验证，实现局部方案]

方案对比后**采用前缀保留 + 局部重规划，暂缓 D* Lite/LPA***：
当前规划器每查询新建 SearchContext/Node 表，无持久搜索图；上 D* Lite 需重构规划器，
与"不随意替换架构"冲突。实测从当前位置重规划省 40% 节点、59% 碰撞（非增量收益，是搜索空间变小）。

`PathReplanner`：几何级失效检测（忽略 revision）→ 保留有效前缀 → 从 pivot 局部规划 →
整体复验 → 失败回退完整重规划。6 个测试覆盖新障碍/障碍消失/移动/连续更新/全阻断，全绿。

修复 3 个真问题：规划器端点漂移（非网格起点被吸附）、prefix 拼接丢起点、全局 revision 过度失效。

### 2.4 性能建模 [已验证 + 部分验证]

| 问题 | 实测 | 决策 |
|---|---|---|
| 宽相位候选过多 | cellSize 8→2 候选 9.46→0.73/查询 | 默认改 4（保守折中） |
| OPEN 半 lazy-deletion | stale 占 ~59%；decrease-key 峰值 -69.5% | 报告给方案，未改源码（风险高） |
| 全局 revision 过度失效 | 无关变更假阳性坐实；短路 2300× 快 | 重规划已用几何级判定绕开 |
| 端点重复检测 | 缓存命中 55-70%，但端到端 COMPLEX 1.21×/LARGE 1.08×/ENDPOINT 0.88× | **不宜默认启用**（哈希开销吃掉收益） |
| swept AABB 剪枝 | sweepSkipped=0 | 否决 |
| 动态索引重建 | N=5000 全量 2.79ms vs 增量 0.00065ms（4291×） | 仅高频批量更新值得 |

**重要归因说明**：cellSize 改动与 CCD 穿透修复同时发生，前后对照中 COMPLEX 的 expanded
970→1132、ENDPOINT_BLOCKED 79420→113261 是**正确性提升导致绕更多路**，不能单独归咎 cellSize。
MULTILAYER/LARGE 的碰撞下降才是 cellSize 净效果。不把混合因素拆开宣称收益。

### 2.5 算法与数据结构 [已验证 + 已发现问题]

- OPEN/CLOSED：closed 惰性删除正确；但同节点重复入队 16-66%，且可变 Node 直接进
  PriorityQueue 后原地改 g/seq，**破坏堆序不变量**（建议不可变 OpenEntry，未改源码）。
- 启发函数：欧氏可采纳+一致；octile 各向同性下等于 26 邻接精确最短路，各向异性正确回退欧氏。
  **发现 P0**：octile ≥ 欧氏，高估"目标直连边"成本，与最优停止规则冲突——
  120 组随机对照 4/120 组 A* 比 Dijkstra 长（最差 0.2085）。公共 API 默认 useOctile=true 却测试全用 false。
  **已修**：`h()` 统一用欧氏（可采纳且是直连边下界），useOctile 保留参数兼容但不再使用。
- 动态环境：SearchContext 每查询独立，无跨查询共享可变状态（除显式 CancellationToken）。
- 分辨率：0.25/0.5/1.0 细网格路径更短但成本激增；窄通道可达性非单调（res=0.2 成功、0.25/0.5 失败），已知限制。

## 3. 已发现问题清单

| ID | 严重度 | 问题 | 状态 |
|---|---|---|---|
| P3-1 | P0 | Sphere/Box CCD 穿透漏检（第二阶段修复引入的回归） | **已修复** + 回归测试 |
| P3-2 | P0 | octile 高估直连边导致 A* 次优（4/120） | **已修复** |
| P3-3 | P1 | 地面支撑硬编码 ±0.3、长段中间不检查（F6） | **已修复** SupportModel |
| P3-4 | P1 | 规划器非网格端点被吸附漂移 | **已修复** 端点重锚 |
| P3-5 | P1 | prefix 拼接 prefix=0 时丢起点 | **已修复** |
| P3-6 | P1 | 全局 revision 过度失效（F12） | **已绕开** 几何级判定 |
| P3-7 | P1 | OPEN 可变 Node 破坏堆序不变量 | 未修，报告给方案 |
| P3-8 | P2 | OPEN stale 条目 ~59% | 未修，decrease-key 方案已验证 |
| P3-9 | P2 | 宽相位候选过多 | 部分修（默认 cellSize 8→4） |
| P3-10 | P2 | 端点重复检测 48-57% | 未修，缓存实测不宜启用 |
| P3-11 | P2 | 动态索引全量重建 4291× 慢于增量 | 未修，仅高频场景值得 |

## 4. 待研究问题（未验证）

1. 斜面支撑法线判定、动态支撑面、跳跃状态机。
2. 旋转姿态变化的 CCD（源码 UNSUPPORTED）。
3. 真正的增量重规划（D* Lite/LPA*）——需重构规划器为持久搜索图，当前暂缓。
4. OPEN 改不可变 OpenEntry + decrease-key（已验证收益，待实现）。
5. 缓存端到端回归的根因（哈希成本 vs 命中收益的临界点）。
6. 多 agent 共享环境的重规划一致性、时变障碍连续更新。

## 5. 验证状态汇总

| 类别 | 内容 |
|---|---|
| 已验证 | 支撑7边界、连续轨迹7类、重规划6测试、A*启发式、分辨率、性能各项实测 |
| 部分验证 | 斜面支撑、前缀保留收益、cellSize 收益归因 |
| 未验证 | 旋转CCD、跳跃状态机、增量算法、多agent |
| 已发现问题 | 11 项，其中 6 项已修复 |
| 暂定结论 | 前缀重规划优于上 D* Lite（当前架构）、缓存不宜默认启用 |

## 6. 文档与能力一致性检查

检查 `docs/` 全部文档与源码：
- README 的阶段状态、docs/API.md 的接口语义：需更新到第三阶段（本次已更新 PHASE3-* 文档）。
- 已实现：SupportModel、PathReplanner、validate(ignoreRevision)、CCD 修复、端点重锚、欧氏启发式。
- 未实现但文档曾暗示：真正局部重规划（PHASE2 已标未实现）、D* Lite、缓存、decrease-key——
  各文档均如实标注，无虚构能力。
- 测试 69/69、云端 CI 待推送后验证。
