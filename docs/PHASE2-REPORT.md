# GeoPath3D 第二阶段总报告：三维寻路验证与优化

日期：2026-12-21。项目：`/root/workspace/GeoPath3D`，分支 `bootstrap`。
本阶段不预设任何算法最佳，所有结论基于代码审查、数学分析与实测。
状态标记：**已验证 / 部分验证 / 未验证 / 已发现问题 / 暂定结论**。

## 1. 成果清单

| # | 成果 | 文件 |
|---|---|---|
| 1 | 修正后的基准报告 | `docs/PHASE2-AUDIT.md`、`reports/benchmark/{archive,cloud,local}/` |
| 2 | 三维测试场景集合 | `docs/PHASE2-SCENARIOS.md`、`src/benchmark/.../Scenario.java` |
| 3 | 算法正确性与路径质量对照 | `docs/PHASE2-ALGORITHMS.md` |
| 4 | 空间索引与碰撞检测性能分析 | `docs/PHASE2-PERFORMANCE.md` |
| 5 | 连续碰撞验证结果 | `docs/PHASE2-CCD.md` |
| 6 | 动态环境测试报告 | `docs/PHASE2-DYNAMIC.md` |
| 7 | Minecraft VoxelShape 适配研究 | `docs/PHASE2-MINECRAFT.md` |
| 8 | 已发现问题与待研究清单 | 本文 §3、§4 |

测试：55/55 通过（JUnit Console，javac -Xmx512m，无 Gradle daemon）。
云端基准：8 场景全部 PASS（Xeon 6975P-C，run 50830996837）。

## 2. 核心结论

### 2.1 基准审查 [已发现问题]

第一阶段基准存在 4 个真问题，原始记录已归档不覆盖：
- **P0** 报告写"64×64×64"，实际闭合区间节点 65×25×65（y 轴范围 -4..20），差 2.48 倍。
- **P0** 100 个障碍全在 y=0..3 单层，agent 无地面约束可从上方飞过——测的不是三维地面寻路。
- **P1** PASS 只看 P95，successes 不参与判定——快速返回 NO_PATH 会误判 PASS。
- **P1** 节点/碰撞/OPEN 统计取单次数据而非 100 次分布；堆统计未 GC、max 是配置非实测。

修正版基准修复全部 4 项：真实网格维度、多层障碍、PASS 含成功率+验证、mean/min/max 统计、
nearest-rank 注明、GC 后堆统计。数据：`reports/benchmark/cloud/phase2-corrected.txt`。

### 2.2 场景与实测 [已验证 / 部分验证]

8 场景 100/100 成功且路径 VALID。云端 x86 全 PASS；手机 aarch64 有 2 场景 P95>200ms
（COMPLEX 216.7ms、ENDPOINT_BLOCKED 236.9ms）。云端约快 2.4–2.9 倍。

发现：NARROW/DYNAMIC 场景被 DirectPath 短路（expanded=0）——自由飞行体模型下"窄通道"
未真正测到绕障能力。地面支撑判定过松（两端任一有支撑即通过，中间 chunk 不检查）。

### 2.3 算法正确性 [已验证 / 部分验证]

- 空旷直线：解析参考 √34=5.8309518948，5 算法全部返回 5.8310、0 展开、0 转折、VALID。
- 单障碍：A* 与 Dijkstra 长度严格相等 8.2426（展开 129 vs 6801，碰撞 2243 vs 129825），
  证实同离散图一致最优。Theta*=8.0052、Lazy Theta*=8.0276 更短，any-angle shortcut 有效。
- 最优性分三类：DirectPath 单段可达即最优；A*/Dijkstra 离散图内最优（h 欧氏一致）；
  Theta*/Lazy Theta* 的 parent shortcut 是局部改父、节点仍限格点，**非全局最优**，不可混为一谈。
- 解析下界（agent 膨胀后紧绷路径）实测全部 ≥ 下界，差距源于格点折点与安全扫掠。

### 2.4 性能分析 [已验证 / 未执行]

- 宽相位候选是真实相交的 33–141×，**漏报恒为 0**（"多不漏"成立）。
- 重复碰撞检测：端点重复率 COMPLEX 48.4%、ENDPOINT_BLOCKED 56.6%；单一目标点被查 2249 次。
- OPEN 有 inOpen 但只增不删、无 membership 守卫，半 lazy-deletion；重复条目下界 164–326。
- testCollision 是纯函数（依赖不可变 shape/transform/policy/snapshot），可安全缓存，命中潜力 48–57%。
- 动态 apply 每次全量重建索引：N=198 实测 0.336ms/次；增量下界 0.52μs，理论差 2–3 数量级。
- **未执行**：调 cellSize / 缓存 / OPEN 修复的端到端 P95 前后对照（需完整基准，本地内存受限）。

### 2.5 连续几何 [已验证 / 已发现问题]

核心命题实测成立：两端点合法但中间穿墙的线段被 CCD 拦下（tContact=0.35），
ProfileMotionChecker（reason=swept collision）与 PathValidator 均拒绝。
七类情形（有尺寸 agent、CCD 薄墙/大步、斜向、Compound、45°OBB、窄通道、跨高度）全部通过。

**发现并修复真 bug**：Sphere/Box conservative advancement 中
`tPen = eps / (speed * max(0, dir·n * -1))` 符号错误，导致 tPenetration 恒钳为 1.0，
且切向滑行（球沿盒顶面平移）被误判碰撞。已改为真实 static 状态判定：
PENETRATING 才算碰撞，TOUCHING/数值相切返回 NaN penetration。回归测试 3 个已加，55/55 绿。

### 2.6 动态环境 [已验证 / 已发现问题]

- 能力齐全：put/remove/apply/replaceAll 原子发布，revision+1；"移动"=同 id put 覆盖。
- 失效检测：revision 比对 19.5µs/次，几何 CCD 校验 8.18µs/次，失败原因 `segment 0 collides (t=0.4875)`。
- **真正的局部重规划算法未实现**：全仓 grep 无 replan/localPlan/repair；partialPath 明确不可当可执行路径。
  替代方案=从当前位置调用完整 plan()，成本随剩余空间下降，但这是搜索空间变小，不是增量算法。
- 发现：R1 `withEnvironmentRevision` 可绕过护栏；R2 `sweepAgainstEnvironment` 忽略传入 env 参数；
  R3 空 apply 也 +1 revision 并重建索引；R4 全局 revision 过度失效（无关变更让所有路径失效）。

### 2.7 Minecraft 适配 [已验证 / 暂定结论]

- 多盒子→CompoundShape 碰撞语义完全等价：9 用例、17,433 次比较、0 mismatch、最大穿透差 0.0。
- 单 union AABB 不等价（NOTCH TEST：union=PENETRATING 但原始=SEPARATED），证明必须保留多盒结构。
- 真实 VoxelShape 是多个 cuboid 并集，形状由 BlockState 决定，VoxelShape.offset(blockPos) 做世界转换（已引用 6 个 URL）。
- 适配层满足"core 只依赖公开类型 + BoxProvider"硬约束，无 Minecraft 规则污染核心。
- 缺口：接口契约偏弱（List 可变性、AABB 有限性、id 稳定性、null=空未文档化）。
- 未执行：真实 server.jar 逐 BlockState 形状差分、动态方块在线刷新（内存约束 + 任务只写报告）。

## 3. 已发现问题清单（按严重度）

| ID | 严重度 | 问题 | 状态 |
|---|---|---|---|
| F1 | P0 | 第一阶段基准"64³"描述与实现不符 | 已记录，修正版已修 |
| F2 | P0 | 第一阶段障碍单层 + 无地面约束 = 测飞行非地面寻路 | 已记录，修正版部分修 |
| F3 | P1 | PASS 不含成功率 | 修正版已修 |
| F4 | P1 | 统计取单次数据 | 修正版已修 |
| F5 | P0 | Sphere/Box 切向滑行误报碰撞 + tPenetration 钳 1.0 | **已修复**，回归测试覆盖 |
| F6 | P1 | 地面支撑判定过松（两端任一有支撑即通过） | 已发现，未修 |
| F7 | P1 | NARROW/DYNAMIC 场景被直达短路，未测绕障 | 已发现，未修场景 |
| F8 | P1 | 局部重规划算法未实现 | 已确认，未实现 |
| F9 | P2 | withEnvironmentRevision 可绕过 revision 护栏 | 已发现，未修 |
| F10 | P2 | PathValidator.sweepAgainstEnvironment 忽略传入 env | 已发现，未修 |
| F11 | P2 | 空 apply 也 +1 revision 并重建索引 | 已发现，未修 |
| F12 | P2 | 全局 revision 过度失效 | 已发现，未修 |
| F13 | P2 | OPEN 半 lazy-deletion 无 membership 守卫 | 已发现，未修 |
| F14 | P2 | 宽相位候选过多（33–141×） | 已发现，未修 |
| F15 | P2 | BoxProvider 接口契约偏弱 | 已发现，未修 |
| F16 | P2 | 云端 environment.txt commit 记录陈旧 | 已发现，已标注 |

## 4. 待研究问题清单

1. 端到端 P95 前后对照：端点缓存、OPEN membership 守卫、cellSize 调优（需完整基准环境）。
2. 地面行走模式的严格约束（修正 F6/F7）：需要 chunk 级地面支撑 + 通道偏离起终点直线的场景。
3. 真正的局部重规划算法（修正 F8）：设计增量 replan 接口，而非从当前位置全量重算。
4. 全局 revision → 空间局部失效（修正 F12）：按障碍影响区域做细粒度失效。
5. 旋转姿态变化的 CCD（当前 UNSUPPORTED）：swept rotation 的数学建模。
6. Sphere-Sphere / 复杂形状 CCD 的退化情形。
7. Minecraft 真实 server.jar 逐 BlockState 形状差分与动态方块在线刷新。
8. 大尺度随机场的多算法统计对照（A*/Theta*/Lazy 路径质量分布）。

## 5. 验证状态汇总

| 类别 | 数量 | 说明 |
|---|---|---|
| 已验证 | 多数 | 8 场景、算法对照、CCD 七类、动态失效、VoxelShape 等价 |
| 部分验证 | 若干 | 解析下界、最优性保证、地面模式 |
| 未验证 | 6 项 | 见 §4 |
| 已发现问题 | 16 项 | 见 §3，其中 F5 已修复 |
| 暂定结论 | 3 项 | 算法最优性分类、适配层合规性、手机性能结论 |
