# GeoPath3D 第四阶段总报告：搜索不变量与运动状态模型

日期：2026-12-21。基线 c7a4d70，本阶段提交见 git log。
原则：任务书/设计/代码都可能错；先建不变量、反例验证，不盲目执行、不虚构。
状态：已实现 / 已验证 / 部分验证 / 未验证 / 暂缓。

## 1. 完成标准逐条对照

| 完成标准 | 结果 | 证据 |
|---|---|---|
| 1. 优先队列不变量有明确证明或反例验证 | ✅ 已验证 | PHASE4-OPEN-INVARIANT.md：Java探针证明旧实现堆序破坏；新实现 I1-I5 + 4测试 |
| 2. A*与Dijkstra对照覆盖公共API默认配置 | ✅ 已验证 | OpenInvariantTest 用 api.request() 默认参数，12组随机场长度严格相等 |
| 3. 支撑模型适用边界明确 | ✅ 已验证 | PHASE4-SLOPE.md：仅水平AABB顶面正确，≥5°斜面失效，列清边界 |
| 4. 运动状态转换无明显逻辑漏洞 | ✅ 已验证(设计+原型) | PHASE4-MOTION.md：最小状态集{GROUNDED,AIRBORNE}，原型11/11 |
| 5. 不支持的旋转碰撞明确拒绝 | ✅ 已实现+已验证 | CCD入口拒绝非OBB旋转扫掠，RotationSweepTest 3个 |
| 6. 性能数据可复现、无错误归因 | ✅ 已验证 | PHASE4-PERFORMANCE.md：同场景5次一致；拒绝跨来源归因 |

## 2. 交付清单

| 成果 | 文件 |
|---|---|
| OPEN不变量审查报告 | docs/PHASE4-OPEN-INVARIANT.md |
| 不可变OpenEntry实现或暂缓 | 已实现（GridSearchPlanner）+ 4测试 |
| 斜面支撑研究与测试 | docs/PHASE4-SLOPE.md（12组实验） |
| 运动状态模型设计 | docs/PHASE4-MOTION.md（原型11/11） |
| 旋转CCD研究 | docs/PHASE4-ROTATION-CCD.md（明确拒绝已落地） |
| 性能对照 | docs/PHASE4-PERFORMANCE.md |
| 重规划边界验证 | docs/PHASE4-REPLAN-BOUNDARY.md |
| 完整回归 | 76/76 通过（javac -Xmx512m + junit-console，无 Gradle daemon） |
| 云端CI | 推送后触发，见末尾 |
| README/文档 | 已更新至第四阶段 |

## 3. 核心结论

### 3.1 P0 OPEN队列 [已实现+已验证]

旧实现：可变 Node 入 PriorityQueue 后原地改 g/seq，比较器读当前值——Java 不感知变化。
探针铁证：peek 返回 A(30) 而非 B(20)，同对象入队两次 poll 两次。

修复：不可变 OpenEntry（快照 f/g/seq）+ 出队 stale 过滤；比较器只读快照，f 相等按 seq 确定性。
不变量 I1-I5 全部满足。76/76 测试绿。

**补上第三阶段遗漏**：新增 4 个测试全部走公共 API 默认参数（不覆盖 useOctile），
12 组随机障碍场 A* 与 Dijkstra 路径长度严格相等。

方案 B（索引堆 decrease-key）暂缓：方案 A 已满足正确性，真实场景 peak OPEN 仅 258；
索引堆复杂度高、易引入新不变量错误。技术债已记录。

### 3.2 斜面支撑 [已验证边界]

SupportModel 只对轴对齐水平盒顶面正确（7 例测试）。≥5° 斜面系统性失效：
脚放真实表面→false negative；脚放AABB顶面→低处悬空却 true（30°斜面悬空1.97仍判支撑）。
根因：用 ob.worldBounds().maxY() 代表整个面，且接触区无面积阈值（1e-4 重叠即 true）。
相邻斜面谷底、带洞不规则面、多面共载、动态支撑绑定静态快照均无法表达。
ConvexPolygon/Plane3D 有法线原语但不实现 Shape3D，接不进支撑。

结论：适用边界明确=水平 AABB 顶面。斜面需要数据结构调整（报告给兼容成本），本阶段暂缓实现。

### 3.3 运动状态模型 [已验证设计+原型]

职责边界：MovementProfile 管静态能力、SupportModel 管瞬时几何支撑、PathValidator 管整段合规，
三者都不管随时间演化的状态。布尔支撑≠grounded：小跳中前3-7帧仍报 supported，朴素状态机半空提前落地。
最小状态集 {GROUNDED, AIRBORNE}，JUMPING/FALLING 由动作与 vy 符号推导，不进最小集。
最小模型需要：对称容差接触带（取代单侧1e-9）+ 扫掠落地（防大dt穿薄台）。原型11/11通过。
本阶段只给设计+独立原型，完整物理引擎列技术债。

### 3.4 旋转CCD [已实现明确拒绝 + 报告]

原代码：sweep 无起止姿态参数，把旋转塞进 start 被静默按固定姿态处理（supported=true），
旋转穿窄通道/原地旋转进墙全部 noHit 被放行——违反完成标准5。
**已修**：入口检测非单位旋转，非 OBB/OBB 组合显式返回 unsupported 并说明原因；
OBB/OBB 固定姿态分支保留。3个回归测试锁住行为。

方案比较：保守包围体（细杆90°膨胀20×、误报但不漏检，适合宽相位）；
分段姿态采样（漏检与步长强相关，需自适应 Δθ<2·asin(t_min/r_max)）；
连续旋转碰撞理论最优但现有15轴swept SAT假设轴恒定，暂缓。

### 3.5 性能与重规划边界 [已验证]

同场景5次：expanded 501 / discovered 610 / collisions 4464 / peak OPEN 258，完全一致。
拒绝把第三阶段 decrease-key 模拟的 -69.5% 归因到本阶段方案 A（场景/机制不同）。
重规划20次连续更新全成功（10局部+10已有效）、全VALID、完全阻断返回NO_PATH、请求间隔离正确。
D* Lite/LPA* 继续暂缓（前缀方案稳定，收益不明确）。

## 4. 已发现问题与技术债

| ID | 问题 | 状态 |
|---|---|---|
| P4-1 | 可变Node破坏堆序 | 已修复 |
| P4-2 | 公共API默认参数未被A*/Dijkstra测试覆盖 | 已修复（本阶段测试） |
| P4-3 | 旋转扫掠静默放行 | 已修复（显式拒绝） |
| P4-4 | 遗留hasGroundSupport硬编码±0.3+忽略env | 已修复（委托SupportModel） |
| P4-5 | 斜面支撑系统性失效 | 已明确边界，暂缓实现 |
| P4-6 | 布尔支撑≠grounded | 设计给最小模型，暂缓实现 |
| P4-7 | OPEN decrease-key未实现 | 暂缓（技术债） |
| P4-8 | 连续旋转CCD未实现 | 暂缓（能力边界已明确） |

## 5. 未验证 / 暂缓

- 斜面法线判定、动态支撑面、摩擦倾覆重力跳跃。
- 变 dt、多 agent 并发重规划、时变障碍不发布快照。
- GC/内存分配字节数（未插桩）。
- 方案B索引堆、连续旋转碰撞、完整物理引擎。
- D* Lite/LPA* 架构调整。

## 6. 一致性检查

代码/文档/测试一致：已实现=SupportModel/PathReplanner/OpenEntry/旋转拒绝/几何级验证；
已验证=76测试+各探针；未实现项（斜面法线/物理引擎/decrease-key/旋转连续CCD/D*Lite）
在各文档均如实标注，无虚构能力。README 已更新至第四阶段。
