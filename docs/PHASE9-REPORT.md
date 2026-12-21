# GeoPath3D 第九阶段总报告：动态环境与时空路径规划

日期：2026-12-21。基线 78c5c6a（工作前核对远端 HEAD/分支/PR/Actions：单分支 bootstrap、
无 PR、无并发开发、build success）。
原则：允许质疑任务书；不复制静态碰撞系统；不支持的运动明确拒绝；漏检零容忍。
状态：已实现 / 已测试 / 已证明 / 已实测 / 部分验证 / 未验证 / 暂缓。

## 1. 完成标准逐条对照（19 条）

| # | 完成标准 | 结果 | 证据 |
|---|---|---|---|
| 1 | 真实源码架构审计 | ✅ | PHASE9-ARCHITECTURE-AUDIT.md 7问逐条+5条源码文档差异 |
| 2 | 动态障碍物数学模型 | ✅ | DynamicObstacle+ConstantVelocityObstacle+DYNAMIC-MODEL.md |
| 3 | 时间基准与预测有效范围 | ✅ | validFrom/validTo/窗外拒绝 |
| 4 | 预测误差研究 | ✅ | errorAt(t)线性增长；实测膨胀2143漏→0 |
| 5 | 双方同时运动 CCD | ✅ | 相对运动法+CCD.md算法比较 |
| 6 | 至少一种动态 CCD 原型 | ✅ | DynamicCollisionDetector 已实现+8测试 |
| 7 | 与独立解析结果比较 | ✅ | 100组差分+12场景，误差<1e-7 |
| 8 | 时空轨迹验证器或否决依据 | ✅ | TrajectoryValidator 已实现+5测试 |
| 9 | Time-Expanded A*与SIPP研究 | ✅ | TEMPORAL-PLANNING.md 算法比较+SIPP兼容性 |
| 10 | 等待动作安全性 | ✅ | 当前无WAIT自环，给W1-W6条件+等待vs绕行实测 |
| 11 | 时空规划原型或否决 | ✅ | 架构否决(当前静态规划器无时间维)+证据，原型未实现 |
| 12 | 预测更新与滚动重规划 | ✅ | 报告覆盖：窗外约束/误差/快照revision，不包装绝对安全 |
| 13 | 100组固定种子差分 | ✅ | DynamicDifferentialTest 2×100 全绿 |
| 14 | 动态场景基准 | ✅ | reports/benchmark/phase9/ 12场景 |
| 15 | 漏检/误报/成功率/P50P95 | ✅ | 漏检=0误报=0，P50/P95全记录 |
| 16 | 保留静态规划器行为 | ✅ | 134测试全绿，未改主规划器 |
| 17 | 本地低内存测试 | ✅ | javac -Xmx512m + junit-console，134/134，无 daemon |
| 18 | 云端 CI | ✅ | 见末尾 Run ID |
| 19 | README与报告 | ✅ | 7份PHASE9文档+README |

## 2. 核心结论

### 2.1 架构审计（关键：不因类名认定已实现）

主链**没有**真正的动态碰撞检测：DynamicWorld 只做离散快照发布，CollisionObject 单静态
transform，CollisionDetector stateless static。CCD 只接受一个 translation + 一个
obstacleTransform，不支持双方同时运动。TrajectoryGenerator 的 env 是**死参数**——
审计探针实测 s1 生成配 s2 validator 仍 validated=true。TimeAwarePlanner 状态 Key 无时间维，
不能扩展。5 条源码-文档差异已记录（src 为准）。

### 2.2 动态障碍物模型（已实现+已验证）

DynamicObstacle 接口（id/shapeAt/transformAt/boundsOver/validFrom/validTo/errorAt），
恒速实现。静态=特例。实测：恒速 boundsOver 端点精确（5001 采样零漏）；
预测误差 δv 必须膨胀——不膨胀漏 2143/5001，用 ‖δv‖·T 膨胀后 0/5001；
旋转障碍端点并集漏 4999/5001，包围球 0 漏。窗外/NaN 误差禁止外推。

### 2.3 动态 CCD（P0 核心，已实现+已证明）

相对运动法：r(t)=r0+(vA−vB)t，把 B 冻结、A 用相对速度扫掠，**复用现有静态 CCD**
（不复制第二套碰撞系统）。球-球给独立解析解（二次方程判别式，不调 CCD 自证）。
实测：相向/同向/交叉/高速/相切/初始重叠/静止/旋转拒绝/窗口边界全部正确，
100 组随机差分零漏检零误报、接触时刻误差<1e-7。朴素忽略 vB 会真实漏检——
证明相对运动法必要。加减速/多形状未测（无加速度 API），明确标注。

**修了一个真 bug**：底层 sweepSphereSphere 给严格相切赋有限 tPenetration，
ALLOW_TOUCHING 下相切被误判碰撞。已修（disc≈0→tPen=NaN），回归测试锁住。

### 2.4 时空轨迹验证器（已实现未集成）

TrajectoryValidator 独立于 Planner，逐段（不止采样点）用动态 CCD 验证，
含时间递增/速度上限/预测窗口/失败原因。5 测试全绿。
但主链 TrajectoryGenerator 的 env 死参数 + motionState 恒 GROUNDED 未修——
"轨迹被动态环境验证"在主链仍未接通，标已实现未集成。

### 2.5 时空规划算法（研究，原型否决）

理论状态 83,886,080（含速度再×8=6.7亿），实际规划器展开 5-26 节点——差 7 个数量级。
SIPP 安全区间压缩时间维可用但不能直接套（本项目 CCD 无绝对时刻，须升级为相对速度扫掠）。
当前代码**无 WAIT 自环**，不能默认任意位置可等待（给 W1-W6 条件）。
h_t=d/vmax 在全局 vmax 上界下仍可采纳一致，但目标最早到达 T_lo 会破坏最优停止判据，
须改 max(d/vmax, T_lo−t) 并重证。实测：随时间变化的门放进静态快照后，
现有规划器仍 success（无时间维、不产 WAIT）——这是真实能力缺口，当前架构不适合直接时空化。

## 3. 问题与技术债

| ID | 问题 | 状态 |
|---|---|---|
| P9-1 | sweepSphereSphere 相切误判 | 已修复+回归 |
| P9-2 | TrajectoryGenerator env 死参数 | 已发现未修（主链缺口） |
| P9-3 | motionState 恒 GROUNDED 未接 | 已发现未修 |
| P9-4 | 动态类未接主链索引 | 已发现未修 |
| P9-5 | 无 WAIT 自环 | 已发现，给条件未实现 |
| P9-6 | SIPP/Time-Expanded 原型 | 暂缓（当前架构不适合） |
| P9-7 | 加减速/多形状动态 CCD | 未验证（无加速度 API） |
| P9-8 | TemporalEnvironmentSnapshot 结构 | 暂缓（用 DynamicObstacle 列表替代） |
| P9-9 | 精确内存/云端 x86 | 未验证 |

## 4. 未验证 / 暂缓

加减速/多形状动态 CCD、浮点极端边界、旋转 CCD（明确拒绝非实现）、
SIPP/Time-Expanded 完整实现、WAIT 动作、滚动重规划端到端、T_lo 修正验证、
精确内存、云端 x86。

## 5. 一致性检查

代码：DynamicObstacle/ConstantVelocityObstacle/DynamicCollisionDetector/DynamicSweepResult/
TrajectoryValidator + 相切修复；8+5+2 测试类。
报告：7 份 PHASE9 文档，逐条标状态，无虚构。README 更新至第九阶段。

## 6. 最终交付信息

- 最终 Commit：见 git log（本阶段提交）。
- 本地测试：`java -Xmx512m -jar /tmp/junit-console.jar execute --class-path
  "/tmp/gp3-out:/tmp/gp3-testout" --scan-class-path --details=summary` → **134/134 成功**。
- 云端 Actions Run ID：见汇报。
- 原始数据：`reports/benchmark/phase9/`。
