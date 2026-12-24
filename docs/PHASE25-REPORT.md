# GeoPath3D 第二十五阶段报告（动态实体避障与时空规划）

- 基线：`bootstrap` = `4bfbac24633d98ac18e674eb77cd2c7658a1cae9`（Phase 24 报告最终提交；任务书要求的 run `51533955192` 在开发开始时核对为 completed **success**）。
- 工作分支：`phase25`（从 `4bfbac2` 创建，未直接在 bootstrap 开发）。
- 代码里程碑 SHA：
  - `a1c0dc8` Phase24 恢复契约三处修复（红测试先行）；
  - `d8f82bf` 不可变 EntityObservation/EntityPrediction 模型（tick 时间轴）；
  - `f07676d` TemporalActionValidator（动作时间轴逐区间 CCD）；
  - `851351e` TemporalActionPlanner（到达 tick 状态、安全 WAIT、A*==Dijkstra）；
  - `87869f4` DynamicRevision 双门禁 + 恢复包络动态风险监控；
  - `0d4bcbc` Fabric 实体观测接入 + 真实客户端 Phase25 harness + workflow job；
  - 本报告前最后代码提交：动态规划基准（entity sweep）。

## 0. 结论速览

- 核心测试 **457/457** 全绿（Phase 19–24 全部历史测试保留，新增 26 个 Phase25 测试：契约 3+实体模型 7+时间验证器 5+时间规划器 6+DynamicRevision 2+运行时门禁 3）。
- Fabric：主+客户端 javac 通过；无客户端单测 13 项绿；本阶段新增 FabricEntityObservationSource（基于 1.21.1 yarn 映射核对的真实语义）。
- 独立差分通过：空中轨迹 vs IndependentJumpReference（零代码共享）TP=19/TN=1、0 FP/FN/UNSUP/UNCERTAIN/REF_FAILED；落地弹道独立参考 TP=48/TN=6 全一致。
- 真实客户端（1.21.1 Fabric + Xvfb，run `51567902094` job `phase25`，artifact `17759838369`）：**20/20 动态实体场景通过**；同 run Phase 19–24 回归（acceptance/phase20/phase21/phase22/phase22cal/phase23/phase24/autonav/execperf）全部 success。
- 七 workflow 在 phase25 分支 CI（commit `0d4bcbc`）全部 success：build `51567874615` / benchmark `51567879239` / benchmark-phase2 `51567883602` / mc-adapter `51567888526` / fabric-adapter `51567892669` / fabric-client-selftest `51567897472`（首轮因 downloadAssets 网络超时 stall，重跑 success）/ fabric-client-autonav `51567902094`（job phase25 `159379063633`，20/20，artifact `17759838369`）。
- **最终代码提交 `eac7cc2`**（含 harness 实体观测源修复 + partial JSON + watchdog 调整 + benchmark 预算回填，纯测试/CI 差异）上七 workflow **再次全部 success**：build `51585046171` / benchmark `51585046319` / benchmark-phase2 `51585046146` / mc-adapter `51585046035` / fabric-adapter `51585046213` / fabric-client-selftest `51585046249` / fabric-client-autonav push 触发 `51585046504` 与 dispatch 触发 `51585046221` 均 success；phase25 job `159436263477`（20/20，artifact 含 maxObs=65 的真实观测计数）。
- 修复记录：中途发现 harness 使用自己的 FabricNavigationExecution 实例而实体观测源只挂在主 client 实例上 → 所有动态场景 obs=0 空转通过；已在 phase25 setup 中为 harness 实例单独挂 FabricEntityObservationSource 并要求 entitySeen（maxObs>0）才算通过。

## 1. Phase24 恢复契约修复（红测试先行，已验证）

- **2.1 版本读取失败必须拒绝**：红测试 `Phase25RecoveryContractTest.brakingRejectsNullVersionObject` 在 Phase24 代码上失败（generation 不 bump、旧轨迹继续下发）。修复后 `checkEnvelopeConsistency` 对 null（`CHUNK_VERSION_UNRELIABLE`）、`reliable=false`（明确拒绝）、token 缺包络区块（`CHUNK_UNLOADED`）、区块状态变化（`CHUNK_UNLOADED`）全部二次失效并递增 generation。BRAKING 与 AIRBORNE_RECOVERY 两条路径都验证。
- **2.2 二次空中失效策略统一（方案 A 保守策略）**：`secondaryInvalidation` 与 `invalidate()` 现在行为一致——空中恢复轨迹被包络失效后设置 `allowAlternateLanding=false`，只允许重新验证原剩余落地轨迹；不安全即明确失败，绝不重新求解新落点（`airborneRecomputations==0` 断言）。选择理由：现有 `AirborneRecovery.solve` 的横向候选在墙/障碍环境中经常不可证明安全，保守策略避免"看起来成功了其实是新发明落点"。
- **2.3 清理无效 coverage 接口**：删除了 `coverageForEnvelope()`（原来 `return null` 且无验证）及其调用点；包络的区块集合 + lifecycle/version token + 非 null live token 三者构成不变量（有专门测试证明 token 缺区块即拒绝）。

## 2. 实体观察数据模型与运动预测契约

- `EntityObservation`（不可变，纯数值/几何，无 Minecraft 类型）：entityId/type/shape(局部盒)/position/velocity(格每 tick)/observedTick/worldToken/dimension/validToTick/errorRatePerTick。
- `EntityPrediction`：窗口 [observedTick, validToTick] 内的 transformAt/motionOver/errorAt/maxErrorOver；**窗口外一律抛异常或返回 UNKNOWN，绝不外推**；UNKNOWN 运动 `maxErrorOver=NaN`（绝不 0）、velocity 保留观测值（不清零）、motionOver=UNKNOWN（CCD 必须 UNSUPPORTED）。保守包络 `conservativeBoundsOver` 仅作宽相剪枝，不是安全证明。
- 时间单位统一为 **tick**（1 tick=1/20s，`ticksToSeconds` 显式转换并有测试）。
- `FabricEntityObservationSource`（客户端线程）：核对过的语义——`getBoundingBox()` 世界 AABB；`getVelocity()` 服务端最后下发的每 tick 速度；`isAlive()/isRemoved()` 过滤死亡/移除；相关实体 = LivingEntity + minecart/boat/shulker（参与碰撞或推挤），排除 item/experience_orb/arrow/display/marker/armor stand 等非阻挡实体；运动能力契约 = 速度历史稳定性（每 tick 变化 ≤0.02 格/tick，MIN_HISTORY=3）证明 CONSTANT_VELOCITY，否则 UNKNOWN。

## 3. 动态碰撞接入动作轨迹

`TemporalActionValidator` 对动作轨迹每对相邻样本 [t_i, t_{i+1}] 构造玩家运动段（位移/每 tick），对每个候选实体用 `DynamicCollisionDetector.sweep` 做连续碰撞（相对速度 CCD），预测误差进入窄相膨胀（既有 DynamicCollisionDetector 契约：UNKNOWN 误差 → UNSUPPORTED）。结果四类：`NO_COLLISION_PROVEN / COLLISION_PROVEN / UNSUPPORTED / NUMERICALLY_UNCERTAIN`，只有第一类可通过。

关键测试 `samePathDifferentDepartureTimeHasDifferentVerdict`：同一几何路径，出发 tick=0 → COLLISION_PROVEN；出发 tick=40 → NO_COLLISION_PROVEN。这证明时间状态真实参与判定，而不是"当前没碰撞就永远安全"。

## 4. 带时间状态的规划器

- `TemporalActionPlanner`：状态 = (动作宏静止位置, 绝对到达 tick)；边 = 真实动作宏，cost = duration(action) ticks；每条边依序通过：静态动作生成/验证 → 终点支撑 → 动态 CCD（整条轨迹逐区间）→ 宏静止契约。A* 启发式 h=ceil(|p−goal|/maxDisplacementPerTick) 可采纳（每 tick 位移上界、动态只增代价），Dijkstra 模式作为最优性 oracle：测试 `astarMatchesDijkstraOptimalCost` 断言两者到达 tick 相等（=96）。
- **WAIT**：零位移时间边，仅在真实地面静止、全程支撑、误差膨胀后的实体扫掠体积不进入玩家碰撞箱、等待时间计入成本时可用（`waitSafe` 逐条验证）；空中不允许。测试：WAIT 后到达 ≥ 无障碍到达；parked 阻挡时 WAIT 也救不了 → 明确失败。
- 搜索规模统计（entities=1 场景，P50）：expanded=966、generated≈19k、WAIT 转移=7718、dynamicChecks=14275、openPeak=5271、positionStates≈4k、timeStates≈100（完整数据见基准报告）。
- `TimeAwarePlanner` 的 (cell, heading) travel-time 原型未被误用——它是 Phase 6 原型，本阶段的真实时间状态在 `TemporalActionPlanner`，报告明确区分。

## 5. DynamicRevision 与运行时安全执行

- `DynamicRevision`：独立于静态 WorldChangeLog 的单调计数器，实体观测/预测实质变化时 bump。
- `RecoverySession.checkEnvelopeConsistency` **最先**运行动态门禁（实体不触发方块版本钩子，静态门禁会漏）：`dynamicRiskInEnvelope`（剩余轨迹体积 × 误差膨胀实体扫掠体积相交 = 风险；UNKNOWN/EXPIRED 观测 = 风险）或 stale revision → 二次失效：generation 递增、旧轨迹控制立即停发、回到 INVALIDATED 从真实状态重新评估。
- `ReplanStateMachine` 增加 BRAKING/AIRBORNE_RECOVERY → INVALIDATED 转移（二次失效）。
- Fabric 接线：`FabricNavigationExecution` 每 tick 在走廊 ROI 观察实体，实质变化 bump DynamicRevision；`FabricRuntimeRecovery` 通过动态桥把观测/revision 传入恢复会话门禁。
- 测试：风险进入包络 → 旧轨迹输入释放 + generation 递增 + 状态 INVALIDATED；stale revision 同样处理；无风险不误伤。静态 RegionVersion 与动态 DynamicRevision 是**双重门禁**（两个独立计数器，测试证明互不替代）。

## 6. 真实客户端动态实体验收（20/20 通过）

场景（真实服务端刷出的僵尸，服务端 tick 驱动速度，非 FakeEntity）：静止实体在路径上、横穿路径（不同出发时刻）、同向、相向、先离开、departure_time 语义、安全等待后通过、实体进入跳跃弧、实体接近落点、变向、突然加速、实体移除、新实体进入走廊、观测过期、UNKNOWN 能力、双实体、实体传送、执行中进入剩余包络（恢复触发）、执行中消失（重规划到达）、动态+静态组合。通过标准区分"绕行/等待/安全继续/明确失败"，安全失败不冒充成功。

## 7. 性能（核心基准 `benchmarkPhase25`，5 预热 + 30 正式，30<100 不报 P99）

| entities | ok | total P50 | total P95 | expanded P50 | WAIT 转移 P50 | dynamicChecks P50 | openPeak P50 |
|---|---|---|---|---|---|---|---|
| 0 | 30/30 | 917.5ms | 1033.2ms | 182 | 1448 | 2463 | 954 |
| 1 | 30/30 | 3125.1ms | 3438.0ms | 966 | 7718 | 14275 | 5271 |
| 2 | 30/30 | 13132.4ms | 14871.0ms | 2619 | 20767 | 39345 | 14907 |

- 成本随实体数近似线性增长（dynamicChecks 与实体数成正比），主瓶颈是时空状态爆炸（WAIT 转移多）——SIPP 安全区间压缩是后续优化方向，本阶段以 Time-Expanded A* 为正确性 oracle。
- 真实客户端每 tick 动态观测开销包含在恢复 tick 指标中（同 Phase24 采集路径，首恢复 tick 0–3ms 未回退）。
- P99 需 ≥100 正式样本，本阶段 30 样本按规则不报。

## 8. 已实现 / 仅模拟 / 未验证 / 暂不支持

- **已实现+核心测试通过**：Phase24 三处契约修复、实体观察模型、预测契约、TemporalActionValidator、TemporalActionPlanner（A*+WAIT+Dijkstra 对照）、DynamicRevision 双门禁、运行时动态风险恢复。
- **独立差分通过**：动态 CCD vs 静态 CCD 参考（静态退化）、时间搜索 vs Dijkstra 最优成本（到达 tick 相等断言）。
- **真实客户端通过**：20/20 动态场景（真实僵尸、真实服务端运动、真实观测）。
- **仅模拟**：预测误差 P95/最大值统计——真实客户端记录了 obs/entityRev/dynRev 指标，但未按实体类型分桶输出完整误差分布（记为部分验证）。
- **未验证**：多人高延迟/服务端回滚下的动态观测（延续 Phase24 限制）；SIPP 实现与对照（本阶段只做 Time-Expanded A* oracle，SIPP 列为后续）；预测窗口 >80 tick 的远期预测精度。
- **暂不支持**：实体旋转碰撞体、非恒速预测模型（未知运动一律 UNKNOWN→拒绝）、战斗/攻击逻辑（实体只作为障碍）。
