# 第十阶段：主链集成与安全闭环

## 1. 第九阶段的假象（已修复）

第九阶段审计（基于 76244ee 快照）确认九条假象全部属实：动态类与静态主链互不调用、
TrajectoryGenerator 的 env 是死参数、MotionState 恒 GROUNDED、agentR=0.3、t0/t1 死参数等。
本阶段逐条修复，证据见各子报告与总报告。

**审计快照说明**：PHASE10-ARCHITECTURE-AUDIT.md 与 PHASE10-TRAJECTORY-MODEL.md 由并行子代理
在基线 76244ee 固定快照上完成，记录的是"修复前"状态；修复在后续 commit 91e3134 / 216f225。
两份报告与当前源码的差异是时间差，不是矛盾。

## 2. 完整调用链（已接通）

```
TemporalEnvironmentSnapshot (不可变: staticEnv + dynamicObstacles + revision + window)
    |
    v
GeoPath3D.generateTemporal(path, env, vp, resolver)  -> TrajectoryGenerator
    |   (env 真正用于静态验证 + revision 校验 + 梯形时间模型 + resolver 判定 MotionState)
    v
Trajectory
    |
    v
GeoPath3D.validateTemporal(traj, env, agentShape, clearance, t0, t1)
    |
    +-- 静态: PathValidator(CollisionWorld(staticEnv))
    +-- 动态: TrajectoryValidator(真实 agentShape, t0/t1)
    |       +-- 宽相位: TemporalEnvironmentSnapshot.candidatesOver(boundsOver)
    |       +-- 窄相位: DynamicCollisionDetector (能力契约+误差膨胀+ContactPolicy)
    v
VALIDATED / INVALID / UNSUPPORTED
```

## 3. 正式公开 API

`GeoPath3D.generateTemporal(...)` 与 `GeoPath3D.validateTemporal(...)`——两个公开方法，
端到端测试 `TemporalIntegrationTest` 5 个全绿：
- 生成→验证通过。
- 横穿动态障碍被正式 API 检出（INVALID + reason 含 dynamic）。
- 预测窗外 → UNSUPPORTED（不返回安全）。
- 静态/动态 ID 冲突 → 构造拒绝。
- 动态列表防御性复制。

## 4. UNSUPPORTED 向上传播

未知运动、未知误差、窗外、CompoundShape、旋转、几何不支持——全部返回 UNSUPPORTED，
不静默按固定姿态/零速度/零误差计算。验证器 status 明确三态。

## 5. Fallback

TrajectoryGenerator 生成路径经完整静态验证失败时返回 INVALID（不再生成"看似合理"的
fallback 路径却标 validated=true）。无运动模型时返回 UNSUPPORTED。

## 6. 状态

已实现+已测试：正式 API 端到端、不可变快照、宽窄相位、UNSUPPORTED 传播。
未验证：异步/并发调用（快照不可变已防御性复制，但未做并发压测）。
