# 第十二阶段：架构审计与安全契约复核

## 1. 执行前审计（基线 cd53c7e）

重新核对：默认分支 bootstrap、单分支、无 PR、build 50873233221 / benchmark 50873187294+50873187486 全 success、
工作区干净、HEAD=cd53c7e 与远端一致。按任务书要求建独立工作分支 phase12 完成，最后合并回 bootstrap。

## 2. 六个缺陷的真实性与重现（Milestone A）

写 `Phase12DefectReproTest` 先重现，再修。结果：
1. **宽相漏检**（Agent 形状/偏移/clearance/曲线极值被忽略）——真实，写在 P0 修复。
2. **静态曲线漏检**（只查端点连线）——真实，写在 P0 修复。
3. **段位置/速度跳变未检查**——真实，3 个失败测试（位置跳变/速度跳变/时间间隙）。
   注：时间间隙测试实际原本就通过（duration 检查已覆盖），如实标注，不冒充缺陷。
4. **ContactPolicy 静态动态不一致**——真实，动态窄相硬编码 TOUCHING_IS_COLLISION。
5. **Resolver 状态丢失**——真实，返回 AIRBORNE 但轨迹节点是 GROUNDED。
6. **加减速阈值混用**——真实，|a|≤max(maxAccel,maxDecel) 会放行超速加速度。

## 3. 关键设计：统一有效几何

新增 `EffectiveShape.of(shape, clearance)` 作为宽相与窄相**共享**的有效碰撞几何：
- Sphere → r+clearance；Box → 保守外接球（覆盖 box 偏移+尺寸+clearance）。
- 无法保守膨胀的形状 → null → 上层 UNSUPPORTED（不静默忽略）。
TrajectoryValidator 窄相用 `effective.narrowShape()`；
TemporalEnvironmentSnapshot.sweptBoundsOf 用 `effective.localBounds()` 扩展参考点运动 AABB。
两者用同一 shape 和 clearance，消除"宽相用 Box、窄相用 Sphere"的不一致。

## 4. 状态

已实现+已测试：6 缺陷重现与修复、统一有效几何、工作分支隔离。
