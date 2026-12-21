# 第十阶段：预测误差真正进入碰撞判定

## 1. 修复的核心问题（P0）

第九阶段 `DynamicCollisionDetector` 完全没调用 `errorAt()` / `boundsOver()`——
预测误差研究停留在报告层，未影响任何碰撞结果。已修复。

新增 `DynamicObstacle.maxErrorOver(t0,t1)`：整个区间的保守误差上界。
- 未知（NaN/Infinity）→ CCD 返回 UNSUPPORTED，绝不当零。
- `ConstantVelocityObstacle` 误差线性增长（errorRate≥0 单调），上界取 t1：`errorRate*(t1-validFrom)`。

## 2. 误差进入窄相（不是只扩 AABB）

- **球-球解析分支**：`R = rA + rB + err`，误差直接膨胀接触半径。
- **Box 障碍分支**：`inflate(baseAABB, err)` 后用静态 CCD 做窄相（不是只宽相位筛选）。
- **Box agent vs Sphere 障碍**：球半径 `rB + err`，复用 sphere-box 静态扫掠。
- **CompoundShape**：显式 UNSUPPORTED（不静默退化成小球）。

宽相位 `TemporalEnvironmentSnapshot.candidatesOver(t0,t1)` 用 `boundsOver` 按整个时间窗筛选，
动态障碍单时刻 AABB 不当全窗口包围。

## 3. 验证

`DynamicSafetyTest.predictionErrorInflatesNarrowPhase`：带误差的障碍比无误差更早或同时检测到接触。
`Dynamic200DifferentialTest.twoHundredScenesBoxVsSphereWithError`：200 组带误差 Box 场景全支持，无误报为安全。
子代理 p9-model 实测：不膨胀漏 2143/5001，‖δv‖·T 膨胀后 0/5001（本阶段把该机制接入窄相）。

## 4. 状态

已实现+已测试：误差上界、未知误差 UNSUPPORTED、球/Box 窄相膨胀、200 组差分。
未验证：非单调误差上界（接口允许自定义 maxErrorOver，但未提供内置模型）。
