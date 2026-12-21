# 第十阶段：正确性验证

## 1. 200 组固定种子差分（已验证）

`Dynamic200DifferentialTest`（seed 20261221）：
- 球-球 200 组：TP>0、TN>0、**FN=0、FP=0**，接触时刻误差 <1e-6。
- Box-vs-Sphere 带误差 200 组：全部 supported，无漏检为安全。
- 未知运动 200 组：**200/200 全 UNSUPPORTED**，绝不返回安全。

## 2. 运动能力契约（已验证）

DynamicSafetyTest 7 个：未知运动 UNSUPPORTED、未知误差 UNSUPPORTED、恒速一致性、
误差膨胀进窄相、相切策略、真实穿透、非有限输入拒绝。

## 3. 轨迹验证器（已验证）

TrajectoryValidatorTest 7 个：真实形状、t0/t1 参与、第一节点速度、段速度、
动态碰撞、CompoundShape UNSUPPORTED。

## 4. 轨迹生成器（已验证）

TrajectoryTest 7 个：env revision 校验、env 真正用于静态验证、unsupported resolver、
时间模型静止起步/静止结束、duration 一致、同 revision 几何变化必须失效。

## 5. 端到端集成（已验证）

TemporalIntegrationTest 5 个：正式 API 生成→验证、动态碰撞检出、窗外 UNSUPPORTED、
ID 冲突、不可变列表。

## 6. 静态回归（已验证）

原 134 测试 + 新增 19 = **153/153 全绿**。静态规划器（A*/Dijkstra/CCD/PathValidator）行为未变。

## 7. 独立参考

球-球用解析判别式（不调用 CCD 自证）；Box 用静态 CCD 的相对运动归约（第九阶段已证）。
采样实验只用于发现错误，非连续安全的数学证明。

## 8. 未验证

Box swept SAT 独立参考（未构造独立实现）、非单调误差上界、旋转 CCD（明确拒绝）、
真段内加速度 CCD 包络（未实现）、异步并发。
