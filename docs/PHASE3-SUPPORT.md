# 第三阶段：移动支撑模型设计与测试

## 1. 先定义，再判断（不预设现有判定必须改）

任务书要求"先建立明确的几何定义，再通过反例和边界测试判断"。定义如下：

- **接触高度 footY** = agent 碰撞形状在参考点 p 处的最低点 y = p.y + localBounds.minY。
- **足迹 footprint** = 碰撞形状在水平面 (x,z) 的投影范围 `[p.x+minX, p.x+maxX] × [p.z+minZ, p.z+maxZ]`。
- **支撑探测体** = 足迹向下延伸 `probeDepth`（MovementProfile.groundSupportProbe）的薄 AABB：
  `[footY - probe, footY - 1e-9]`。
- **被支撑** = 存在环境物体与探测体相交，且该物体**顶面** `ob.maxY ∈ [footY - probe, footY + 1e-9]`。
  即支撑面必须在脚底附近或以下；头顶物体（ob.minY > footY）不算支撑。
- **连续支撑** = 沿移动的每个 primitive chunk 采样点都被支撑。

这个定义刻意区分"接触"与"支撑"：接触是碰撞检测（不能穿入），支撑是重力约束（不能悬空）。
两者语义不同，不能互相替代。

## 2. 现有判定的反例（证据）

原 `PathValidator` 判定：

```java
if (!hasGroundSupport(from) && !hasGroundSupport(to)) fail;   // 两端都没支撑才失败
```

且 `hasGroundSupport` 的探测盒**硬编码 ±0.3**，与 agent 实际尺寸无关。探针实测（`/tmp/SupportProbe.java`）：

| 反例 | 结果 | 判定 |
|---|---|---|
| 长段两端有地面、中间 4 单位空隙 | 两端 true、中间 false，旧判定仍通过 | **已发现问题 F6** |
| agent 宽 4（±2）跨在 x=±1.5 两柱上 | 硬编码 ±0.3 探测中心 → false，实际有支撑 | **已发现问题**：尺寸变化失效 |
| 物体在脚上方 0.9（超 probe） | false | 正确 |
| 物体顶面正好在 footY | true | 正确 |
| 头顶物体（底 y=1，脚 y=0） | 旧判定可能误判 | 需顶面约束 |

结论：现有判定**确实需要修改**，但不是因为"任务书说要改"，而是反例证明它在尺寸变化和跨空隙时出错。

## 3. 修正实现

新增 `io.geopath3d.movement.SupportModel`：
- 探测范围取 `collisionShape.worldBounds(IDENTITY)` 的真实水平范围，不再硬编码。
- 顶面约束：`ob.maxY <= footY + 1e-9 && ob.maxY >= footY - probe - 1e-9`。
- `unsupportedFraction(profile, from, to)` 按 movement profile 的 chunk 划分逐点采样。
- `supportAlong()` 要求每段每个 chunk 都有支撑。
- 不实现重力/跳跃：本模型只回答"位置是否被支撑"，时间维度留给后续。

`PathValidator` 接入 SupportModel：segment 判定改为 `unsupportedFraction > 0` 即失败。
保留 `hasGroundSupport(pos)` 作为单点查询 API，并明确标注它是单点语义。

## 4. 边界测试（7 个，全部通过）

`src/test/java/io/geopath3d/regression/SupportModelTest.java`：

| 测试 | 期望 | 结果 |
|---|---|---|
| 间隙 0.9 > probe | 不支撑 | PASS |
| 顶面贴脚 | 支撑 | PASS |
| 头顶物体 | 不支撑 | PASS |
| 小 agent 跨柱中心 | 不支撑 | PASS |
| 大 agent 跨柱中心 | 支撑 | PASS |
| 长段中间空隙 | 连续支撑=false | PASS |
| 平坦地面整段 | 连续支撑=true | PASS |

另加 `noRequirementMeansAlwaysSupported`：不要求支撑的 profile 恒返回支撑（自由飞行体）。

## 5. 验证状态与未覆盖

- **已验证**：上述 7 个边界 + 原有 62 个回归测试（合计 69/69 绿）。
- **部分验证**：斜面支撑（顶面约束按 AABB 近似，未做任意斜面法线判定）。
- **未验证**：动态支撑面（移动平台）、跳跃状态机、支撑面摩擦/稳定性。
  原因：本阶段聚焦几何定义与反例，时间维度模型需要新的状态机接口，列为后续问题。

## 6. 与碰撞检测的一致性

支撑判定复用 `world.queryAabb`（broad phase）的候选，但**不**用 CCD——支撑是瞬时几何关系，
不是扫掠事件。碰撞检测（CCD）防止穿入，支撑模型防止悬空，两者独立且互补。
`ContactPolicy` 只影响碰撞判定，不影响支撑（支撑是几何接触，不是"碰撞"）。
