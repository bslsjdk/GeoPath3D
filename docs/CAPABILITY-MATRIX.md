# GeoPath3D 能力矩阵（v0.6.0，协议 1.0）

基线：`bootstrap` `d1b1a5c4e61d75ee81dba85dd06aa00536a9e2f6`（v0.5.0）+
`CapabilityMatrix` API（v0.6.0，additive，协议仍 1.0）。本文件与 `Capabilities`/`CapabilityMatrix`
代码一致；任何能力变更必须同时更新代码、测试、本文件、`INTEGRATION_CONTRACT.md` §12/§18 与版本发布。

## 1. 如何查询

```java
GeoPath3D engine = new GeoPath3D();
CapabilityMatrix m = engine.capabilityMatrix();     // 不可变，按 id 排序
m.status("movement.swim");                          // Optional<CapabilityStatus> = UNSUPPORTED
m.unsupported();                                    // 带 reason 的列表
m.requestModeSupported(MovementMode.SPRINT);        // true
engine.capabilities().supportsRequestMode(MovementMode.STEP_UP); // false（action/primitive）
engine.capabilities().supportsMovementMode(MovementMode.SNEAK);   // true
```

规则：
- **`supportsMovementMode`** 表示该模式是引擎支持的动作/执行原语或请求模式（与 0.5.0 兼容）。
- **`supportsRequestMode` / `CapabilityMatrix.requestModeSupported`** 只对 `WALK/SPRINT/SNEAK` 为 true；
  只有这些值可以传给 `PlannerRequestBuilder.mode(...)`。`STEP_UP/STEP_DOWN/JUMP/FALL/WAIT/STOP/LOOK_AT`
  是动作/执行原语，不是请求模式；传入 `mode()` 会被 `PlannerRequest` 以 `IllegalArgumentException:
  unsupported request movement mode` 明确拒绝（不会静默降级）。
- **`CapabilityStatus`**：`SUPPORTED`（引擎实现+测试；真实客户端证据另记）、`UNVERIFIED`（代码或提案存在但
  缺少真实客户端/完整验证）、`UNSUPPORTED`（未实现；调用方不得发送请求或动作）。内置矩阵不声明任何
  UNVERIFIED 能力，所有非 supported 项都是 UNSUPPORTED 且带非空 reason；未知 id 返回 `Optional.empty()`，
  绝不视为 supported。

## 2. 内置矩阵（`CapabilityMatrix.engine()`）

| id | 状态 | 说明/证据 | 限制/后续 |
|---|---|---|---|
| `movement.walk` | SUPPORTED | 地面请求模式 + 逐 tick 动作生成（默认）；`ActionGenerator/ActionMotionChecker` | 仅地面资格（onGround，无流体/飞行/骑乘）；真实客户端 WALK 证据见 mc-ai v0.5.0 / Phase36 |
| `movement.sprint` | SUPPORTED | 请求模式；`MotionParameters.sprintGroundSpeedFactor=1.3`、`Output.sprint()`；单测 `SprintSneakDynamicsTest/BoundaryTest`；真实客户端 mc-ai PR #125/run 52340232591 job 161882076938，v0.5.0 复核 | 仅地面；真实客户端证据在 mc-ai 仓库 |
| `movement.sneak` | SUPPORTED | 请求模式；0.3 速度因子、边缘退让 0.05、1.5 高 profile；真实客户端同 run（8 方向边缘/净空/重放） | 仅地面；真实客户端证据在 mc-ai 仓库 |
| `movement.step_up` / `step_down` / `jump` / `fall` / `wait` | SUPPORTED | action/路径原语（`ActionKind`/`ActionGenerator`/`JumpDynamics`/`WaitAction`），非 `mode()` 请求值 | 动作/时序与真实客户端证据分别见 PHASE21/27/36；不含游泳/攀爬 |
| `movement.stop` / `look_at` | SUPPORTED | 执行/恢复制动与朝向原语（`BrakePlanner`/`Output`），非 `mode()` 请求值 | 执行层能力，不是路径 step |
| `movement.swim` | UNSUPPORTED | `PlayerState.groundNavigationEligible()` 排除 `inWater/swimming`；`NavigationExecutionController`/`RecoverySession`/`NavigationCoordinator` 显式拒绝并 `PLAYER_STATE_UNSTABLE`；无流体观察契约、游泳物理/动作、桥输入 | 0.7.0 候选：需 mc-ai 提供液体状态/高度（`WorldStateSource` 扩展）、`ActionKind.SWIM`/输入语义与真实客户端探针；最小生存可用搭桥/绕行 |
| `movement.climb` | UNSUPPORTED | 无可攀爬方块观察契约、爬升 profile/动作/桥输入；地面资格拒绝 | 0.7.0 候选：需 `WorldStateSource` 可攀爬状态、`CLIMB` 动作与真实客户端探针 |
| `movement.fly` | UNSUPPORTED | `PlayerState.groundNavigationEligible()` 排除 `flying`；无飞行/鞘翅动力学与控制模型 | 非地面自主生存范围；需新物理/控制契约 |
| `movement.lava` | UNSUPPORTED | `inLava` 排除；无熔岩危险运动模型 | 作为危险环境安全停止，而不是穿越 |
| `vehicle.boat` | UNSUPPORTED | `PlayerState.passenger` 被地面资格拒绝；无载具观察/控制契约、船运动模型 | 非最小生存必需；未来 `VehicleObservation`/`VehicleControl` 契约（见 §3） |
| `vehicle.minecart` | UNSUPPORTED | 同上；无轨道/矿车观察或控制模型 | 同上 |
| `vehicle.horse` | UNSUPPORTED | 同上；无骑乘实体观察/控制/运动模型 | 同上 |

**真实客户端验证边界**：GeoPath3D 仓库是纯 Java 引擎，`src/main/java` 无 Minecraft/Fabric/Mojang 引用；
本仓库的证据层为单测/随机边界/基准（当前 742 测试；Stage 9 复核见 `docs/STAGE9-AUDIT.md`）。真实客户端行为证据
（1.21.1/26.3/26.4.1 或历史 Fabric 套件）保存在 mc-ai 仓库；本版本只新增纯 Java API/文档/测试，
不会把 mc-ai 的真机结果外推到未验证能力。

## 3. 未来 0.7.0 契约字段建议（不本次实现，不提前开表）

- **SWIM/CLIMB（引擎侧）**：`WorldStateSource` 增加有界查询（建议 `fluidStateAt(x,y,z)` 返回
  `NONE/WATER/LAVA` + 高度/充满度，`climbableAt(x,y,z)`/支撑类 `climbableTag`）；`PlayerState` 已有
  `inWater/swimming/inLava`，需明确水中/贴墙状态；新增 `ActionKind.SWIM/CLIMB` 与 `MovementProfile`
  参数（浮力/阻力/划水/爬升速度）；`NavigationExecutionController.Output` 增加对应输入/释放语义；
  mc-ai Bridge 需 `set_input` 水中/攀爬输入与真实探针（含水下导航、上浮、梯子/藤蔓上升下降、边缘失败）。
- **载具（mc-ai 侧采集 + GeoPath3D 模型）**：`VehicleObservation{vehicleId,type,position,velocity,
  collisionShape,worldToken,dimension,observedTick,validToTick}`、`VehicleControl{forward,sideways,
  yaw,jump/brake,release}`；`PlayerState.passenger` 与 `vehicleId` 关联；GeoPath3D 需独立的载具运动
  模型与可取消/安全停止语义；在契约、引擎测试与真实客户端探针全部就绪前保持 `UNSUPPORTED`。
- **真实客户端证据门槛**：任何 `UNVERIFIED -> SUPPORTED` 开表必须带真实客户端 run/job/artifact 与
  可复现探针；不得以 fake-bridge/单测代替。
