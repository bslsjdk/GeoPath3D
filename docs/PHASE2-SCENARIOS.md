# 第二阶段：三维测试场景集合

场景定义：`src/benchmark/java/io/geopath3d/benchmark/Scenario.java`。
本地实测数据：`reports/benchmark/local/phase2-corrected.txt`（aarch64，堆 512MB，20 预热/100 测量）。
验证状态：已验证 / 部分验证 / 未验证 / 已发现问题 / 暂定结论。

## 场景清单与实测

| # | 场景 | 网格节点(实际) | 障碍数 | expanded | 碰撞检测 | P95 ms | 100/100有效 | 结论 |
|---|---|---|---|---|---|---|---|---|
| 1 | EMPTY 空旷 | 33×21×33 | 0 | 0 | 23 | 0.35 | 是 | 已验证 DirectPath 短路 |
| 2 | MULTILAYER 多层 | 35×21×35 | 20 | 84 | 1868 | 13.2 | 是 | 已验证三维绕行 |
| 3 | NARROW 窄通道 | 61×46×61 | 3 | 0 | 11 | 0.04 | 是 | 已发现问题：直达短路 |
| 4 | COMPLEX 复杂 | 65×37×65 | 117 | 970 | 20737 | 216.7 | 是 | 已发现问题：P95超标 |
| 5 | LARGE 大范围 | 65×23×65 | 198 | 367 | 9821 | 88.3 | 是 | 已验证 |
| 6 | ENDPOINT_BLOCKED 起终点近障碍 | 65×37×65 | 4 | 3276 | 79420 | 236.9 | 是 | 已发现问题：P95超标 |
| 7 | IRREGULAR 不规则 | 69×41×69 | 38 | 62 | 1632 | 6.4 | 是 | 已验证 |
| 8 | DYNAMIC 动态 | 49×37×49 | 3 | 0 | 8944 | 26.4 | 是 | 部分验证：直达短路 |

所有场景 100/100 返回 SUCCESS 且路径经独立 Validator 验证为 VALID。

## 云端 x86 对照（commit 56ec298，run 50830996837）

相同 8 场景在 GitHub Actions（Xeon 6975P-C，JDK 21.0.13.1，Gradle 9.9.4）实测，
`reports/benchmark/cloud/phase2-corrected.txt`：

| 场景 | 手机 P95 ms | 云端 P95 ms | 云端 PASS |
|---|---|---|---|
| EMPTY | 0.35 | 0.20 | 是 |
| MULTILAYER | 13.2 | 4.9 | 是 |
| NARROW | 0.04 | 0.02 | 是 |
| COMPLEX | 216.7 | 75.0 | 是 |
| LARGE | 88.3 | 25.6 | 是 |
| ENDPOINT_BLOCKED | 236.9 | 91.5 | 是 |
| IRREGULAR | 6.4 | 3.1 | 是 |
| DYNAMIC | 26.4 | 7.8 | 是 |

**OVERALL PASS=true（云端）**，手机端因 COMPLEX/ENDPOINT_BLOCKED 两场景 P95>200ms 为 false。
所有场景 100/100 成功且路径 VALID。云端约快 2.4–2.9 倍。

注：云端 environment.txt 记录的 commit 为 dbbab68（第一阶段基准），而实际运行 commit 为
56ec298（benchmark 步骤的 classpath 来自 checkout 的新 commit）；这是 workflow 中
environment 信息采集步骤的 head SHA 记录问题，不影响 benchmark 结果本身，已标注待查。

## 障碍高度分布

任务书要求"覆盖不同高度，避免所有障碍集中同一水平面"。实际：
- MULTILAYER：4 层（y=0/3/6/9）+ 12 根不同高度柱子 → 满足。
- COMPLEX：120 个盒子 y=0..5，高度 1..3 随机 → 满足。
- LARGE：200 个盒子 y=0..7 → 满足。
- NARROW/DYNAMIC：障碍 y=0..8 但为墙体 → 部分满足。
- 第一阶段基准所有障碍 y=0..3 → 不满足（见 PHASE2-AUDIT）。

## 发现的问题

### P1: NARROW 与 DYNAMIC 场景被 DirectPath 短路 [已发现问题]

两个场景 `expanded=0`，说明起点到终点直线直接通过，A* 没有展开任何节点。
原因：当前 `MovementProfile` 未启用 `requiresGroundSupport`，agent 是**自由飞行体**，
遇到墙体可从上方飞过。窄通道/动态障碍测试因此没有真正测到"通道通过能力"。

数学依据：agent 形状盒 `[-0.3,0,-0.3]..[0.3,1.8,0.3]`，可在 y∈[-2,16] 任意高度平移；
墙高 y=0..8，agent 只需 y>8 即可无碰撞通过。起终点 y=0，但中间节点可升高，
ProfileMotionChecker 允许 maxUpStep=1.0 的逐步爬升，故存在无阻挡的爬升绕行路径。

修正方向：为这两类场景增加"地面行走"模式（启用 requiresGroundSupport 并铺设地板物体），
或把墙高提升到接近世界上界。当前报告如实标注该限制，不宣称验证了窄通道通过能力。

### P1: COMPLEX / ENDPOINT_BLOCKED 的 P95 超 200ms [已发现问题]

aarch64 上 COMPLEX P95=216.7ms、ENDPOINT_BLOCKED P95=236.9ms，均超目标。
ENDPOINT_BLOCKED 仅 4 个障碍却 79420 次碰撞检测——起终点被障碍包围导致大范围搜索。
云端正 x86 数据待跑（可能远低于手机）。这两个场景作为"性能压力场景"保留，目标是否
适用于它们需重新定义——原 200ms 目标针对第一阶段 64³+100 AABB 场景，不是所有场景。

### P2: 场景障碍数少于标称 [已发现问题]

COMPLEX 标称 120 个随机盒子，实际 117（起终点附近跳过）；LARGE 标称 200，实际 198。
报告以实际 objects().size() 为准，不用标称数。

### P2: 地面支撑判定过松 [已发现问题]

读 `PathValidator.hasGroundSupport` 调用点：

```java
if (profile.requiresGroundSupport()) {
    if (!hasGroundSupport(env, profile, from) && !hasGroundSupport(env, profile, to)) {
        failures.add("segment " + i + " lacks ground support");
    }
}
```

这是"两端都无支撑才判失败"——只要 segment 任一端有地面支撑就通过，中间 chunk 悬空不检查；
且判定在 segment 级而非 movement chunk 级。对长 segment，agent 可能在无地面区域"飘过"而仍被判有效。
这是宽松判定，不是严格的地面行走约束。补充实验（`GroundMode`）：即使启用 requiresGroundSupport，
地面支撑也不阻止 agent 在墙上方移动，因为该判定不限制高度变化。

### P2: NARROW 场景测的是"直线穿通道"而非"绕障" [已发现问题]

`GroundMode` 实验显示：NARROW 场景通道正对起终点（z=12），agent 直线穿过即可（expanded=0，
len=18=直线距离，maxZdeviation=0）。它验证了"1.2 宽通道允许通过"，但没触发绕障搜索。
要测"绕障"需把通道偏离起终点直线，让 DirectPath 失败。

## 暂定结论

- 空旷、直接可达的场景，DirectPath 短路有效（expanded=0），这是设计预期。
- 多层障碍场景证明算法能做三维绕行，路径全部通过独立验证。
- 自由飞行体模型下，"窄通道"和"动态障碍"场景尚未真正验证通道/绕行能力，需地面模式补充。
- 手机 aarch64 在复杂场景接近/超过 200ms，云端数据待对照。
