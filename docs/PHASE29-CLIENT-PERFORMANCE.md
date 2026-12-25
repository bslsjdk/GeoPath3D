# GeoPath3D Phase 29：Minecraft 真实客户端测试极限提速

- 基线：Phase 28 提交 `243e02d`（分支 `phase28`），从 `bootstrap` `4215392` 的 CI 实测数据做耗时拆解。
- 独立分支：`phase29`（worktree `/tmp/gp3-phase29`）。
- 纪律：保留全部场景、真实 Fabric 客户端、真实世界状态、真实导航执行、原有断言与 ARRIVED / SAFE_STOP 判定；没有改动导航算法；只 dispatch 了针对性手动验证，没有触发完整 Minecraft 回归。

## 1. P0：真实耗时分布（先定位，不归因于“Minecraft 启动”）

### 1.1 基线 `4215392` 单轮 11 个客户端 job 的步骤耗时（GitHub Actions API 实测）

| 步骤类别 | 11 job 合计秒 | 占比 | 说明 |
|---|---|---|---|
| `Run ... scenarios under Xvfb`（11 个客户端场景循环） | **2227 s** | 73.4% | 真实客户端内跑场景，其中每个 job 只有前 ~22–32s 是 Fabric/世界加载 |
| `Create a singleplayer world with the Fabric server` | **554 s** | 18.3% | 11 个 job 各自启动 `runServer` 生成**内容相同**的世界（每 job 45–59s，含固定 `sleep 5`） |
| `Install Xvfb, Mesa ...` | 140 s | 4.6% | 每 job 各装一次 |
| `Setup Gradle` | 112 s | 3.7% | 每 job 各初始化一次 |
| Artifact 上传 + checkout + setup-java | 13 s | 0.4% | 不是瓶颈 |
| **合计（CPU 秒）** | **3033 s** | 100% | 11 个 job 并行在多个 runner 上，wall = 最长 job 612s |

**Top5 最慢场景所在 job / 单 job 墙钟**：`phase26` 612s（其中 Xvfb 519s，单场景 `static_entity_on_path` ~80s）、`phase24` 526s（Xvfb 432s）、`phase23` 402s（Xvfb 297s，单场景 `stone_to_ice_replan` ~50s、`ice_to_stone_replan` ~50s）、`phase25` 352s（Xvfb 243s）、`acceptance` 308s（Xvfb 203s，单场景 `detour_wall` ~60s）。
详细按阶段拆解见 §1.2；单场景 `flat_walk` / `static_entity_on_path` 的事件级证据见 §1.3。

### 1.2 客户端内部阶段拆解（来自 `latest.log` 时间戳 + artifact JSON）

每个客户端 job 里**已经**是同一个 JVM 连续跑 10–20 个场景，不存在“每个场景起一个 JVM”的浪费。真实分布（以基线 `phase26` 612s job 为例）：

| 阶段 | 实测耗时 | 证据 |
|---|---|---|
| JVM 启动 + Fabric Loader 加载 1.21.1 | ~5–9 s | `Loading Minecraft 1.21.1 with Fabric Loader` → `Setting user` |
| Minecraft 客户端启动 + 资源加载 | ~4–8 s | `Setting user` → `Reloading ResourceManager` → `Starting integrated minecraft server` |
| 世界创建/加载 + 进入游戏首 tick | **12–14 s**（从服务端启动到首个场景事件），加上建世界步骤 45s | 时间戳 + `runServer` step 计时 |
| 区块加载与 arena 准备 | ~10 s | 场景初始化事件 `arena ready` |
| 场景初始化与重置 `settle` | **15–40 s/场景**（`resetTicks=802` 反复出现，卡满 800 tick 兜底才放行） | `ClientPhase20Acceptance.settle()` + artifact 日志 |
| 世界快照切片采集（`collectSlice(512)`） | 每轮 20–40 tick | `collect` phase 日志 |
| **时间扩展规划 worker（最大头）** | 单次规划 20–60 s（CI 软渲染 4 核）；STALE 后反复重规划 5–6 次 | phase26 JSON 连续 5 条 `plan -> STALE (live region version changed during planning)`；本地空闲机单次 A* 实测 **9.7 s**、`generated=18240`、`positionStates=3997` |
| 实际导航执行（20 TPS tick 推进） | 每场景 76–156 tick 的到达/等待判定 + 看门狗 | JSON `arrival=76`、`obs t=1..300` |
| 等待条件满足 / 清理 | 与重置一起计入上面的 15–40 s | — |
| 结果检查与 JSON 上传 | ~1–2 s | step 计时 |

### 1.3 三个真实根因（不是启动慢）

1. **场景间重置 `settle()` 卡满 800 tick**：`resetTicks==1` 时一次性 `teleportCenter` + `clearPlaced`。若传送被异步队列覆盖或玩家残留速度偏离中心 `>=0.6`，之后**再也不纠偏**，只能一直等到 `resetTicks>800`（40s）兜底；同时 `clearPlaced` 逐个 `setBlockState` 把上百个方块变空气，每个方块一条更新包，导致 `environmentVersion` 持续抖动、`quietTicks` 不断归零。日志中 `resetTicks=802 quiet=0..6` 大量出现。
2. **规划 STALE 后重做全部切片采集**：`plan -> STALE` 后 harness 重新 `beginPlan`，又从零采集整个静态区域 512 格/tick，再排队规划；多次 STALE 把一个场景拖到 80–120s。
3. **11 个 job 重复建同一个世界 + 11 次安装环境 + 11 次客户端冷启动**：每轮 554s 建世界 + 140s apt + 112s Setup Gradle，全是同内容重复劳动。

### 1.4 Top5 最慢场景（基线 artifact 实测）

| 场景 | 所属 job | 耗时（≈s） | 主要花费 |
|---|---|---|---|
| `static_entity_on_path` | phase26 | 80 | 5 次 `plan -> STALE` + reset 卡满 800 tick |
| `flat_walk` | phase21 | 70 | reset `resetTicks=802` + 动作链采集 |
| `detour_wall` | acceptance | 60 | reset + 绕墙执行 |
| `static_entity_on_path` | phase25 | 60 | 动态规划 STALE + 重试 |
| `walk_rest_closure` | phase22 | 50 | reset + action macro 收集 |
（另有 phase23 的 `stone_to_ice_replan`、`ice_to_stone_replan` 各 ~50s，根因是 `REPLAN_RETRY_EXHAUSTED` 重试预算耗尽。）

## 2. P1/P2：客户端会话复用 + 确定性世界模板 + 状态隔离

### 2.1 设计（`ClientPhase29Session`）

同一个 JVM、同一个 Minecraft 客户端、同一个 Fabric loader 内连续执行多个场景组：
1. 启动客户端，等待真实玩家进入 overworld 并落地；
2. 对每组：
   - 从**预构建的纯净世界模板**逐文件还原 `saves/world`（不是伪造方块或隐藏实体），
   - 通过 `client.createIntegratedServerLoader().start(name, ...)` 重进真实单人世界，
   - 执行真实世界隔离校验：
     - 附近 hostile 实体数 == 0，
     - 竞技场中心 13×13×4 区域无残留非空气方块，
     - 玩家落地于 overworld 模板出生点，
     - W/A/S/D/Space/Shift 输入键全部释放；
   - 调用**未修改**的原 harness 执行该组全部场景与断言；
   - 每组结果写独立文件 `${sessionOutDir}/${group}.json`，绝不互相覆盖。
3. 全部组完成后关闭客户端一次，写 `session-summary.json`（各阶段墙钟、隔离检查记录、错误原因）。

`GeoPath3DFabricClient.onClientTick` 在 session 模式下**只 tick 管理器**，原字段里的各 harness 不 tick，杜绝双实例并行污染。每组通过 `System.setProperty("geopath3d.phaseXX","1")` 激活对应 harness，结束后清除。
`SessionIsolationGate` 是纯 Java 隔离/确定性判定器（3 个单测覆盖实体残留、方块残留、输入残留、出生点错误、同场景重复运行结果不一致等反例）。

### 2.2 确定性世界模板

`fabric-client-autonav.yml` 新增 `template` job：启动一次 `./gradlew -p fabric-adapter runServer` 建一个纯净世界，上传 `phase29-world-template` artifact。所有客户端 job 通过 `actions/download-artifact` 复用同一个 `saves/world`，跳过各自 45–59s 的 `runServer` 步骤；session 模式在每组之间用同一份模板做磁盘级还原，保证世界内容可重复、场景与执行顺序无关。

## 3. P3：场景执行器优化

- `ClientPhase20Acceptance.settle()`：每 20 tick 若玩家距中心 >=0.6 则重新传送纠偏；**仍保留 `quietTicks>=30`（1.5s 世界静默）和 800 tick 上限**，不放宽任何安全判定。
- `clearPlaced()`：对 `placed` 列表去重后再 `setBlockState` 空气，减少重复方块更新包。
- **新增阶段性能采样（纯附加字段，不改任何判据）**：`ScenarioPerfMetrics` 在基类 `tick()` 按 phase 累计 `cleanTicks`、`setupTicks`、`collectTicks`、`planWaitTicks`、`execTicks`、`totalTicks`，记录堆峰值、GC 时间、隔离检查结果，输出 `metrics` JSON 和 P50/P95/P99，写入所有 harness 的最终 JSON 与 phase25/26 的 partial JSON。3 个纯 Java 单测验证分位数与序列化。

## 4. P4：并行调度

单 Runner 内优先做客户端复用，减少重复初始化；跨 Runner 仍按组分配。`fabric-client-autonav.yml` 的 `workflow_dispatch` 新增 `phase29Session` 开关，开启时跳过 11 个原有独立 job，只跑 3 个针对性 job（`template`、`session-reuse`、`single-phase20`），从而实现可控并发而不触发完整回归。

## 5. 优化前后实测对照

（待针对性验证 run 完成后填入真实数字与结果一致性校验；不得虚报。）

## 6. 剩余瓶颈

1. 时间扩展规划 worker 计算本身（本地空闲机单次 A* 9.7s，CI 抢 CPU 时 20–60s；`positionStates=3997` 而 3 位小数量化后仅 478，说明浮点落点造成状态碎片化，是后续优化核心，但属导航算法改动，本阶段按要求不动）。
2. phase23 `REPLAN_RETRY_EXHAUSTED` 失败重试预算耗尽导致单场景 30–50s（属恢复策略，未改断言）。
3. Mesa llvmpipe 软渲染与规划线程争抢 4 核 CPU（可探索降低 `renderDistance` 或 headless 渲染，但需验证不影响真实客户端语义）。
EOF
echo written