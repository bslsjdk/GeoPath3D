# GeoPath3D 第十六阶段报告：Minecraft 真实世界适配与导航闭环

日期：2026-12-22。基线：`9f7157b`（执行前核对：仓库 bslsjdk/GeoPath3D，单分支 bootstrap，无 PR，HEAD=远端，工作区干净）。
核心原则不变：不能证明接触不报接触，不能证明无碰撞不报安全，边界无法判定明确失败；未验证的不写成已验证。

## 0. 结论摘要（先看这里）

**已实现并本地验证：**
- Phase-15 测试契约补强：案例 A/B/C 不再允许 UNSUPPORTED 跳过；随机差分新增 `refUncertain==0` 断言。
- `SupportModel` 默认 SurfaceProvider 改为逐子盒展开 `CompoundShape`，不再用 `worldBounds()` 虚构支撑面。
- 新增独立 Gradle 子项目 `mc-adapter/`，依赖**真实 Minecraft 1.21.1 官方类**（mojmap jar），
  用真实 `BlockState.getCollisionShape → VoxelShape.toAabbs()` 提取碰撞形状；核心零 Minecraft 依赖。
- `MinecraftWorldSnapshotProvider`：已加载/未加载/更新中三态，未加载绝不当地板/空气，增量更新与版本号。
- 真实玩家模型：position=脚底、0.6×1.8 碰撞箱进入 CCD、地面支撑 MovementProfile。
- 导航闭环 `MinecraftNavigationLoop`：快照→规划→独立验证→输出路径；11 个验收场景全过。
- 发现并修复两个核心缺陷（见 §4）：AABB 扫掠把"贴地滑行"误判为穿透；规划器与验证器支撑检查不一致。

**未验证 / 未完成（如实标注）：**
- **没有在真实 Minecraft 客户端（Fabric 运行中）里跑过**。本机是 Android/proot，无 GPU 客户端可稳定运行。
  所有"真实"数据来自真实 1.21.1 server 类的 `BlockState.getCollisionShape` 与真实 `VoxelShape`，
  由 `RealMinecraftWorldFixture` 组织成世界；这不是 FakeBlocks，但也不是运行中的 Fabric 客户端。
- 渲染距离 4 的真实客户端性能未测；本报告性能是**本机 ARM64 上的真实形状流水线**测量，不是游戏内测量。
- 跳跃、游泳、飞行、复杂动态运动未实现（接口保留，不标记为支持）。
- 斜面积木/模组方块扩展接口保留，未实现所有模组形状。

## 1. 阶段结构与执行前核对

- 仓库 bslsjdk/GeoPath3D，默认分支 bootstrap，HEAD `9f7157beb5ed74dadee69caa6226be9add9507b2` = 基线 `9f7157b`。
- 无开放 PR；Actions 全 success（上一阶段）。工作区干净。无其他 Agent 并发修改。
- 现有 Minecraft 适配：`io.geopath3d.adapter.minecraft` 的接口版（BoxProvider），无 MC 类依赖。
- 本机可用真实 MC 材料：`/sdcard/FCL/.minecraft`（1.20.1 Fabric 0.19.3 客户端实例，只有中间映射 jar），
  `/root/workspace/mc-ai-java-research/jars/server-1.21.1-mojmap.jar`（官方 1.21.1 server，mojmap 命名）
  + 97 个官方库。**版本结论：现有项目未锁定 MC 版本**，本阶段采用现有研究资产 1.21.1 mojmap 做真实 API 验证，
  未升级任何既有依赖。目标版本需用户确认（见 §7）。

## 2. Phase-15 测试契约补强

文件：`src/test/java/io/geopath3d/regression/Phase15NumericReproTest.java`、
`Phase15ReferenceThreeStateTest.java`。
- 案例 A/B/C 的 `if (!r.supported()) return/continue` 全部改为 `assertTrue(r.supported())`，UNSUPPORTED 不再能"跳过通过"。
- 随机差分新增 `assertEquals(0, refUnc)`（两处）。参考算法确实证明了所有样本，未强行归类。
- 结果：本地 229/229 绿（含新增 5 个 SupportModel 测试）。

## 3. 支撑面模型修复（P1）

`SupportModel.defaultSurfaceProvider()` 原用 `CollisionObject.worldBounds()`；`CompoundShape.worldBounds`
是子盒外包，会把不存在的顶部区域当支撑面。改为递归展开 `CompoundShape`，每个子盒贡献自己的 `BoxTopSurface`。
- 保留每个支撑面的高度、范围、法线（BoxTopSurface 本就提供）。
- 测试 `Phase16SupportCompoundTest`（5 个）：楼梯下层/上层有支撑、下层上方空气**无**支撑、栅栏横杆顶有支撑、
  立柱顶不被合并、普通方块行为不变。
- 已知限制：`CompoundShape` 之外的斜面积木需要注入 `SurfaceProvider`（扩展接口保留，未实现模组形状）。

## 4. 真实碰撞形状提取与核心缺陷

### 4.1 适配层 `mc-adapter/`（独立子项目）
`MinecraftVoxelShapeAdapter.shapeAt(level, pos, ctx)`：真实 `BlockState.getCollisionShape` → `VoxelShape.toAabbs()`
→ 每个 AABB 加**一次** BlockPos 偏移 → `BoxShape`/`CompoundShape`。空形状→null；坐标越界/非有限→异常。
多盒全部保留，绝不 union。只用碰撞形状，不读渲染/outline。

真实 API 测试 `RealMinecraftShapeAdapterTest`（9 个，全部真实类）：
完整方块、上下半砖、四向楼梯（双盒）、栅栏（高 1.5、窄）、墙（高 1.5）、门开关、活板门开关、
雪层 3 层（0.25）、空形状、世界偏移一次、非法坐标。

### 4.2 发现的核心缺陷：AABB 扫掠的"贴地滑行"误判
玩家站在石头上（脚底 y=1.0、碰撞箱 y 0..1.8 与地面 y 0..1 仅在 y=1 零厚度接触），沿 x 走，
旧 `sweepAabb` 的 SAT 把零厚度接触当成穿透（`tPen=eps/speed`），导致任何地面行走都被判碰撞、全图 NO_PATH。
修复：只有 [0,1] 内存在**所有轴正重叠**的开区间才报穿透；否则只算相切接触（tPen=NaN），
起始相切按方向余弦分类（接近/远离/切向/歧义→UNSUPPORTED），与 Phase-15 球-盒契约一致。
副作用：两个旧规划器测试的墙顶恰好停在网格顶（y=8），修复后贴顶行走合法，故墙高加到 10 才真正"围住"。
这是测试输入缺陷的修正，不是放宽断言。

### 4.3 发现的核心缺陷：规划器与验证器支撑检查不一致
`ProfileMotionChecker` 不检查地面支撑，而 `PathValidator` 检查 → 规划器找到路径、重建验证时被拒 → INTERNAL_ERROR。
修复：`ProfileMotionChecker` 在 `requiresGroundSupport` 时按与 `PathValidator` 相同的分块采样检查支撑。
核心测试 229 仍全绿。

## 5. 世界快照与玩家模型

`MinecraftWorldSnapshotProvider`（`mc-adapter`）：
- 三态：LOADED（有碰撞→障碍；空→自由）、UNLOADED、UPDATING。
- **未加载 ≠ 空气**：快照边界裁剪到已加载列；`fullyLoaded()` 报告；`loadedColumns`/`unknownColumns` 计数。
- 增量：按区块缓存，`markDirty` 只重建脏区块；版本号/内容哈希变化才推进 revision。
- 目标/起点在未加载区块 → 规划立即失败（`GOAL_BLOCKED`/`INVALID_INPUT`），不浪费预算。
- 测试 `RealMinecraftSnapshotTest`（4 个）：加载空气 vs 未加载未知、方块变化增量、区块卸载移除碰撞、半砖顶高 0.5。

`PlayerState` / `MinecraftPlayerProfiles`：
- 明确 position=脚底；0.6×1.8；`ofMinecraftFeet` 计算真实碰撞箱；记录 onGround/inWater/inLava/flying/swimming/passenger。
- `fromState` 对不支持状态（水/熔岩/飞行/游泳/骑乘/离地）明确拒绝，不假装支持。
- MovementProfile：maxHorizontalStep 0.5、maxUpStep 0.6（原版台阶，无跳跃）、maxDownStep 3.0、requiresGroundSupport、probe 0.05。

## 6. 导航闭环与验收场景

`MinecraftNavigationLoop.plan(...)`：真实世界→快照→环境→MovementProfile→A*→独立 `PathValidator`→输出路径。
11 个场景测试 `RealMinecraftNavigationTest`（真实 BlockState 形状）：
平地直达、墙绕行、楼梯多盒、半砖支撑、栅栏非整块、门开关更新、方块变化后重验证、区块卸载不穿越未知、
目标被堵失败、长路径超过渲染距离 4（80+ 格）、玩家碰撞箱尺寸进入碰撞。全部通过。

## 7. 性能（本机实测，非游戏内）

环境：ARM64（8 核），OpenJDK 21.0.13.1，Ubuntu 24.04 proot，`-Xmx1g`，无 Gradle daemon。
场景：64×32 列真实方块（石地板 + 墙/楼梯/半砖/栅栏），网格 0.5，`SearchBudget` 宽松。
原始数据：`reports/benchmark/phase16/{results,stages,incremental}.csv`。

| 指标 | P50 | P95 | P99 |
|---|---|---|---|
| 快照构建（4 区块列） | 2.6 ms | 6.2 ms | 31.7 ms |
| 增量方块更新（1 块+快照） | 2.7 ms | 4.8 ms | 8.5 ms |
| 平地规划含验证 | 82 ms | 118 ms | 151 ms |
| 墙绕行 | 12.0 s | 12.3 s | 12.3 s |
| 楼梯/半砖 | 722 ms | 753 ms | 775 ms |
| 栅栏线 | 980 ms | 1019 ms | 1031 ms |
| 增量更新后重规划 | 83 ms | 127 ms | 140 ms |

诚实结论：
- **墙绕行 12 秒是严重瓶颈**，来自 0.5 网格 A* 在 64×32 列上的大量扩展；必须优化（更粗网格/更好的启发式/分层搜索）才能用于游戏内。
- 快照与增量更新很快（ms 级）。
- 未加载误穿越 0 次、已知障碍穿越 0 次（11 个场景断言 + 验证器）。
- 主线程阻塞未测（无真实客户端）；规划允许在后台线程做，世界采集需主线程——设计上 provider 非线程安全，由调用方加锁。
- 渲染距离 4 的游戏内性能**未测**，本报告不能替代它。

## 8. 未完成与已知限制

- 未在运行中的 Fabric 客户端里执行；需要真实 GPU 客户端环境才能完成第十节的游戏内性能与主线程阻塞测量。
- MC 版本未由仓库锁定；本阶段用 1.21.1 mojmap 验证，目标版本请确认。
- 跳跃/游泳/飞行/复杂动态未实现；斜面/模组方块仅保留扩展接口。
- 墙绕行性能需优化。
- 适配层为独立子项目，未接入核心 Gradle 构建（核心零 MC 依赖；适配层单独编译）。

## 9. 交付信息

- 新增/修改：`mc-adapter/`（build.gradle、VoxelShapeAdapter、WorldStateSource、ChunkKey、SnapshotProvider、
  PlayerState、PlayerProfiles、NavigationLoop、RealMinecraftWorldFixture、benchmark）、
  `docs/PHASE16-REPORT.md`、`reports/benchmark/phase16/`、核心 `SupportModel`、`ProfileMotionChecker`、
  `ContinuousCollisionDetector`、测试若干。
- 里程碑 commit：`c03a911`（Phase15 契约 + SupportModel）、`cd5613b`（真实 MC 适配）、`d27f8b6`（快照/闭环/修复）。
- 最终 HEAD 与 Actions 状态见汇报。
