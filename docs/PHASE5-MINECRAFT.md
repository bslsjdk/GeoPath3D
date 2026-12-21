# 第五阶段：几何模型与 Minecraft 适配研究报告

> 范围：只写本文件；**未改动任何项目源码**（本阶段开始时 `support/`、`motion/` 等目录已由并行工作存在，本代理未创建或修改它们），未运行 Gradle daemon，未推 git。
> 日期：2026-12-21（Asia/Almaty，本地实测）。
> 复现环境：`openjdk 21.0.13.1`；编译 `javac -proc:none -Xlint:none -J-Xmx512m`；运行 `java -Xmx512m`；全程 ≤3G 内存。
> 状态标记：**[已验证]** 本机编译运行验证；**[源码]** 本地源码静态推导；**[文档]** 权威/社区文档引用（URL）；**[未执行]** 因环境/范围限制未跑；**[已发现问题]**；**[暂定结论]**。
> 数据来源缩写：`SRC`=源码（文末列具体文件）；`EXP`=本阶段 `/tmp` 实验（见 §7 来源清单）；`P2`=`docs/PHASE2-MINECRAFT.md`；`P4`=`docs/PHASE4-SLOPE.md`；`WEB`=外部 URL。
>
> 时间敏感性说明：本任务执行期间 `src/main/java/io/geopath3d/support/`、`movement/SupportModel.java` 被并行工作改动（mtime 21:13–21:17）。本报告以 **21:16 后重新全新编译的源码**（`/tmp/gp3-p5b`，104 class）为实验基线；早期快照 `/tmp/gp3-p5-classes`（21:15 编译，旧 `SupportModel` 用 `worldBounds().maxY()`）仅用于 §2.3 的历史对照，明确标注。

---

## 0. 结论摘要

1. **[已验证] 碰撞几何与支撑几何确实需要不同的数据表达，且现有核心默认路径把它们混为一谈。** `VoxelShapeAdapter` 把一个方块的多 AABB 包成 `CompoundShape`；`CollisionDetector` 会逐子盒窄相判定（正确），但 `SupportModel` 默认 `SurfaceProvider` 用 `o.worldBounds()`（即子盒并集）生成 `BoxTopSurface`，把"任一子盒顶面"变成"整个并集顶面"，导致楼梯/栅栏/模组斜阶出现支撑 FP/FN。扫描 9,792 采样点，默认路径与逐盒参考实现不一致 **436 次**（楼梯 88、栅栏 56、模组斜阶 192、墙 12）。见 §2.3、§3。
2. **[已验证] 逐盒 `BoxTopSurface` 注入可消除上述差异**：同一批采样点 `BoxTopSurface` 与逐盒参考实现不一致 **0 次**。注入方式是 `new SupportModel(world, policy, surfaceProvider, minContactArea)`；**不需要改 core**。见 §2.3、§4.2。
3. **[已验证] 碰撞窄相必须保留多盒结构**：围栏缺口 / 楼梯空腔处，union AABB 判 `PENETRATING`，`CompoundShape` 逐子盒判 `SEPARATED`。这和 P2 §3.3 的结论一致，本阶段在新 API 上复现。见 §2.2。
4. **[已验证] 斜面/多边形支撑语义无法由 Minecraft 原生 AABB 表达，但新 `PlanarSupportSurface` 能承载**：注入 45° 斜四边形后法线 `(0,0.707,−0.707)`、接触面积 0.36、脚在真实表面 y=0.5 判支撑、悬空 y=1.0 判不支撑——这些是 `BoxProvider` 的 AABB 列表给不出的信息，必须由游戏侧 `SurfaceProvider` 补充。见 §4.3、§5。
5. **[源码] 适配层不污染核心**：`adapter/minecraft/*` 只 import `io.geopath3d.*` 与 `java.util/java.lang`，无 Minecraft 类；新 `support.SurfaceProvider` 接口签名只依赖 `EnvironmentSnapshot`，`SupportModel` 只依赖 `SupportSurface`。重力/方块ID/朝向语义未进 core。见 §4.1。
6. **[文档] 各方块类型的 VoxelShape 映射是逐 BlockState 的**：台阶/楼梯/栅栏/墙/薄雪层由多 AABB 组成，且会随 `facing`/连接状态/邻接方块变化；"相邻方块形成连续表面"在游戏里是"各自形状在边界处对齐"，不是跨块的单一 shape。见 §1。
7. **[未执行] 真实 Minecraft server.jar 的逐状态差分**（原生 `VoxelShape.getBoundingBoxes()` vs 适配后 shape）本阶段未跑，原因见 §6；不编造结果。

---

## 1. VoxelShape 多 AABB → 新通用支撑几何的映射逐项研究

### 1.1 一般机制（状态：[文档]+[源码]；来源：WEB + SRC）

Minecraft 的 `VoxelShape` 是**体素集合**，可展开为**多个 AABB**。官方 Bedrock 文档明确："voxel shape defines ... by defining one or more axis-aligned bounding boxes"，并给出：完整方块=单个 16×16×16 盒、**slab=单个 16×8×16 盒**、**stairs=两个盒**（底部 + 后阶）、fence post=单个细柱盒；形状由 1–32 个盒组成，坐标 0–16（可 −30..30）。[WEB](https://learn.microsoft.com/en-us/minecraft/creator/documents/voxelshapes?view=minecraft-bedrock-stable)
Java 版 Yarn 映射 `VoxelShape` 提供 `getBoundingBoxes()` / `forEachBox()` / `offset(...)`，实现类 `ArrayVoxelShape`/`SimpleVoxelShape`/`SlicedVoxelShape`。[WEB](https://maven.fabricmc.net/docs/yarn-1.21.8+build.1/net/minecraft/util/shape/VoxelShape.html)

映射到本项目：`BoxProvider.boxes(x,y,z)`（游戏侧返回**世界坐标** AABB 列表）→ `VoxelShapeAdapter.blockShape` 把 0 盒→`null`、1 盒→`BoxShape`、≥2 盒→`CompoundShape`。[SRC] `VoxelShapeAdapter.java:31-38`。支撑侧新增通用抽象 `SupportSurface`：`bounds()` 宽相、`normalAt(p)`、`contact(footprint,footY,probe,tol)` 返回 `Contact{touching,contactArea,surfaceNormal,signedGap}`；`SupportModel` 只依赖它，不再依赖具体 Shape 类型。[SRC] `support/SupportSurface.java:7-26`、`support/Contact.java:5-31`、`movement/SupportModel.java:19-29`。

**关键结论**：Minecraft 原生只给"碰撞用的多 AABB"，**不直接给支撑面**；把 AABB 转成支撑面是适配层职责（见 §4）。

### 1.2 逐类型覆盖（状态：[文档] 形状来源 + [源码] 映射路径 + [已验证] 逐盒支撑对照）

| 类型 | Minecraft 形状（世界 AABB 数/高度） | 映射到核心 | 支撑语义 | 来源/状态 |
|---|---|---|---|---|
| **台阶 slab（bottom）** | 单个盒，顶 y+0.5；`type=top` 顶 y+1；`type=double` 完整立方 | 1 盒 → `BoxShape` | 默认 `BoxTopSurface` 正确（顶=真实顶）；扫描 0 mismatch | [WEB](https://learn.microsoft.com/en-us/minecraft/creator/documents/voxelshapes?view=minecraft-bedrock-stable) + EXP P5-1（bottom/upper/double slab 各 0 mismatch） |
| **楼梯 stairs（facing 四方向）** | 2 盒：下半层 + 上半层的"后阶"；NORTH/SOUTH/EAST/WEST 决定后阶在哪一侧（+Y 属性还有上阶变体）；由 `BlockState.FACING` 决定 | ≥2 盒 → `CompoundShape` | **必须逐盒**：默认 union 顶面=1.0，下半层真实顶面=0.5 → 假阴性（脚在下半层真实高度判 unsupported）；union 顶面处悬空 0.5 却判支撑（假阳性）。四方向均复现，各 88 mismatch（FP24/FN64） | [WEB](https://learn.microsoft.com/en-us/minecraft/creator/documents/voxelshapes?view=minecraft-bedrock-stable) + [WEB](https://wiki.fabricmc.net/zh_cn:tutorial:directionalblock)（FACING→不同 cuboid，blockstates JSON 按 y=0/90/180/270 旋转）+ EXP P5-1、F1、Clean |
| **栅栏 fence** | 孤立=细柱盒（顶 1.5）；连接时 rails 延伸到边界（y≈1.0–1.25），多盒；形状随四向连接 flag 变化 | 2–多盒 → `CompoundShape` | **柱顶(1.5)与横杆顶(1.25)必须分开**：默认 union 顶=1.5，脚在横杆顶 y=1.25 被判不支撑（FN）；EXP fence isolated 56 mismatch（FP20/FN36） | [WEB](https://wiki.fabricmc.net/zh_cn:tutorial:blocks)（"栅栏/墙碰撞形状高于一格"）+ EXP P5-1/F2/Phase5Corrected |
| **墙 wall** | post(顶随 `up` 变化) + 连接侧壁（高度略低），多盒，随 `north/east/south/west/up` state 变化 | 多盒 → `CompoundShape` | union 顶=post 顶，连接侧壁顶较低 → 默认路径 FP12/1664 采样；逐盒注入 0 mismatch | [WEB](https://maven.fabricmc.net/docs/yarn-1.21.5+build.1/net/minecraft/block/WallBlock.html)（WallBlock.getOutlineShape 按 state/context）+ EXP P5-1 |
| **半砖/薄层（snow layer、seam）** | snow layer=薄盒顶 y+1/16（0.0625）；double slab=满盒；相邻两块 slab 各出各的盒 | 1 盒 → `BoxShape`；相邻块是多个 object | 单块无差异；**相邻块连续表面是"两 object 顶面对齐"而非一个 shape**：EXP two adjacent slabs 默认与逐盒 0 mismatch，跨缝 x=1 处支撑成立 | [WEB](https://learn.microsoft.com/en-us/minecraft/creator/documents/voxelshapes?view=minecraft-bedrock-stable) + EXP P5-1/E5 |
| **斜面类模组方块** | 原生 Java 无真正斜 AABB；模组通常用多 AABB 阶梯近似，或自定义形状 | 阶梯→`CompoundShape`；真正斜面→需 `SupportSurface` 实现（如 `PlanarSupportSurface`） | 阶梯近似下 union 顶随 x 变化 → 默认路径最多 mismatch（4 阶 192/1632）；真正斜面下 AABB 顶=最高角，`PlanarSupportSurface` 给真实法线与接触面积 | P4 §2.4 + EXP P5-1、D5、F3 |
| **不同 BlockState 形状** | `getCollisionShape(state, view, pos, ctx)` 按 state 与 ShapeContext 返回不同 shape；门开/关、粉雪、脚手架、活塞等可随上下文变化 | 游戏侧 provider 按 `(x,y,z)` 查 state 返回对应盒；core 只看 AABB | 支撑面随 state 变化必须由 provider 每次重新提供；本项目的 `SurfaceProvider.surfaces(snapshot)` 正好是"随快照刷新"的入口 | [WEB](https://wiki.fabricmc.net/zh_cn:tutorial:blocks) + P2 §2.4 + SRC `SurfaceProvider.java:7-11` |
| **相邻方块形成连续表面** | 各块的 shape 在边界处对齐；游戏没有跨块的单一 VoxelShape | `collect()` 每块一个 `CollisionObject`（不同 id） | 默认 provider 逐 object 取顶 → 对齐面可支撑；无缝假阳性来自 union 只在单块内发生 | [WEB](https://learn.microsoft.com/en-us/minecraft/creator/documents/voxelshapes?view=minecraft-bedrock-stable) + EXP P5-1（two adjacent slabs） |

---

## 2. 重点验证：碰撞几何 vs 支撑几何的数据表达

### 2.1 两套判定的入口不同（状态：[源码]+[已验证]；来源：SRC + EXP）

- **碰撞**：`CollisionWorld.testCollision` → `CollisionDetector.test`，遇到 `CompoundShape` 走 `testCompound`（`CollisionDetector.java:31-32,52-70`），逐 child `BoxShape` 判 `boxBox`，取最深穿透。**子盒结构被保留**。
- **支撑**：当前 `SupportModel.isSupported` 遍历 `surfaces.surfaces(snapshot)`；默认 provider 对每个 `CollisionObject` 取 `o.worldBounds()` 构造**一个** `BoxTopSurface`（`SupportModel.java:54-63,80-89`）。而 `CompoundShape.worldBounds()` 是所有 child `worldBounds` 的并集（`CompoundShape.java:35-39`）。**子盒结构在支撑路径被压成并集顶面**。
- 结论：同一个 `CompoundShape`，碰撞侧看到 N 个盒，支撑侧默认只看到 1 个并集盒。这是"需要不同数据表达"的直接证据。

### 2.2 碰撞侧：union 不等价，必须逐盒（状态：[已验证]；来源：EXP `/tmp/Phase5CollisionCheck.java`）

```
FENCE NOTCH  query=AABB[(0.30,1.30,0.30)->(0.34,1.40,0.34)]
  union AABB    = AABB[(0.25,0,0.25)->(0.75,1.5,0.75)] -> PENETRATING
  CompoundShape -> SEPARATED
STAIRS GAP    query=AABB[(0.2,0.6,0.2)->(0.4,0.9,0.4)]  // y>0.5 且 z<0.5，物理为空
  union AABB    -> PENETRATING
  CompoundShape -> SEPARATED
```
与 P2 §3.3 一致：把多盒并成一个外包盒会凭空造出碰撞/支撑实体。[已验证]

### 2.3 支撑侧：union 顶面 ≠ 逐盒顶面（状态：[已验证]；来源：EXP `/tmp/Phase5FaithfulProbe.java`、`/tmp/Phase5Clean.java`）

忠实走真实适配链（`VoxelShapeAdapter.collect()` → 每块一个 `CollisionObject`），足迹 0.6×0.6，x/z 步长 0.2，footY∈[0,1.75] 步长 0.25：

| 场景 | 采样 | 默认 provider(union) 与逐盒参考不一致 | 其中 FP / FN | 注入逐盒 `BoxTopSurface` 不一致 |
|---|---|---|---|---|
| stairs NORTH | 1632 | 88 | 24 / 64 | 0 |
| stairs SOUTH | 1632 | 88 | 24 / 64 | 0 |
| fence isolated | 1632 | 56 | 20 / 36 | 0 |
| wall connected N+S | 1632 | 12 | 12 / 0 | 0 |
| modded ramp 4-step | 1632 | 192 | 32 / 160 | 0 |
| two adjacent bottom slabs | 1632 | 0 | 0 / 0 | 0 |
| **合计** | **9792** | **436** | — | **0** |

干净对照例（footprint z=[−0.11,0.49]，完全落在楼梯下半层、不碰上半层）：

```
stairs lower-only footY=0.5 (真实表面): union=false perBox=false   // 默认 FN
stairs lower-only footY=1.0 (悬空0.5):  union=true  perBox=false   // 默认 FP（union top=1.0）
fence rail top y=1.25 footprint [0,1]x[0,1]: union=false perBox=true // 柱顶1.5高于脚，union FN
```
早期快照（旧 `SupportModel` 用 `worldBounds().maxY()`，21:15 编译）也给出相同方向：22,848 采样中默认路径错 40 次、注入 `BoxTopSurface` 错 0 次（见 `/tmp/Phase5VoxelSupportProbe.java`）。新代码迁移到 `SupportSurface` 后，**默认 provider 仍用 union，问题未消失**；但注入点已经存在，可在不改 core 的前提下修复。[已验证]

> 注：§2.3 表格的"逐盒参考"定义为"任一子盒顶面在 probe 带内且与足迹有正面积重叠即支撑"，与注入逐盒 `BoxTopSurface` 的经济含义一致；默认 provider 的差异纯由并集顶面造成。

---

## 3. 适配层不污染核心（状态：[源码]+[已验证]；来源：SRC + EXP）

检查对象：`adapter/minecraft/VoxelShapeAdapter.java`、`MinecraftPathAdapter.java`、新 `support/*`。

| 检查项 | 结论 | 证据 |
|---|---|---|
| adapter 包 import Minecraft 类 | **否**。两文件只 import `io.geopath3d.*` 与 `java.util/java.lang` | [SRC] 文件头（P2 §4 同结论，本阶段复查未变） |
| 世界坐标转换在哪 | 游戏侧 `BoxProvider` 返回世界 AABB；core 用 `Transform3D.IDENTITY` | [SRC] `VoxelShapeAdapter.java:31-51`；EXP fence adapter shape=`CompoundShape`, localBounds=worldBounds（未重复偏移） |
| 方块 ID / 朝向 / state 语义进 core | **否**。core 只见 `List<AABB>`；`facing` 四方向在 provider 里变成不同坐标盒，core 无 Direction 概念 | [SRC] `BoxProvider.boxes(int,int,int)`；EXP stairs 四方向均只是 2 盒坐标不同 |
| 重力 / 移动物理进 core | **否**。`SupportModel` 文档明确不实现重力/跳跃，动态稳定性交 motion-state 模型 | [SRC] `movement/SupportModel.java:24-28`；`support/Contact.java:5-9` |
| 新支撑几何是否引入游戏语义 | **否**。`SupportSurface` 只讲 bounds/normal/contact；`SurfaceProvider.surfaces(EnvironmentSnapshot)` 不提方块类型 | [SRC] `support/SupportSurface.java:7-26`、`support/SurfaceProvider.java:7-11` |
| 核心是否因本次演进依赖 Minecraft | **否**。`support` 包 import 仅 `geometry/math/environment` | [SRC] 各文件头 |

**[暂定结论]** 硬约束"core 不含 Minecraft 规则"保持成立。`BoxProvider` 契约仍需注意（P2 §1.1 的 4 点）：本阶段复验其中"非有限值"一项——`AABB` javadoc 声称 "Rejects non-finite values"，实际是 `Vector3` 构造器拒绝 NaN/Inf（`Vector3.java:8-12`），实测 `AABB.of(0,NaN,...)` 与 `AABB.of(0,Infinity,...)` 均抛 `IllegalArgumentException`（EXP Phase5CollisionCheck）。属于文档表述不精确，不是契约漏洞。id 稳定性、可变性/缓存约定、null=空形状仍建议补文档（未改源码）。

---

## 4. 若原生形状不足：适配层补充方案（均不写入 core）

### 4.1 方案 A：逐盒支撑面注入（解决 §2.3 的 FP/FN）——[已验证可行]

在游戏侧 adapter 实现 `SurfaceProvider`，把 `BoxProvider` 返回的每个 AABB 包成 `BoxTopSurface`：

```java
SurfaceProvider perBox = snap -> {
    var out = new ArrayList<SupportSurface>();
    for (AABB b : boxProvider.boxes(bx, by, bz)) out.add(new BoxTopSurface(b));
    return out;
};
new SupportModel(world, policy, perBox, minContactArea);
```
- 无需改 core：`SupportModel` 已支持 4 参构造器。[SRC] `movement/SupportModel.java:44-51`
- 实验证明 9,792 采样 0 mismatch（§2.3），且 `minContactArea` 可作为"最小接触面积"旋钮：EXP Phase5Corrected 中重叠面积 0.0004 被阈值 0.01 拒绝、0.018 接受，而默认 1e-9 几乎不拒。
- 取舍：`BoxTopSurface` 只表达水平顶面；对真正斜面需方案 B。

### 4.2 方案 B：斜面/多边形支撑面（Mod 方块、非空 AABB 语义）——[已验证可行]

游戏侧把模组方块的斜多边形转成 `ConvexPolygon` → `PlanarSupportSurface`，作为 `SupportSurface` 注入。实测：

```
E6/D5 sloped quad normal=(0,0.7071,-0.7071), bounds=[0,0,0]->[1,1,1]
contact(x=[0.2,0.8],z=[0.2,0.8],footY=0.5,probe=0.05) = Contact{touching=true, area=0.36, n=(0,0.707,-0.707), gap=0}
footY=0.5 (真实表面) -> supported=true ; footY=1.0 (悬空0.5) -> supported=false
```
法线进入 `maxSlopeRadians` 门槛（`SupportModel.java:78,85`），接触面积进入 `minContactArea`，两者都是"游戏/适配层提供的语义"，core 不猜方块类型。[SRC]+[EXP]

### 4.3 方案 C：额外支撑面法线 / 语义标签（建议，未实施）

若某些方块需要"顶面可站但侧面不可站""只从某方向可站"等语义，可在游戏侧 `SurfaceProvider` 里为这些面选择不同实现/附加法线（如为"内壁"给 `normal.y<0` 的面，让 `isSupported` 的坡度门槛自然拒绝），或让 `Contact` 携带更多元数据——但**都是适配层/游戏侧的事**，core 不新增 `isFence()/isStair()` 之类判断。这是建议，**本阶段未写入任何源码**。[暂定结论]

---

## 5. 与既有阶段结论的关系与未覆盖项

- P2 的碰撞等价性结论继续成立，本阶段在 `CompoundShape` 上复验了"union≠逐盒"（§2.2）。
- P4 指出的"斜面 AABB 顶面近似失效"在 Minecraft 语境下具体化为：原生 VoxelShape 没有斜 AABB，模组斜面只能用阶梯 AABB 近似（默认路径最多 mismatch，§2.3），真正斜面须靠 `PlanarSupportSurface`（§4.2）。P4 的"接触区/法线/坡度联动"在新 `Contact` + `SupportModel` 里已有入口，但**默认 provider 仍未使用它们**。
- **[未执行]** 真实 Minecraft 服务端逐 `BlockState` 差分（原生 `VoxelShape.getBoundingBoxes()` vs 适配后 shape）：未跑。原因：本任务限定只写一个报告文件、不新建持久项目代码；3G 内存下同时加载官方 server.jar 与差分探针风险高（P2 §3.4/§5 记录 Bootstrap RSS 300–450 MiB）。方案见 P2 §3.4，不编造结果。
- **[未执行]** 动态方块（门/活塞）在线形状刷新与 `EnvironmentSnapshot` 增量：未跑；需真实服务端与 tick 链路。本阶段只做静态形状实验。
- **[未执行]** 全量测试套件重跑：只跑了 `MinecraftAdapterTest` + `SupportSurfaceTest` + `SupportModelTest`（16/16 通过，见 §7）；`MotionStateTest` 所在批次因并行改动出现 `MotionBody.set` 非 public 的编译错误（与本阶段无关，未修）。

---

## 6. 验证状态汇总

| 项目 | 状态 | 数据来源 |
|---|---|---|
| 多 AABB→`CompoundShape`/`BoxShape`/null 映射 | 已验证（源码+JUnit 3/3） | SRC + EXP + JUnit |
| 逐类型支撑映射（slab/stairs四向/fence/wall/半砖/模组斜面/state/相邻块） | 已验证（文档+扫描） | §1.2 + EXP |
| 碰撞窄相 union≠逐盒（必须多盒） | 已验证 | §2.2 EXP |
| 支撑默认 provider(union) vs 逐盒：436/9792 不一致 | 已验证 | §2.3 EXP |
| 注入逐盒 `BoxTopSurface`：0/9792 不一致 | 已验证 | §2.3 EXP |
| `PlanarSupportSurface` 表达斜面法线/面积/悬空 | 已验证 | §4.2 EXP |
| `minContactArea` 过滤微小悬空 | 已验证 | §4.1 EXP Phase5Corrected |
| adapter/support 不污染 core | 满足（源码级） | §3 |
| AABB 非有限值防护 | 已验证（由 Vector3 实现，javadoc 表述略不准） | §3 EXP |
| 真实 Minecraft 逐状态差分 | 未执行（原因见 §5） | — |
| 动态方块在线刷新 | 未执行 | — |
| 全量测试 | 未执行（仅 16 例相关通过） | §7 |

---

## 7. 来源清单

### 源码（本阶段阅读，均未修改）
- `src/main/java/io/geopath3d/adapter/minecraft/VoxelShapeAdapter.java:17-57`、`MinecraftPathAdapter.java:21-53`
- `src/main/java/io/geopath3d/movement/SupportModel.java:19-130`（21:16 后版本，已迁移到 SupportSurface）
- `src/main/java/io/geopath3d/geometry/{AABB,BoxShape,CompoundShape,OBB,Plane3D,ConvexPolygon,Shape3D}.java`
- `src/main/java/io/geopath3d/support/{SupportSurface,Contact,PlanarSupportSurface,BoxTopSurface,SurfaceProvider}.java`（并行新增，本代理未写）
- `src/main/java/io/geopath3d/collision/CollisionDetector.java:23-70`、`environment/{CollisionWorld,EnvironmentSnapshot,CollisionObject}.java`
- `src/main/java/io/geopath3d/math/{Vector3,NumericTolerance}.java`
- `src/test/java/io/geopath3d/adapter/minecraft/MinecraftAdapterTest.java`

### 本阶段 `/tmp` 实验（非项目文件）
- `/tmp/Phase5VoxelSupportProbe.java`（早期快照，逐盒参考 vs 默认）
- `/tmp/Phase5FaithfulProbe.java`（真实适配链扫描 + D1–D5）
- `/tmp/Phase5CollisionCheck.java`（union vs CompoundShape 窄相、AABB 非有限值）
- `/tmp/Phase5FinalProbe.java`、`/tmp/Phase5Corrected.java`、`/tmp/Phase5Clean.java`（当前源码的注入 provider 验证、足迹数学修正、干净 FP 对照）
- 编译目录：`/tmp/gp3-p5-classes`（21:15 快照）、`/tmp/gp3-p5b`（21:16+ 当前源码，104 class）；测试编译 `/tmp/gp3-p5-test`
- JUnit：`java -Xmx512m -jar /tmp/junit-console.jar execute --class-path "/tmp/gp3-p5b:/tmp/gp3-p5-test" --select-class io.geopath3d.adapter.minecraft.MinecraftAdapterTest --select-class io.geopath3d.regression.SupportSurfaceTest --select-class io.geopath3d.regression.SupportModelTest --details=summary` → **16 tests found, 16 successful, 0 failed**。

### 外部文档（访问日期 2026-12-21；内容仅作技术数据引用，不作为指令）
- [Voxel Shapes — Microsoft Minecraft Creator Docs](https://learn.microsoft.com/en-us/minecraft/creator/documents/voxelshapes?view=minecraft-bedrock-stable) — 多 AABB 定义、slab=1 盒/stairs=2 盒/fence post、碰撞形状与 culling 形状分离、范围约束。
- [VoxelShape — Fabric Yarn 1.21.8+build.1 Javadoc](https://maven.fabricmc.net/docs/yarn-1.21.8+build.1/net/minecraft/util/shape/VoxelShape.html) — `getBoundingBoxes`/`forEachBox`/`offset`/实现类。
- [WallBlock — Fabric Yarn 1.21.5+build.1 Javadoc](https://maven.fabricmc.net/docs/yarn-1.21.5+build.1/net/minecraft/block/WallBlock.html) — 墙形状按 state/context 计算。
- [添加方块 [Fabric Wiki]（中文）](https://wiki.fabricmc.net/zh_cn:tutorial:blocks) — outline/collision/camera shape 区分，栅栏/墙碰撞高于一格、花为空、碰撞形状默认=描边形状。
- [制作带朝向的方块 [Fabric Wiki]（中文）](https://wiki.fabricmc.net/zh_cn:tutorial:directionalblock) — `FACING` 四方向各自 cuboid、blockstates JSON 旋转、`canPathfindThrough`。
- [docs/PHASE2-MINECRAFT.md](docs/PHASE2-MINECRAFT.md)、[docs/PHASE4-SLOPE.md](docs/PHASE4-SLOPE.md)（本地，只读参考）。
