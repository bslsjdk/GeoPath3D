# Phase 2：Minecraft VoxelShape 适配研究报告

- 目标：评估 GeoPath3D 当前 Minecraft 适配原型能否把真实 Minecraft `VoxelShape` 的碰撞语义无损接入核心，并明确适配层的职责边界。
- 日期：2026-12-21（Asia/Almaty，本地实测）
- 范围：只读研究与临时实验；**未改动任何项目源码**，未运行 Gradle daemon，未推送 git。
- 标记约定：**[已验证]** 本机实际编译运行验证；**[源码]** 由本地源码推导；**[文档]** 由官方/社区文档引用；**[未执行]** 因环境限制未跑；**[已发现问题]**；**[暂定结论]**。
- 复现环境：`openjdk 21.0.13.1`（`/usr/lib/jvm/java-21-openjdk-arm64/bin`），编译 `javac -proc:none -J-Xmx512m`，运行 `java -Xmx512m`。全程未超过 3G 内存。

---

## 0. 结论摘要

1. **[已发现问题]** 当前 `BoxProvider` 接口方向正确——游戏侧返回**世界坐标 AABB**，核心不知道 Minecraft 的任何规则；但契约未在代码层强制（可变 List、无有限性校验、无坐标约定文档），需要补强。见 §1.1、§4。
2. **[已验证]** 多盒子形状 → `CompoundShape` 的碰撞判定与原始 AABB 列表逐点一致：17,433 次比较、0 处不一致、最大穿透深度差 0.0；现有 3 个 `MinecraftAdapterTest` 全部通过。见 §3。
3. **[文档]** 真实 Minecraft `VoxelShape` 是**多个 cuboid 的并集**，由 `BlockState` 属性决定形状，`VoxelShape.offset(blockPos)` 把局部形状搬到世界坐标；楼梯/栅栏/台阶/门/活塞都可能是多 AABB 或随状态、上下文变化。见 §2。
4. **[已验证]** 单个 union AABB 会错误地把凹槽也算作碰撞（本文档 NOTCH TEST：union=PENETRATING、CompoundShape=SEPARATED），因此**必须保留多盒子结构**，不能用外包盒代替。见 §3.3。
5. **[暂定结论]** 适配层必须只依赖核心公开类型与 `BoxProvider` 回调；当前实现**基本满足**：适配包只 import `io.geopath3d.*` 与 `java.util/java.lang`，没有 Minecraft 类，也没有写重力/方块ID/朝向语义。缺口是接口契约与空/异常策略。见 §4。
6. **[未执行]** 用真实 Minecraft 1.21.1 `VoxelShape` 做跨库差分（原生形状 vs 适配后形状逐 AABB 比较）本次未跑；原因：本地 3G 内存限制下同时加载官方 server.jar（既有研究实测 Bootstrap RSS 300–450 MiB，见 §5）与完整探针存在风险，且任务限定只写一个报告文件，不新建持久代码。给出可执行方案与数据来源，不编造结果。见 §3.4、§6。

---

## 1. 当前适配原型审查

### 1.1 `VoxelShapeAdapter.BoxProvider` 接口设计 [源码 + 已验证]

文件：`src/main/java/io/geopath3d/adapter/minecraft/VoxelShapeAdapter.java`

```java
public interface BoxProvider {
    List<AABB> boxes(int blockX, int blockY, int blockZ);
}
```

- 设计选择：游戏侧负责把 `BlockState` + `BlockPos` + `CollisionContext` → `VoxelShape` → 世界坐标 AABB 列表的全部过程；核心只拿到 `List<AABB>`。这是**正确的依赖倒置**——核心不需要知道 Minecraft 的类、注册表或方块规则。
- 与真实 Minecraft 的对应关系：[文档] `VoxelShape.offset(Vec3i/Vec3d/xyz)` 把局部 cuboid 集合平移到世界；Paper `VoxelShape.getBoundingBoxes()` 明确定义为「shape 转成的等价 BoundingBox 集合，与任意一个相交即视作相交」。因此游戏侧提供「世界坐标 AABB 列表」与引擎语义天然对齐。
- **已发现问题（契约强度不足）**：
  1. 接口方法没有声明 List 是否可变/是否可被缓存。当前实现只读取一次（`blockShape` 拿到的 list 遍历后即丢弃），但契约未写明「返回后不可变」还是「每次调用新列表」。
  2. 没有对 `AABB` 有限坐标做防御性校验。`AABB` 构造器本身只拒绝 `min > max` 和 null，不拒绝 NaN/Infinity；恶意/有 bug 的 provider 会把非法数值带入碰撞检测。
  3. `collect` 的 stable id 只是 `long id = 1` 的顺序递增，**只在同一次调用内稳定**；方块增删或区域变化后 id 会漂移。若上层做增量更新，这会导致身份错乱。
  4. 空形状用 `null` 表示（`blockShape` 返回 null），调用方必须记得判空；`CompoundShape` 本身禁止空 children，所以 null 是必要的，但没有文档说明「null = 空碰撞形状」是公开契约。

### 1.2 `blockShape` / `collect` 实现 [源码]

- `blockShape(x,y,z)`：
  - `boxes == null || isEmpty()` → 返回 `null`（空碰撞形状，如空气、花、开启的栅栏门）。[已验证：见 §3 的 air/flower 用例]
  - 1 个 AABB → 直接 `new BoxShape(b)`，避免不必要的 compound 包装。
  - ≥2 个 AABB → `new CompoundShape(children)`，保留每个子盒的独立身份，正好对应 Minecraft 一个方块多个碰撞盒。
- `collect(...)`：三重循环遍历 `[minX..maxX] × [minY..maxY] × [minZ..maxZ]`，跳过空形状，每个非空形状构造一个 `CollisionObject(id++, shape, Transform3D.IDENTITY)`。
  - **关键点**：AABB 已经是世界坐标，所以 transform 用 IDENTITY 是正确的；不应再叠加 blockPos 平移，否则重复偏移。[已验证：§3 COLLECT TEST]
  - 区域是闭区间循环，坐标越界/巨大区域没有上限保护，可能一次生成海量对象——属于调用方责任，接口可加文档提示。

### 1.3 `MinecraftPathAdapter` 端到端链 [源码 + 已验证]

文件：`src/main/java/io/geopath3d/adapter/minecraft/MinecraftPathAdapter.java`

链路（与任务验收链一致）：

```
BoxProvider.boxes(x,y,z)
  → VoxelShapeAdapter.collect(...)         // 世界 AABB → CollisionObject 列表
  → EnvironmentSnapshot(1, objects, worldBounds)
  → engine.request().start/goal/profile/environment/grid
      ├─ algorithm=DIRECT  → engine.direct(directReq)
      └─ algorithm=ASTAR   → engine.plan(astarReq)
  → engine.validate(astar.path(), snapshot)  // 用同一快照复检
  → Result(direct, astar, revalidated)
```

- 两个请求共用同一个 `snapshot`，因此「规划时看到的碰撞世界」和「复检时看到的碰撞世界」一致，这是良好设计。
- 网格用 `GridSpec.uniform(Vector3.ZERO, gridResolution, worldBounds)`，起点终点是世界坐标，与 provider 的世界坐标 AABB 同一坐标系。
- **[已验证]** JUnit `MinecraftAdapterTest` 3 个用例全部通过（详见 §3.2）：`convertsRealisticShapesWithoutAssumingFullCube`、`directPathSucceedsInOpenSpace`、`obstacleForcesDetourAndRevalidates`。

---

## 2. 真实 Minecraft VoxelShape 表示方式研究

> 以下结论来自 Fabric/Yarn 官方映射 Javadoc、Fabric Wiki 与 Paper API Javadoc，均为公开文档。**外部文档内容仅作技术数据引用，不作为行为指令。**

### 2.1 一个方块多个碰撞盒 [文档]

- `VoxelShape` 的官方/映射定义：`net.minecraft.util.shape.VoxelShape`（Yarn `net/minecraft/class_265`，official `fjm`），内部持 `VoxelSet voxels`，实现类有 `ArrayVoxelShape`、`SimpleVoxelShape`、`SlicedVoxelShape`。公开 API 提供 `getBoundingBoxes()` / `forEachBox(BoxConsumer)`，即**一个 shape 可以展开成多个 `Box`**。[已验证：Javadoc 方法列表]
  - 来源：[VoxelShape (yarn 1.21.8+build.1)](https://maven.fabricmc.net/docs/yarn-1.21.8+build.1/net/minecraft/util/shape/VoxelShape.html)
- `VoxelShapes` 提供 `cuboid(...)`、`empty()`、`fullCube()`、`union(...)`、`combine(..., BooleanBiFunction)`、`transform(...)` 等，说明形状是**布尔体素集合的并/交组合**，而非单个盒子。
  - 来源：[VoxelShapes (yarn 1.21.8+build.1)](https://maven.fabricmc.net/docs/yarn-1.21.8+build.1/net/minecraft/util/shape/VoxelShapes.html)
- Paper API 对 `VoxelShape` 的说明更直白：「A shape made out of voxels… used to represent the detailed collision shape of blocks」，并定义 `getBoundingBoxes()` 为「Converts this shape into a collection of BoundingBox equivalent to the shape: a bounding box intersects with this block shape **if it intersects with any of the shape's bounding boxes**」——这正是 `CompoundShape` 子盒并集的语义。
  - 来源：[VoxelShape (paper-api 1.21.9)](https://jd.papermc.io/paper/1.21.9/org/bukkit/util/VoxelShape.html)
- Fabric Wiki 举例：栅栏和墙的碰撞形状**高于一格**，花的碰撞形状为空；碰撞形状默认等于描边形状，可用 `noCollision` 或覆写 `getCollisionShape` 修改。
  - 来源：[添加方块 [Fabric Wiki]](https://wiki.fabricmc.net/zh_cn:tutorial:blocks)

### 2.2 方块状态对应不同形状 [文档]

- Fabric Wiki 明确：方块状态映射（blockstates JSON）根据 `BlockState` 决定模型；碰撞形状由 `getCollisionShape(BlockState state, BlockView view, BlockPos pos, ShapeContext context)` 返回，**同一个方块不同 state 可以返回不同 `VoxelShape`**。
  - 来源：[添加方块（自定义形状）](https://wiki.fabricmc.net/zh_cn:tutorial:blocks)、[赋予方块状态](https://wiki.fabricmc.net/zh_cn:tutorial:blockstate)
- 非完整方块（台阶、楼梯、铁砧）：Fabric Wiki 说明如果模型不完整但形状仍是完整立方体，相邻面会错误暴露；解决方式是覆写 `getOutlineShape` 返回 `VoxelShapes.cuboid(...)`，碰撞形状默认取描边形状。
  - 来源：[添加方块（自定义形状）](https://wiki.fabricmc.net/zh_cn:tutorial:blocks)

### 2.3 旋转 / 朝向（如楼梯 facing） [文档]

- Fabric Wiki 的垂直台阶示例直接展示了同一形状按 `Properties.FACING` 返回四个不同 cuboid：NORTH=(0,0,0)–(1,1,0.5)、SOUTH=(0,0,0.5)–(1,1,1)、EAST=(0.5,0,0)–(1,1,1)、WEST=(0,0,0)–(0.5,1,1)，blockstates JSON 再按 `facing=north/east/south/west` 配 `y=0/90/180/270` 旋转。**这说明 facing 语义属于游戏侧方块规则，核心不应知道。**
  - 来源：[制作带朝向的方块 [Fabric Wiki]](https://wiki.fabricmc.net/zh_cn:tutorial:directionalblock)
- `VoxelShapes` 还提供 `createFacingShapeMap` / `createHorizontalFacingShapeMap` / `createAxisShapeMap` / `transform(shape, DirectionTransformation, anchor)`，用于按方向生成/变换形状。
  - 来源：[VoxelShapes (yarn 1.21.8+build.1)](https://maven.fabricmc.net/docs/yarn-1.21.8+build.1/net/minecraft/util/shape/VoxelShapes.html)

### 2.4 动态方块状态（门 / 活塞） [文档 + 部分实测引用]

- Fabric Wiki：碰撞形状可随 state 变化（门开关、栅栏门、脚手架），也可以依赖 `ShapeContext`（如粉雪、脚手架、水）。`getCollisionShape` 的签名带 `BlockView pos ShapeContext` 正是为了处理这些**上下文相关形状**。
  - 来源：[添加方块 [Fabric Wiki]](https://wiki.fabricmc.net/zh_cn:tutorial:blocks)
- 既有研究（只读参考）在 1.21.1 上实测：`BlockState.getCollisionShape` 对 23 个重写子类分派；粉雪在 `CollisionContext.empty()` 下返回 EMPTY、脚手架 empty=完整方块/above=完整方块、栅栏门开=EMPTY/关=1.5 高、活塞（`MovingPistonBlock`）依赖 `BlockGetter.getBlockEntity`，**形状必须带真实上下文计算**。这印证了「形状解析必须在游戏侧完成」。
  - 来源：`/root/workspace/mc-ai-java-research/report/REPORT.md` §2.1、§8.2（[本地文件]）
- **[未验证]** 本报告没有在本次会话中直接连真实 Minecraft 服务端读取门/活塞的运行期形状；上述为既有研究的实测记录引用，不是本次新测。

### 2.5 世界坐标转换（blockpos + shape offset） [文档 + 源码]

- `VoxelShape.offset(double x, double y, double z)` / `offset(Vec3i)` / `offset(Vec3d)`：把局部形状平移；典型调用是 `shape.offset(pos)`（`pos` 为 `BlockPos`）得到世界坐标形状。
  - 来源：[VoxelShape.offset (yarn 1.21.8+build.1)](https://maven.fabricmc.net/docs/yarn-1.21.8+build.1/net/minecraft/util/shape/VoxelShape.html)
- 既有研究实测的官方碰撞查询链：`Shapes.joinIsNotEmpty(shape.move(pos), Shapes.create(box), BooleanOp.AND)`——同样是「局部 shape + blockPos → 世界 shape」。[本地文件] `REPORT.md` §2.2。
- 当前适配原型选择让 `BoxProvider.boxes(x,y,z)` **直接返回世界坐标 AABB**，等价于把 `offset(pos)` 交给游戏侧完成；`VoxelShapeAdapter` 再用 `Transform3D.IDENTITY` 包成 `CollisionObject`。[已验证：§3.2 COLLECT TEST]

---

## 3. 碰撞语义一致性实验（临时 /tmp Java）

### 3.1 实验方法 [已验证]

- 临时文件：`/tmp/VoxelEquivalenceProbe.java`（**不在项目目录内**）。
- 编译：`javac -proc:none -J-Xmx512m -cp /tmp/gp3-fresh -d /tmp/gp3-fresh`，其中 `/tmp/gp3-fresh` 是从当前源码全新编译的 class 目录（91 个 class）。
- 运行：`java -Xmx512m -cp /tmp/gp3-fresh VoxelEquivalenceProbe`。
- 对照方法 `reference(raw, query)` 直接对原始世界 AABB 列表逐个调用 `CollisionDetector.boxBox`，按与 `CollisionDetector.testCompound` 相同的「取最深穿透；没有穿透取首个 touching」规则归并。
- 实测对象：`stone`（单盒）、`bottom slab`（非完整方块）、`fence`（3 AABB）、`stairs facing NORTH`（2 AABB）、`stairs facing EAST`（旋转 2 AABB）、`door closed`（2 AABB）、`door open`（旋转 2 AABB）、`air/flower`（空形状）、`shape offset +0.125`（随机偏移）。
- 每个用例在方块实际世界位置周围做密集扫描：query box 尺寸 0.3×0.4×0.3，步长 0.25，覆盖 x/y/z ∈ [pos−0.5, pos+1.5]（门因高 2 格，y 扫到 pos+2.5），对 `ALLOW_TOUCHING` 与 `TOUCHING_IS_COLLISION` 两种 ContactPolicy 都比较 state、isColliding 与 penetrationDepth。

### 3.2 实测结果 [已验证]

```
CASE stone full cube     rawBoxes=1 adapted=BoxShape     penetr=125 touch=91  sep=837  mismatches=0
CASE bottom slab         rawBoxes=1 adapted=BoxShape     penetr=75  touch=69  sep=909  mismatches=0
CASE fence 3 AABBs       rawBoxes=3 adapted=CompoundShape(3) penetr=48 touch=44 sep=961 mismatches=0
CASE stairs facing NORTH rawBoxes=2 adapted=CompoundShape(2) penetr=105 touch=87 sep=861 mismatches=0
CASE stairs facing EAST  rawBoxes=2 adapted=CompoundShape(2) penetr=105 touch=87 sep=861 mismatches=0
CASE door closed         rawBoxes=2 adapted=CompoundShape(2) penetr=165 touch=99 sep=789 mismatches=0
CASE door open           rawBoxes=2 adapted=CompoundShape(2) penetr=165 touch=99 sep=789 mismatches=0
CASE air/flower empty    rawBoxes=0 adapted=null(empty)
CASE shape offset +0.125 rawBoxes=1 adapted=BoxShape     penetr=20  touch=16  sep=1017 mismatches=0

COLLECT TEST objects=8 rawBoxes=14 adaptedHits=132 rawHits=132
SUMMARY totalComparisons=17433 mismatches=0 maxPenetrationDiff=0.0
```

JUnit 端到端验收（同一全新编译目录）：

```
java -Xmx512m -jar /tmp/junit-console.jar execute --class-path /tmp/gp3-fresh \
  --select-class io.geopath3d.adapter.minecraft.MinecraftAdapterTest --details=summary
→ 3 tests found, 3 tests successful, 0 failed (403 ms)
```

- 结论：**在静态碰撞判定层面，`BoxProvider → CompoundShape` 转换与原始 AABB 列表等价**；单盒用 `BoxShape`、多盒用 `CompoundShape`、空形状用 `null` 的处理都正确。[已验证]
- 注意：这里验证的是静态 `CollisionDetector` 的碰撞判定等价性，不等价于完整 Minecraft 物理（逐轴扫掠、台阶自动跨越、重力、流体）——那些属于游戏侧移动规则，不在 core 适配范围。[已验证范围限定]

### 3.3 为什么必须保留多盒子结构 [已验证]

NOTCH TEST（围栏方块，世界 AABB 并集 vs CompoundShape）：

```
union   = AABB[(2.25,0,0.25) -> (2.75,1.5,0.75)]
query   = AABB[(2.26,0.2,0.26) -> (2.3,0.4,0.3)]   // 落在 union 的角缺口里
unionBoxBox = PENETRATING
compound    = SEPARATED
reference   = SEPARATED
```

如果适配层把多个 AABB 合并成一个外包盒，就会凭空产生碰撞——这正是 Minecraft 栅栏/楼梯的凹槽区域。`CompoundShape` 保留了子盒结构，避免了这个问题。[已验证]

### 3.4 未执行项 [未执行]

- **[未执行]** 真实 Minecraft 1.21.1 `VoxelShape.getBoundingBoxes()` 与适配后 `CompoundShape` 的逐盒子差分（对每个 BlockState 比较坐标）。原因：本次任务限定只写一个报告文件、不新建持久代码；且本地 3G 上限下同时跑官方 server.jar（既有研究实测 Bootstrap RSS 300–450 MiB）与完整差分探针风险较高。
- **[未执行]** 动态方块（活塞/门在 tick 中变化）的在线形状刷新与 `EnvironmentSnapshot` 增量更新。原因：需要真实服务端与增量采集链路，超出本次静态实验范围。
- 可执行方案（不编造结果）：在游戏侧实现 `BoxProvider`，内部 `state.getCollisionShape(view, pos, context).offset(pos).getBoundingBoxes()` 逐个转成核心 `AABB`；再写一个差分程序遍历 `BuiltInRegistries.BLOCK` 的全部状态（既有研究实测 26,684 个状态），对每个状态比较盒子数量与坐标，在本地 `-Xmx512m` 下分批运行。数据依据见 §5、§2.1。

---

## 4. 重点结论：适配层职责边界 [源码 + 暂定结论]

**原则：适配层只依赖核心公开类型 + `BoxProvider` 回调；Minecraft 规则（重力、方块 ID、朝向语义、状态→形状映射、CollisionContext）不得进入 core。**

检查当前实现：

| 检查项 | 结论 | 证据 |
|---|---|---|
| 适配包是否 import Minecraft 类 | **否**。`VoxelShapeAdapter` / `MinecraftPathAdapter` 只 import `io.geopath3d.*` 与 `java.util/java.lang` | [源码] 两文件头部 |
| 世界坐标转换放在哪 | 游戏侧 `BoxProvider` 返回世界坐标；core 用 IDENTITY transform，不重复偏移 | [源码] `VoxelShapeAdapter.blockShape` / `collect`，[已验证] §3.2 |
| 方块 ID / 朝向 / 状态语义是否进入 core | **否**。core 只看到 `AABB`，不知道它是楼梯、门还是栅栏 | [源码] `BoxProvider.boxes(int,int,int)` 签名 |
| 重力 / 移动物理是否进入 core | **否**。`MinecraftPathAdapter` 只组装 `EnvironmentSnapshot` 并调用规划器，重力/步高由 `MovementProfile` 在游戏侧配置 | [源码] `MinecraftPathAdapter.plan` |
| 多盒子是否保真 | **是**。用 `CompoundShape` 而非 union AABB | [源码] + [已验证] §3.2/§3.3 |
| 职责边界是否完整 | **基本满足，但契约需补强**：见 §1.1 的 4 个缺口（可变性、有限性校验、id 稳定性、null=空的公开约定） | [源码] + [暂定结论] |

**[暂定结论]** 当前原型**满足**“core 不含 Minecraft 规则”的硬约束，方向正确；但 `BoxProvider` 的接口契约还不够工程化，正式落地前建议：

1. 文档化「返回的世界 AABB 列表在调用期间必须不可变，且坐标有限」；必要时在 `blockShape` 里对 `AABB` 做 `isFinite` 校验。
2. 明确 `null = 空碰撞形状` 为公开契约，或改成显式的 `Optional<Shape3D>` / 空 `CompoundShape` 策略，降低误用。
3. `collect` 的稳定 id 改为基于 `(x,y,z)` 的确定性编码（如 `(x<<32)|(y<<16)|z` 的哈希或显式坐标记录），避免增量更新时身份漂移。
4. 保持 `Transform3D.IDENTITY`：这是世界坐标 AABB 方案的基础，任何“顺手加个 blockPos 变换”的改动都会造成双重偏移。

上述建议属于**接口契约增强**，不是把 Minecraft 规则塞进 core。

---

## 5. 数据来源与参考

### 5.1 外部文档（均为公开 URL，访问日期 2026-12-21）

- [VoxelShape — Fabric Yarn 1.21.8+build.1 Javadoc](https://maven.fabricmc.net/docs/yarn-1.21.8+build.1/net/minecraft/util/shape/VoxelShape.html) — `getBoundingBoxes`/`forEachBox`/`offset(Vec3i|Vec3d|xyz)`/实现类。
- [VoxelShapes — Fabric Yarn 1.21.8+build.1 Javadoc](https://maven.fabricmc.net/docs/yarn-1.21.8+build.1/net/minecraft/util/shape/VoxelShapes.html) — `cuboid`/`empty`/`fullCube`/`union`/`combine`/`transform`/`createFacingShapeMap`。
- [VoxelShape — Paper API 1.21.9 Javadoc](https://jd.papermc.io/paper/1.21.9/org/bukkit/util/VoxelShape.html) — 「与任意一个 bounding box 相交即相交」的等价语义。
- [添加方块 [Fabric Wiki]（中文）](https://wiki.fabricmc.net/zh_cn:tutorial:blocks) — 自定义形状、碰撞形状 vs 描边形状、栅栏/墙高于一格、花为空、blockstate 决定模型。
- [制作带朝向的方块 [Fabric Wiki]（中文）](https://wiki.fabricmc.net/zh_cn:tutorial:directionalblock) — `FACING` 属性决定形状与 blockstates JSON 旋转；寻路需覆写 `canPathfindThrough`。
- [赋予方块状态 [Fabric Wiki]（中文）](https://wiki.fabricmc.net/zh_cn:tutorial:blockstate) — 方块状态系统。

### 5.2 本地只读参考

- `/root/workspace/mc-ai-java-research/report/REPORT.md`：1.21.1 官方 server.jar 研究，实测 1060 方块/26,684 状态、`getCollisionShape` 23 个重写子类、上下文相关形状（粉雪/脚手架/栅栏门/活塞）、`Shapes.joinIsNotEmpty(shape.move(pos), ...)` 等。仅引用结论，不复制代码，不进入交付产物。
- `/root/workspace/GeoPath3D/src/main/java/io/geopath3d/adapter/minecraft/*.java` 与 `src/test/java/io/geopath3d/adapter/minecraft/MinecraftAdapterTest.java`：本报告 §1 的直接审查对象。
- `/tmp/VoxelEquivalenceProbe.java`、`/tmp/gp3-fresh`：临时实验文件与全新编译目录，非项目源码，未修改项目任何文件。

---

## 6. 验证状态汇总

| 项目 | 状态 | 数据来源 |
|---|---|---|
| 当前适配原型接口/实现审查 | 已验证（源码级） | 本地源码 §1 |
| BoxProvider → CompoundShape 多盒碰撞等价性 | **已验证** | §3.2：17,433 次比较、0 mismatch、pen 差 0.0 |
| 单 union AABB 不等价 | **已验证** | §3.3 NOTCH TEST |
| 端到端 DirectPath / A* / 复检 | **已验证** | §3.2 JUnit 3/3 通过 |
| VoxelShape 多盒/状态相关/朝向/动态/blockpos 偏移 | 已验证（文档层） | §2 各 URL + 本地 REPORT.md |
| 真实 Minecraft 形状逐盒差分 | 未执行（原因见 §3.4） | — |
| 动态方块在线刷新 / 增量 snapshot | 未执行 | — |
| 核心层不含 Minecraft 规则 | 满足，但接口契约需补强 | §4 表格 |
| 性能/内存（大区域 collect） | 未验证（本次只做小规模正确性实验） | — |
