# 第二阶段：三维连续几何（CCD / 扫掠）验证报告

验证对象：`ContinuousCollisionDetector`、`CollisionDetector`、`CollisionResult/SweepResult` 语义、`PathValidator`、`ProfileMotionChecker` 及 `geometry` 下的 `AABB/OBB/BoxShape/CompoundShape`。
状态标记：`[已验证]` / `[部分验证]` / `[未验证]` / `[已发现问题]` / `[暂定结论]`。

**运行环境**：OpenJDK 21.0.13.1（手机 proot，Java 21）。本地仅用 `javac -J-Xmx512m -proc:none -Xlint:none` 编译到 `/tmp/gp3-out`，运行 `java -Xmx512m`；未启动 Gradle daemon、未做长编译。JUnit 控制台为 `/tmp/junit-console.jar`，依赖取自 `/root/.gradle/caches/modules-2`（JUnit Jupiter 6.1.3）。

**数据来源**：
- S1 = 现有 `src/test/java/io/geopath3d/collision/CollisionTest.java`（7 个测试全部通过：本次实测 `7 tests successful, 0 failed`）。
- S2 = 本次临时探针 `/tmp/CCDProbe.java`（默认包，编译到 `/tmp/gp3-out`，未改仓库），33 项断言 32 PASS / 1 FAIL；该 FAIL 是探针自身几何设置错误，已在 E1 修正后重测通过。
- S3 = 本次临时探针 `/tmp/CCDProbe2.java`（同源修正与补充实验）。
- 所有数值均为实际打印输出，未估算。t 值为 `[0,1]` 区间比例；`NaN` 表示对应事件不发生。

---

## 1. 逐项验证状态

| # | 情形 | 状态 | 关键实测 |
|---|---|---|---|
| 1 | 有尺寸 agent（非点） | [已验证] | 半宽 0.5 的 agent 撞墙；点 agent 在缝内起点无初始重叠 |
| 2 | CCD 连续扫掠 | [已验证] | 薄墙 0.1 厚、单步 100 单位仍命中 t=0.035 |
| 3 | 斜向移动 | [已验证] | 斜穿墙命中 t=0.35；斜升越过墙顶 noHit |
| 4 | 不规则障碍（Compound / OBB） | [已验证] | L 形 Compound 最早接触 t=0.275；45° 旋转 OBB 命中 t=0.329289 |
| 5 | 窄通道 | [已验证] | 半宽 0.5 agent 沿 z=2 中线穿过宽 2 通道无碰撞；偏离中线撞墙 t=0.25 |
| 6 | 不同高度移动 | [已验证] | 墙下 0.5 间隙 noHit；同高命中 t=0.35；垂直穿悬空块命中 t=0.35；斜升飞越 noHit |
| 7 | 路径节点之间的连续线段 | [已验证] | 两端点合法、中间穿墙的线段被 CCD / ProfileMotionChecker / PathValidator 全部拦下 |
| 8 | swept slab（AABB）边界 | [已验证] | 起点重叠/终点重叠/零位移/擦边四类均符合语义 |
| 9 | conservative advancement（Sphere/Box）边界 | [已发现问题] | `tPenetration` 在接近命中时恒为 1.0（应≈tContact+ε）；纯切向滑行被误报为碰撞（详见 §3） |
| 10 | OBB swept SAT 边界 | [已验证] | 起点/终点重叠、零位移、擦边均符合语义 |
| 11 | 旋转姿态变化的过程 | [未验证] | 源码明确返回 UNSUPPORTED；本次未构造旋转扫掠用例，按文档记为不支持 |

---

## 2. 核心实验：两端点合法 ≠ 节点间运动安全

构造（S2 §B）：墙 `AABB[4,-1,-2 .. 6,3,2]`，agent 为半边长 0.5 的立方体，起点 `(0,0,0)`、终点 `(10,0,0)`，中点 `(5,0,0)` 完全在墙内。

实测：
- 离散端点检查：`start state=SEPARATED, goal state=SEPARATED` —— **两端点均合法**。这正是"只看节点"的陷阱。
- 整段连续 sweep：`hit=true, initialOverlap=false, tContact=0.350000, tPenetration=0.350000, normal=(-1,0,0)`。几何上首次接触 x=0.5（墙左面 x=4 减 agent 半宽 0.5），`t=3.5/10=0.35`，与实测一致。
- `ProfileMotionChecker.check(from,to)`（maxHorizontalStep=10，整段一块）：`allowed=false, reason="swept collision", collisionChecks=2`。
- `ProfileMotionChecker` 分块（maxHorizontalStep=1）：`allowed=false, reason="endpoint blocked", collisionChecks=4` —— 因为 y=0、z=0、x 为整数时第 4 块终点 x=4 已侵入墙体（[4,6]），端点检查即拦下；即便如此，单块版本证明纯端点检查会漏、必须靠扫掠。
- `PathValidator.validate(Path.of([from,to], profile, rev=1))`：`valid=false, failures=[segment 0 collides (t=0.35, initial=false)]`。

结论 [已验证]：离散节点合法不能推出节点间运动安全；`ProfileMotionChecker`（扫掠）与 `PathValidator`（逐段 sweep）都能拦住这类"穿墙线段"。这与源码注释（`ProfileMotionChecker.java:17-18` "No endpoint-only shortcut is used"）一致。

补充（S1 `sweepAabbFastAndSlow` 已覆盖）：慢速 6 单位 t=4.5/6、快速 100 单位 t=4.5/100 均命中；短距 4 单位 noHit；擦边 `collides(ALLOW)=false, collides(TOUCH)=true`。

---

## 3. 算法正确性边界

### 3.1 swept slab（AABB，S2 §H；S1 `sweepAabbFastAndSlow`）—— [已验证]

- 起点重叠：agent `[4.5,0.5,0.5..5.5,1.5,1.5]` 在墙内 → `initialOverlap=true`。
- 终点重叠：`x 0→5.5`，`hit=true, initialOverlap=false, tContact=0.636364 < 1`（= 3.5/5.5）。
- 零位移：分离 → `noHit`；重叠 → `initialOverlap`。
- 擦边（x 位移 3.5，恰在 x=4 处接触）：`hit=true, tContact=1.0, tPenetration=NaN, collides(ALLOW)=false, collides(TOUCH)=true`。
- 角部穿越（S1）：对角穿角命中、对角落空 noHit；零尺寸查询盒仍命中 t=0.5。
- 语义符合 `SweepResult.collides()`：接触是否算碰撞由 `ContactPolicy` 决定。

### 3.2 conservative advancement（Sphere/Box，S2 §I 与 S3）—— [已发现问题]

- 正常命中：球半径 0.5、`(0,0.5,0.5)` 沿 +x 速度 5、盒 `[2,0,0..3,1,1]`，得 `tContact=0.300000000`（解析 1.5/5=0.3，正确）。
- 起点重叠（球心 `(2.5,0.5,0.5)` 在盒内）：`initialOverlap=true`，正确。
- 终点重叠（速度 2.5）：`hit=true, tContact=0.600000000`，正确。
- 零位移：分离 → `noHit`，正确。
- **问题 1（tPenetration 错误）**：速度 5/2 时 `tPenetration=1.000000000`，而接触发生在 t=0.3/0.75，穿透时间应约为 `tContact + ε/speed`（远小于 1）。`ContinuousCollisionDetector.java:230` 处 `tPen = Math.min(1.0, t + eps / Math.max(1e-12, speed * Math.max(0, dir.dot(n) * -1)))`：当接近盒时 `dir·n > 0`（n 从球指向盒），`dir.dot(n)*-1 < 0` 被 `Math.max(0,·)` 截为 0，分母退化为 1e-12，于是 `tPen` 恒被钳到 1.0。碰撞判定本身仍为真（因 `tPenetration` 非 NaN），但 `tPenetration` 这个时间量不可信。
- **问题 2（切向滑行误报）**：球从 `(0,0.5,1.5)` 沿 +x 平行移动，盒 z 上界=1、球半径=0.5，球与盒顶面恰好相切（gap=0），全程无穿透。实测 `hit=true, tContact=0.399999999, tPenetration=1.0, collides(ALLOW)=true`，法线 `(1.48e-8,0,-1)`。在 `ALLOW_TOUCHING` 策略下这次"擦边"本应只算接触而非碰撞；实现把 gap≤0 即判 hit 且给出有限 tPen，导致沿切面滑行被当作碰撞。
- **附带观察**：S3 中速度 1.0 与 0.5 时（位移 1/0.5，终点 x=1/0.5）本就到不了盒，`noHit` 正确。
- 数据来源：S2 §I、S3。S1 `sweepOtherShapes` 中 sphere/box 仅断言 `tContact≈1.5/5=0.3`，未覆盖 tPenetration 与切向情形，故问题未被现有测试发现。

### 3.3 OBB swept SAT（S2 §J、§D；S1 `obbPairs`/`sweepOtherShapes`）—— [已验证]

- 正常命中：轴对齐 OBB 半边长 0.5、中心 0→4、位移 10：`tContact=0.300000000`（=(4−1)/10），正确。
- 起点重叠：`initialOverlap=true`；终点重叠：`tContact=0.714286<1`；零位移分离：`noHit`；零位移重叠：`initialOverlap=true`。
- 擦边（位移 3.0，恰在 t=1 接触）：`hit=true, tContact=1.0, tPenetration=NaN`，`collides(ALLOW)=false, collides(TOUCH)=true`。
- 旋转障碍：45° 旋转 OBB 墙命中 `t=0.329289`，法线 `(-0.7071,0,+0.7071)`，与旋转面法线一致；静态 SAT 15 轴含 45° 重叠/分离判定（S1 `obbPairs` 亦通过）。
- 数据来源：S2 §J/§D、S1。

### 3.4 静态检测与复合形状（S1 `compoundAndUnsupported`/`obbPairs`；S2 §D）—— [已验证]

- `CompoundShape` 子形状展开取最早接触；L 形障碍静态点 `(3.5,0,4)` 判定 PENETRATING，扫掠 t=0.275。
- 不支持组合（Capsule）返回 `supported=false`、`signedDistance` 为空，调用 `isColliding` 抛 `IllegalStateException` —— 不伪造结果，符合 `COLLISION_SEMANTICS.md`。

---

## 4. 其他说明与限制

- [已验证] 有尺寸 agent：S2 §A 中半宽 0.5 的 agent 在缝宽 0.4 的墙缝处 `initialOverlap=true`（放不进，被正确拒绝）；S3 中修正后的点 agent 从缝内 x=4.1 出发，对两侧墙 `initialOverlap=false`、`noHit`，对墙 R 在 t=0.6 命中。说明"点能过、有尺寸过不了"的尺寸效应被正确建模。
- [已验证] G 薄墙高速：0.1 厚墙、100 单位/步，`tContact=0.035000`（=3.5/100），未发生隧穿。
- [已发现问题，探针侧] S2 §A 第一版点 agent 起点 x=3.9 落在墙 L `[0,4]` 内，导致 `initialOverlap=true` 使该断言 FAIL；S3 用正确缝内起点 x=4.1 重测通过。此为探针设置错误，非产品缺陷。
- [未验证] 旋转姿态变化（agent/障碍在扫掠中旋转）过程：源码返回 UNSUPPORTED，本次未构造该用例。
- [未验证] `sweepSphereSphere` 圆锥解析解在退化情形（同心球、零半径）的行为：S1 仅覆盖一般命中与异常输入，未做退化边界专项。
- [部分验证] 规则形状（Box/Sphere/OBB/Compound）已覆盖；`Capsule/ConvexPolygon/Triangle3D` 等复杂形状在 CCD 中不支持，静态检测中亦不支持（见 S1），本次未扩展。

---

## 5. 结论

1. **核心命题成立且被实测拦截**：离散节点合法 ≠ 节点间安全；`CCD`、`ProfileMotionChecker`、`PathValidator` 均能拦住"两端点合法、中间穿墙"的线段（t=0.35）。
2. 有尺寸 agent、CCD、斜向、Compound/OBB、窄通道、跨高度、节点间连续线段——七类情形全部通过实测。
3. swept slab 与 OBB swept SAT 的四类边界（起点重叠/终点重叠/零位移/擦边）语义正确。
4. **发现一个真实缺陷**：Sphere/Box 的 conservative advancement 在接近命中时把 `tPenetration` 钳为 1.0，且把纯切向滑行误判为碰撞；现有 7 个测试未覆盖，建议补测并修正 `ContinuousCollisionDetector.java:230` 的法线符号处理与切向接触策略。
5. 机器实测数值均为真实运行输出；旋转过程、部分退化/复杂形状未执行，已明确标注，未编造。
