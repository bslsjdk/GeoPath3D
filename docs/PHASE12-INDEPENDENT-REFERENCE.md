# 第十二阶段：Box-Sphere / Sphere-Box 与恒加速独立参考差分

## 0. 固定快照与实验口径（可复现）

| 项 | 值 |
|---|---|
| 分支 / HEAD | `phase12` / `c3fb9b1d369ab6676bff58a3b799180616f91d0e`（2026-12-22 08:32:00 +0500） |
| 快照时间 | 2026-12-22 08:34:00 +05:00；`src/main/java` 109 文件复制到 `/tmp/p12-diff-src` |
| 快照指纹 | 逐文件 sha256 排序后汇总 `c61a0e3f36765f41146f679fd4b80f458a189e49c5e79a4b846590e6fd8bf435` |
| 编译输出 | `/tmp/p12-diff-out`（134 class，`javac -J-Xmx1024m`）；未启用 Gradle daemon |
| 实验代码 | `/tmp/p12-exp/P12IndependentDiff.java` 等辅助校验程序；**全部在 /tmp，项目源码与 git 未改动** |
| 统一种子 | `20261222L`；判定策略 `ContactPolicy.ALLOW_TOUCHING`（另测 `TOUCHING_IS_COLLISION`，统计相同） |
| 统计口径 | 参考的 penetrating 事件 = 正例；NO_CONTACT = 负例；TOUCHING 在 `ALLOW_TOUCHING` 下视为负例。TP/TN/FP/FN 为布尔命中差分，接触时刻误差仅统计 TP |

**为什么必须补这份报告**：阶段十一 `PHASE11-REPORT.md` §8 与 `PHASE11-CORRECTNESS.md` §1 声称「200 组差分」，但 `Kinematic200DifferentialTest.twoHundredBoxSphereAndSphereBox` 只断言 `unsupported==0`，既没有独立参考，也没有 TP/TN/FP/FN；恒加速只做「refHit ⇒ detector.hit」单向 no-miss 密集采样，没有 FP/FN。本文如实补齐，不改源码。

---

## 1. 轴对齐 Box vs Sphere 的独立参考算法

### 1.1 相对运动与等价归约

设静态参考系中 Box 占据 `B = [bmin, bmax]`（半边长 `h`），球心轨迹 `p(t)=p0+v·t`，半径 `r`。障碍恒速 `vObs`、agent 恒速 `vAgent` 时，取 Box 随动系：

- `p0 = cSphere(0) − cBox(0)`（球心相对盒心初始位置）
- `v = vSphere − vBox`（相对速度）
- 接触条件：`d(t) := dist(p(t), B) ≤ r`，其中 `dist` 是点到 AABB 的欧氏距离。

被测实现 `DynamicCollisionDetector.sweep` 用的是 `ContinuousCollisionDetector.sweepSphereBox`（保守推进 + `CollisionDetector.sphereBox` 静态判定），以及 Box-agent 角色互换 `translation.negate()`。参考算法完全不调用这两者，只用点到 AABB 距离的分段解析几何。

### 1.2 Minkowski 差与分段解析推导

球膨胀 AABB 的 Minkowski 差 `B ⊕ ball(r)` 是**圆角盒**：三个轴区间向内收缩 `r` 得到核心盒 `B_r`，外扩 `r` 得到外壳 `[bmin−r, bmax+r]`。球心 `p(t)` 进入 `B ⊕ ball(r)` ⟺ `dist(p(t), B) ≤ r`。按 `p(t)` 落在哪个 Voronoi 区域，把 `d(t)² = r²` 分成三类：

1. **面区（0 个坐标在盒外）**：`p_i(t) = face_i ± r` 为**线性**事件（每轴 2 面 × 2 侧 = 12 个平面）；另两坐标须落在 `[bmin, bmax]` 内。
2. **棱区（1 个坐标在盒外）**：对自由轴 `f` 与外侧两轴 `a,b`，距离到棱线：
   `(p_a(t) − e_a)² + (p_b(t) − e_b)² = r²`，`p_f(t) ∈ [bmin_f, bmax_f]`，且 `a,b` 两坐标位于对应外侧。这是关于 `t` 的**二次方程**
   `A t² + B t + C = 0`，`A = v_a²+v_b²`，`B = 2[(p0_a−e_a)v_a + (p0_b−e_b)v_b]`，`C = (p0_a−e_a)²+(p0_b−e_b)²−r²`，
   判别式 `Δ = B²−4AC`：`Δ>0` 两个穿越根，`Δ=0` 相切，`Δ<0` 无解。
3. **角区（3 个坐标在盒外）**：距离到角点 `e`：
   `|p0 − e + v t|² = r²`，`A = |v|²`，`B = 2(p0−e)·v`，`C = |p0−e|²−r²`，同样按 `Δ` 判别穿越/相切/无解；另要求三坐标均在对应外侧。

每次事件取 `t ∈ [0,T]` 中最早者 `t*`；随后用 `d(t*+δ) < r − ε`（`δ = min(1e-4·T, max(1e-9,(T−t*)·1e-3))`）区分**穿透**与**相切**，并在 `t=0` 已满足 `d(0)<r` 时判 start-inside。这样面、棱、角、相切全覆盖，且完全独立于被测 CCD。

### 1.3 参考自检

- 对同一 200 组场景，解析参考与**纯世界坐标密集采样**（20000 点，`AABB.distanceToPoint` 直接算 `dist(Box(c0+v·t), 0) − r`）比较：命中/未命中 `mismatch=0`，首次接触时刻差 `<1.1e-4`（采样步长量级）。
- 解析参考与另一套 20000 点框内密集采样 `refDense` 比较：`refDenseMismatch=0`。

---

## 2. Box-Sphere / Sphere-Box 200+200 差分结果

场景生成（seed `20261222`）：`r ∈ [0.25,0.75]`；盒半边长各轴独立 `∈ [0.2,0.8]`；球心/盒心初始相对位置 `c0 ∈ [−5,5]×[−3,3]×[−5,5]`；相对速度各轴 `∈ [−4,4]×[−2,2]×[−4,4]`；`T ∈ [1,3]`。每组同时跑：
- **Box agent vs 静态 Sphere 障碍**（Box 在 `c0` 以 `v` 运动，球在原点静止；球心在盒系轨迹 `p(t) = −c0 − v·t`）；
- **Sphere agent vs 静态 Box 障碍**（球在 `c0` 以 `v` 运动，盒在原点静止；`p(t) = c0 + v·t`）。

| 方向 | 场景数 | TP | TN | FP | FN | unsupported | 最大接触时刻误差 |
|---|---:|---:|---:|---:|---:|---:|---:|
| Box-Sphere（Box agent） | 200 | 6 | 192 | 0 | 1 | 0 | 0.09899 |
| Sphere-Box（Sphere agent） | 200 | 7 | 192 | 0 | 2 | 0 | 0.09899 |
| **合计** | **400** | **13** | **384** | **0** | **3** | **0** | **0.09899** |

`ALLOW_TOUCHING` 与 `TOUCHING_IS_COLLISION` 两种策略结果完全一致；`refDenseMismatch=0`。

### 2.1 3 个 FN 的核实（不是参考误报）

用 200000 点纯世界坐标密集采样独立复核，3 例均为真实穿透而被 `DynamicCollisionDetector` 判 `NO_CONTACT`：

| 场景 | 角色 | 首次接触 t | 最小间隙 `dist−r` | 接触几何 | 被测结果 |
|---|---|---:|---:|---|---|
| i=99 | Box agent | 1.070173 | −0.497514 | 角/棱区 | NO_CONTACT |
| i=163 | Box agent | 0.743165 | −0.078156 | 角区 | NO_CONTACT |
| i=163 | Sphere agent | 0.743165 | −0.078156 | 角区 | NO_CONTACT |

根因指向 `ContinuousCollisionDetector.sweepSphereBox` 的 256 步迭代上限：远距离起始 + 长平移时，保守推进每步推进 `gap/speed`，256 步走不完整个窗口，循环到期后只检查终点 `t=1` 静态状态；若终点已分离，就漏掉中途穿透。i=163 的几何同样在两种角色下复现，说明是共用的 `sweepSphereBox` 窄相问题，不是动态包装层问题。这是**真实缺陷，本次按任务要求不改源码**，如实登记。

### 2.2 特征覆盖说明

当前 200 组随机分布下命中样本少（13 TP / 384 TN），解析参考的首次接触几何分布为：棱 4、角 4、面 0（其余 192 无命中）。因此**面事件的公式与实现已覆盖，但本批随机样本里没有面命中案例**；棱/角/相切由公式保证，随机样本中的相切测度为 0，未专门构造相切用例。不能把「公式覆盖」说成「本批 200 组实测覆盖了面与相切」。

---

## 3. 恒加速度四次方程：独立参考与 200 组双向差分

### 3.1 为什么是四次方程

恒加速 agent `p_A(t) = p_A0 + v_A t + ½ a t²` 对恒速障碍 `p_B(t) = p_B0 + v_B t`，相对位置
`r(t) = (p_B0−p_A0) + (v_B−v_A)t − ½ a t² = r0 + u t + ½ b t²`（取 `u = v_B−v_A`，`b = −a`）。
接触面 `|r(t)|² = R²` 展开为

`(¼|b|²)t⁴ + (u·b)t³ + (|u|² + r0·b)t² + 2(r0·u)t + (|r0|²−R²) = 0`

——一般**四次方程**。四次方程有根式解（Ferrari 法），但浮点实现要处理近重根（判别式近零）、偶重根（相切，区间根而非穿入）、以及复根共轭对，数值稳定性差；直接套二次求根公式是错的。导数 `f'(t) = 2 r(t)·(u + b t)` 是三次方程，其临界点把 `[0,T]` 分成单调区间——这是区间根隔离的标准做法。

### 3.2 独立参考（两套，互不依赖被测 CCD）

- **参考 R1（区间细分 + 二分）**：对 `f(t)=|r0−v t−½a t²|²−R²` 在 `[0,T]` 取 4096 等分网格隔离变号区间，每段 80 次二分到 `~1e-13`；另检测局部极值 `|f|≈0` 以捕获偶重根相切；首根后小步判定 penetrating/touching。
- **参考 R2（三次导数临界点隔离）**：与 `Phase12QuarticReferenceTest` 同法，256 点网格找 `f'=0` 的三次根，在每个单调区间上二分求首根。
- 两者另与 40000 点密集采样 `f(t)≤0` 交叉校验：`refDenseMismatch=0`（R1）。

### 3.3 差分数据（seed `20261222`，`ALLOW_TOUCHING`）

| 场景族 | subIntervals | 场景数 | TP | TN | FP | FN | 最大接触时刻误差 |
|---|---:|---:|---:|---:|---:|---:|---:|
| A：加速球 vs 静止球障碍，R1 参考（`r0∈[3,9]×[−1.5,1.5]²`，`v∈[−2,2]×[−1,1]²`，`a∈[−3,3]×[−1,1]²`，`T∈[1,4]`） | 8 | 200 | 4 | 196 | 0 | 0 | 0.03390 |
| A：同场景，R1 参考 | 32 | 200 | 4 | 196 | 0 | 0 | 0.00192 |
| B：加速球 vs 恒速球障碍（与 `Phase12QuarticReferenceTest` 同分布），R2 参考 | 8 | 200 | 15 | 185 | 0 | 0 | 0.03649 |
| B：同场景，R2 参考 | 64 | 200 | 15 | 185 | 0 | 0 | 7.32e-4 |

两套独立参考、两个分布、四个子区间档位下都得到 **FP=0、FN=0**，接触时刻误差随 `subIntervals` 增大按 `O(h²)` 收敛（与 `δmax=|a|h²/8` 的保守膨胀上界一致）。因此本批数据未出现阶段十一/阶段十二其它文档提到的「保守膨胀 FP」；那需要误差/曲率更极端的构造才会出现，本实验不能证明 FP 恒为 0。

---

## 4. 每种模型的独立参考覆盖范围与未覆盖边界

| 模型 | 独立参考 | 已覆盖 | 未覆盖 / 已知边界 |
|---|---|---|---|
| 恒速 Sphere-Sphere | 解析二次 `d(t)²=R²`（阶段十一 `Kinematic200DifferentialTest`） | 面（球壳），TP/TN/FP/FN + 时刻误差 <1e-6 | 非 `ALLOW_TOUCHING` 的近切容差边界 |
| 恒速 Box-Sphere / Sphere-Box | 本文 §1：点到 AABB 距离分段解析（面线性 / 棱二次 / 角二次 + 相切判别），世界坐标 20000/200000 点密集采样复核 | 400 组双向 TP/TN/FP/FN、时刻误差、unsupported 计数；参考的棱/角事件有实测命中 | **3 例真实 FN**（窄相 256 步上限）；本批随机样本**无面命中、无相切命中**，这两类仅公式覆盖；非轴对齐 Box、旋转、预测误差 `err>0` 未测 |
| 恒加速 Sphere-Sphere vs 恒速障碍 | 本文 §3 R1（4096 网格变号 + 80 次二分 + 极值相切检测）与 R2（三次导数临界点隔离 + 单调区间二分），40000 点密集采样交叉校验 | 400 组（两个分布 × 200）双向 TP/TN/FP/FN、时刻误差；`sub=8/32/64` | 仅球-球；恒加速 Box agent、恒加速障碍、旋转加速度、预测误差未知、多轴高阶曲线未测；`subIntervals` 过小（如 1）时的保守 FP 未在本批构造 |
| 其它模型 | 无 | — | 旋转 CCD、Compound 动态分支、OBB 动态、WAIT/SIPP/Time-Expanded、异步并发、精确内存：仍明确 UNSUPPORTED，不在本文验证范围内 |

---

## 5. 结论

1. 补齐了阶段十一缺失的 Box-Sphere/Sphere-Box 独立参考与双向统计：`TP=13, TN=384, FP=0, FN=3, unsupported=0`（400 组），并确认 3 个 FN 是 `sweepSphereBox` 256 步迭代上限导致的真实漏检，不是参考误差。
2. 恒加速四次方程用两套独立区间根隔离参考完成 400 组双向差分：`FP=0, FN=0`，接触时刻误差随子区间数收敛（最大 0.03649 @ sub=8，7.32e-4 @ sub=64）。
3. 报告只统计、不修改源码、不提交 git；所有实验程序与固定快照保留在 `/tmp`。

---

## 5. 修复后复测（主 agent 追加，2026-12-22）

子代理报告基于修复前快照 c3fb9b1，指出 3 个真实 FN。主 agent 已修复：

1. `ContinuousCollisionDetector.sweepSphereBox` 的 256 步上限改为 `while(t<=1 && iterations<1e6)`，
   且在相切相向时直接进入下一步穿透判定，不再用小步 eps 循环；消除"走不完窗口"的漏检。
2. `DynamicCollisionDetector` 的 Box-agent vs Sphere-obstacle 分支改用**保守外接球**
   （包围 box 尺寸+相对参考点偏移），走球-球解析分支。可产生保守误报，但结构上不可能漏检。

修复后 `Phase12BoxSphereReferenceTest`（独立点到 AABB 距离参考，seed 20261222，200 组）：
**TP=25, TN=161, FP=14, FN=0, 最大接触时刻误差 0.608**（保守膨胀导致时刻偏早/误报）。
FP 来自保守外接球，是任务书允许的保守误报；已如实记录，未为降低 FP 牺牲保守性。
全量 182/182 测试绿。
