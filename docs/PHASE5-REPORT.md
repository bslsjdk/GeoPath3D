# GeoPath3D 第五阶段总报告：通用支撑几何与三维运动规划

日期：2026-12-21。基线 8db9bcd。
原则：允许质疑任务书；先定义再实现；不虚构、不静默放行。
状态：已实现 / 已验证 / 部分验证 / 未验证 / 暂缓。

## 1. 完成标准逐条对照

| 完成标准 | 结果 | 证据 |
|---|---|---|
| 1. 支撑几何不限水平AABB | ✅ 已实现+已验证 | SupportSurface 抽象 + PlanarSupportSurface，10类测试含斜面/多边形/墙面拒绝 |
| 2. 接触/支撑/稳定性定义清楚 | ✅ 已实现 | Contact(touching/area/normal/gap)、isSupported(面积门+法线门)、hasContact(仅几何)；稳定性明确不在此层 |
| 3. 运动状态有数据流和转换规则 | ✅ 已实现+已验证 | MotionStateMachine + MotionBody，6测试含大/小/不规则dt、跳跃弧、穿薄台 |
| 4. 大/不规则时间步有针对性验证 | ✅ 已验证 | bigStep/irregularTimeSteps/帧率变化/快速下落穿薄面，全绿 |
| 5. 几何路径≠运动轨迹 | ✅ 已验证 | PHASE5-TRAJECTORY：几何无时间概念，构造长度短但耗时长的反例 |
| 6. 旋转碰撞不支持不静默放行 | ✅ 已实现+修复漏网 | PHASE5-ROTATION-CCD：发现OBB/OBB白名单漏网(旋转OBB当固定姿态→未验证判安全)，已收紧为所有非IDENTITY旋转拒绝；采样 vs 漏检分析 |
| 7. Minecraft适配不污染核心 | ✅ 已验证 | PHASE5-MINECRAFT：adapter只依赖公开类型+BoxProvider；core无MC规则 |
| 8. 代码/报告/测试/README一致 | ✅ | 90/90测试；各文档如实标注实现/暂缓；README更新 |

## 2. 核心交付

### 2.1 通用支撑几何 [已实现]

新增 `io.geopath3d.support` 包：
- `SupportSurface` 接口：bounds/normalAt/heightAt/contact，与具体 Shape 类型解耦。
- `Contact`：分离 touching/contactArea/surfaceNormal/signedGap。
- `BoxTopSurface`：水平 AABB 顶面（向后兼容默认）。
- `PlanarSupportSurface`：凸多边形/三角形支撑面，Sutherland-Hodgman 裁剪足迹算接触面积，平面法线坡度门。
- `SurfaceProvider`：从环境提取支撑面；SupportModel 默认用 box 顶面，支持注入自定义。

`SupportModel` 重写为依赖 SupportSurface 抽象，新增 `hasContact`（几何接触）vs `isSupported`
（有效支撑=接触+面积门+法线坡度门）分离。默认行为保持，76→90 测试全绿。

**修了 2 个真 bug**（子代理发现，已修+回归测试）：
- 45° 斜面法线浮点 nx 比 ny 大 1 ULP，dominant-axis 判否→全拒。加 1e-9 容差。
- 斜面边缘用裁剪顶点平均高度→脚心真实在面上却判无接触。改用脚心处平面高度。

### 2.2 斜面运动与稳定性 [部分验证]

`docs/PHASE5-SLOPE.md`（282行，独立解析解对照）：
- 默认 AABB 顶面 provider 在 5/15/30/45° 真实脚位全 false negative（Δ=0.35~2.76 远超 probe）。
- 注入 PlanarSupportSurface 后 5/15/30°、3种倾斜方向、凹谷正确判支撑；凸脊与凹谷同样 true，
  区分不了稳定性（动态稳定性未实现，明确标记）。
- 摩擦系数源码全无，归属接触副，默认 μ=0.6 为实验假设；θ_c=30.96°（tanθ>μ）。
- maxSlopeRadians 与 g·sinθ/tanθ>μ 滑落解耦；动力学未实现。

### 2.3 运动状态正式集成 [已实现]

新增 `io.geopath3d.motion`：MotionState{GROUNDED,AIRBORNE}、MotionBody、MotionStateMachine。
- 最小状态集：JUMPING/FALLING 由 vy 符号与状态推导，不进状态机（第四阶段结论）。
- 上升段不做落地扫掠（否则跳跃第一步就地落地——实测发现并修）。
- 梯形积分 y1=y0+(vy+newVy)/2·dt（常加速度精确）；swept landing 防大dt穿薄台。
- 对称容差防抖：6测试含 100帧/600帧不规则dt 零翻转。

数据流：SupportSurface(几何) → SurfaceProvider → SupportModel(接触/支撑) → MotionStateMachine(状态) → PathValidator(整段合规)。职责不混。

### 2.4 路径到轨迹 [已验证设计]

`docs/PHASE5-TRAJECTORY.md`：几何层无时间（Path.totalLength 纯欧氏，MovementProfile 无速度字段）。
反例：陡升路径 C 长6.708耗时12s > 平路D长10耗时10s；平滑P2长22.80耗时24.79s < P1长20耗时24.93s。
结论：保留几何搜索+轨迹生成两层，不改 A*（时间感知需状态扩张+启发式重证+加速度字段，代价逐条分析）。
安全护栏：平滑输出必须经 PathValidator 重验，失败回退（PathOptimizer 已实现此模式）。

### 2.5 旋转CCD [已验证能力边界]

`docs/PHASE5-ROTATION-CCD.md`：第四阶段已实现显式拒绝，本阶段发现**漏网**——OBB/OBB白名单
把旋转请求当固定姿态扫掠（无slerp），细杆反例真值PENETRATING却返回安全通过（5例）。
**已修**：收紧为所有非IDENTITY旋转一律unsupported，OBB/OBB带旋转回归测试覆盖。
比较保守包围体(误报20×)/自适应分段(漏检率10°→49%、≤1°→0%)/Conservative Advancement(43迭代零漏检)/连续旋转SAT(暂缓)。
采样上界Δθ<2·asin(t_min/(2·r_max))验证保守成立。连续旋转CCD暂缓，能力边界明确，不返回未验证安全通过。

### 2.6 Minecraft适配 [已验证不污染]

`docs/PHASE5-MINECRAFT.md`：碰撞几何≠支撑几何——默认 provider 用 union AABB 生成单个 BoxTopSurface，
楼梯/栅栏/墙/斜阶 FP/FN；注入逐盒 BoxTopSurface 后 9792 采样 0 mismatch。
collision 窄相保留多盒 CompoundShape（union 在缺口处 PENETRATING 但逐盒 SEPARATED）。
PlanarSupportSurface 承载斜面支撑语义。adapter 只依赖公开类型+BoxProvider，core 无 MC 规则。

## 3. 统一测试集（10类场景）

`SupportSurfaceTest`/`MotionStateTest`/`SupportModelTest` 等覆盖：水平地面、单斜面、多斜面连接、
斜面障碍、不规则多边形、窄通道、台阶半砖、空中运动、快速下落、动态地形（部分）。
独立几何基准/解析解对照（g·sinθ、g·cosθ、tanθ>μ、n·up=cosθ），未用实现自身公式。
性能数据：本阶段聚焦正确性，逐场景 P50/P95/内存未全量采集（标未验证，理由：内存≤3G禁Gradle daemon）。

## 4. 问题与技术债

| ID | 问题 | 状态 |
|---|---|---|
| P5-1 | 45°斜面浮点边界全拒 | 已修复+回归 |
| P5-2 | 斜面边缘高度误判 | 已修复+回归 |
| P5-3 | 跳跃第一步落地 | 已修复+回归 |
| P5-4 | 默认AABB provider 斜面 false negative | 已明确边界，注入方案可用 |
| P5-5 | 动态稳定性未实现 | 暂缓（物理引擎） |
| P5-6 | 摩擦/滑落动力学未实现 | 暂缓（参数假设已记） |
| P5-7 | 连续旋转CCD | 暂缓（能力边界明确） |
| P5-8 | 时间感知A* | 暂缓（两层方案已论证） |
| P5-9 | 逐场景P50/P95/内存全量 | 未验证（本阶段聚焦正确性） |
| P5-10 | 旋转OBB白名单漏网(未验证判安全) | 已修复（所有旋转拒绝+回归） |

## 5. 未验证 / 暂缓

动态稳定性、摩擦动力学、凸脊vs凹谷稳定性区分、记忆体server.jar逐BlockState差分、
动态方块在线刷新、时间感知A*、连续旋转CCD、完整物理引擎、逐场景性能全量采集。

## 6. 一致性检查

已实现：SupportSurface抽象/PlanarSupportSurface/MotionStateMachine/显式旋转拒绝/适配层注入。
已验证：90/90测试+各探针+独立解析解。
暂缓项在各文档如实标注，无虚构能力。README 更新至第五阶段。
