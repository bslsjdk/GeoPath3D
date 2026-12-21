# 第十阶段：动态碰撞接触语义统一

## 1. 修复的核心问题（P0）

第九阶段球-球解析分支没用 ContactPolicy，非球分支把 SweepResult.hit() 直接转动态结果，
混淆 TOUCHING 与 PENETRATING。已统一。

`DynamicSweepResult` 改为四态：NO_CONTACT / TOUCHING / PENETRATING / UNSUPPORTED。
`collides(policy)` 与静态 CCD 语义一致：PENETRATING 恒碰撞；TOUCHING 仅在
TOUCHING_IS_COLLISION 下碰撞；UNSUPPORTED 抛异常（绝不返回安全）。

## 2. 球-球解析分支数学

d(t)²=|pa-pb+(vA-vB)t|²，R=rA+rB+err。
- c=d²-R²<0：起点严格穿透 → PENETRATING(t0)。
- c≈0：起点相切，相向→TOUCHING(t0)，相离→NO_CONTACT。
- 判别式<0：NO_CONTACT。
- 判别式≈0：tau=-bq/2aq 在窗内→TOUCHING。
- 判别式>0：穿透区间 (tau1,tau2) 与窗口交集长度>0 → PENETRATING；否则 TOUCHING（仅端点接触）。

## 3. 非球分支

`fromStatic(SweepResult)`：tPenetration 有限→PENETRATING；NaN→TOUCHING；
initialOverlap→PENETRATING；not hit→NO_CONTACT。Box-vs-Sphere 用角色互换 + flipDynamic。

## 4. 回归测试

`DynamicSafetyTest`：严格相切（ALLOW 不碰 / STRICT 碰）、真实穿透（两种策略都碰）、
起始重叠、末端相切、非有限输入。
`DynamicCcdTest.tangencyIsContactNotCollisionUnderAllowTouching`：静态层相切语义。
`Dynamic200DifferentialTest`：200 球-球零 FN/FP。

## 5. 状态

已实现+已测试：四态语义、ContactPolicy 一致、球/Box/Box-vs-Sphere 分支。
未验证：CompoundShape 动态分支（显式 UNSUPPORTED，非实现）。
