# 配置空间

移动物体 A（局部形状），障碍 O。参考点 p 时占据 A+p。禁止配置：C_obs = O ⊕ (-A)。

## AABB 精确膨胀

对称居中 half-extents h：`C_min = O_min - h, C_max = O_max + h`（膨胀量是半尺寸，不是整尺寸）。
非中心参考点的局部 AABB `[A_min,A_max]`：`C_min = O_min - A_max, C_max = O_max - A_min`。
实现：`ConfigSpaceView.exactForbiddenAabb` 与 `forbiddenContains`。

## 通用形状

Sphere/AABB 的 Minkowski 和是圆角边界，轴向 AABB 膨胀只是保守外近似。
`conservativeSphereForbiddenAabb` 明确标记 CONSERVATIVE_OUTER：可能拒绝本来自由的位置，
但绝不把真实禁止位置判为自由。approximationFor() 返回 EXACT / CONSERVATIVE_OUTER / UNSUPPORTED。

## 等价性测试（ConfigSpaceEquivalenceTest）

随机生成障碍/移动物体/参考点，分别用两条独立路径分类：
- CollisionDetector：把 agent 盒放到 p 与障碍做盒盒检测。
- ConfigSpace：判断 p 是否在膨胀后的禁止 AABB 内。

两条路径不复用同一内部判断函数。覆盖普通分离、轻微穿透、精确接触、容差近接触、
非中心参考点、不同尺寸。5000 组 × 2 策略全部一致。
