# 碰撞语义

## 两层

Broad Phase（SpatialIndex.queryAabb）只筛候选，允许多返回，绝不漏返回。
Narrow Phase（CollisionDetector.test）做精确几何判定。宽相位结果不能直接当碰撞结论。

## 支持的静态组合

| 组合 | 实现 | signedDistance |
|---|---|---|
| Box(AABB) / Box | 分离轴 + 穿透深度 | 精确（分离时）|
| Sphere / Sphere | 中心距 - 半径和 | 精确 |
| Sphere / Box | 最近点距离 | 精确 |
| Box / Sphere | 转发并翻转法线 | 精确 |
| OBB / OBB | SAT 15 轴 | 不支持时留空 |
| Compound / 任意 | 子形状递归，取最深穿透 | 留空 |
| 其他（Capsule 等）| UNSUPPORTED | 留空 |

## 碰撞结果

CollisionResult { state, contactPoints, normal, penetrationDepth, signedDistance(Optional), supported }。
不支持的组合返回 supported=false 且 signedDistance 为空，绝不伪造距离。

## 连续碰撞（CCD）

SweepResult { hit, initialOverlap, tContact, tPenetration, normal, supported }，t ∈ [0,1]。
- AABB/AABB：swept slab 解析区间。
- Sphere/Sphere：二次方程解析。
- Sphere/Box：conservative advancement（精确 sphere-box 距离，非稀疏采样）。
- OBB/OBB：swept SAT 15 轴。
- Compound：子形状取最早接触。
- 旋转姿态变化的过程：UNSUPPORTED（第一版只支持固定朝向平移）。

tContact 是首次接触比例，tPenetration 是首次穿透超容差比例；不相交事件为 NaN。
