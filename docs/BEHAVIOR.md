# 退化行为规范

| 输入/情况 | 行为 |
|---|---|
| 零向量归一化 | tryNormalize() 返回 null；normalize() 抛 IllegalArgumentException |
| NaN / Infinity 输入 | 构造时抛 IllegalArgumentException |
| 零长度线段 | 作为点处理（isPoint()=true，closestPoint 返回 start）|
| 零方向射线 | Ray3D 构造拒绝 |
| 零法线平面 | Plane3D 构造拒绝 |
| 零面积三角形 | 允许存在；normal()/plane() 抛 IllegalStateException |
| 共线线段 | LineSegment3D.collinearWith 按跨积与容差判定 |
| 零四元数 | 构造拒绝 |
| AABB min>max | 构造拒绝 |
| AABB 零尺寸 | 允许作为查询几何，不自动认定为有体积障碍物 |
| 空 CompoundShape | 构造拒绝 |
| 不支持的碰撞组合 | CollisionResult.supported=false，signedDistance 留空；调用 isColliding 抛异常 |
| 不支持的 sweep 组合 | SweepResult.supported=false，reason 说明原因 |
| 优化候选未通过验证 | 回退原路径，绝不返回未验证 SUCCESS |

任何模块不得静默产生不确定几何结果。所有拒绝都有明确异常或 supported=false。
