# 坐标系

右手坐标系：

```
       +Y
        ↑
        │
        └──────── +X
       /
      /
    +Z
```

| 轴 | 方向 |
|---|---|
| +X | 东 |
| -X | 西 |
| +Y | 上 |
| -Y | 下 |
| +Z | 南 |
| -Z | 北 |

满足 X × Y = Z。世界位置用 double。Minecraft 坐标可直接映射（+Y 上、+Z 南一致）。

## 角度（弧度）

- yaw=0 观察方向 +Z；yaw 增大朝 -X 转。
- pitch=0 水平；pitch>0 向下；pitch<0 向上。
- pitch 限制 [-π/2, π/2]，yaw 规范到 [-π, π)。

方向向量：

```
x = -sin(yaw) cos(pitch)
y = -sin(pitch)
z =  cos(yaw) cos(pitch)
```

实现见 `math/Angles.java`。`Angles.yawPitch()` 是逆变换。

## 矩阵

行主序存储，列向量参与变换，使用 `M * v`。平移在最后一列。复合 `M1*M2` 表示先 M2 后 M1。
Matrix4.transformPoint 做透视除法，transformDirection 取 w=0。

## 四元数

Hamilton 四元数，分量顺序 (w,x,y,z)，主动旋转 v'=q v q⁻¹。零四元数在构造时拒绝。
支持 normalize/inverse/multiply/rotate/axis-angle/slerp/与 Matrix3 互转。

## 负坐标

网格与空间索引必须用 Math.floor 求 cell，不能用整数除法截断（C 风格向零取整会把 -0.5 归到 0）。
UniformGridSpatialIndex 的 floorDiv 用 Math.floor，负坐标测试在 SpatialIndexTest 覆盖。
