# 数值规范

统一 double，核心算法不用 float。float 仅通过 Vector3f 用于渲染/外部边界转换。

## NumericTolerance（默认基线）

| 参数 | 值 |
|---|---|
| absoluteLengthTolerance | 1e-9 |
| relativeTolerance | 1e-12 |
| angularTolerance | 1e-10 rad |

长度比较：

```
eps_l = eps_abs + eps_rel * max(|a|, |b|, scale)
```

scale 是场景特征长度（如参与比较的几何体尺寸）。

面积、体积、行列式必须按量纲推导独立容差，不得复用长度容差：
- areaEpsilon(scale) = eps_l * max(1, scale)
- volumeEpsilon(scale) = eps_l * max(1,scale)²

## 禁止项

NaN 输入拒绝；Infinity 输入拒绝（所有向量/矩阵/四元数构造时检查）；零向量归一化用
tryNormalize 返回 null，强制 normalize 抛异常；极小分母检查；大坐标相减用局部坐标减少精度损失。

## 接触语义

默认 ContactPolicy.ALLOW_TOUCHING：只有穿透深度 > 容差才判定碰撞。
另一策略 TOUCHING_IS_COLLISION：接触即碰撞。
有符号间隙 g(A,B)：g>0 分离，g=0 接触，g<0 穿透。
