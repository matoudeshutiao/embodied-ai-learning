# Day 2 笔记：静力学与动力学（二维双连杆完整推导）

> 参考版：按二维双连杆从头推到 M / C / G，建议对照手写笔记复习。
>
> 原始记录：[learning_journal/2026-12-01-day41/raw.md](../../learning_journal/2026-12-01-day41/raw.md)

## 0. 符号与约定

```text
q1, q2     关节角，q2 是相对角
qdot, qddot 关节速度、加速度
L1, L2     连杆长度
r1, r2     质心到各自关节的距离
m1, m2     质量
I1, I2     绕质心的转动惯量
g          重力加速度，取正；y 轴向上
```

## 1. 静力学回顾：τ = JᵀF

虚功：

```text
δx = J·δq
Fᵀ·δx = τᵀ·δq
→ τ = Jᵀ·F
```

例子 `q=(30°, 60°)`，末端挂 10 N：

```text
J = [ -0.45   -0.3  ]
    [  0.2598   0    ]

τ = Jᵀ·(0, -10) = (-2.598, 0) N·m
```

解释：肩到末端的水平距离 `0.2598 m`，所以 `10 × 0.2598 ≈ 2.6 N·m`；肘到末端的水平距离为 0，所以肘力矩为 0。

记号提醒：手写笔记里第一行矩阵实际写的是 `Jᵀ` 的排列，第二行乘的矩阵才是 `J`；数值结果是对的。

## 2. 位置（FK）

```text
x1 = r1·cos(q1)
y1 = r1·sin(q1)

x2 = L1·cos(q1) + r2·cos(q1+q2)
y2 = L1·sin(q1) + r2·sin(q1+q2)
```

## 3. 速度与动能

对时间求导：

```text
v1² = r1²·qdot1²

v2² = L1²·qdot1²
    + r2²·(qdot1+qdot2)²
    + 2·L1·r2·qdot1·(qdot1+qdot2)·cos(q2)
```

第二根连杆的角速度是 `qdot1 + qdot2`，不是 `qdot2`。

动能：

```text
T = ½·m1·v1² + ½·I1·qdot1²
  + ½·m2·v2² + ½·I2·(qdot1+qdot2)²
```

把 `v2²` 代进去，按 `qdot1²`、`qdot1·qdot2`、`qdot2²` 收集：

```text
T = ½·M11·qdot1² + M12·qdot1·qdot2 + ½·M22·qdot2²
```

其中：

```text
M11 = m1·r1² + I1 + m2·(L1² + r2² + 2·L1·r2·cos q2) + I2
M12 = M21 = m2·(r2² + L1·r2·cos q2) + I2
M22 = m2·r2² + I2
```

**M 是直接从 T 的二次型系数读出来的**，不需要先解欧拉–拉格朗日方程。这是最省力的一步。

## 4. 势能

```text
V = m1·g·y1 + m2·g·y2
  = m1·g·r1·sin(q1)
  + m2·g·(L1·sin(q1) + r2·sin(q1+q2))
```

## 5. 拉格朗日函数与欧拉–拉格朗日方程

```text
L = T − V

d/dt(∂L/∂qdot_i) − ∂L/∂q_i = τ_i
```

因为 `L = T − V`，可以写成：

```text
d/dt(∂T/∂qdot_i) − ∂T/∂q_i + ∂V/∂q_i = τ_i
```

最后一项就是 `G_i`。

## 6. 求 M（从 T 读）

```text
M = [ M11  M12 ]
    [ M21  M22 ]
```

检查：

```text
M 只依赖 q2，不依赖 q1
M 对称：M12 = M21
M 正定：T = ½·qdotᵀ·M·qdot > 0（qdot ≠ 0）
```

正定的一个直接验算（先忽略 I1、I2）：

```text
det(M) = m2·r2²·[m1·r1² + m2·L1²·sin²(q2)] > 0
```

## 7. 求 C（欧拉–拉格朗日展开）

令：

```text
h = m2·L1·r2·sin(q2)
```

注意：

```text
∂M11/∂q2 = -2h
∂M12/∂q2 = -h
∂M22/∂q2 = 0
```

先算：

```text
∂T/∂q1 = 0
∂T/∂q2 = -h·qdot1² - h·qdot1·qdot2
```

再算：

```text
d/dt(∂T/∂qdot1)
  = M11·qddot1 + M12·qddot2
    - 2h·qdot1·qdot2 - h·qdot2²

d/dt(∂T/∂qdot2)
  = M12·qddot1 + M22·qddot2
    - h·qdot1·qdot2
```

代入欧拉–拉格朗日：

```text
τ1 = M11·qddot1 + M12·qddot2
     - h·(2·qdot1·qdot2 + qdot2²) + G1

τ2 = M12·qddot1 + M22·qddot2
     + h·qdot1² + G2
```

所以：

```text
C·qdot = [ -h·(2·qdot1·qdot2 + qdot2²) ]
         [          h·qdot1²           ]
```

一个可用的 C 矩阵：

```text
C = [ -h·qdot2      -h·(qdot1+qdot2) ]
    [  h·qdot1              0        ]
```

注意：C 矩阵不唯一，只有 `C·qdot` 是唯一的。也可以用 Christoffel 符号系统构造：

```text
c_ijk = ½(∂M_ij/∂q_k + ∂M_ik/∂q_j − ∂M_jk/∂q_i)
C_ij = Σ_k c_ijk·qdot_k
```

## 8. 求 G

```text
G1 = ∂V/∂q1
   = g·[(m1·r1 + m2·L1)·cos(q1) + m2·r2·cos(q1+q2)]

G2 = ∂V/∂q2
   = g·m2·r2·cos(q1+q2)
```

## 9. 自检（做完必须过一遍）

```text
1. 静止时 qdot = 0
   → C·qdot 整项为零，只剩 M·qddot + G = τ

2. 无重力 g = 0
   → G = 0

3. 单连杆退化：m2 = 0、L2 = 0、I2 = 0
   → M11 = m1·r1² + I1
   → G1 = m1·g·r1·cos(q1)
   → τ1 = M11·qddot1 + G1

4. G 用雅可比验证：
   G = -Σ J_iᵀ·F_gravity,i
   其中 F_gravity,i = (0, -m_i·g)，负号来自"重力已移到方程左边"
   等价写法：G = Σ J_iᵀ·(0, +m_i·g)

5. 量纲：
   M 是 kg·m²，C·qdot 和 G 是 N·m
```

## 10. 最终方程

```text
M(q)·qddot + C(q,qdot)·qdot + G(q) = τ + Jᵀ·F_ext
```

- `M(q)`：当前姿态下"推起来多难"
- `C(q,qdot)·qdot`：速度耦合，静止时为零
- `G(q)`：重力负载，无重力时为零
- `Jᵀ·F_ext`：末端外力映射到关节

## 11. 和前面知识的连接

```text
Day 39 FK/J：q → x，qdot → v
Day 40 IK：x → q
Day 41 静力学：F → τ = JᵀF
Day 41 动力学：
  G(q) 来自 FK 的高度（势能），也等于各连杆重力的 Jᵀ 映射
  M(q) 来自各连杆平动/转动雅可比的平方和
  C(q,qdot) 来自 M(q) 随姿态变化
```

## 12. 现实应用

```text
1. 重力补偿：τ_g = G(q)，真机松手不下坠、示教拖动轻松
2. 负载估计：末端加负载，G 和 M 都会变
3. 碰撞检测：τ_ext = τ_实测 − (M·qddot + C·qdot + G)，超阈值即停
4. 力矩限幅：伸太远拿重物，肩关节可能先超限
5. 计算力矩控制：τ = M(q)(qddot_d + Kp·e + Kd·edot) + C·qdot + G
6. 阻抗/柔顺控制：装配插孔、擦桌子、人拖着走
7. Sim-to-Real：仿真力矩控制要和真机的 M/C/G 对上
```

## 13. 和 Panda 7 自由度的关系

```text
二维双连杆是手推的“最小可运行例子”
真机不会手推 7 自由度，直接用 Pinocchio / RBDL 算 M、C、G
手推的目的：知道库里返回的三个矩阵各是什么、量纲对不对、什么时候该为零
```
