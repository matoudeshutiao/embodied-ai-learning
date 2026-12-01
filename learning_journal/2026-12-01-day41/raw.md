# 2026-12-01 Day 41 原始记录

## 今天的目标

- Day 2：静力学 + 动力学基础。
- 静力学：`τ = JᵀF`，用昨天的 J 做数值例子，理解"力 × 水平力臂"。
- 动力学：`M(q)q̈ + C(q,q̇)q̇ + G(q) = τ + JᵀF_ext` 的结构，各项物理意义。
- 拉格朗日完整推导：从 T、V 到 M、C、G，完整步骤整理到 notes/04。

## 手写笔记

静力学：

![静力学手写笔记](https://cdn.jsdelivr.net/gh/matoudeshutiao/embodied-ai-learning@59b1cb2/learning_journal/2026-12-01-day41/assets/note3_web.jpg)

动力学：

![动力学手写笔记](https://cdn.jsdelivr.net/gh/matoudeshutiao/embodied-ai-learning@59b1cb2/learning_journal/2026-12-01-day41/assets/note4_web.jpg)

原图：`assets/note3.jpg`（4.7 MB）、`assets/note4.jpg`（3.4 MB）。

## 静力学：τ = JᵀF

虚功原理：

```text
δx = J·δq
Fᵀ·δx = τᵀ·δq
→ τ = Jᵀ·F
```

一句话：把末端的力，翻译成每个关节需要出的力矩。

数值例子（q1=30°, q2=60°，末端挂 10 N）：

```text
J = [ -0.45   -0.3  ]
    [  0.2598   0    ]

F = (0, -10) N

τ = Jᵀ·F = (-2.598, 0) N·m
```

解释：

```text
肩：到末端的水平距离 0.2598 m → 10 × 0.2598 ≈ 2.6 N·m
肘：到末端的水平距离 0     → 重力作用线穿过肘关节，力矩为 0
```

现实应用（笔记里列的四条）：

```text
① 重力补偿：真机松手不下坠
② 负载估计：抓多重的东西，力矩变大
③ 碰撞检测：外力矩超阈值即停
④ 力矩限幅：伸太远拿重物，肩关节可能超限
```

复核记号（我补充）：

```text
手写笔记里第一行矩阵实际是 Jᵀ 的排列，
第二行乘的矩阵才是 J；
τ 的两个数值 -2.598、0 是对的，只是 J / Jᵀ 标签写反了。
```

## 动力学：M、C、G 的结构

笔记里的方程：

```text
M(q)·q̈ + C(q,q̇)·q̇ + G(q) = τ + Jᵀ·F_ext
```

每项的意思：

| 项 | 物理意义 | 什么时候为零 |
|---|---|---|
| `M(q)·q̈` | 当前姿态"推起来多难" | 加速度为零时这一项为零，但 M 本身不为零 |
| `C(q,q̇)·q̇` | 科氏/离心项，速度耦合 | 静止时 q̇=0，整项为零 |
| `G(q)` | 当前姿态下重力带来的关节负载 | 无重力时为零；某些平衡位形下某些关节为零 |
| `Jᵀ·F_ext` | 末端被拉/被推带来的额外力矩 | 没有外力时为零 |

和昨天知识的连接：

```text
G(q)：两条路，结果必须一致
  A. 势能 V(q) = m·g·y(q)，G = ∂V/∂q
  B. 每根连杆的重力 F_i = (0, -m_i·g)，G = Σ J_iᵀ·F_i

M(q)：每根连杆的雅可比拼出来
  M(q) = Σ [ m_i·Jv_iᵀ·Jv_i + Jω_iᵀ·I_i·Jω_i ]
```

## 拉格朗日完整推导

> 纸上推二维双连杆的拉格朗日方程，亲手得到 M、C、G 告诉我应该往哪个方向思考

推导路线：先写位置，再求速度，写 T、V，最后套欧拉–拉格朗日。

### 1. 位置

```text
x1 = r1·cos(q1)
y1 = r1·sin(q1)

x2 = L1·cos(q1) + r2·cos(q1+q2)
y2 = L1·sin(q1) + r2·sin(q1+q2)
```

### 2. 速度

```text
v1² = r1²·qdot1²

v2² = L1²·qdot1²
    + r2²·(qdot1+qdot2)²
    + 2·L1·r2·qdot1·(qdot1+qdot2)·cos(q2)
```

### 3. 动能 T 与 M

```text
T = ½·m1·v1² + ½·I1·qdot1²
  + ½·m2·v2² + ½·I2·(qdot1+qdot2)²
```

整理成 `T = ½·qdotᵀ·M·qdot`，直接读系数：

```text
M11 = m1·r1² + I1 + m2·(L1² + r2² + 2·L1·r2·cos q2) + I2
M12 = M21 = m2·(r2² + L1·r2·cos q2) + I2
M22 = m2·r2² + I2
```

M 直接从 T 的二次型读出来，不需要先解欧拉–拉格朗日。

### 4. 势能 V 与 G

```text
V = m1·g·r1·sin(q1)
  + m2·g·(L1·sin(q1) + r2·sin(q1+q2))

G1 = ∂V/∂q1
   = g·[(m1·r1 + m2·L1)·cos(q1) + m2·r2·cos(q1+q2)]

G2 = ∂V/∂q2
   = g·m2·r2·cos(q1+q2)
```

### 5. 欧拉–拉格朗日与 C

```text
L = T − V
d/dt(∂L/∂qdot_i) − ∂L/∂q_i = τ_i
```

令 `h = m2·L1·r2·sin(q2)`，则：

```text
∂M11/∂q2 = -2h
∂M12/∂q2 = -h

∂T/∂q1 = 0
∂T/∂q2 = -h·qdot1² - h·qdot1·qdot2

d/dt(∂T/∂qdot1)
  = M11·qddot1 + M12·qddot2 - 2h·qdot1·qdot2 - h·qdot2²

d/dt(∂T/∂qdot2)
  = M12·qddot1 + M22·qddot2 - h·qdot1·qdot2
```

代入后：

```text
τ1 = M11·qddot1 + M12·qddot2
     - h·(2·qdot1·qdot2 + qdot2²) + G1

τ2 = M12·qddot1 + M22·qddot2
     + h·qdot1² + G2
```

所以：

```text
C·qdot = [ -h·(2·qdot1·qdot2 + qdot2²) ]
         [           h·qdot1²          ]
```

一个可用的 C 矩阵：

```text
C = [ -h·qdot2      -h·(qdot1+qdot2) ]
    [  h·qdot1              0        ]
```

### 6. 自检

```text
m2 = 0 退化成单连杆：
  M11 = m1·r1² + I1
  G1  = m1·g·r1·cos(q1)

qdot = 0 时 C·qdot = 0

G 用雅可比核对：
  G = -Σ J_iᵀ·(0, -m_i·g)
```

完整展开步骤：[notes/04_statics_dynamics.md](../../project17_vla_learning/notes/04_statics_dynamics.md)。

## 还没做（可选补做）

```text
1. 手算任务 (45°, -45°) 的 τ，未提交
2. PyBullet calculateInverseDynamics 对比
3. 打印 M(q)，检查对称正定
```

## 用户原话

> 纸上推二维双连杆的拉格朗日方程，亲手得到 M、C、G 告诉我应该往哪个方向思考

> 把这两张放到今天日志：“E:\Desktop\abandon\personal journal\note3.jpg” “E:\Desktop\abandon\personal journal\note4.jpg” 记得更新大表格

> 拉格朗日我不推了，没时间了，你把完整过程贴上去，不需要写“拉格朗日待完成”

## 提交

```text
59b1cb2 assets: add day 41 statics and dynamics notes
```
