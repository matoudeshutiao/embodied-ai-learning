# FK 与 Jacobian 双连杆实验

两个不依赖 ROS2 / Gazebo 的小实验，用来亲手拆开 FK 和 J。

## 文件

```text
two_link_common.py   # FK、解析 Jacobian、数值 Jacobian
fk_2link.py          # 实验一：关节角 → 末端位置
jacobian_2link.py    # 实验二：有限差分验证 J + 奇异位形对比
```

## 运行

```bash
cd project17_vla_learning/scripts/fk_jacobian
python fk_2link.py
python jacobian_2link.py
```

图片输出到：

```text
project17_vla_learning/assets/fk_2link.png
project17_vla_learning/assets/jacobian_2link.png
```

## 实验一：FK

输入 `q1, q2`，输出末端 `x, y`。

核心公式：

```text
x = L1·cos(q1) + L2·cos(q1+q2)
y = L1·sin(q1) + L2·sin(q1+q2)
```

先手算这四组，再跑脚本：

```text
(0°,   0°)   -> (0.6000, 0.0000)
(90°,  0°)   -> (0.0000, 0.6000)
(90°,  90°)  -> (-0.3000, 0.3000)
(45°, -45°)  -> (0.5121, 0.2121)
```

问题：

```text
1. q2 变化时，末端为什么绕肘关节转？
2. q2=0 时，手臂是什么形状？
3. 为什么 FK 是非线性的？
```

## 实验二：Jacobian

解析 J：

```text
J =
[ -L1·sin(q1) - L2·sin(q1+q2),  -L2·sin(q1+q2) ]
[  L1·cos(q1) + L2·cos(q1+q2),   L2·cos(q1+q2) ]
```

关系：

```text
v = J · qdot
```

有限差分验证结果：

```text
q=(30°, 60°)
max |analytic J - numeric J| ≈ 1.9e-11
```

同一末端速度 `v=(0.1, 0)`：

| 姿态 | 最小奇异值 | qdot1 | qdot2 | qdot 模长 | 残差 |
|---|---:|---:|---:|---:|---:|
| 弯 90° | 0.1854 | 0.000 | -0.333 | 0.333 | 0.000 |
| 近伸直 5° | 0.0117 | 3.810 | -7.635 | 8.532 | 0.000 |
| 完全伸直 0° | 0.0000 | 0.000 | 0.000 | 0.000 | 0.100 |

结论：

```text
弯曲姿态：关节速度正常
近伸直：同样末端速度，关节速度大很多
完全伸直：x 方向根本走不了，残差 0.1 m/s
```

问题：

```text
1. 为什么 q2=0 时 J 退化？
2. 为什么近伸直时 qdot 变大？
3. 为什么完全伸直时 qdot=0 但残差不是 0？
```
