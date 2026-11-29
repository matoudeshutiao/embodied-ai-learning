# 2026-11-29 Day 39 原始记录

## 今天的目标

- 拆开 FK（正运动学）和 Jacobian（速度关系）。
- 用二维双连杆做两个小实验，不接 ROS2 / Gazebo。
- 先手算，再看代码结果。

## 手写笔记

![FK 与 Jacobian 手写笔记](assets/fk_jacobian_note.jpg)

## 文件

```text
project17_vla_learning/scripts/fk_jacobian/
├── two_link_common.py
├── fk_2link.py
├── jacobian_2link.py
└── README.md
```

## 实验一：FK

命令：

```bash
cd project17_vla_learning/scripts/fk_jacobian
python fk_2link.py
```

实际输出：

```text
q1=   0.0  q2=   0.0  ->  x=+0.6000  y=+0.0000
q1=  90.0  q2=   0.0  ->  x=+0.0000  y=+0.6000
q1=  90.0  q2=  90.0  ->  x=-0.3000  y=+0.3000
q1=  45.0  q2= -45.0  ->  x=+0.5121  y=+0.2121
```

图：

![FK 双连杆](assets/fk_2link.png)

## 实验二：Jacobian

命令：

```bash
cd project17_vla_learning/scripts/fk_jacobian
python jacobian_2link.py
```

解析 J 和数值 J 对比：

```text
q=(30°, 60°)
analytic J =
[[-0.45   -0.3   ]
 [ 0.2598  0.    ]]

numeric J =
[[-0.45   -0.3   ]
 [ 0.2598  0.    ]]

max |analytic - numeric| = 1.912887e-11
```

同一末端速度 `v=(0.1, 0)`：

```text
config              sigma_min  sigma_max   qdot1     qdot2    |qdot|   |v-Jqdot|
bent 90               0.1854    0.4854    +0.000    -0.333     0.333       0.000
near-straight 5       0.0117    0.6702    +3.810    -7.635     8.532       0.000
straight 0            0.0000    0.6708    +0.000    +0.000     0.000       0.100
```

图：

![Jacobian 双连杆](assets/jacobian_2link.png)

## 今天看到的三个现象

1. FK 是非线性的：q2 变，末端绕肘关节转，不是绕基座。
2. 近伸直时，最小奇异值变小，同样的末端速度需要大得多的关节速度。
3. 完全伸直时，x 方向根本走不了：qdot 解出来是 0，但残差 0.1 m/s。

## 还没想明白

- 近伸直时 qdot1 和 qdot2 为什么方向相反？
- 完全伸直时，如果要沿 x 方向走，应该先动哪个关节？
- 真机遇到这种位形，控制器会限幅还是直接报错？

## 用户原话

> 我今天真的没有很多精力学了，你先把答案填上我一会看看

> 写成脚本推到GitHub 今天的day，以及之前的那个大表格里面也要写
