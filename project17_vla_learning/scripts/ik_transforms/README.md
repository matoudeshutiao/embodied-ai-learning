# IK 与空间变换链实验

两个不依赖 ROS2 / Gazebo 的小实验，接在 Day 39 的 FK / Jacobian 之后。

## 文件

```text
two_link_ik.py      # 解析 IK、数值 IK 多种子、不可达目标
transform_chain.py  # 4x4 齐次变换链：相机点 -> base
```

运行：

```bash
python E:/Desktop/abandon/project17_vla_learning/scripts/ik_transforms/two_link_ik.py
```

```bash
python E:/Desktop/abandon/project17_vla_learning/scripts/ik_transforms/transform_chain.py
```

打印前 10 次迭代的 q、Δq、末端位置和误差：

```bash
python E:/Desktop/abandon/project17_vla_learning/scripts/ik_transforms/two_link_ik.py --trace 10
```

`--trace` 不带数字时默认打印 5 次迭代。

图片输出到：

```text
project17_vla_learning/assets/ik_workspace.png
project17_vla_learning/assets/ik_numeric.png
project17_vla_learning/assets/ik_numeric_joint.png
project17_vla_learning/assets/ik_transform_chain.png
```

## 实验一：解析 IK

公式：

```text
cos(q2) = (r² − L1² − L2²) / (2·L1·L2)
q2 = ± arccos(cos q2)
q1 = atan2(y, x) − atan2(L2·sin q2, L1 + L2·cos q2)
```

结果：

| 目标点 | r² | cos q2 | 可达 | 两组解 |
|---|---:|---:|---|---|
| A (0.4, 0.2) | 0.2000 | 0.1111 | 是 | (−15.25°, +83.62°) / (+68.38°, −83.62°) |
| B (0.55, 0) | 0.3025 | 0.6806 | 是 | (−23.56°, +47.11°) / (+23.56°, −47.11°) |
| C (0.7, 0) | 0.4900 | 1.7222 | 否 | 无实数解 |

两组解的 FK 残差都在 `1e-16 m` 量级。

## 实验二：数值 IK 多种子

目标 A = (0.4, 0.2)：

```text
seed (deg)        q1 (deg)  q2 (deg)  iters  resid (mm)  matches
(10, 10)            -15.25    +83.62     10       0.000       #1
(90, 10)            -15.25    +83.62     17       0.000       #1
(-90, -10)          +68.38    -83.62     27       0.000       #2
(170, -20)          +68.38    -83.62     28       0.000       #2
```

关键观察：

```text
seed (90, 10) 离解 #2 的 q1 更近，却收敛到解 #1
决定终点的是迭代路径，不是直线距离
```

## 实验三：不可达目标

```text
目标 C = (0.7, 0)
迭代 500 次，残差 0.1011 m
末端停在 (0.600, 0.000)，即最大可达半径
```

数值 IK 不会主动报“不可达”，必须靠残差阈值和最大迭代次数判失败。

## 实验四：4×4 变换链

注意：两个变换矩阵是教学用合成数据，不是 Day 33 手眼标定的真实结果。

```text
组合后一次变换：p_base = (0.395, 0.150, 0.375)
逐级变换：      p_base = (0.395, 0.150, 0.375)
最大差 0.00e+00 m

相机到点距离：相机系 0.3008 m，base 系 0.3008 m（距离不变量）

顺序写反：p = (-0.200, -0.105, 0.565)，差 0.6746 m
```

## 问题

```text
1. 为什么 IK 有多解？
2. 为什么换种子会得到不同关节角？
3. 不可达目标应该在 IK、规划还是执行阶段报错？
4. 为什么矩阵乘法的顺序不能反？
5. 迭代路径经过奇异位形，为什么不一定危险？
```
