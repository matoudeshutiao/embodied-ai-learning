# 2026-11-30 Day 40 原始记录

## 今天的目标

- 按 3–4 天计划做 Day 1：IK + 空间变换链。
- 解析 IK：多解、可达性、两组关节角。
- 数值 IK：不同种子、迭代过程、不可达目标。
- 4×4 齐次变换链：相机点变到 base。

## 手写笔记

![IK 手写笔记](https://cdn.jsdelivr.net/gh/matoudeshutiao/embodied-ai-learning@92feb04/learning_journal/2026-11-30-day40/assets/note2_web.jpg)

原图：`assets/note2.jpg`（5.7 MB，未压缩）。

## 文件

```text
project17_vla_learning/scripts/ik_transforms/
├── two_link_ik.py      # 实验 1-3：解析 IK、数值 IK、不可达
├── transform_chain.py  # 实验 4：4x4 变换链
└── README.md
```

## 实验一：解析 IK

命令：

```bash
python E:/Desktop/abandon/project17_vla_learning/scripts/ik_transforms/two_link_ik.py
```

实际输出：

```text
Experiment 1: analytic IK
  pt  p (x,y)                r^2   cos(q2)  reachable
  A   (+0.400, +0.200)    0.2000   +0.1111       True
       q1=  -15.25 deg  q2=  +83.62 deg  |FK(q)-p|=6.21e-17 m
       q1=  +68.38 deg  q2=  -83.62 deg  |FK(q)-p|=2.48e-16 m
  B   (+0.550, +0.000)    0.3025   +0.6806       True
       q1=  -23.56 deg  q2=  +47.11 deg  |FK(q)-p|=0.00e+00 m
       q1=  +23.56 deg  q2=  -47.11 deg  |FK(q)-p|=0.00e+00 m
  C   (+0.700, +0.000)    0.4900   +1.7222      False
```

结论：

```text
A、B 各两组解，两组 FK 都精确回到目标点
C 的 cos(q2) = 1.7222 > 1，无实数解
多解来自三角形的两种翻面，不是算法问题
```

![解析 IK 多解](https://cdn.jsdelivr.net/gh/matoudeshutiao/embodied-ai-learning@92feb04/learning_journal/2026-11-30-day40/assets/ik_workspace.png)

## 实验二：数值 IK 多种子

目标固定 A = (0.4, 0.2)，四种初始种子：

```text
seed (deg)        q1 (deg)  q2 (deg)  iters  resid (mm)  matches
(10, 10)            -15.25    +83.62     10       0.000       #1
(90, 10)            -15.25    +83.62     17       0.000       #1
(-90, -10)          +68.38    -83.62     27       0.000       #2
(170, -20)          +68.38    -83.62     28       0.000       #2
```

关键现象：

```text
seed (90, 10) 离解 #2 的 q1 更近，却收敛到解 #1
说明决定终点的是迭代路径，不是直线距离
```

![数值 IK 末端路径](https://cdn.jsdelivr.net/gh/matoudeshutiao/embodied-ai-learning@92feb04/learning_journal/2026-11-30-day40/assets/ik_numeric.png)

关节空间的同一组数据（横纵坐标就是 q1/q2）：

![数值 IK 关节空间](https://cdn.jsdelivr.net/gh/matoudeshutiao/embodied-ai-learning@92feb04/learning_journal/2026-11-30-day40/assets/ik_numeric_joint.png)

### 迭代 trace：seed (10, 10)

命令：

```bash
python E:/Desktop/abandon/project17_vla_learning/scripts/ik_transforms/two_link_ik.py --trace 10
```

实际输出：

```text
Trace: seed (10, 10), first 10 iterations
  iter        q1        q2       dq1       dq2     end_x     end_y       e_x       e_y       |e|
             deg       deg       deg       deg         m         m        mm        mm        mm
     0     10.00     10.00        --        --    0.5774    0.1547   -177.35    +45.30    183.04
     1      6.06     20.76     -3.94    +10.76    0.5661    0.1670   -166.06    +33.01    169.31
     2      1.80     31.40     -4.25    +10.64    0.5509    0.1737   -150.87    +26.28    153.15
     3     -2.37     42.07     -4.18    +10.67    0.5306    0.1792   -130.57    +20.79    132.21
     4     -6.35     52.82     -3.98    +10.75    0.5048    0.1843   -104.79    +15.69    105.96
     5    -10.04     63.67     -3.68    +10.85    0.4733    0.1893    -73.30    +10.71     74.08
     6    -13.29     74.65     -3.26    +10.99    0.4357    0.1943    -35.75     +5.68     36.20
     7    -15.31     83.47     -2.01     +8.81    0.4010    0.1993     -0.96     +0.72      1.20
     8    -15.24     83.61     +0.06     +0.15    0.4000    0.2000     -0.02     -0.00      0.02
     9    -15.25     83.62     -0.00     +0.01    0.4000    0.2000     -0.00     -0.00      0.00
    10    -15.25     83.62     -0.00     +0.00    0.4000    0.2000     -0.00     -0.00      0.00
  target = (0.400, 0.200) m
```

看到的三个现象：

```text
1. 前 6 步 (dq1, dq2) 的向量长度都是 11.46 deg = 0.2 rad
   正好顶到代码里的 max_step，说明步长上限在起作用
2. 第 6 -> 7 步不再顶上限，误差从 36.20 mm 直接掉到 1.20 mm
3. 第 7 -> 8 步有一次反向小修正，把 0.96 mm 的过冲拉回来
```

## 实验三：不可达目标

实际输出：

```text
iters=500  residual=0.1011 m
final end=(+0.600, +0.000)  |end|=0.5997 m  (max reach 0.6)
```

结论：

```text
数值 IK 不会报“不可达”
它一路压到手臂伸直的边界，残差卡在 0.1 m
必须靠残差阈值 + 最大迭代次数才能判失败
```

## 实验四：4×4 变换链

说明：这个实验里的两个变换矩阵是教学用合成数据，不是 Day 33 的手眼标定结果。

实际输出（节选）：

```text
p_base (compose then apply) = [0.395 0.15  0.375]
p_base (apply link by link) = [0.395 0.15  0.375]
max |difference| = 0.00e+00 m

camera origin in base = [ 0.385 -0.15   0.395]
distance camera -> point, in camera frame = 0.3008 m
distance camera -> point, in base frame   = 0.3008 m

wrong order (T_link8_cam @ T_base_link8) ->
  p = [-0.2   -0.105  0.565]
  difference from correct answer = 0.6746 m
```

两个验算：

```text
距离不变量：换坐标系距离不变（0.3008 m）
顺序：T_base_link8 @ T_link8_cam 和反着乘，差 0.6746 m
```

![变换链](https://cdn.jsdelivr.net/gh/matoudeshutiao/embodied-ai-learning@92feb04/learning_journal/2026-11-30-day40/assets/ik_transform_chain.png)

## 三个验收问题

```text
1. 为什么 IK 有多解？
   两条定长连杆组成三角形，末端距离定了形状就定了，
   但三角形能翻面，所以肘上/肘下各一组。

2. 为什么换种子会得到不同关节角？
   数值迭代沿误差方向一步步走，起点决定落进哪个收敛域。
   (90, 10) 离解 #2 更近却到解 #1，说明不是“就近选择”。

3. 不可达目标应该在哪一阶段报错？
   求解阶段先判：解析解直接无解；数值解靠残差/超时。
   规划阶段兜底拒绝；不能拖到执行阶段。
   Day 27 还说明：IK 成功（error_code=1）也不等于解合法，
   还要查关节限位、碰撞、姿态约束。
```

## 今天修正的两张图 + 一处表述

```text
1. 数值 IK 旧图横纵坐标是末端 x/y（米），
   但 seed 是关节角（度），容易看错；
   补了横纵坐标就是 q1/q2 的关节空间图。

2. workspace 图 y 轴下限 -0.5 把半径 0.6 的圆裁掉一截，
   改成 -0.7，圆完整显示。

3. 之前说“腕部伺服每一步都用当前关节角当 seed”，
   说得太绝对。Day 27 日志里有 “sampled goal states”，
   说明目标 IK 解可能由 goal sampler 采样，不一定由当前角决定。
   准确说法：迭代内部每步用上一步；跨调用能否链式 seed 要看具体调用方式。
```

## 用户原话

> 这个怎么推的cos(q2) = (r² − L1² − L2²) / (2·L1·L2)

> 实验二没看懂，seed（a，b）是什么意思

> 那你图画错了啊，你自己看那个横纵坐标

> 还是觉得抽象，我可以在脚本里加个 --trace，把 seed (10,10) 前 5 次迭代的 q 和末端坐标一行行打出来，你能看到数字是怎么一步步爬过去的。要加吗？

> 所以每一步都用上一步的末尾作为新的种子吗，这样不会有太奇异的轨迹？

## 还没想明白 / 下一步

```text
1. 数值 IK 还没加关节限位，Day 27 的 joint4 压限位没在小模型复现。
2. 奇异判据（σ_min 阈值、DLS 阻尼对比）还没做实验。
3. 分支连续性检查没做：故意把 seed 放到另一个收敛域，看怎么拒绝或跳解。
```

## 提交

```text
待提交：脚本、图片、Day 40 日志、notes/03、两个 README 更新
```
