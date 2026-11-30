# Day 1 笔记：IK 与空间变换链

> 参考版：根据今天的脚本实际输出整理，建议按自己的话改写后再当笔记。
>
> 实验脚本：[scripts/ik_transforms/](../scripts/ik_transforms/)
>
> 原始记录：[learning_journal/2026-11-30-day40/raw.md](../../learning_journal/2026-11-30-day40/raw.md)

## 1. 解析 IK：多解从哪来

二维双连杆，`L1 = L2 = 0.3 m`。

```text
r² = x² + y²
cos(q2) = (r² − L1² − L2²) / (2·L1·L2)
q2 = ± arccos(cos q2)
q1 = atan2(y, x) − atan2(L2·sin q2, L1 + L2·cos q2)
```

`cos q2` 的推导：把 FK 的 x、y 平方相加，`q1` 被余弦差角公式消掉，只剩 `q2`。

几何解释：已知三角形三边求夹角，余弦定理反过来用。`q2` 是关节角，三角形内角是 `π − q2`。

两种解就是三角形翻面：肘朝上 / 肘朝下。

可达条件：

```text
|cos q2| ≤ 1
等价于 |L1 − L2| ≤ r ≤ L1 + L2
这里 L1 = L2，所以 0 ≤ r ≤ 0.6
```

## 2. 数值 IK：迭代在干什么

```text
q ← seed
repeat:
    e = x_target − FK(q)
    Δq = J⁺ · e                 # 或阻尼最小二乘
    q ← q + Δq
until ‖e‖ < 容差 或 达到最大迭代
```

今天实际跑出来的规律：

```text
1. seed 决定落进哪个收敛域，不是“离谁近就选谁”
   seed (90, 10) 离解 #2 更近，但收敛到解 #1
2. 前 6 步关节增量被 max_step = 0.2 rad 按住
   每步增量向量长度都是 11.46°
3. 靠近解后，一步就能把误差从 36 mm 拉到 1.2 mm
4. 第 7 步过冲 0.96 mm，第 8 步反向修正
```

种子和收敛解的关系：

```text
同一次求解内部：每步用上一步（q_{k+1} = q_k + Δq）
不同次求解之间：上一次的解可以当下一次的 seed，
                 但求解器可能换分支，需要做连续性检查
```

## 3. 不可达目标

```text
解析解：cos q2 > 1 → 直接无解
数值解：不会报错，会压到边界后残差卡住
        今天 C=(0.7,0) 停在 (0.6,0)，残差 0.1011 m
```

失败判断链路：

```text
IK 有解？ → 解合法（关节限位）？ → 无碰撞？ → 规划可达？
```

Day 27 的教训：`/compute_ik` 返回 `error_code.val = 1` 是 SUCCESS，解存在但 `panda_joint4` 压在软下限。**IK 成功 ≠ 解可用。**

## 4. 4×4 齐次变换链

```text
T = [ R  t ]
    [ 0  1 ]

p_base = T_base_link8 · T_link8_cam · p_cam
```

记忆规则：

```text
1. 矩阵乘法从右往左作用：先变到 link8，再变到 base
2. R 的每一列 = 子坐标系的某根轴在父坐标系里的方向
3. t 的每一行 = 子坐标系原点在父坐标系里的位置
4. 同一个点换坐标系表示，距离不变（sanity check）
```

今天用合成数据验证：

```text
组合乘法 vs 逐级变换：差 0.00e+00 m
相机到点的距离：0.3008 m（两种坐标系一致）
顺序写反：差 0.6746 m
```

注意：实验里的矩阵是教学用合成数据，不是 Day 33 手眼标定结果。真实链路只是把 `T_base_link8` 换成当时 TF/FK 的值，`T_link8_cam` 换成标定结果。

## 5. 和已有项目对上

| 现象 | 对应概念 | 证据 |
|---|---|---|
| Day 25 姿势诡异 | 7 自由度冗余、多解/零空间 | [Day 25 raw](../../learning_journal/2026-11-15-day25/raw.md) |
| Day 27 joint4 压限位 | IK 成功但解不合法 | [Day 27 raw](../../learning_journal/2026-11-17-day27/raw.md) |
| Day 27 位置到、姿态不到 | 6 维误差只满足 3 维 | [Day 27 raw](../../learning_journal/2026-11-17-day27/raw.md) |
| Day 34 IK 分支变化、点云被切 | 不同收敛域 = 不同手腕姿态 | [Day 34 raw](../../learning_journal/2026-11-24-day34/raw.md) |
| Day 30 笛卡尔弧线 | 笛卡尔路径 vs 关节空间插值 | [Day 30 raw](../../learning_journal/2026-11-20-day30/raw.md) |

## 6. 还没验证的边界

```text
1. 数值 IK 还没有关节限位，Day 27 的限位现象未在小模型复现
2. σ_min 阈值、DLS 阻尼对比还没做实验
3. 分支连续性检查还没做
4. MoveIt 的 seed 行为：Day 27 日志有 sampled goal states，
   说明目标 IK 不一定由当前关节角直接 seed，
   不能简单说“MoveIt 总是用当前角当种子”
```
