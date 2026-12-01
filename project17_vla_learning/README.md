# 项目 17：VLA / Video Action Model 入门

> 状态：2026-11-25 开始
> 当前阶段：video action model 入门
> 时间预算：每天 30–60 分钟，到 2026 年 12 月底
> 设备：RTX 4060 Laptop 8GB

## 这个项目要做什么

不是从零训练 VLA，也不是复现 LingBot-VA / mimic-video 的完整模型。

目标是先用小算力走通概念链路：

```text
视频 backbone
→ 未来帧 / latent 表示
→ IDM / action decoder
→ 动作
→ 执行后用真实观测回灌
```

最终交付：

```text
1. 一页 pipeline 图，能讲清 LingBot-VA 和 mimic-video
2. 一个 GPU 可跑的 toy IDM：相邻帧预测动作
3. 一个 frozen encoder + action decoder 小实验
4. 一页差距分析：toy 和真模型差在数据、算力、闭环
5. 5 分钟讲解 + README
```

## 目录

```text
project17_vla_learning/
├── README.md
├── PLAN.md             # 近一个月计划
├── PLAN_3_4_DAYS.md    # 3–4 天机器人学补强计划
├── notes/              # 每周笔记、问题、pipeline 图
├── references/     # 论文和官方仓库入口
├── scripts/        # 不依赖 ROS2 的小实验
│   └── fk_jacobian/
├── toy_idm/        # CPU/GPU 小实验
└── assets/         # 截图、图、视频封面
```

## 近一个月计划

详细版见 [PLAN.md](PLAN.md)。

| 周 | 日期 | 时间 | 交付 |
|---|---|---:|---|
| 第 1 周 | 11.25–12.01 | 3–4 h | `notes/01_pipeline.md` |
| 第 2 周 | 12.02–12.08 | 3–5 h | `notes/02_basics.md` |
| 第 3 周 | 12.09–12.15 | 3–4 h | `notes/03_code_reading.md` |
| 第 4 周 | 12.16–12.22 | 4–6 h | `toy_idm/` 代码与结果 |
| 第 5 周 | 12.23–12.31 | 2–4 h | README、5 分钟讲解、差距分析 |

## 3–4 天机器人学补强计划

前提：Day 39 已完成 FK 和 Jacobian，不再重学，只做 10 分钟回顾。

对着陈立鹏老师课题组的要求，优先补：

```text
P0 IK + 空间变换链
P1 静力学 + 动力学：tau = JᵀF、M/C/G、拉格朗日、牛顿–欧拉
P2 轨迹生成 + 时间参数化 + 运动规划：配置空间 / A* / RRT
P3 闭链、标定、动力学辨识：只做阅读
P4 RL / Sim-to-Real / C++ / Docker：只列问题
```

详细日计划和实验安排见 [PLAN_3_4_DAYS.md](PLAN_3_4_DAYS.md)。

进度：

```text
Day 1  IK + 空间变换链：2026-11-30 已完成
Day 2  静力学 + 动力学：2026-12-01 已完成理论推导（含拉格朗日 M/C/G，PyBullet 对比可选）
Day 3-4：待做
```

## 两个核心参考

- [LingBot-VA](references/01_lingbot_va.md)
- [mimic-video](references/02_mimic_video.md)

## Day 39：FK 与 Jacobian 双连杆实验

脚本：

```text
project17_vla_learning/scripts/fk_jacobian/
```

运行：

```bash
cd project17_vla_learning/scripts/fk_jacobian
python fk_2link.py
python jacobian_2link.py
```

实验结果：

```text
解析 J 和数值 J 最大误差约 1.9e-11
近伸直 5°：同样末端速度需要 |qdot| ≈ 8.53
完全伸直 0°：x 方向不可达，残差 0.1 m/s
```

图：

![FK 双连杆](https://cdn.jsdelivr.net/gh/matoudeshutiao/embodied-ai-learning@main/project17_vla_learning/assets/fk_2link.png)

![Jacobian 双连杆](https://cdn.jsdelivr.net/gh/matoudeshutiao/embodied-ai-learning@main/project17_vla_learning/assets/jacobian_2link.png)

手写笔记：

![FK 与 Jacobian 手写笔记](https://cdn.jsdelivr.net/gh/matoudeshutiao/embodied-ai-learning@main/learning_journal/2026-11-29-day39/assets/fk_jacobian_note.jpg)

更多问题见 [脚本 README](scripts/fk_jacobian/README.md)。

## Day 40：IK 与空间变换链实验

脚本：

```text
project17_vla_learning/scripts/ik_transforms/
├── two_link_ik.py
├── transform_chain.py
└── README.md
```

运行：

```bash
python E:/Desktop/abandon/project17_vla_learning/scripts/ik_transforms/two_link_ik.py
```

```bash
python E:/Desktop/abandon/project17_vla_learning/scripts/ik_transforms/transform_chain.py
```

逐行打印迭代过程：

```bash
python E:/Desktop/abandon/project17_vla_learning/scripts/ik_transforms/two_link_ik.py --trace 10
```

实验结果：

```text
解析 IK：A、B 各两组解，C 不可达（cos q2 = 1.7222）
数值 IK：4 个种子落进两个收敛域，迭代 10/17/27/28 次
不可达：跑满 500 次，停在 (0.6, 0)，残差 0.1011 m
变换链：组合乘法和逐级变换差 0，距离不变量 0.3008 m
        顺序写反差 0.6746 m
```

图：

![解析 IK 多解](https://cdn.jsdelivr.net/gh/matoudeshutiao/embodied-ai-learning@06e6e69/project17_vla_learning/assets/ik_workspace.png)

![数值 IK 关节空间](https://cdn.jsdelivr.net/gh/matoudeshutiao/embodied-ai-learning@06e6e69/project17_vla_learning/assets/ik_numeric_joint.png)

![变换链](https://cdn.jsdelivr.net/gh/matoudeshutiao/embodied-ai-learning@06e6e69/project17_vla_learning/assets/ik_transform_chain.png)

手写笔记：

![IK 与变换链手写笔记](https://cdn.jsdelivr.net/gh/matoudeshutiao/embodied-ai-learning@92feb04/learning_journal/2026-11-30-day40/assets/note2_web.jpg)

笔记与记录：

- [notes/03_ik_transforms.md](notes/03_ik_transforms.md)
- [Day 40 raw](../learning_journal/2026-11-30-day40/raw.md)

更多问题见 [脚本 README](scripts/ik_transforms/README.md)。

## 边界

```text
本机 8GB：只跑 toy、小视频预测、冻结小 encoder
LingBot-VA / mimic-video 本体：需要 24GB 级 GPU 或云服务器
不在本机硬刚完整模型
```

## 和 project16 的关系

`project16_ros2_vla_bridge` 解决的是机器人与执行链路：

```text
ROS2 → MoveIt2 → 夹爪 → 手眼标定 → 视觉抓放
```

`project17_vla_learning` 解决的是学习型策略：

```text
视频/图像观测 → 动作模型 → 策略评估
```

以后可以把 project17 训练出的 action decoder 接到 project16 的仿真抓取环境里。
