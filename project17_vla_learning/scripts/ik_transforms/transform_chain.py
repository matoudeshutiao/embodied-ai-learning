"""Day 1 实验 4：4x4 齐次变换链，把相机坐标点变到 base。

注意：这里的两个变换矩阵是教学用的合成数据，
不是 Day 33 手眼标定的真实结果。
"""

from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

ASSETS = Path(__file__).resolve().parent.parent.parent / "assets"


def rot_x(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array(
        [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
    )


def rot_y(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array(
        [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
    )


def rot_z(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array(
        [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    )


def make_T(R, t):
    """旋转 + 平移 -> 4x4 齐次变换。"""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t, dtype=float)
    return T


def apply_T(T, p):
    """把 4x4 变换作用到一个三维点上。"""
    return T[:3, :3] @ np.asarray(p, dtype=float) + T[:3, 3]


def print_T(name, T):
    print(f"{name} =")
    with np.printoptions(precision=4, suppress=True):
        print(T)
    print()


def main():
    # 合成数据：base 到 link8（相当于 FK 给出的末端位姿）
    T_base_link8 = make_T(
        rot_z(np.deg2rad(-90.0)) @ rot_x(np.deg2rad(180.0)),
        [0.45, -0.15, 0.50],
    )
    # 合成数据：link8 到相机（相当于手眼标定结果）
    T_link8_cam = make_T(
        rot_y(np.deg2rad(-90.0)),
        [0.0, 0.065, 0.105],
    )
    p_cam = np.array([0.02, -0.01, 0.30])

    print("=" * 72)
    print("Experiment 4: transform chain  base <- link8 <- camera")
    print("(the two matrices below are SYNTHETIC teaching data)")
    print("=" * 72)
    print_T("T_base_link8", T_base_link8)
    print_T("T_link8_cam", T_link8_cam)

    # 先组合再作用：T_base_cam = T_base_link8 @ T_link8_cam
    T_base_cam = T_base_link8 @ T_link8_cam
    p_base_composed = apply_T(T_base_cam, p_cam)

    # 逐级作用：p_link8 = T_link8_cam * p_cam，再变到 base
    p_link8 = apply_T(T_link8_cam, p_cam)
    p_base_sequential = apply_T(T_base_link8, p_link8)

    print(f"p_cam = {np.round(p_cam, 4)}")
    print(f"p_base (compose then apply) = {np.round(p_base_composed, 4)}")
    print(f"p_base (apply link by link) = {np.round(p_base_sequential, 4)}")
    print(
        "max |difference| = "
        f"{np.max(np.abs(p_base_composed - p_base_sequential)):.2e} m"
    )
    print()

    cam_origin = T_base_cam[:3, 3]
    print(f"camera origin in base = {np.round(cam_origin, 4)}")
    print("camera axes in base (columns of R):")
    with np.printoptions(precision=4, suppress=True):
        print(T_base_cam[:3, :3])
    print()

    dist_cam = np.linalg.norm(p_cam)
    dist_base = np.linalg.norm(p_base_composed - cam_origin)
    print(f"distance camera -> point, in camera frame = {dist_cam:.4f} m")
    print(f"distance camera -> point, in base frame   = {dist_base:.4f} m")
    print()

    # 顺序错误演示：反着乘
    T_wrong = T_link8_cam @ T_base_link8
    p_wrong = apply_T(T_wrong, p_cam)
    print("wrong order (T_link8_cam @ T_base_link8) ->")
    print(f"  p = {np.round(p_wrong, 4)}")
    print(
        "  difference from correct answer = "
        f"{np.linalg.norm(p_wrong - p_base_composed):.4f} m"
    )
    print()

    plot_frames(T_base_link8, T_base_cam, cam_origin, p_base_composed)


def draw_frame(ax, T, name, length=0.08):
    origin = T[:3, 3]
    colors = ["red", "green", "blue"]
    labels = ["x", "y", "z"]
    for axis in range(3):
        direction = T[:3, axis] * length
        ax.quiver(
            origin[0],
            origin[1],
            origin[2],
            direction[0],
            direction[1],
            direction[2],
            color=colors[axis],
            arrow_length_ratio=0.25,
            lw=1.8,
        )
        ax.text(
            origin[0] + direction[0] * 1.15,
            origin[1] + direction[1] * 1.15,
            origin[2] + direction[2] * 1.15,
            f"{name}.{labels[axis]}",
            fontsize=8,
            color=colors[axis],
        )


def plot_frames(T_base_link8, T_base_cam, cam_origin, p_base):
    fig = plt.figure(figsize=(7.6, 6.4))
    ax = fig.add_subplot(111, projection="3d")

    base = make_T(np.eye(3), [0.0, 0.0, 0.0])
    draw_frame(ax, base, "base", length=0.10)
    draw_frame(ax, T_base_link8, "link8", length=0.10)
    draw_frame(ax, T_base_cam, "cam", length=0.10)

    link8_origin = T_base_link8[:3, 3]
    ax.plot(
        [0.0, link8_origin[0], cam_origin[0]],
        [0.0, link8_origin[1], cam_origin[1]],
        [0.0, link8_origin[2], cam_origin[2]],
        "k--",
        lw=1.2,
        label="base -> link8 -> camera",
    )
    ax.plot(
        [cam_origin[0], p_base[0]],
        [cam_origin[1], p_base[1]],
        [cam_origin[2], p_base[2]],
        "-",
        color="tab:red",
        lw=2.0,
        label="camera -> point",
    )
    ax.scatter(
        [p_base[0]], [p_base[1]], [p_base[2]],
        color="tab:red", s=60, label="point in base",
    )
    ax.scatter(
        [cam_origin[0]], [cam_origin[1]], [cam_origin[2]],
        color="black", s=40, label="camera origin",
    )

    ax.set_xlim(0.0, 0.65)
    ax.set_ylim(-0.35, 0.35)
    ax.set_zlim(0.0, 0.65)
    try:
        ax.set_box_aspect([1.0, 1.0, 1.0])
    except AttributeError:
        pass
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    ax.set_title("Transform chain: camera point -> base (synthetic)")
    ax.legend(fontsize=8, loc="upper right")
    fig.tight_layout()
    path = ASSETS / "ik_transform_chain.png"
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f"saved {path}")


if __name__ == "__main__":
    main()
