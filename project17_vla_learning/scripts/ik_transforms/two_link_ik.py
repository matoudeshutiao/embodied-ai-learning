"""Day 1 实验 1-3：解析 IK、数值 IK 多种子、不可达目标。"""

import argparse
import sys
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "fk_jacobian"))
from two_link_common import (  # noqa: E402
    L1,
    L2,
    fk,
    jacobian,
    joint_positions,
)

ASSETS = HERE.parent.parent / "assets"


def wrap_angle(a):
    """把角度折到 [-pi, pi]，只用于显示。"""
    return (a + np.pi) % (2.0 * np.pi) - np.pi


def analytic_ik(xy, tol=1e-9):
    """给末端 [x, y]，返回所有 (q1, q2)；不可达返回空列表。"""
    x, y = float(xy[0]), float(xy[1])
    r2 = x * x + y * y
    c2 = (r2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    if c2 > 1.0 + tol or c2 < -1.0 - tol:
        return []
    c2 = float(np.clip(c2, -1.0, 1.0))
    q2_abs = np.arccos(c2)
    solutions = []
    for q2 in (q2_abs, -q2_abs):
        q1 = np.arctan2(y, x) - np.arctan2(
            L2 * np.sin(q2), L1 + L2 * np.cos(q2)
        )
        q = np.array([wrap_angle(q1), wrap_angle(q2)])
        if not any(np.allclose(q, s, atol=1e-6) for s in solutions):
            solutions.append(q)
    return solutions


def numeric_ik(
    target,
    seed_deg,
    damping=0.05,
    max_iter=500,
    tol=1e-6,
    max_step=0.2,
):
    """阻尼最小二乘迭代：返回 q、迭代次数、残差、末端轨迹。"""
    target = np.asarray(target, dtype=float)
    q = np.radians(np.asarray(seed_deg, dtype=float))
    trace = [fk(q).copy()]
    q_trace = [q.copy()]
    residual = np.linalg.norm(target - fk(q))
    used = max_iter
    for it in range(1, max_iter + 1):
        e = target - fk(q)
        residual = np.linalg.norm(e)
        if residual < tol:
            used = it - 1
            break
        used = it
        J = jacobian(q)
        # 阻尼最小二乘，奇异附近不会把步长放大到无穷
        dq = J.T @ np.linalg.solve(
            J @ J.T + damping**2 * np.eye(2), e
        )
        step = np.linalg.norm(dq)
        if step > max_step:
            dq *= max_step / step
        q = q + dq
        trace.append(fk(q).copy())
        q_trace.append(q.copy())
    return q, used, residual, np.array(trace), np.array(q_trace)


def print_analytic_table(targets):
    print("Experiment 1: analytic IK")
    print(
        f"  {'pt':<4}{'p (x,y)':<18}{'r^2':>8}{'cos(q2)':>10}"
        f"{'reachable':>11}"
    )
    for name, p in targets.items():
        r2 = float(p @ p)
        c2 = (r2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
        sols = analytic_ik(p)
        print(
            f"  {name:<4}({p[0]:+.3f}, {p[1]:+.3f})  "
            f"{r2:>8.4f}{c2:>+10.4f}{str(bool(sols)):>11}"
        )
        for q in sols:
            err = np.linalg.norm(fk(q) - p)
            print(
                f"       q1={np.degrees(q[0]):+8.2f} deg  "
                f"q2={np.degrees(q[1]):+8.2f} deg  "
                f"|FK(q)-p|={err:.2e} m"
            )
    print()


def match_solution(q, solutions):
    """返回数值解对应的解析解编号（按角度差最近）。"""
    best, best_err = "-", np.inf
    for index, s in enumerate(solutions):
        err = max(
            abs(wrap_angle(q[0] - s[0])),
            abs(wrap_angle(q[1] - s[1])),
        )
        if err < best_err:
            best, best_err = f"#{index + 1}", err
    return best, best_err


def print_trace(target, q_trace, n, seed_deg):
    """逐行打印前 n 次迭代：q、关节增量、末端位置、误差。"""
    rows = min(n + 1, len(q_trace))
    print(f"Trace: seed {seed_deg}, first {n} iterations")
    print(
        f"  {'iter':>4}{'q1':>10}{'q2':>10}"
        f"{'dq1':>10}{'dq2':>10}"
        f"{'end_x':>10}{'end_y':>10}"
        f"{'e_x':>10}{'e_y':>10}{'|e|':>10}"
    )
    print(
        f"  {'':>4}{'deg':>10}{'deg':>10}"
        f"{'deg':>10}{'deg':>10}"
        f"{'m':>10}{'m':>10}"
        f"{'mm':>10}{'mm':>10}{'mm':>10}"
    )
    for i in range(rows):
        q = q_trace[i]
        end = fk(q)
        e = target - end
        q1 = np.degrees(wrap_angle(q[0]))
        q2 = np.degrees(wrap_angle(q[1]))
        if i == 0:
            dq1 = f"{'--':>10}"
            dq2 = f"{'--':>10}"
        else:
            prev = q_trace[i - 1]
            dq1 = f"{np.degrees(wrap_angle(q[0] - prev[0])):>+10.2f}"
            dq2 = f"{np.degrees(wrap_angle(q[1] - prev[1])):>+10.2f}"
        print(
            f"  {i:>4}{q1:>10.2f}{q2:>10.2f}"
            f"{dq1}{dq2}"
            f"{end[0]:>10.4f}{end[1]:>10.4f}"
            f"{e[0] * 1000:>+10.2f}{e[1] * 1000:>+10.2f}"
            f"{np.linalg.norm(e) * 1000:>10.2f}"
        )
    print(f"  target = ({target[0]:.3f}, {target[1]:.3f}) m")
    print()


def main():
    parser = argparse.ArgumentParser(
        description="Day 1: analytic IK, numeric IK, unreachable target."
    )
    parser.add_argument(
        "--trace",
        nargs="?",
        type=int,
        const=5,
        default=0,
        metavar="N",
        help="print the first N iterations for seed (10, 10)",
    )
    args = parser.parse_args()

    targets = {
        "A": np.array([0.4, 0.2]),
        "B": np.array([0.55, 0.0]),
        "C": np.array([0.7, 0.0]),
    }
    print_analytic_table(targets)

    target_a = targets["A"]
    sols_a = analytic_ik(target_a)
    seeds = [(10, 10), (90, 10), (-90, -10), (170, -20)]

    print("Experiment 2: numeric IK for A=(0.4, 0.2), different seeds")
    print(
        f"  {'seed (deg)':<16}{'q1 (deg)':>10}{'q2 (deg)':>10}"
        f"{'iters':>7}{'resid (mm)':>12}{'matches':>9}"
    )
    traces_a = []
    for seed in seeds:
        q, used, residual, trace, q_trace = numeric_ik(target_a, seed)
        label, _ = match_solution(q, sols_a)
        traces_a.append((seed, trace, q_trace))
        print(
            f"  {str(seed):<16}"
            f"{np.degrees(wrap_angle(q[0])):>+10.2f}"
            f"{np.degrees(wrap_angle(q[1])):>+10.2f}"
            f"{used:>7}{residual * 1000:>12.3f}{label:>9}"
        )
    print()

    if args.trace > 0:
        seed, _, q_trace = next(
            item for item in traces_a if item[0] == (10, 10)
        )
        print_trace(target_a, q_trace, args.trace, seed)

    print("Experiment 3: numeric IK for unreachable C=(0.7, 0.0)")
    q, used, residual, trace_c, _ = numeric_ik(targets["C"], (10, 10))
    end = fk(q)
    print(f"  iters={used}  residual={residual:.4f} m")
    print(
        f"  final end=({end[0]:+.3f}, {end[1]:+.3f})  "
        f"|end|={np.linalg.norm(end):.4f} m  (max reach 0.6)"
    )
    print()

    plot_workspace(targets, sols_a)
    plot_numeric(targets, traces_a, trace_c)
    plot_joint_space(sols_a, traces_a)


def plot_workspace(targets, sols_a):
    fig, ax = plt.subplots(figsize=(6.4, 6.4))
    theta = np.linspace(0.0, 2.0 * np.pi, 400)
    ax.plot(
        0.6 * np.cos(theta),
        0.6 * np.sin(theta),
        "k--",
        lw=1.0,
        label="max reach r = 0.6 m",
    )
    colors = ["tab:blue", "tab:orange"]
    for index, q in enumerate(sols_a):
        base, elbow, end = joint_positions(q)
        ax.plot(
            [base[0], elbow[0], end[0]],
            [base[1], elbow[1], end[1]],
            "-o",
            color=colors[index % 2],
            lw=2.0,
            ms=5,
            label=(
                f"A solution #{index + 1}: "
                f"q1={np.degrees(q[0]):+.1f}, "
                f"q2={np.degrees(q[1]):+.1f} deg"
            ),
        )
        ax.annotate(
            "elbow",
            (elbow[0], elbow[1]),
            textcoords="offset points",
            xytext=(6, 6),
            fontsize=9,
        )
    ax.plot(0.0, 0.0, "ks", ms=8, label="base")
    offsets = {"A": (8, -14), "B": (8, -18), "C": (8, 12)}
    for name, p in targets.items():
        reachable = bool(analytic_ik(p))
        ax.plot(
            p[0],
            p[1],
            "*",
            ms=15,
            color="tab:red" if reachable else "tab:gray",
        )
        ax.annotate(
            f"{name} ({p[0]}, {p[1]})",
            (p[0], p[1]),
            textcoords="offset points",
            xytext=offsets[name],
            fontsize=9,
        )
    ax.set_aspect("equal")
    ax.set_xlim(-0.75, 0.75)
    ax.set_ylim(-0.7, 0.75)
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title(
        "Analytic IK: same end point, elbow-up vs elbow-down"
    )
    ax.legend(fontsize=8, loc="lower left")
    fig.tight_layout()
    path = ASSETS / "ik_workspace.png"
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f"saved {path}")


def plot_numeric(targets, traces_a, trace_c):
    fig, axes = plt.subplots(1, 2, figsize=(12.0, 5.6))
    colors = ["tab:blue", "tab:orange", "tab:green", "tab:purple"]

    ax = axes[0]
    for index, (seed, trace, _) in enumerate(traces_a):
        ax.plot(
            trace[:, 0],
            trace[:, 1],
            "-",
            color=colors[index],
            lw=1.6,
            label=f"seed {seed}",
        )
        ax.plot(
            trace[0, 0],
            trace[0, 1],
            "o",
            color=colors[index],
            ms=7,
        )
        ax.plot(
            trace[-1, 0],
            trace[-1, 1],
            "X",
            color=colors[index],
            ms=9,
        )
    target_a = targets["A"]
    ax.plot(
        target_a[0], target_a[1], "r*", ms=18, label="target A"
    )
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("Numeric IK: end-effector path from 4 seeds")
    ax.legend(fontsize=8)

    ax = axes[1]
    theta = np.linspace(0.0, 2.0 * np.pi, 400)
    ax.plot(
        0.6 * np.cos(theta),
        0.6 * np.sin(theta),
        "k--",
        lw=1.0,
        label="max reach r = 0.6 m",
    )
    ax.plot(
        trace_c[:, 0],
        trace_c[:, 1],
        "-",
        color="tab:red",
        lw=1.6,
        label="seed (10, 10)",
    )
    ax.plot(
        trace_c[0, 0],
        trace_c[0, 1],
        "o",
        color="tab:red",
        ms=7,
    )
    ax.plot(
        trace_c[-1, 0],
        trace_c[-1, 1],
        "X",
        color="tab:red",
        ms=10,
    )
    target_c = targets["C"]
    ax.plot(
        target_c[0], target_c[1], "k*", ms=18, label="target C (unreachable)"
    )
    ax.set_aspect("equal")
    ax.set_xlim(0.0, 0.8)
    ax.set_ylim(-0.15, 0.25)
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("Unreachable target: stalls at the boundary")
    ax.legend(fontsize=8)

    fig.tight_layout()
    path = ASSETS / "ik_numeric.png"
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f"saved {path}")


def plot_joint_space(sols_a, traces_a):
    """横纵坐标就是关节角 q1/q2（度），种子直接画在角度平面上。"""
    colors = ["tab:blue", "tab:orange", "tab:green", "tab:purple"]
    fig, ax = plt.subplots(figsize=(6.8, 6.2))
    handles = []
    for index, (seed, _, q_trace) in enumerate(traces_a):
        q_deg = np.degrees(q_trace)
        # 折到 [-180, 180]，跨边界处断开，避免线横穿全图
        q_deg = (q_deg + 180.0) % 360.0 - 180.0
        for i in range(len(q_deg) - 1):
            if np.max(np.abs(q_deg[i + 1] - q_deg[i])) > 180.0:
                continue
            ax.plot(
                q_deg[i : i + 2, 0],
                q_deg[i : i + 2, 1],
                color=colors[index],
                lw=1.6,
            )
        ax.plot(
            q_deg[0, 0],
            q_deg[0, 1],
            "o",
            color=colors[index],
            ms=7,
        )
        ax.annotate(
            f"seed {seed}",
            (q_deg[0, 0], q_deg[0, 1]),
            textcoords="offset points",
            xytext=(6, 6),
            fontsize=8,
            color=colors[index],
        )
        handles.append(
            Line2D(
                [0], [0], color=colors[index],
                lw=1.6, label=f"seed {seed}",
            )
        )
    offsets = [(8, -18), (8, 8)]
    for index, q in enumerate(sols_a):
        q1 = np.degrees(wrap_angle(q[0]))
        q2 = np.degrees(wrap_angle(q[1]))
        ax.plot(q1, q2, "*", color="black", ms=17)
        ax.annotate(
            f"solution #{index + 1}\n(q1={q1:+.1f}, q2={q2:+.1f})",
            (q1, q2),
            textcoords="offset points",
            xytext=offsets[index % 2],
            fontsize=8,
        )
    handles.append(
        Line2D(
            [0], [0], marker="*", linestyle="None",
            color="black", markersize=14, label="analytic solutions",
        )
    )
    ax.set_xlim(-180, 180)
    ax.set_ylim(-180, 180)
    ax.set_xticks(np.arange(-180, 181, 60))
    ax.set_yticks(np.arange(-180, 181, 60))
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("q1 [deg]")
    ax.set_ylabel("q2 [deg]")
    ax.set_title(
        "Joint space: seeds (q1, q2) and convergence paths"
    )
    ax.legend(handles=handles, fontsize=8, loc="upper left")
    fig.tight_layout()
    path = ASSETS / "ik_numeric_joint.png"
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f"saved {path}")


if __name__ == "__main__":
    main()
