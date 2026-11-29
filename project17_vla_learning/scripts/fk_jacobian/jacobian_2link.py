#!/usr/bin/env python3
"""实验二：二维双连杆 Jacobian。

1. 用有限差分验证解析 Jacobian
2. 比较弯曲/接近伸直/完全伸直时的关节速度
"""

import argparse
from pathlib import Path

import numpy as np
import matplotlib

parser = argparse.ArgumentParser()
parser.add_argument("--show", action="store_true")
args = parser.parse_args()
if not args.show:
    matplotlib.use("Agg")
import matplotlib.pyplot as plt

from two_link_common import (
    fk,
    jacobian,
    numeric_jacobian,
    singular_values,
)


def deg(q):
    return np.deg2rad(q)


CONFIGS = [
    ("bent 90", deg([0.0, 90.0])),
    ("near-straight 5", deg([0.0, 5.0])),
    ("straight 0", deg([0.0, 0.0])),
]


def main():
    q_check = deg([30.0, 60.0])
    J_ana = jacobian(q_check)
    J_num = numeric_jacobian(q_check)
    err = float(np.max(np.abs(J_ana - J_num)))
    print("Check J = dFK/dq at q=(30, 60) deg")
    print("  analytic J:")
    print(np.array2string(J_ana, precision=4, suppress_small=True))
    print("  numeric J:")
    print(np.array2string(J_num, precision=4, suppress_small=True))
    print(f"  max |analytic - numeric| = {err:.6e}")

    v_des = np.array([0.1, 0.0])
    rows = []
    print("\nDesired end velocity v = (0.1, 0.0) m/s")
    print(
        "config              sigma_min  sigma_max   qdot1     qdot2"
        "    |qdot|   |v-Jqdot|"
    )
    for name, q in CONFIGS:
        J = jacobian(q)
        sv = singular_values(q)
        qdot = np.linalg.pinv(J) @ v_des
        residual = float(np.linalg.norm(v_des - J @ qdot))
        rows.append((name, q, sv, qdot))
        print(
            f"{name:18s}  {sv[1]:8.4f}  {sv[0]:8.4f}"
            f"  {qdot[0]:+8.3f}  {qdot[1]:+8.3f}"
            f"  {np.linalg.norm(qdot):8.3f}"
            f"  {residual:10.3f}"
        )

    # 两个子图：关节速度和奇异值
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    names = [r[0] for r in rows]
    x = np.arange(len(rows))
    width = 0.35

    q1_vals = [abs(r[3][0]) for r in rows]
    q2_vals = [abs(r[3][1]) for r in rows]
    axes[0].bar(x - width / 2, q1_vals, width, label="|qdot1|")
    axes[0].bar(x + width / 2, q2_vals, width, label="|qdot2|")
    axes[0].set_xticks(x, names, rotation=15)
    axes[0].set_ylabel("joint speed [rad/s]")
    axes[0].set_title("Joint speed for same end velocity")
    axes[0].grid(True, axis="y", alpha=0.3)
    axes[0].legend()

    smin = [r[2][1] for r in rows]
    smax = [r[2][0] for r in rows]
    axes[1].bar(x - width / 2, smin, width, label="sigma_min")
    axes[1].bar(x + width / 2, smax, width, label="sigma_max")
    axes[1].set_xticks(x, names, rotation=15)
    axes[1].set_ylabel("singular value")
    axes[1].set_title("Singular values of J")
    axes[1].grid(True, axis="y", alpha=0.3)
    axes[1].legend()

    outdir = Path(__file__).resolve().parents[2] / "assets"
    outdir.mkdir(parents=True, exist_ok=True)
    out = outdir / "jacobian_2link.png"
    fig.tight_layout()
    fig.savefig(out, dpi=160)
    print(f"\nfigure: {out}")
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
