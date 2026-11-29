#!/usr/bin/env python3
"""实验一：二维双连杆 FK。

输入关节角 q，算末端位置 (x, y)，并把三种姿态画出来。
"""

import argparse
import os
from pathlib import Path

import numpy as np
import matplotlib

parser = argparse.ArgumentParser()
parser.add_argument("--show", action="store_true")
args = parser.parse_args()
if not args.show:
    matplotlib.use("Agg")
import matplotlib.pyplot as plt

from two_link_common import fk, joint_positions


def deg(q):
    return np.deg2rad(q)


CASES = [
    (0.0, 0.0),
    (90.0, 0.0),
    (90.0, 90.0),
    (45.0, -45.0),
]

POSES = [
    ((0.0, 0.0), "q2 = 0 deg"),
    ((0.0, 90.0), "q2 = 90 deg"),
    ((0.0, -90.0), "q2 = -90 deg"),
]


def main():
    print("FK table: q1, q2 (deg) -> x, y (m)")
    for q1d, q2d in CASES:
        p = fk(deg([q1d, q2d]))
        print(
            f"  q1={q1d:6.1f}  q2={q2d:6.1f}"
            f"  ->  x={p[0]:+.4f}  y={p[1]:+.4f}"
        )

    fig, axes = plt.subplots(
        1, len(POSES), figsize=(12, 4), sharex=True, sharey=True
    )
    for ax, ((q1d, q2d), title) in zip(axes, POSES):
        q = deg([q1d, q2d])
        base, elbow, end = joint_positions(q)
        xs = [base[0], elbow[0], end[0]]
        ys = [base[1], elbow[1], end[1]]
        ax.plot(xs, ys, "-o", lw=2, ms=5)
        ax.plot([end[0]], [end[1]], "r*", ms=12)
        ax.set_title(title)
        ax.set_xlim(-0.65, 0.65)
        ax.set_ylim(-0.65, 0.65)
        ax.set_aspect("equal")
        ax.grid(True, alpha=0.3)
        ax.set_xlabel("x [m]")
        if ax is axes[0]:
            ax.set_ylabel("y [m]")
        ax.text(
            end[0] + 0.02,
            end[1] + 0.02,
            f"({end[0]:.2f}, {end[1]:.2f})",
            fontsize=8,
        )

    fig.suptitle(
        "Two-link FK: same q1, different q2", fontsize=12
    )
    outdir = Path(__file__).resolve().parents[2] / "assets"
    outdir.mkdir(parents=True, exist_ok=True)
    out = outdir / "fk_2link.png"
    fig.tight_layout()
    fig.savefig(out, dpi=160)
    print(f"figure: {out}")
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
