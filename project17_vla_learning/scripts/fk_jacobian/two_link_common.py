"""二维双连杆的 FK 和 Jacobian。"""

import numpy as np

L1 = 0.3
L2 = 0.3


def fk(q):
    """输入关节角 q=[q1,q2]（弧度），返回末端 [x,y]。"""
    q1, q2 = q
    x = L1 * np.cos(q1) + L2 * np.cos(q1 + q2)
    y = L1 * np.sin(q1) + L2 * np.sin(q1 + q2)
    return np.array([x, y], dtype=float)


def joint_positions(q):
    """返回基座、肘、末端的二维位置，方便画图。"""
    q1, q2 = q
    base = np.array([0.0, 0.0])
    elbow = np.array(
        [L1 * np.cos(q1), L1 * np.sin(q1)]
    )
    end = fk(q)
    return base, elbow, end


def jacobian(q):
    """解析 Jacobian：v = J @ qdot。"""
    q1, q2 = q
    s1 = np.sin(q1)
    c1 = np.cos(q1)
    s12 = np.sin(q1 + q2)
    c12 = np.cos(q1 + q2)
    return np.array(
        [
            [-L1 * s1 - L2 * s12, -L2 * s12],
            [L1 * c1 + L2 * c12, L2 * c12],
        ],
        dtype=float,
    )


def numeric_jacobian(q, eps=1e-6):
    """中心差分，用来验证解析 Jacobian。"""
    q = np.asarray(q, dtype=float)
    J = np.zeros((2, 2))
    for i in range(2):
        dq = np.zeros(2)
        dq[i] = eps
        J[:, i] = (fk(q + dq) - fk(q - dq)) / (2.0 * eps)
    return J


def singular_values(q):
    return np.linalg.svd(jacobian(q), compute_uv=False)
