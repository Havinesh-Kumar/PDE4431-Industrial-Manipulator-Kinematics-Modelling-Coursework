# kinematics.py
# Forward kinematics, Jacobian and inverse kinematics for my
# R-R-P-R-R arm (waist, shoulder, telescopic upper arm, elbow, wrist).

import numpy as np

import config as cfg


def dh_matrix(theta, d, a, alpha):
    """Standard DH transform  A = Rz(theta) * Tz(d) * Tx(a) * Rx(alpha)."""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0,        sa,       ca,      d],
        [0,         0,        0,      1],
    ])


def link_params(i, q):
    """theta, d, a, alpha of link i for joint value q (puts q in the right place)."""
    theta_off, d_off, a, alpha = cfg.DH[i]
    if cfg.JOINT_TYPES[i] == "R":
        return q + theta_off, d_off, a, alpha
    return theta_off, q + d_off, a, alpha        # prismatic: q is added to d


def forward_kinematics(q):
    """Returns the list [T0_0, T0_1, ..., T0_5] of every frame w.r.t. the base."""
    T = np.eye(4)
    frames = [T]
    for i in range(len(q)):
        T = T @ dh_matrix(*link_params(i, q[i]))
        frames.append(T)
    return frames


def end_effector(q):
    return forward_kinematics(q)[-1][:3, 3]


def jacobian(q):
    """Geometric Jacobian (6 x 5). Top 3 rows = linear velocity, bottom 3 = angular."""
    frames = forward_kinematics(q)
    p_end = frames[-1][:3, 3]
    J = np.zeros((6, len(q)))
    for i in range(len(q)):
        z = frames[i][:3, 2]        # joint i moves about / along z of frame i-1
        o = frames[i][:3, 3]
        if cfg.JOINT_TYPES[i] == "R":
            J[:3, i] = np.cross(z, p_end - o)
            J[3:, i] = z
        else:
            J[:3, i] = z
    return J


def manipulability(q):
    """Yoshikawa index w = sqrt(det(Jv Jv^T)). Goes to 0 at a singularity."""
    Jv = jacobian(q)[:3]
    return float(np.sqrt(max(np.linalg.det(Jv @ Jv.T), 0.0)))


def in_limits(q):
    return all(lo - 1e-9 <= v <= hi + 1e-9 for v, (lo, hi) in zip(q, cfg.LIMITS))


class Unreachable(Exception):
    pass


# ---------------------------------------------------------------------------
# Inverse kinematics 1: geometric (closed form)
# ---------------------------------------------------------------------------
def ik_for_slide(target, q3, pitch=-np.pi / 2):
    """
    Closed-form IK when the upper-arm slide q3 is already chosen.
    pitch = tool angle in the arm's vertical plane (-90 deg = pointing down).
    Returns q, or None if this q3 does not work.
    """
    x, y, z = target
    q1 = np.arctan2(y, x)                   # waist turns towards the target
    r = np.hypot(x, y)

    # wrist centre = target moved back along the tool
    wr = r - cfg.TOOL * np.cos(pitch)
    wz = z - cfg.TOOL * np.sin(pitch)
    Lu = cfg.UPPER_MIN + q3                 # upper arm length set by the slide
    Lf = cfg.FOREARM
    dr, dz = wr, wz - cfg.BASE_HEIGHT
    c4 = (dr**2 + dz**2 - Lu**2 - Lf**2) / (2 * Lu * Lf)
    if abs(c4) > 1:
        return None
    q4 = -np.arccos(c4)                                       # elbow up
    q2 = np.arctan2(dz, dr) - np.arctan2(Lf * np.sin(q4), Lu + Lf * np.cos(q4))
    q5 = pitch - q2 - q4                    # q2 + q4 + q5 = tool pitch
    q = np.array([q1, q2, q3, q4, q5])
    return q if in_limits(q) else None


def choose_slide(target, pitch=-np.pi / 2):
    """
    The arm has one more joint than it needs (5 joints, 4 things to control:
    x, y, z and tool pitch), so there are infinitely many solutions.
    My rule: slide the upper arm so the elbow sits at 90 degrees.
    Then the cosine rule becomes Pythagoras:
        D^2 = Lu^2 + Lf^2   ->   Lu = sqrt(D^2 - Lf^2)
    Far targets -> arm slides out, near targets -> arm pulls in.
    """
    x, y, z = target
    wr = np.hypot(x, y) - cfg.TOOL * np.cos(pitch)
    wz = z - cfg.TOOL * np.sin(pitch) - cfg.BASE_HEIGHT
    Lu = np.sqrt(max(wr**2 + wz**2 - cfg.FOREARM**2, 0.0))
    return float(np.clip(Lu - cfg.UPPER_MIN, 0.0, cfg.UPPER_STROKE))


def ik(target, pitch=-np.pi / 2):
    q = ik_for_slide(target, choose_slide(target, pitch), pitch)
    if q is None:
        for s in np.linspace(0, cfg.UPPER_STROKE, 36):
            q = ik_for_slide(target, s, pitch)
            if q is not None:
                break
    if q is None:
        raise Unreachable(f"cannot reach {np.round(target, 3)}")
    return q


# ---------------------------------------------------------------------------
# Inverse kinematics 2: numerical, damped least squares (Levenberg-Marquardt)
# Used for the straight-line moves so the joints change smoothly from the
# previous pose instead of jumping to a new solution.
# ---------------------------------------------------------------------------
TOOL_DOWN = np.array([0.0, 0.0, -1.0])


def ik_numeric(target, q_start, damping=0.05, iters=100, tol=1e-6):
    q = np.array(q_start, dtype=float)
    for _ in range(iters):
        T = forward_kinematics(q)[-1]
        pos_err = target - T[:3, 3]
        rot_err = np.cross(T[:3, 0], TOOL_DOWN)       # tool axis is x of the last frame
        e = np.concatenate([pos_err, rot_err])
        if np.linalg.norm(e) < tol:
            break
        J = jacobian(q)
        dq = J.T @ np.linalg.solve(J @ J.T + damping**2 * np.eye(6), e)
        q = q + dq
        q = np.clip(q, [lo for lo, _ in cfg.LIMITS], [hi for _, hi in cfg.LIMITS])
    if np.linalg.norm(end_effector(q) - target) > 1e-4:
        raise Unreachable(f"numerical IK did not converge for {np.round(target, 3)}")
    return q
