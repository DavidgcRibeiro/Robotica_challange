"""Conditioning of the Lite 6 along a commanded motion (FR-07, PR-07, T-02, T-08).

sigma_min(q)      smallest singular value of the 6x6 Jacobian of {6} in {0}: the Jacobian of
                  LW3 (lite6_velocity.velocity_control.jacobian), reused unchanged
manipulability(q) sqrt(det(J J^T)) (Yoshikawa), for the T-02 survey

The wrist singularity of the Lite 6 (joint 5 = 0: joint 4 and joint 6 aligned) lies, with the tool
axis vertical, on a ring around the base axis that crosses the board below about 80 mm (its radius
goes from about 0.24 m at the table to 0.10 m at 70 mm). At q5 = 0 the Jacobian loses one direction,
and with joints 4 and 6 aligned that direction is a TILT of the tool axis. A motion that keeps the
tool vertical never asks for that direction: the vertical descents and the horizontal flights of the
game cross the ring with joint 4 constant and bounded joint speeds. Two policies, in the config:

  estrito      abort wherever sigma_min < sigma_abort (the LW3 rule). With the tool vertical this
               refuses most moves that touch the middle row of the board.
  direcional   abort where sigma_min < sigma_abort AND the commanded twist has a component of more
               than max_singular_projection along the lost direction(s) (the left singular vectors
               of the singular values below sigma_abort), or the joint step per unit of twist
               explodes. A motion that needs the lost direction is refused before it gets there;
               one that does not is allowed and its sigma_min is logged.

Twists here are [v (m); w (rad)] between two consecutive commanded points, as in LW3.
"""
import math

import numpy as np

try:
    from lite6_velocity.velocity_control import jacobian as _jacobian_lw3
    from lite6_velocity.velocity_control import rotation_vector as _rotvec_lw3
except Exception:                       # LW3 not importable here: same finite differences
    _jacobian_lw3 = _rotvec_lw3 = None


def _rotation_vector(R):
    if _rotvec_lw3 is not None:
        return _rotvec_lw3(R)
    c = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
    th = math.acos(c)
    if th < 1e-9:
        return np.zeros(3)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return w * th / (2.0 * math.sin(th))


def jacobian(q, fk=None):
    """6x6 Jacobian of {6} in {0}: LW3's when available, else central differences of fk."""
    if _jacobian_lw3 is not None and fk is None:
        return _jacobian_lw3(q)
    if fk is None:
        from lite6_kinematics.forward_kinematics import forward_kinematics as fk
    h, q = 1e-6, np.asarray(q, float)
    J = np.zeros((6, 6))
    for i in range(6):
        e = np.zeros(6)
        e[i] = h
        Tp, Tm = fk(q + e), fk(q - e)
        J[:3, i] = (Tp[:3, 3] - Tm[:3, 3]) / (2 * h)
        J[3:, i] = _rotation_vector(Tp[:3, :3] @ Tm[:3, :3].T) / (2 * h)
    return J


def sigma_min(q):
    return float(np.linalg.svd(jacobian(q), compute_uv=False)[-1])


def manipulability(q):
    J = jacobian(q)
    return float(math.sqrt(max(np.linalg.det(J @ J.T), 0.0)))


def twist(T0, T1):
    """[dp; dtheta] from pose T0 to pose T1 (base frame)."""
    return np.r_[T1[:3, 3] - T0[:3, 3], _rotation_vector(T1[:3, :3] @ T0[:3, :3].T)]


class SingularMotion(Exception):
    def __init__(self, why, sigma):
        super().__init__(why)
        self.sigma = sigma


def check_step(q0, q1, fk, policy):
    """sigma_min at q0, and whether the step q0 -> q1 is allowed by the policy.

    policy: dict with sigma_abort, singular_policy ('estrito'|'direcional'),
            max_singular_projection. Raises SingularMotion when refused; returns sigma_min."""
    J = jacobian(q0)
    U, S, _ = np.linalg.svd(J)
    s_min = float(S[-1])
    s_abort = float(policy.get('sigma_abort', 0.02))
    if s_min >= s_abort:
        return s_min
    if policy.get('singular_policy', 'direcional') == 'estrito':
        raise SingularMotion(f'sigma_min {s_min:.4f} < {s_abort} (policy estrito)', s_min)
    V = twist(fk(q0), fk(q1))
    n = float(np.linalg.norm(V))
    if n < 1e-12:
        return s_min
    lost = U[:, S < s_abort]                       # directions the arm (almost) cannot move in
    proj = float(np.linalg.norm(lost.T @ V)) / n
    if proj > float(policy.get('max_singular_projection', 0.2)):
        raise SingularMotion(f'sigma_min {s_min:.4f} < {s_abort} and the motion needs the lost '
                             f'direction (projection {proj:.2f})', s_min)
    return s_min
