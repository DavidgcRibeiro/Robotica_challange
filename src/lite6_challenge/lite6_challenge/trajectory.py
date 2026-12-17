"""
The velocity law of the challenge (Sec. 3.2, FR-04): transit fast, arrive slowly.

Every approach that ends in contact (with a mark, with the board) must rise to at most v_pico in
the free motion, then decrease MONOTONICALLY to v_contacto before the contact, and not exceed
v_contacto from the start of the final approach segment to the contact.

How (topic 7, trajectory generation, slides "Introdução ao Planeamento de Trajectória"): the
path of the fingertip is fixed (straight lines, LW3); what is planned is the speed along it, as
a function of the path length s. Each point of the path has a speed limit (v_pico in transit,
v_contacto on a final approach, the smaller of the two at a corner) and the acceleration is at
most a_max. The fastest profile under those limits is found by a forward pass (accelerate as
much as allowed) and a backward pass (decelerate in time for every lower limit ahead):

    v_i = min(v_lim_i, sqrt(v_{i-1}^2 + 2 a_max ds_i))        forward
    v_i = min(v_i,     sqrt(v_{i+1}^2 + 2 a_max ds_{i+1}))    backward

Between two limits this is the trapezoid of the slides: a constant-acceleration ramp (a
parabolic blend in position), a linear segment at the limit, a constant-deceleration ramp; when a
line is too short for the limit the trapezoid becomes a triangle. A corner between a transit
line and a final approach is passed at v_contacto without stopping (a via point passed with a
given speed). The motion starts and ends at rest.

Then each interval gets its time, dt = 2 ds / (v_{i-1} + v_i) (constant acceleration in the
interval), and no joint may turn faster than qdot_max: dt >= max|dq| / qdot_max. Near the wrist
singularity that can slow the fingertip down; so that the law still holds, the speed is made
non-increasing (a running minimum) from the transit peak to the start of each final approach.

Plain numpy, unit tested; the executor applies it to its solved lines (executor.apply_velocity_law).
"""
import numpy as np


def speed_limits_profile(s, v_lim, a_max, v_start=0.0, v_end=0.0):
    """Fastest speed at each point of a path under per-point limits and an acceleration bound.

    s      path length at each point (non-decreasing, s[0] = start)
    v_lim  speed limit at each point (v_lim[0] is ignored: the start speed is v_start)
    Returns v (same length): v[0] = v_start, v[-1] <= v_end."""
    s = np.asarray(s, float)
    v = np.minimum(np.asarray(v_lim, float), np.inf).copy()
    n = len(s)
    v[0] = v_start
    v[-1] = min(v[-1], v_end)
    ds = np.diff(s)
    for i in range(1, n):
        v[i] = min(v[i], np.sqrt(v[i - 1] ** 2 + 2.0 * a_max * ds[i - 1]))
    for i in range(n - 2, -1, -1):
        v[i] = min(v[i], np.sqrt(v[i + 1] ** 2 + 2.0 * a_max * ds[i]))
    return v


def interval_times(s, v, q=None, qdot_max=None, dt_min=1e-3):
    """Time of each interval (len(s) - 1 values) for the speeds v at the points: constant
    acceleration inside an interval, and no joint faster than qdot_max when q is given."""
    s, v = np.asarray(s, float), np.asarray(v, float)
    ds = np.diff(s)
    vm = v[:-1] + v[1:]
    with np.errstate(divide='ignore', invalid='ignore'):
        dt = np.where(ds > 0, 2.0 * ds / np.maximum(vm, 1e-12), 0.0)
    if q is not None and qdot_max:
        dq = np.max(np.abs(np.diff(np.asarray(q, float), axis=0)), axis=1)
        dt = np.maximum(dt, dq / qdot_max)
    return np.maximum(dt, dt_min)


def enforce_monotonic_decrease(s, dt, ranges):
    """Make the mean speed of the intervals non-increasing inside each (i0, i1) interval range
    (indices of intervals), by lengthening intervals only: from the transit peak to the start of
    a final approach. Returns the new dt."""
    s, dt = np.asarray(s, float), np.asarray(dt, float).copy()
    ds = np.diff(s)
    for i0, i1 in ranges:
        cap = np.inf
        for i in range(i0, i1):
            if ds[i] <= 0:
                continue
            v = ds[i] / dt[i]
            if v > cap:
                dt[i] = ds[i] / cap
            else:
                cap = v
    return dt


def joint_velocities(q, t):
    """Joint velocities at the points for a smooth (cubic) interpolation: central differences,
    zero at the first and last point (the motion starts and ends at rest)."""
    q, t = np.asarray(q, float), np.asarray(t, float)
    qd = np.zeros_like(q)
    if len(q) > 2:
        qd[1:-1] = (q[2:] - q[:-2]) / (t[2:] - t[:-2])[:, None]
    return qd


def tip_speed_profile(tips, t):
    """Mean fingertip speed in each interval (for checks and for T-05): (t_mid, v)."""
    tips, t = np.asarray(tips, float), np.asarray(t, float)
    d = np.linalg.norm(np.diff(tips, axis=0), axis=1)
    dt = np.diff(t)
    return 0.5 * (t[1:] + t[:-1]), np.where(dt > 0, d / np.maximum(dt, 1e-12), 0.0)
