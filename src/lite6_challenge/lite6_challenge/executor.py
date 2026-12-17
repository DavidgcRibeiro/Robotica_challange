"""
The robot executor of the tic-tac-toe game: turns the plan of lite6_galo (steps with names of
cells and supply places, `Passo('colocar', 'X', 'x3', 'b2')`) into motions of the Lite 6.

Contract (lite6_galo/plan.py, INTERFACE.md):
    executar(plano) -> Resultado(ok, moveu, motivo, passo, robo)
    * FR-07: every waypoint of the whole plan is solved with the IK BEFORE anything moves; if one
      has no solution, nothing moves: Resultado(ok=False, moveu=False).
    * FR-09: if something fails after the arm started moving, Resultado(ok=False, moveu=True):
      the real board is then uncertain.
    * FR-01: a safe session is opened at start-up (session.py) and the arm goes to the home
      CONFIGURATION (config home.q_deg: fixed joint angles, T-06); every plan ends there.
    * FR-10: `robo` carries the joint configurations and the controller's return codes.
    * T-03/T-05/T-06: the measured joint angles of every plan (all of /joint_states while it
      runs), with the commanded trajectory of every segment and its start/end times, go to one
      JSON file per plan (config log.folder); `robo['registo_juntas']` gives its path.

One pick-and-place (both 'colocar' and 'recolher'), tip of the fingers, heights from
config/challenge.yaml (h_voo is derived: the carried mark clears the marks already played):

    above origin at h_voo  ->  down to h_grasp (slow)  ->  close  ->  up to h_voo (slow)
    -> straight line at h_voo to above the destination  ->  down to h_release (slow)
    -> open  ->  up to h_voo (slow)

Every motion is a STRAIGHT LINE of the tip, cut into points 5 mm apart, each solved with the IK
of LW2 (the solution nearest the previous one) and sent as one joint trajectory: a joint-space
move between two points at the same height would dip in between and could hit the marks.

The maths (waypoints, IK chain, timing) is plain numpy and is unit tested; the ROS part (the
trajectory action and the gripper) is only imported when the executor is built.

Gripper:
    sim   the action /lite_gripper_traj_controller/follow_joint_trajectory on finger_joint1
          (0.0089 open, 0 closed: xarm_gazebo/LAB.md). After closing, finger_joint1 tells whether
          a mark is held (about 2-3 mm on a mark, 0 on nothing).
    real  the xArm Python SDK (pip install xarm-python-sdk), as tools/recover_joint_limit.py does:
          XArmAPI(ROBOT_IP).open_lite6_gripper() / close_lite6_gripper(). `lab real` does not offer
          the gripper services of the driver (only /ufactory/set_mode and a few others), so the
          gripper is driven over a second connection to the controller; the arm stays with
          ros2_control. No feedback: a missed grasp is not detected.
    none  no gripper (dry runs of the motions only).

Stand-alone, to test without the game:
    ros2 run lite6_challenge pick_place x1 b2 [--registration FILE] [--gripper sim|real|none]
                                              [--robot-ip IP]   (real: default $ROBOT_IP)
"""
import json
import math
import os
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime

import numpy as np

from lite6_challenge.board import Board, all_squares, rot_x_pi, rot_z, transform
from lite6_challenge.conditioning import SingularMotion, check_step, sigma_min
from lite6_challenge.session import (SafeSession, SessionError, check_speeds, inside,
                                     session_config, software_boundary)

JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
# goal not accepted (-100, ours) or INVALID_GOAL (-1, FollowJointTrajectory): refused before moving
REJECTED = (-100, -1)


# --------------------------------------------------------------------------- the plan as motions
@dataclass
class Line:
    """A straight line of the tip from wherever the previous action ended to `to` (base frame),
    the tool pointing down; its yaw about the vertical goes linearly to `yaw` (rad, board frame)."""
    to: np.ndarray
    speed: float
    label: str
    yaw: float = 0.0
    contact: bool = False       # a final approach: it ends in contact (FR-04: <= v_contacto)


@dataclass
class Turn:
    """The wrist turning to its twin solution, in place (no tip motion to speak of)."""
    label: str


@dataclass
class Grip:
    action: str                 # 'open' | 'close'
    label: str


# Tool yaws tried for each pick-and-place, in this order (deg). Both marks can be grasped at any
# yaw (the handle is a cylinder; the fingers pass 5 mm over the X's bars at any yaw: README of
# lite6_tictactoe), so the yaw is free. It matters for the arm: where joint 5 passes close to 0
# (the wrist singularity, which with the tool vertical lies right over the board), joints 4 and 6
# turn half a turn in opposite directions, and with a bad yaw joint 6 runs into its limit.
YAWS_DEG = (0, 90, -90, 45, -45, 135, -135, 180)


def home_q(board):
    """The home configuration (FR-01, T-06), rad: config home.q_deg. Fixed joint angles, so that
    home is the same configuration every time (spread < 0.5 deg per joint) and does not depend on
    the registration. None when the config only gives a Cartesian home (x, y, h)."""
    q = board.cfg.get('home', {}).get('q_deg')
    return None if q is None else np.radians(np.asarray(q, dtype=float))


def home_point(board):
    """Home (FR-01) fingertip in the base frame: of home.q_deg when given; else config home
    (x, y, h) in the board frame."""
    q = home_q(board)
    if q is not None:
        return tip_of(board, q, fk_lw1)
    hm = board.cfg.get('home', {'x': -0.10, 'y': 0.0, 'h': 0.15})
    p = np.array([float(hm['x']), float(hm['y']), float(hm['h'])])
    return board.T_base_tab[:3, :3] @ p + board.T_base_tab[:3, 3]


def home_yaw(board):
    """Tool yaw (rad, as in Line.yaw: about the vertical, from the board's x + tool yaw) of the
    home configuration; 0 for a Cartesian home."""
    q = home_q(board)
    if q is None:
        return 0.0
    R = fk_lw1(q)[:3, :3]
    B = board.T_base_tab[:3, :3]
    a = math.atan2(R[1, 0], R[0, 0]) - math.atan2(B[1, 0], B[0, 0]) - board.tool_yaw
    return math.atan2(math.sin(a), math.cos(a))


def pick_place_actions(board, origin, destination, what='', yaw_pick=0.0, yaw_place=None):
    """The actions of one pick-and-place, origin and destination as names ('x3', 'b2'). The tool
    yaw is yaw_pick at the origin and turns to yaw_place while carrying (the mark turns with the
    gripper, which does not matter for the game)."""
    yaw_place = yaw_pick if yaw_place is None else yaw_place
    return (pick_actions(board, origin, f'{what} {origin}->{destination}'.strip(), yaw_pick)
            + place_actions(board, destination, f'{what} {origin}->{destination}'.strip(), yaw_place))


def v_lift(board):
    """Speed limit of the vertical lifts (after grasping, after releasing): not an approach, so
    the velocity law does not bind them; config speeds.v_subida (default v_pico). The corner at
    the top is still taken at v_canto (apply_velocity_law)."""
    sp = board.cfg['speeds']
    return float(sp.get('v_subida', sp['v_pico']))


def pick_actions(board, origin, tag, yaw):
    hv, hg = board.h_voo, board.height('h_grasp')
    sp = board.cfg['speeds']
    v_fast, v_slow = float(sp['v_pico']), float(sp['v_contacto'])
    return [
        Line(board.point(origin, hv), v_fast, f'{tag}: above {origin}', yaw),
        Line(board.point(origin, hg), v_slow, f'{tag}: down to grasp {origin}', yaw, contact=True),
        Grip('close', f'{tag}: close on {origin}'),
        Line(board.point(origin, hv), v_lift(board), f'{tag}: lift from {origin}', yaw),
    ]


def place_actions(board, destination, tag, yaw):
    hv, hr = board.h_voo, board.height('h_release')
    sp = board.cfg['speeds']
    v_fast, v_slow = float(sp['v_pico']), float(sp['v_contacto'])
    return [
        Line(board.point(destination, hv), v_fast, f'{tag}: carry to {destination}', yaw),
        Line(board.point(destination, hr), v_slow, f'{tag}: down to release {destination}', yaw,
             contact=True),
        Grip('open', f'{tag}: release on {destination}'),
        Line(board.point(destination, hv), v_lift(board), f'{tag}: up from {destination}', yaw),
    ]


# --------------------------------------------------------------------------- IK along the lines
def tool_rotation(board, yaw=0.0):
    """Tool pointing straight down (along -z of link_base, i.e. vertical), turned about the
    vertical by the board's yaw + the tool yaw + yaw, in the base frame.

    Only the board's YAW is taken from the registration, not its tilt: the registered board is
    tilted by about 0.5 deg (measured in Gazebo too, where the board is flat: it is the forward
    kinematics against the model), and a tool tilted by that much puts the wrist singularity
    (joint 5 = 0) just where joints 4 and 6 have to turn half a turn over the board."""
    R = board.T_base_tab[:3, :3]
    board_yaw = math.atan2(R[1, 0], R[0, 0])
    return rot_z(board_yaw + board.tool_yaw + yaw) @ rot_x_pi()


def flange_target(board, tip, yaw=0.0):
    R = tool_rotation(board, yaw)
    return transform(R, np.asarray(tip, dtype=float) - R @ np.array([0.0, 0.0, board.tcp_offset]))


def tip_of(board, q, fk):
    """Tip position (base frame) of joint angles q, with the forward kinematics of LW1."""
    T = fk(q)
    return T[:3, 3] + T[:3, :3] @ np.array([0.0, 0.0, board.tcp_offset])


@dataclass
class Segment:
    """A solved Line: joint points, their times (s, from the start of the segment) and the
    sigma_min of the Jacobian at each point (FR-07 monitoring, logged)."""
    label: str
    q: list
    t: list
    sigma: list = field(default_factory=list)
    s: list = field(default_factory=list)       # fingertip path length at each point (m)
    qd: list = None                             # joint velocities at the points (velocity law)
    parts: list = None                          # the lines of a chain (apply_velocity_law)
    v: list = None                              # planned fingertip speed at the points (m/s)


class Unreachable(Exception):
    def __init__(self, label, why):
        super().__init__(f'{label}: {why}')
        self.label = label
        self.index = None
        self.singular = False
        self.sigma = None


def solve_line(board, p_from, yaw_from, line, q_start, ik, step=0.005, qdot_max=0.6, policy=None,
               fk=None):
    """IK of the points of a straight line, each nearest the previous solution.

    Points start 5 mm apart; where a joint would turn more than 0.1 rad between two points (near
    the wrist singularity joints 4 and 6 turn fast and compensate each other) the interval is
    halved, down to 5/32 mm. A jump still there at the finest step is a change of IK branch (or a
    joint limit), not a fast wrist, and the line is refused."""
    p_from, p_to = np.asarray(p_from, float), np.asarray(line.to, float)
    dist = float(np.linalg.norm(p_to - p_from))
    turn = abs(line.yaw - yaw_from)
    n = max(1, int(math.ceil(max(dist / step, turn / 0.05))))
    qs, ts, sig, ss = [], [], [], []
    state = {'q': np.asarray(q_start, float), 's': 0.0, 't': 0.0}

    def go(s1, depth):
        p = p_from + (p_to - p_from) * s1
        yaw = yaw_from + (line.yaw - yaw_from) * s1
        q = ik(flange_target(board, p, yaw), state['q'])
        if q is None:
            raise Unreachable(line.label, f'no IK solution at {np.round(p * 1000, 1)} mm (base frame)')
        dq = np.abs(q - state['q'])
        if np.max(dq) > 0.1 and depth < 5:
            mid = 0.5 * (state['s'] + s1)
            go(mid, depth + 1)
            go(s1, depth + 1)
            return
        if np.max(dq[:3]) > 0.1 or np.max(dq) > 0.6:
            raise Unreachable(line.label, f'the arm would change configuration ({math.degrees(np.max(dq)):.0f}'
                                          ' deg in one step)')
        if policy is not None:
            try:
                sig.append(check_step(state['q'], q, fk or fk_lw1, policy))
            except SingularMotion as e:
                err = Unreachable(line.label, f'near a singular configuration at '
                                              f'{np.round(p * 1000, 1)} mm: {e}')
                err.singular, err.sigma = True, e.sigma
                raise err
        ds = (s1 - state['s']) * dist
        state['t'] += max(ds / line.speed, float(np.max(dq)) / qdot_max, 0.01)
        state['q'], state['s'] = q, s1
        qs.append(q)
        ts.append(state['t'])
        ss.append(s1 * dist)

    for k in range(1, n + 1):
        go(k / n, 0)
    return Segment(line.label, qs, ts, sig, ss)


def solve_actions(board, actions, q, p, yaw, ik, policy=None):
    """Solve a list of actions from joint angles q, tip p, tool yaw; returns (solved, q, p, yaw)."""
    out = []
    for i, a in enumerate(actions):
        if isinstance(a, Line):
            try:
                seg = solve_line(board, p, yaw, a, q, ik, policy=policy)
            except Unreachable as e:
                e.index = i
                raise
            out.append(seg)
            q, p, yaw = seg.q[-1], np.asarray(a.to, float), a.yaw
        else:
            out.append(a)
    return out, q, p, yaw


Q_LIMIT_WRIST = math.pi * 0.99         # joints 4 and 6 (LW2 JOINT_LIMITS)


def wrist_twin(q):
    """The other wrist solution of the same pose: (q4 + pi, -q5, q6 + pi), with q4 and q6 brought
    into their range; None when one of them does not fit."""
    t = np.array(q, dtype=float)
    for j in (3, 5):
        a = t[j] + math.pi
        if a > Q_LIMIT_WRIST:
            a -= 2 * math.pi
        if abs(a) > Q_LIMIT_WRIST:
            return None
        t[j] = a
    t[4] = -t[4]
    return t


def turn_segment(q_from, q_to, label, qdot=0.6):
    """A joint-space move in place (the wrist turning to its twin): one point."""
    span = float(np.max(np.abs(np.asarray(q_to) - np.asarray(q_from))))
    return Segment(label, [np.asarray(q_to, float)], [max(2.0, span / qdot)])


@dataclass
class Program:
    actions: list = field(default_factory=list)      # Line / Grip, in execution order
    solved: list = field(default_factory=list)       # Segment / Grip, the same order
    step_of: list = field(default_factory=list)      # plan step of each action (None: home)
    yaws: list = field(default_factory=list)         # tool yaw chosen for each step (deg)
    q0: object = None                                # joint angles where the program starts


@dataclass
class Chain:
    """Consecutive straight lines run as ONE motion with the velocity law (apply_velocity_law)."""
    label: str
    parts: list


HOME_LABEL = 'home configuration'


def plan_program(board, steps, q0, ik, fk, yaws_deg=YAWS_DEG, policy=None, q_home='config'):
    """The whole plan solved before anything moves (FR-07), from joint angles q0 at home.

    steps: [(origin, destination, label)]. Opens the gripper first, then each pick-and-place with
    the first tool yaw of yaws_deg that the arm can do, then back home: a straight line to the
    home point and, when the line ends on another wrist solution than the home configuration
    q_home (default: config home.q_deg), a joint move in place to exactly q_home. Raises
    Unreachable with .step set (None for home) when a step has no yaw that works."""
    if isinstance(q_home, str):
        q_home = home_q(board)
    hyaw = home_yaw(board)
    prog = Program(q0=np.asarray(q0, float))
    q, p, yaw = np.asarray(q0, float), tip_of(board, q0, fk), 0.0
    prog.actions.append(Grip('open', 'open at home'))
    prog.solved.append(prog.actions[-1])
    prog.step_of.append(None)
    v_fast = float(board.cfg['speeds']['v_pico'])
    for k, (o, d, label) in enumerate(steps):
        last = k == len(steps) - 1
        tag = f'{label} {o}->{d}'.strip()
        found, first_error = None, None
        # Where joint 5 passes 0 over the board, joint 4 can run into its limit; the twin wrist
        # solution (q4 + pi) then runs the other way. So the arm may turn its wrist to the twin
        # in place before picking (never while carrying a mark), when nothing else works.
        twin = wrist_twin(q)
        starts = [(q, None)] + ([(twin, turn_segment(q, twin, f'{tag}: wrist turn before picking'))]
                                if twin is not None else [])
        for q_start, turn in starts:
            for yp in yaws_deg:
                pick = pick_actions(board, o, tag, math.radians(yp))
                try:
                    sol_p, qa, pa, ya = solve_actions(board, pick, q_start, p, yaw, ik, policy)
                except Unreachable as e:
                    first_error = first_error or str(e)
                    continue
                twin_a = wrist_twin(qa)
                place_starts = [(qa, None)] + (
                    [(twin_a, turn_segment(qa, twin_a, f'{tag}: wrist turn above {o}, holding the mark'))]
                    if twin_a is not None else [])
                for qa_start, turn_a in place_starts:
                    for yd in (yp,) + tuple(y for y in yaws_deg if y != yp):
                        place = place_actions(board, d, tag, math.radians(yd))
                        if last:
                            place.append(Line(home_point(board), v_fast, 'back to home', hyaw))
                        try:
                            sol_d, qb, pb, yb = solve_actions(board, place, qa_start, pa, ya, ik,
                                                              policy)
                        except Unreachable as e:
                            first_error = first_error or str(e)
                            continue
                        acts, sol = pick, sol_p
                        if turn is not None:
                            acts, sol = [Turn(turn.label)] + acts, [turn] + sol
                        if turn_a is not None:
                            acts, sol = acts + [Turn(turn_a.label)], sol + [turn_a]
                        found = (acts + place, sol + sol_d, (yp, yd), (qb, pb, yb))
                        break
                    if found:
                        break
                if found:
                    break
            if found:
                break
        if not found:
            e = Unreachable(tag, 'no tool yaw works; first problem: ' + str(first_error))
            e.step = k
            raise e
        acts, sol, yy, (q, p, yaw) = found
        prog.actions += acts
        prog.solved += sol
        prog.step_of += [None if getattr(a, 'label', '') == 'back to home' else k for a in acts]
        prog.yaws.append(yy)
    if not steps:
        acts = [Line(home_point(board), v_fast, 'back to home', hyaw)]
        sol, *_ = solve_actions(board, acts, q, p, yaw, ik, policy)
        prog.actions += acts
        prog.solved += sol
        prog.step_of.append(None)
    if q_home is not None:
        last_q = next(x.q[-1] for x in reversed(prog.solved) if isinstance(x, Segment))
        seg = home_config_segment(last_q, q_home)
        if seg is not None:
            prog.actions.append(Turn(HOME_LABEL))
            prog.solved.append(seg)
            prog.step_of.append(None)
    return prog


def plan_return(board, place, q0, ik, fk, yaws_deg=YAWS_DEG, policy=None, q_home='config',
                label='return the mark'):
    """Program that puts a mark HELD in the gripper back on `place` (its supply place, or any
    cell): from q0 (at home), straight to above the place at h_voo, down slowly to h_release,
    open, up, back to home, into the home configuration. Raises Unreachable when no tool yaw
    works. The plan step of every action is 0."""
    if isinstance(q_home, str):
        q_home = home_q(board)
    hyaw = home_yaw(board)
    v_fast = float(board.cfg['speeds']['v_pico'])
    p0 = tip_of(board, q0, fk)
    first = None
    for y in yaws_deg:
        acts = place_actions(board, place, f'{label} to {place}', math.radians(y))
        acts.append(Line(home_point(board), v_fast, 'back to home', hyaw))
        try:
            sol, q, _, _ = solve_actions(board, acts, np.asarray(q0, float), p0, hyaw, ik, policy)
        except Unreachable as e:
            first = first or str(e)
            continue
        prog = Program(actions=list(acts), solved=list(sol), step_of=[0] * len(acts), yaws=[(y, y)],
                       q0=np.asarray(q0, float))
        if q_home is not None:
            seg = home_config_segment(q, q_home)
            if seg is not None:
                prog.actions.append(Turn(HOME_LABEL))
                prog.solved.append(seg)
                prog.step_of.append(None)
        return prog
    e = Unreachable(f'{label} to {place}', 'no tool yaw works; first problem: ' + str(first))
    e.step = 0
    raise e


def velocity_settings(board):
    sp = board.cfg['speeds']
    return {'v_pico': float(sp['v_pico']), 'v_contacto': float(sp['v_contacto']),
            'a_max': float(sp.get('a_max', 0.25)), 'qdot_max': float(sp.get('qdot_max', 0.6)),
            'settle': float(sp.get('settle', 0.008)),
            'fator_contacto': float(sp.get('fator_contacto', 0.95)),
            'v_canto': float(sp.get('v_canto', sp['v_contacto']))}


def apply_velocity_law(prog, board, fk=None):
    """The velocity law (trajectory.py, FR-04) on a solved Program: every run of consecutive
    straight lines between two gripper actions (or joint moves in place) becomes ONE Chain
    segment, timed with the speed profile along the fingertip path: it starts and ends at rest
    and does not stop at the corners (above the place, the transit arrives already at v_contacto
    and the descent goes on at that speed). Each chain carries its joint velocities (for a cubic
    interpolation in the controller) and its parts (label, first and last point, final approach
    or not, limit) for the log and T-05."""
    from lite6_challenge.trajectory import (enforce_monotonic_decrease, interval_times,
                                            joint_velocities, speed_limits_profile)
    fk = fk or fk_lw1
    vs = velocity_settings(board)
    out = Program(yaws=prog.yaws, q0=prog.q0)
    q_prev = None if prog.q0 is None else np.asarray(prog.q0, float)
    i, n = 0, len(prog.solved)
    while i < n:
        a, item = prog.actions[i], prog.solved[i]
        if not isinstance(a, Line):
            out.actions.append(a)
            out.solved.append(item)
            out.step_of.append(prog.step_of[i])
            if isinstance(item, Segment):
                q_prev = np.asarray(item.q[-1], float)
            i += 1
            continue
        j = i
        while j < n and isinstance(prog.actions[j], Line):
            j += 1
        lines, segs = prog.actions[i:j], prog.solved[i:j]
        q0 = q_prev if q_prev is not None else np.asarray(segs[0].q[0], float)
        Q, S, VL, parts, sig = [q0], [0.0], [0.0], [], []
        p_start = tip_of(board, q0, fk)
        d_prev = None
        for ln, sg in zip(lines, segs):
            base = S[-1]
            i0 = len(Q)
            d = np.asarray(ln.to, float) - p_start
            if len(Q) > 1:                      # a corner: the smaller of the two limits, and a
                VL[-1] = min(VL[-1], ln.speed)  # real change of direction at most at v_canto
                nd, np_ = np.linalg.norm(d), np.linalg.norm(d_prev)
                # (not into a final approach: there the corner is taken at the final speed, set by
                # `settle` below; a lower corner would make the speed rise again: not monotonic)
                if nd > 1e-6 and np_ > 1e-6 and (d @ d_prev) / (nd * np_) < math.cos(math.radians(20)) \
                        and not ln.contact:
                    VL[-1] = min(VL[-1], vs['v_canto'])
            if np.linalg.norm(d) > 1e-6:
                d_prev = d
            p_start = np.asarray(ln.to, float)
            for qq, ss in zip(sg.q, sg.s or np.linspace(0, 1, len(sg.q))):
                Q.append(np.asarray(qq, float))
                S.append(base + float(ss))
                VL.append(ln.speed)
            sig += list(sg.sigma)
            parts.append({'acao': ln.label, 'i0': i0 - 1, 'i1': len(Q) - 1, 'contacto': ln.contact,
                          'v_max': ln.speed})
        Q, S, VL = np.array(Q), np.array(S), np.array(VL)
        # the real arm follows the command ~0.1 s late and brakes more softly: the transit reaches
        # v_contacto `settle` before the top of each final approach, so that the arm is already
        # down to v_contacto when the descent starts (measured on the Lite 6)
        # final approaches are commanded at fator_contacto * v_contacto: the real arm tracks with
        # bumps of 1-2 mm/s, and the measured speed must stay <= v_contacto + 5 % (PR-04 target)
        for k, pt in enumerate(parts):
            if pt['contacto']:
                v_fin = pt['v_max'] * vs['fator_contacto']
                VL[pt['i0'] + 1:pt['i1'] + 1] = np.minimum(VL[pt['i0'] + 1:pt['i1'] + 1], v_fin)
                if k > 0:               # from the last point at least `settle` before the corner
                    corner = S[pt['i0']]
                    first = max(0, int(np.searchsorted(S, corner - vs['settle'], side='right')) - 1)
                    VL[first:pt['i0'] + 1] = np.minimum(VL[first:pt['i0'] + 1], v_fin)
        v = speed_limits_profile(S, VL, vs['a_max'])
        dt = interval_times(S, v, Q, vs['qdot_max'])
        # monotonic decrease from the transit peak to the start of each final approach
        ranges = []
        for k, pt in enumerate(parts):
            if pt['contacto'] and k > 0:
                lo = parts[k - 1]['i0']
                seg_v = np.where(dt[lo:pt['i0']] > 0, np.diff(S)[lo:pt['i0']] / dt[lo:pt['i0']], 0)
                peak = lo + int(np.argmax(seg_v)) if len(seg_v) else lo
                ranges.append((peak, pt['i1']))
        dt = enforce_monotonic_decrease(S, dt, ranges)
        T = np.concatenate([[0.0], np.cumsum(dt)])
        for pt in parts:
            pt['t0'], pt['t1'] = round(float(T[pt['i0']]), 4), round(float(T[pt['i1']]), 4)
        qd = joint_velocities(Q, T)
        label = ' | '.join(ln.label for ln in lines)
        seg = Segment(label, list(Q[1:]), list(T[1:]), sig, list(S[1:]), list(qd[1:]), parts,
                      list(v[1:]))
        steps = [prog.step_of[k] for k in range(i, j)]
        out.actions.append(Chain(label, parts))
        out.solved.append(seg)
        out.step_of.append(next((st for st in steps if st is not None), None))
        q_prev = Q[-1]
        i = j
    return out


def home_config_segment(q_from, q_home, qdot=0.6, tol=1e-6):
    """A joint move from q_from (at the home point) to exactly the home configuration; None when
    already there. Usually a few hundredths of a degree; half a turn of joints 4 and 6 when the
    line ended on the twin wrist solution."""
    span = float(np.max(np.abs(np.asarray(q_home, float) - np.asarray(q_from, float))))
    if span < tol:
        return None
    return Segment(HOME_LABEL, [np.asarray(q_home, float)], [max(0.3, span / qdot)])


def outside_boundary(board, prog, box, fk):
    """First planned fingertip point of a Program outside the TCP boundary box (m):
    (label, step, point) or None."""
    for i, item in enumerate(prog.solved):
        if not isinstance(item, Segment):
            continue
        for q in item.q:
            p = tip_of(board, q, fk)
            if not inside(box, p):
                return item.label, prog.step_of[i], p
    return None


def joint_move_time(board, q0, q1, fk, v_tip_max, qdot_max=0.35, t_min=3.0, n=60):
    """Duration of a joint-space move q0 -> q1 (joints interpolated linearly by the controller)
    such that no joint turns faster than qdot_max and the fingertip and the flange do not go
    faster than v_tip_max on average: the reduced mode limits the TCP speed, and a joint move
    with the arm stretched out can easily exceed it."""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    length = 0.0
    prev = None
    for k in range(n + 1):
        T = fk(q0 + (q1 - q0) * k / n)
        pts = (T[:3, 3], T[:3, 3] + T[:3, :3] @ np.array([0.0, 0.0, board.tcp_offset]))
        if prev is not None:
            length += max(float(np.linalg.norm(a - b)) for a, b in zip(pts, prev))
        prev = pts
    return max(t_min, float(np.max(np.abs(q1 - q0))) / qdot_max, length / v_tip_max)


def _samples(samples, t0, source):
    """samples: (t, q[, finger[, qd]]) tuples -> dict of lists; qd (measured joint velocities,
    rad/s) when the source gives them."""
    t = [round(s[0] - t0, 4) for s in samples]
    q = [[round(float(v), 6) for v in s[1]] for s in samples]
    g = [None if len(s) < 3 or s[2] is None else round(float(s[2]), 6) for s in samples]
    out = {'fonte': source, 't': t, 'q': q, 'garra': g, 'n': len(t)}
    if samples and len(samples[0]) > 3:
        out['qd'] = [[round(float(v), 6) for v in s[3]] for s in samples]
    return out


def joint_log(header, samples, t0, trace, samples_ros=None, source='/joint_states'):
    """The joint log of one plan as a dict (written as JSON): header fields, the segments
    (commanded trajectory, start/end times, return codes) and the measured samples, times in s
    from t0. On the real arm `samples` are the MEASURED joint positions and velocities polled
    from the controller (SDK get_joint_states, ~100 Hz) and samples_ros those of /joint_states
    (10 Hz there), kept for comparison."""
    out = dict(header)
    out.update({'segmentos': trace, 'amostras': _samples(samples, t0, source)})
    if samples_ros is not None:
        out['amostras_joint_states'] = _samples(samples_ros, t0, '/joint_states')
    return out


def ik_lw2(T, q_near):
    """The IK of LW2: all solutions, then the one nearest q_near within the joint limits."""
    from lite6_ik.inverse_kinematics import inverse_kinematics, select_solution
    sols = inverse_kinematics(T)
    if not sols:
        return None
    # Every wrist solution has a twin (q4 + pi, -q5, q6 + pi) with the same pose. Offering both
    # lets select_solution keep the branch continuous when joint 5 passes through 0 (the wrist
    # singularity) instead of jumping half a turn in joints 4 and 6.
    sols = list(sols) + [np.array([s[0], s[1], s[2], s[3] + math.pi, -s[4], s[5] + math.pi])
                         for s in sols]
    q = select_solution(sols, q_near)
    return None if q is None else np.asarray(q, dtype=float)


def fk_lw1(q):
    from lite6_kinematics.forward_kinematics import forward_kinematics
    return forward_kinematics(q)


def make_result(**kw):
    """lite6_galo's Resultado when that package is there, else a stand-in with the same fields
    (so lite6_challenge does not depend on lite6_galo)."""
    try:
        from lite6_galo.plan import Resultado
    except ImportError:
        from types import SimpleNamespace
        base = dict(ok=False, moveu=False, motivo='', passo=None, robo={})
        base.update(kw)
        return SimpleNamespace(**base)
    return Resultado(**kw)


def steps_from_plan(plano):
    """lite6_galo Passos -> [(origin, destination, label)]."""
    return [(p.origem, p.destino, f'{p.tipo} {p.marca}') for p in plano]


# --------------------------------------------------------------------------- the ROS executor
STOPPED = -200          # our code: the goal was cancelled by the operator stop (FR-08)
SINGULAR = -201         # our code: aborted by the runtime conditioning monitor (FR-07)
OPERATOR_TOPIC = '/lite6_galo/operador'      # std_msgs/String: 'parar' | 'reativar'


def log_config(board):
    lg = dict(board.cfg.get('log', {}))
    lg.setdefault('joints', True)
    lg.setdefault('folder', '~/shared/logs/juntas')
    lg.setdefault('real_source', 'sdk')      # real arm: 'sdk' (get_joint_states polled) or 'joint_states'
    lg.setdefault('sdk_rate_hz', 100.0)
    return lg


def safety_policy(board):
    """The `safety` section of the config, with defaults."""
    s = dict(board.cfg.get('safety', {}))
    s.setdefault('sigma_abort', 0.02)
    s.setdefault('singular_policy', 'direcional')
    s.setdefault('max_singular_projection', 0.2)
    s.setdefault('stop_robot_state', False)
    return s


class ExecutorRobo:
    """The executor of lite6_galo on the Lite 6 (Gazebo with `lab sim`/`lab sim-lite`, or the real arm
    with `lab real`).

    Start-up (FR-01): the safe session is opened (session.py: on the real arm errors cleared,
    motion enabled, reduced mode and TCP boundary set and read back; in Gazebo only the checks of
    the planner) and the arm goes to the home configuration. Pass sessao=False to skip both.

    Safety (FR-07, FR-08):
      * every point of every planned line is checked for conditioning before anything moves
        (conditioning.check_step, config `safety`), and the measured joints are monitored while
        moving: a singular configuration ahead aborts the motion;
      * parar() (from the GUI, Ctrl+C in the terminal, or `ros2 run lite6_challenge operador parar`)
        cancels the motion in progress within one control period and latches: nothing moves until
        reativar();
      * after any fault once the arm has moved (controller error, failed grasp, singular abort),
        the arm retreats to home: straight up to the flight height, then straight to home.
    A node spins in a background thread, so stops and joint states are handled at any time.
    """

    nome = 'robo'

    def __init__(self, registration=None, gripper='sim', config=None, board_world=None,
                 action='/lite6_traj_controller/follow_joint_trajectory', move_home_speed=0.35,
                 robot_ip=None, sessao=True, real=None):
        import threading

        import rclpy
        from ament_index_python.packages import get_package_share_directory
        from control_msgs.action import FollowJointTrajectory
        from rclpy.action import ActionClient
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String

        self._rclpy, self._FJT = rclpy, FollowJointTrajectory
        config = config or os.path.join(get_package_share_directory('lite6_challenge'), 'config',
                                        'challenge.yaml')
        if registration:
            self.board = Board.load(config, registration)
            if not self.board.registered:
                raise SystemExit(f'registration file not found: {registration}')
        else:
            self.board = Board.load(config)
            if board_world:
                from lite6_challenge.goto_square import board_in_base_from_world
                self.board.T_base_tab = board_in_base_from_world(*board_world)
        self.policy = safety_policy(self.board)
        try:
            check_speeds(self.board)            # v_pico, v_contacto within the reduced mode
        except SessionError as e:
            raise SystemExit(f'config refused: {e}')
        self.log_cfg = log_config(self.board)
        self.real = (gripper == 'real') if real is None else bool(real)
        self.robot_ip = robot_ip or os.environ.get('ROBOT_IP')
        self.registration, self.gripper_kind = registration, gripper
        self.move_home_speed = move_home_speed
        self.nome = f'robo ({gripper})'
        self.sdk = None

        # operator stop (FR-08): an event any thread can set; latched until reativar()
        self._stop = threading.Event()
        self.parado = False
        self._t_stop = None
        self._lock = threading.Lock()

        self._own_rclpy = not rclpy.ok()
        if self._own_rclpy:
            rclpy.init()
        self.node = Node('lite6_galo_executor')
        self.q, self.finger, self.t_js = None, None, None
        self._rec, self._trace = None, None     # joint log of the plan in progress (T-03, T-05)
        # a mark held in the gripper (closed on it and not yet opened): set after a successful
        # close, cleared after an open. While it is set, no new plan runs (its first action opens
        # the gripper at home and would drop the mark there): devolver_marca() puts it back on its
        # place, or garra_esvaziada() after the operator took it out by hand.
        self.marca_na_garra = None
        # known gripper state: True open, False closed (or closing), None unknown (start-up): the
        # 'open at home' that starts every plan is skipped when the gripper is known to be open
        self.garra_aberta = None

        def on_js(msg):
            pos = dict(zip(msg.name, msg.position))
            if 'finger_joint1' in pos:
                self.finger = pos['finger_joint1']
            if all(n in pos for n in JOINT_NAMES):
                with self._lock:
                    self.q = np.array([pos[n] for n in JOINT_NAMES])
                    self.t_js = time.monotonic()
                    if self._rec is not None:
                        self._rec.append((self.t_js, self.q, self.finger))

        def on_operator(msg):
            cmd = msg.data.strip().lower()
            if cmd == 'parar':
                self.parar('topic')
            elif cmd == 'reativar':
                self.reativar()

        self.node.create_subscription(JointState, '/joint_states', on_js, 50)
        self.node.create_subscription(String, OPERATOR_TOPIC, on_operator, 10)
        self.arm = ActionClient(self.node, FollowJointTrajectory, action)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()
        import atexit
        atexit.register(self.fechar)        # play/gui/pick_place all end cleanly

        self._wait(lambda: self.q is not None, 10.0, '/joint_states')
        if not self.arm.wait_for_server(timeout_sec=15.0):
            raise SystemExit(f'no trajectory controller on {action}: is `lab sim` / `lab real` running?')

        self.set_state = None
        if self.policy['stop_robot_state']:
            from xarm_msgs.srv import SetInt16
            self._SetInt16 = SetInt16
            self.set_state = self.node.create_client(SetInt16, '/ufactory/set_state')
            self.set_mode = self.node.create_client(SetInt16, '/ufactory/set_mode')
            if not self.set_state.wait_for_service(timeout_sec=3.0):
                self.set_state = None       # simulation: the cancel alone stops the arm

        if gripper == 'sim':
            self.grip_action = ActionClient(self.node, FollowJointTrajectory,
                                            '/lite_gripper_traj_controller/follow_joint_trajectory')
            if not self.grip_action.wait_for_server(timeout_sec=10.0):
                raise SystemExit('no gripper controller in the simulation (/lite_gripper_traj_controller):'
                                 ' was it started with the gripper (lab sim-lite)?')
        elif gripper == 'real':
            ip = robot_ip or os.environ.get('ROBOT_IP')
            if not ip:
                raise SystemExit('gripper real: give --robot-ip or set ROBOT_IP (in .env)')
            try:
                from xarm.wrapper import XArmAPI
            except ImportError:
                raise SystemExit('gripper real needs the xArm SDK: pip install xarm-python-sdk '
                                 '(again after `lab nuke`/a new container)')
            self.sdk = XArmAPI(ip, is_radian=True)
            if not self.sdk.connected:
                raise SystemExit(f'could not connect to the controller at {ip} for the gripper')
        elif gripper != 'none':
            raise SystemExit("gripper must be 'sim', 'real' or 'none'")

        # joint log source on the real arm: /joint_states comes at only 10 Hz from `lab real` (also
        # with report_type:=dev), too coarse for T-05; the controller's real-time report (port
        # 30003, about 100 Hz) is read over one more SDK connection, only for the log
        self.sdk_rec, self._rec_sdk = None, None
        if self.real and self.log_cfg['joints'] and self.log_cfg['real_source'] == 'sdk':
            self._open_sdk_recorder()

        # home (FR-01): a fixed configuration; the planner keeps every fingertip point inside the
        # same boundary that the controller gets in the safe session
        self.q_home = home_q(self.board)
        if self.q_home is None:
            self.q_home = ik_lw2(flange_target(self.board, home_point(self.board)), self._q_now())
            if self.q_home is None:
                raise SystemExit('home has no IK solution: check `home` in the config')
        self.home_tip = home_point(self.board)
        self.fronteira = software_boundary(self.board, self.home_tip)
        self.sessao, self.home_inicial = None, None
        if sessao:
            self.sessao = self.abrir_sessao()
            self.home_inicial = self.ir_para_home('start-up')
            if not self.home_inicial['ok']:
                raise SystemExit(f'could not reach home at start-up: {self.home_inicial["mensagem"]}')
            if self.sessao.get('fronteira_adiada'):
                try:
                    self.sessao['fronteira_em_home'] = self._session.ligar_fronteira()
                    self.sessao['fronteira_adiada'] = False
                except SessionError as e:
                    raise SystemExit(f'safe session: TCP boundary NOT switched on at home: {e}')

    # -- plumbing -----------------------------------------------------------------------------
    def _spin(self, seconds):
        time.sleep(seconds)             # the background thread spins

    def _wait(self, cond, timeout, what):
        end = time.monotonic() + timeout
        while not cond():
            if time.monotonic() > end:
                raise SystemExit(f'timed out waiting for {what}')
            time.sleep(0.02)

    def _q_now(self):
        with self._lock:
            return None if self.q is None else self.q.copy()

    def _rel(self):
        """Seconds since the start of the joint log of this plan (None when not logging)."""
        t0 = getattr(self, '_rec_t0', None)
        return None if self._trace is None or t0 is None else round(time.monotonic() - t0, 4)

    def _move(self, seg, kind='linha', step=None, monitor='default', info=None):
        """Send one solved segment and log it (commanded points, start/end times, return code).
        kind 'linha' (a Cartesian line, monitored for conditioning: FR-07) or 'junta' (a joint
        move in place: the wrist turning to its twin or into the home configuration; no Cartesian
        motion is commanded, so the conditioning monitor does not apply)."""
        if monitor == 'default':
            monitor = self._runtime_monitor() if kind == 'linha' else None
        t_start = self._rel()
        code = self._send(self.arm, JOINT_NAMES, seg.q, seg.t, monitor=monitor, info=info,
                          velocities=getattr(seg, 'qd', None))
        if self._trace is not None:
            entry = {'acao': seg.label, 'passo': step, 'tipo': kind,
                     't_inicio': t_start, 't_fim': self._rel(), 'codigo': code,
                     'comandado': {'t': [round(float(t), 4) for t in seg.t],
                                   'q': [[round(float(v), 6) for v in q] for q in seg.q]}}
            if getattr(seg, 'parts', None):     # the lines of a chain: T-05 finds the final approach
                entry['partes'] = [{k: pt[k] for k in ('acao', 'contacto', 'v_max', 't0', 't1')}
                                   for pt in seg.parts]
            self._trace.append(entry)
        return code

    @staticmethod
    def _wait_future(fut, timeout):
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.005)
        return fut.done()

    def _send(self, client, names, points, times, extra_s=10.0, monitor=None, info=None,
              velocities=None):
        """One FollowJointTrajectory goal; returns the controller's error_code (0 = ok), STOPPED
        when the operator stopped it, or SINGULAR when the conditioning monitor aborted it.

        While it runs: the operator stop is checked every 10 ms (FR-08), and with `monitor`
        (a function q -> None or a reason) the measured joints are checked too (FR-07)."""
        from builtin_interfaces.msg import Duration
        from trajectory_msgs.msg import JointTrajectoryPoint
        if self._stop.is_set():
            return STOPPED
        goal = self._FJT.Goal()
        goal.trajectory.joint_names = list(names)
        for k, (q, t) in enumerate(zip(points, times)):
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in np.atleast_1d(q)]
            if velocities is not None:          # cubic interpolation through the velocity law
                pt.velocities = [float(v) for v in np.atleast_1d(velocities[k])]
            sec = int(t)
            pt.time_from_start = Duration(sec=sec, nanosec=int((t - sec) * 1e9))
            goal.trajectory.points.append(pt)
        fut = client.send_goal_async(goal)
        if not self._wait_future(fut, 10.0):
            return -100
        handle = fut.result()
        if handle is None or not handle.accepted:
            return -100
        res = handle.get_result_async()
        end = time.monotonic() + times[-1] + extra_s
        last_check = 0.0
        while not res.done():
            if time.monotonic() > end:
                handle.cancel_goal_async()
                return -101
            reason = None
            if self._stop.is_set():
                reason = 'stop'
            elif monitor is not None and time.monotonic() - last_check > 0.02:
                last_check = time.monotonic()
                q = self._q_now()
                why = monitor(q) if q is not None else None
                if why:
                    reason = why
            if reason:
                t_cancel = time.monotonic()
                handle.cancel_goal_async()
                still = self._wait_still(3.0)
                if info is not None:
                    info['cancelado_em'] = round(t_cancel - (self._t_stop or t_cancel), 3)
                    info['parado_em_s'] = round(still - (self._t_stop or t_cancel), 3) if still else None
                    if reason != 'stop':
                        info['monitor'] = reason
                return STOPPED if reason == 'stop' else SINGULAR
            time.sleep(0.01)
        return int(res.result().result.error_code)

    def _wait_still(self, timeout, tol=0.002):
        """Time when the measured joints stopped changing (max step < tol rad over 50 ms)."""
        end = time.monotonic() + timeout
        prev = self._q_now()
        while time.monotonic() < end:
            time.sleep(0.05)
            q = self._q_now()
            if prev is not None and q is not None and np.max(np.abs(q - prev)) < tol:
                return time.monotonic()
            prev = q
        return None

    def _runtime_monitor(self, strict=False):
        """FR-07 at run time: abort if the measured configuration is singular and the arm is moving
        in a way the policy refuses. With strict, any sigma_min below sigma_abort aborts."""
        pol = dict(self.policy)
        if strict:
            pol['singular_policy'] = 'estrito'
        state = {'q': None, 'min': float('inf')}

        def monitor(q):
            # compare with the last configuration at least 0.1 deg away, so that the twist is a
            # motion and not measurement noise
            prev = state['q']
            if prev is None:
                state['q'] = q
                return None
            if np.max(np.abs(q - prev)) < 0.002:
                return None
            state['q'] = q
            try:
                s = check_step(prev, q, fk_lw1, pol)
                state['min'] = min(state['min'], s)
            except SingularMotion as e:
                state['min'] = min(state['min'], e.sigma)
                return f'conditioning monitor: {e}'
            return None
        monitor.state = state
        return monitor

    def _gripper(self, action):
        """Open or close; returns (ok, message)."""
        g = self.board.cfg.get('gripper', {})
        if self.gripper_kind == 'none':
            return True, ''
        if self._stop.is_set():
            return False, 'stopped by the operator'
        if self.gripper_kind == 'sim':
            target = float(g.get('open', 0.0089)) if action == 'open' else float(g.get('closed', 0.0))
            code = self._send(self.grip_action, ['finger_joint1'], [target], [float(g.get('time', 1.0))])
            self._spin(0.3)
            # closing on a mark ends with a code != 0 (the fingers stop on it): judged by the gap below
            if action == 'close':
                if self.finger is None or self.finger < float(g.get('grasp_min', 0.0012)):
                    return False, f'nothing between the fingers (finger_joint1 = {self.finger})'
            elif self.finger is not None and self.finger < 0.5 * float(g.get('open', 0.0089)):
                return False, f'the gripper did not open (finger_joint1 = {self.finger}, code {code})'
            return True, ''
        code = self.sdk.open_lite6_gripper() if action == 'open' else self.sdk.close_lite6_gripper()
        if code != 0:
            return False, f'{action}_lite6_gripper returned {code}'
        self._spin(float(g.get('time', 1.0)))
        if action == 'open':
            self.sdk.stop_lite6_gripper()       # open: power off the gripper (closed stays powered)
        return True, ''

    # -- safe session and home (FR-01) ------------------------------------------------------------
    def abrir_sessao(self):
        """FR-01: open the safe session; returns the report. On the real arm through the SDK
        (session.SafeSession); in Gazebo there is no controller to configure, and only the
        planner's checks apply (speeds within the reduced mode, TCP boundary)."""
        box_mm = [round(v * 1000.0, 1) for v in self.fronteira]
        if not self.real:
            rep = {'modo': 'simulacao', 'aberta': True, 'fronteira_tcp_software_mm': box_mm,
                   'nota': 'Gazebo: no controller session; speeds checked against the reduced mode '
                           'and every planned fingertip point against the TCP boundary'}
            print(f'safe session (simulation): planner checks only, TCP boundary {box_mm} mm')
            return rep
        sdk = self.sdk
        if sdk is None:
            if not self.robot_ip:
                raise SystemExit('real arm: give --robot-ip or set ROBOT_IP (in .env) for the safe session')
            try:
                from xarm.wrapper import XArmAPI
            except ImportError:
                raise SystemExit('the safe session needs the xArm SDK: pip install --break-system-packages '
                                 'xarm-python-sdk (again after a new container)')
            sdk = self.sdk = XArmAPI(self.robot_ip, is_radian=True)
            if not sdk.connected:
                raise SystemExit(f'could not connect to the controller at {self.robot_ip}')
        try:
            self._session = SafeSession(sdk, self.board, self.home_tip)
            rep = self._session.open()
        except SessionError as e:
            raise SystemExit(f'safe session NOT opened, nothing will move: {e}')
        rep['fronteira_tcp_software_mm'] = box_mm
        return rep

    def _home_check(self, settle=2.0):
        """The measured configuration once the arm is still, against the home configuration (T-06)."""
        self._wait_still(settle)
        q = self._q_now()
        d = np.degrees(q - self.q_home)
        return {'q_graus': [round(float(v), 3) for v in np.degrees(q)],
                'desvio_graus': [round(float(v), 3) for v in d],
                'desvio_max_graus': round(float(np.max(np.abs(d))), 3)}

    def ir_para_home(self, motivo=''):
        """Go to the home configuration (start-up, after reativar()); returns a report."""
        out = {'motivo': motivo, 'segmentos': []}
        ok, dt, msg = self.recuar_para_home(out)
        out.update({'ok': ok, 'tempo_s': round(dt, 2), 'mensagem': msg})
        if ok:
            out.update(self._home_check())
            print(f'home ({motivo}): {msg} in {dt:.1f} s; joints {out["q_graus"]} deg, '
                  f'max deviation {out["desvio_max_graus"]:.3f} deg')
        return out

    def na_home(self, q=None, tol_deg=0.1):
        q = self._q_now() if q is None else q
        return q is not None and float(np.max(np.abs(np.degrees(q - self.q_home)))) < tol_deg

    # -- operator stop (FR-08) -----------------------------------------------------------------
    def parar(self, origem='operador'):
        """Stop all motion now and stay stopped until reativar(). Safe from any thread."""
        if not self._stop.is_set():
            self._t_stop = time.monotonic()
            self._stop.set()
        self.parado = True
        self.origem_paragem = origem
        if self.set_state is not None:          # also stop the controller itself (state 4)
            self.set_state.call_async(self._SetInt16.Request(data=4))

    def reativar(self):
        """Explicit re-enable after a stop. Does not move: the next command (or recuar_para_home)
        does, starting with a retreat to home."""
        if self.set_state is not None:
            self.set_mode.call_async(self._SetInt16.Request(data=1))
            time.sleep(0.2)
            self.set_state.call_async(self._SetInt16.Request(data=0))
            time.sleep(0.2)
        self._stop.clear()
        self.parado = False
        self._t_stop = None

    # -- retreat to home (FR-01, FR-07) ------------------------------------------------------------
    def _retreat_program(self, q0):
        """Lines from the arm's current pose to home: straight up to the flight height (only if
        below it and the tool is vertical), then straight to home. None if it cannot be planned."""
        b = self.board
        F = fk_lw1(q0)
        tip = F[:3, 3] + F[:3, :3] @ np.array([0.0, 0.0, b.tcp_offset])
        vertical = F[:3, 2] @ np.array([0.0, 0.0, -1.0]) > math.cos(math.radians(5))
        if not vertical:
            return None
        inv = np.linalg.inv(b.T_base_tab)
        h_now = float((inv @ np.r_[tip, 1.0])[2])
        R = F[:3, :3]
        yaw_now = math.atan2(R[1, 0], R[0, 0]) - math.atan2(b.T_base_tab[1, 0], b.T_base_tab[0, 0]) \
            - b.tool_yaw
        yaw_now = math.atan2(math.sin(yaw_now), math.cos(yaw_now))
        sp = b.cfg['speeds']
        lines = []
        if h_now < b.h_voo - 0.002:
            up = tip + (b.T_base_tab[:3, :3] @ np.array([0.0, 0.0, b.h_voo - h_now]))
            lines.append(Line(up, float(sp['v_contacto']), 'retreat: straight up', yaw_now))
        lines.append(Line(home_point(b), float(sp['v_pico']), 'retreat: to home', home_yaw(b)))
        try:
            sol, *_ = solve_actions(b, lines, q0, tip, yaw_now, ik_lw2, self.policy)
        except Unreachable:
            return None
        prog = apply_velocity_law(Program(actions=list(lines), solved=list(sol),
                                          step_of=[None] * len(lines), q0=np.asarray(q0, float)), b)
        return prog.solved

    def recuar_para_home(self, robo=None):
        """Back to the home configuration after a fault (FR-07), after reativar() or at start-up;
        returns (ok, seconds, message). From below the flight height with the tool vertical:
        straight up, straight to the home point, then into the home configuration; otherwise
        (tool not vertical, or nothing plannable) one joint move."""
        t0 = time.monotonic()
        q0 = self._q_now()
        if q0 is None:
            return False, 0.0, 'no joint states'
        if self.na_home(q0):
            return True, 0.0, 'already at home'
        if np.linalg.norm(tip_of(self.board, q0, fk_lw1) - self.home_tip) < 0.005:
            segs = [(home_config_segment(q0, self.q_home), 'junta')]
        else:
            sol = self._retreat_program(q0)
            if sol is None:                 # not vertical or not plannable: joint-space move
                v_tip = 0.5 * float(session_config(self.board)['reduced_tcp_speed'])
                t = joint_move_time(self.board, q0, self.q_home, fk_lw1, v_tip, self.move_home_speed)
                segs = [(Segment('retreat: joint move to home', [self.q_home], [t]), 'junta')]
            else:
                segs = [(x, 'linha') for x in sol]
                last = home_config_segment(sol[-1].q[-1], self.q_home)
                if last is not None:
                    segs.append((last, 'junta'))
        for seg, kind in segs:
            if seg is None:
                continue
            code = self._move(seg, kind)
            if robo is not None:
                robo['segmentos'].append({'acao': seg.label, 'q_fim': [float(v) for v in seg.q[-1]],
                                          'codigo': code})
            if code != 0:
                return False, time.monotonic() - t0, f'{seg.label}: code {code}'
        return True, time.monotonic() - t0, 'at home'

    # -- the contract ---------------------------------------------------------------------------
    def executar(self, plano):
        Resultado = make_result
        t0 = time.monotonic()
        robo = {'executor': self.nome, 'registo': self.registration, 'segmentos': [],
                'politica_singular': self.policy['singular_policy'],
                'sigma_abort': self.policy['sigma_abort']}
        if self._stop.is_set():
            return Resultado(ok=False, moveu=False, motivo='stopped by the operator: re-enable first',
                             robo=robo)
        if self.marca_na_garra is not None:
            m = self.marca_na_garra
            return Resultado(ok=False, moveu=False, robo=robo, motivo=(
                f'the gripper still holds the {m["marca"]} mark taken from {m["origem"]}: put it back '
                f'first (devolver_marca) or take it out by hand and confirm (garra_esvaziada)'))
        self._rec_start()
        try:
            r = self._executar(plano, robo, t0)
        except KeyboardInterrupt:           # Ctrl+C in the terminal is an operator stop
            self.parar('Ctrl+C')
            r = Resultado(ok=False, moveu=True, motivo='stopped by the operator (Ctrl+C)', robo=robo)
        finally:
            samples, trace, samples_ros = self._rec_stop()
        if r.moveu:
            self._rec_save(robo, plano, samples, trace, r, samples_ros)
        return r

    # -- joint log (T-03, T-05, T-06) ------------------------------------------------------------
    def _open_sdk_recorder(self):
        """Measured joints at ~100 Hz on the real arm: a thread polls get_joint_states() over one
        more SDK connection. (The controller's real-time report, port 30003, sends the TARGET
        angles in servo mode, not the measured ones: it matched the commanded points to 1e-6 rad.)"""
        import threading
        if not self.robot_ip:
            print('joint log: no ROBOT_IP, logging /joint_states (10 Hz) only')
            return
        try:
            from xarm.wrapper import XArmAPI
            rec = XArmAPI(self.robot_ip, is_radian=True)
            code, st = rec.get_joint_states(is_radian=True)
        except Exception as e:                  # the log must never stop the game
            print(f'joint log: SDK polling not available ({e}); logging /joint_states only')
            return
        if not rec.connected or code != 0:
            print(f'joint log: get_joint_states not available (code {code}); logging /joint_states only')
            return
        self.sdk_rec = rec
        self._rec_period = 1.0 / float(self.log_cfg['sdk_rate_hz'])

        def poll():
            while self.sdk_rec is not None:
                if self._rec_sdk is None:
                    time.sleep(0.02)
                    continue
                t0 = time.monotonic()
                try:
                    code, st = rec.get_joint_states(is_radian=True)
                except Exception:
                    code = -1
                t1 = time.monotonic()
                if code == 0:
                    with self._lock:
                        if self._rec_sdk is not None:
                            self._rec_sdk.append((0.5 * (t0 + t1), np.array(st[0][:6], dtype=float),
                                                  None, np.array(st[1][:6], dtype=float)))
                time.sleep(max(0.0, self._rec_period - (t1 - t0)))
        self._rec_thread = threading.Thread(target=poll, daemon=True)
        self._rec_thread.start()
        print(f'joint log: measured joints polled from the controller (SDK get_joint_states, '
              f'{self.log_cfg["sdk_rate_hz"]:.0f} Hz)')

    def _rec_start(self):
        with self._lock:
            self._rec_t0 = time.monotonic()
            self._rec, self._trace = [], []
            self._rec_sdk = [] if self.sdk_rec is not None else None
            self._rec_wall = datetime.now()

    def _rec_stop(self):
        with self._lock:
            samples, trace = self._rec or [], self._trace or []
            sdk = self._rec_sdk
            self._rec, self._trace, self._rec_sdk = None, None, None
        if sdk:                                 # real arm: the polled measured joints are the log
            return sdk, trace, samples
        return samples, trace, None

    def _rec_save(self, robo, plano, samples, trace, result, samples_ros=None):
        """One JSON file per plan that moved the arm; its path in robo['registo_juntas']."""
        if not self.log_cfg['joints']:
            return None
        b = self.board
        header = {
            'formato': 'lite6_challenge/juntas v1',
            'inicio': self._rec_wall.isoformat(timespec='milliseconds'),
            'juntas': JOINT_NAMES, 'unidades': 'rad; t em s desde o inicio',
            'executor': self.nome, 'registo_tabuleiro': self.registration,
            'T_base_tab': np.round(b.T_base_tab, 6).tolist(),
            'tcp_offset': b.tcp_offset,
            'velocidades': dict(b.cfg['speeds']),
            'alturas': {'h_grasp': b.height('h_grasp'), 'h_release': b.height('h_release'),
                        'h_wait': b.height('h_wait'), 'h_voo': b.h_voo},
            'q_home_graus': [round(float(v), 3) for v in np.degrees(self.q_home)],
            'plano': [{'tipo': getattr(p, 'tipo', None), 'marca': getattr(p, 'marca', None),
                       'origem': getattr(p, 'origem', None), 'destino': getattr(p, 'destino', None)}
                      for p in plano],
            'resultado': {'ok': result.ok, 'moveu': result.moveu, 'motivo': result.motivo,
                          'passo': result.passo},
            'home': robo.get('home'),
        }
        folder = os.path.expanduser(self.log_cfg['folder'])
        try:
            os.makedirs(folder, exist_ok=True)
            path = os.path.join(folder, self._rec_wall.strftime('jogada_%Y%m%d_%H%M%S_%f')[:-3] + '.json')
            with open(path, 'w') as f:
                json.dump(joint_log(header, samples, self._rec_t0, trace, samples_ros,
                                    'sdk_get_joint_states' if samples_ros is not None else '/joint_states'), f)
        except OSError as e:
            robo['registo_juntas_erro'] = str(e)
            return None
        robo['registo_juntas'] = path
        robo['amostras_juntas'] = len(samples)
        robo['fonte_juntas'] = 'sdk_get_joint_states' if samples_ros is not None else '/joint_states'
        return path

    def _executar(self, plano, robo, t0):
        Resultado = make_result
        q0 = self._q_now()

        # FR-07 / FR-05(b): everything is solved and checked before anything moves. When the arm is
        # not at home (after a stop) the plan starts from home and the arm first retreats there.
        far = not self.na_home(q0, tol_deg=0.5)
        try:
            prog = plan_program(self.board, steps_from_plan(plano), self.q_home if far else q0,
                                ik_lw2, fk_lw1, policy=self.policy, q_home=self.q_home)
        except Unreachable as e:
            return Resultado(ok=False, moveu=False, motivo=f'refused before moving: {e}',
                             passo=getattr(e, 'step', None), robo=robo)
        prog = apply_velocity_law(prog, self.board)       # FR-04
        out = self.fora_da_fronteira(prog)
        if out is not None:
            label, k, p = out
            return Resultado(ok=False, moveu=False, motivo=f'refused before moving: "{label}" leaves '
                             f'the TCP boundary at {np.round(p * 1000, 1)} mm (base frame)',
                             passo=k, robo=robo)
        robo['yaw_garra_graus'] = prog.yaws
        robo['sigma_min_planeado'] = round(min((min(s.sigma) for s in prog.solved
                                                if isinstance(s, Segment) and s.sigma), default=1.0), 5)

        moved = False
        if far:
            ok, dt, why = self.recuar_para_home(robo)
            if not ok:
                code = robo['segmentos'][-1]['codigo'] if robo['segmentos'] else None
                if code in REJECTED:
                    return Resultado(ok=False, moveu=False, motivo=f'the controller refused the move to '
                                     f'home ({why}): is the arm in error or the e-stop pressed?', robo=robo)
                return self._fault(robo, f'move to home failed ({why})', None)
            moved = True

        return self._run_program(prog, robo, t0, moved, steps_from_plan(plano), plano)

    def _run_program(self, prog, robo, t0, moved, steps, plano=None):
        """Run a solved Program: segments monitored (FR-07, FR-08), gripper actions, faults ->
        retreat home. Keeps marca_na_garra up to date. Returns the Resultado."""
        Resultado = make_result
        for i, item in enumerate(prog.solved):
            k = prog.step_of[i]
            if isinstance(item, Grip):
                if item.action == 'open' and k is None and getattr(self, 'garra_aberta', None) is True:
                    robo['segmentos'].append({'acao': item.label, 'passo': k, 'garra': 'open',
                                              'ok': True, 'saltado': 'already open'})
                    continue                    # PR-06: no time spent opening an open gripper
                t_g = self._rel()
                if item.action == 'close':
                    self.garra_aberta = False
                ok, why = self._gripper(item.action)
                if ok and item.action == 'open':
                    self.garra_aberta = True
                robo['segmentos'].append({'acao': item.label, 'passo': k, 'garra': item.action,
                                          'ok': ok, 'finger_joint1': self.finger})
                if self._trace is not None:
                    self._trace.append({'acao': item.label, 'passo': k, 'tipo': 'garra',
                                        'garra': item.action, 't_inicio': t_g, 't_fim': self._rel(),
                                        'ok': ok})
                if ok and item.action == 'close' and k is not None:
                    o, d, _ = steps[k]
                    marca = getattr(plano[k], 'marca', None) if plano else None
                    self.marca_na_garra = {'origem': o, 'destino': d, 'passo': k, 'marca': marca}
                elif ok and item.action == 'open':
                    self.marca_na_garra = None
                robo['marca_na_garra'] = self.marca_na_garra
                if not ok:
                    if self._stop.is_set():
                        return Resultado(ok=False, moveu=moved, motivo='stopped by the operator',
                                         passo=k, robo=robo)
                    return self._fault(robo, f'{item.label}: {why}', k) if moved else \
                        Resultado(ok=False, moveu=False, motivo=f'{item.label}: {why}', passo=k, robo=robo)
                continue
            kind = 'junta' if isinstance(prog.actions[i], Turn) else 'linha'
            mon = self._runtime_monitor() if kind == 'linha' else None
            info = {}
            code = self._move(item, kind, k, monitor=mon, info=info)
            entry = {'acao': item.label, 'passo': k, 'q_fim': [float(v) for v in item.q[-1]],
                     'codigo': code, 'sigma_min_planeado': round(min(item.sigma), 5) if item.sigma else None,
                     'sigma_min_medido': None if mon is None or mon.state['min'] == float('inf')
                     else round(mon.state['min'], 5)}
            entry.update(info)
            robo['segmentos'].append(entry)
            if code == STOPPED:
                robo['paragem'] = info
                held = ('; the gripper holds the mark: after re-enabling, put it back '
                        f'(devolver_marca) on {self.marca_na_garra["origem"]} or take it out by hand'
                        if self.marca_na_garra else '')
                return Resultado(ok=False, moveu=True, motivo=f'stopped by the operator during '
                                 f'"{item.label}" (stopped {info.get("parado_em_s")} s after the command); '
                                 're-enable to retreat to home' + held, passo=k, robo=robo)
            if code in REJECTED and not moved:
                return Resultado(ok=False, moveu=False, motivo=f'{item.label}: the controller refused the '
                                 f'motion (code {code}): is the arm in error or the e-stop pressed?',
                                 passo=k, robo=robo)
            moved = True
            if code == SINGULAR:
                return self._fault(robo, f'{item.label}: aborted, {info.get("monitor")}', k)
            if code != 0:
                return self._fault(robo, f'{item.label}: controller error {code}', k)
        robo['home'] = self._home_check()       # T-06: the configuration reached at home
        robo['tempo_s'] = round(time.monotonic() - t0, 1)
        return Resultado(ok=True, moveu=moved, robo=robo)

    # -- a mark left in the gripper by a stop or a fault ----------------------------------------
    def devolver_marca(self, lugar=None):
        """Put the mark held in the gripper back on `lugar` (default: the place it was taken
        from): to home first if not there, then above the place, down slowly, open, up, home.
        Returns a Resultado like executar (plano = the return)."""
        Resultado = make_result
        t0 = time.monotonic()
        robo = {'executor': self.nome, 'segmentos': [], 'devolver': True}
        m = self.marca_na_garra
        if m is None:
            return Resultado(ok=False, moveu=False, motivo='no mark in the gripper', robo=robo)
        if self._stop.is_set():
            return Resultado(ok=False, moveu=False, motivo='stopped by the operator: re-enable first',
                             robo=robo)
        lugar = (lugar or m['origem']).lower()
        robo['marca'], robo['lugar'] = dict(m), lugar
        from types import SimpleNamespace
        plano = [SimpleNamespace(tipo='devolver', marca=m.get('marca'), origem=lugar, destino=lugar)]
        self._rec_start()
        try:
            r = self._devolver(lugar, robo, t0, plano)
        except KeyboardInterrupt:
            self.parar('Ctrl+C')
            r = Resultado(ok=False, moveu=True, motivo='stopped by the operator (Ctrl+C)', robo=robo)
        finally:
            samples, trace, samples_ros = self._rec_stop()
        if r.moveu:
            self._rec_save(robo, plano, samples, trace, r, samples_ros)
        return r

    def _devolver(self, lugar, robo, t0, plano):
        Resultado = make_result
        try:
            prog = plan_return(self.board, lugar, self.q_home, ik_lw2, fk_lw1, policy=self.policy,
                               q_home=self.q_home, label=f'return the {plano[0].marca or ""} mark'.replace('  ', ' '))
        except Unreachable as e:
            return Resultado(ok=False, moveu=False, motivo=f'refused before moving: {e}', robo=robo)
        prog = apply_velocity_law(prog, self.board)       # FR-04
        out = self.fora_da_fronteira(prog)
        if out is not None:
            return Resultado(ok=False, moveu=False, robo=robo,
                             motivo=f'refused before moving: "{out[0]}" leaves the TCP boundary')
        moved = False
        if not self.na_home(tol_deg=0.5):
            ok, dt, why = self.recuar_para_home(robo)
            if not ok:
                return self._fault(robo, f'move to home failed ({why})', None)
            moved = True
        return self._run_program(prog, robo, t0, moved, [(lugar, lugar, 'devolver')], plano)

    def garra_esvaziada(self):
        """The operator took the mark out of the gripper by hand: forget it (the next plan opens
        the gripper at home, on nothing)."""
        m, self.marca_na_garra = self.marca_na_garra, None
        return m

    def fora_da_fronteira(self, prog):
        return outside_boundary(self.board, prog, self.fronteira, fk_lw1)

    def _fault(self, robo, why, passo):
        """FR-07: abort, retreat to home, report."""
        if self._stop.is_set():
            return make_result(ok=False, moveu=True, motivo=f'{why} (operator stop)', passo=passo, robo=robo)
        ok, dt, msg = self.recuar_para_home(robo)
        robo['recuo'] = {'ok': ok, 'tempo_s': round(dt, 2), 'mensagem': msg}
        if ok:
            robo['home'] = self._home_check()
        where = f'retreated to home in {dt:.1f} s' if ok else f'retreat to home FAILED ({msg})'
        if self.marca_na_garra:
            where += (f'; the gripper holds the mark from {self.marca_na_garra["origem"]}: put it back '
                      '(devolver_marca) or take it out by hand (garra_esvaziada)')
        robo['marca_na_garra'] = self.marca_na_garra
        return make_result(ok=False, moveu=True, motivo=f'{why}; {where}', passo=passo, robo=robo)

    # -- T-08(b): abort before a singular configuration ----------------------------------------
    def celula_mais_singular(self, h_from=0.08, h_to=None):
        """The cell whose vertical descent from h_from to h_to gets closest to the singularity
        (lowest sigma_min), with that sigma_min: where the ring crosses this board."""
        b = self.board
        h_to = b.height('h_grasp') if h_to is None else h_to
        q0 = self._q_now()
        best = (None, float('inf'))
        for cell in all_squares():
            try:
                qa = ik_lw2(flange_target(b, b.point(cell, h_from)), q0)
                seg = solve_line(b, b.point(cell, h_from), 0.0,
                                 Line(b.point(cell, h_to), 0.02, 'probe', 0.0), qa, ik_lw2)
            except (Unreachable, TypeError):
                continue
            m = min(sigma_min(q) for q in seg.q)
            if m < best[1]:
                best = (cell, m)
        return best

    def teste_singularidade(self, cell='auto', h_from=0.08, h_to=None, margin_points=2):
        """Command a vertical Cartesian descent over `cell` that crosses the wrist-singularity ring,
        monitored with the STRICT rule (sigma_min < sigma_abort aborts): the motion is cut before
        the first point below the threshold, executed up to there, reported, and the arm retreats
        to home. Returns a dict for the log and the report."""
        b, pol = self.board, dict(self.policy)
        pol['singular_policy'] = 'estrito'
        h_to = b.height('h_grasp') if h_to is None else h_to
        if cell == 'auto':
            cell, s_min = self.celula_mais_singular(h_from, h_to)
            if cell is None:
                return {'teste': 'T-08(b)', 'resultado': 'no cell could be probed'}
        out = {'teste': 'T-08(b)', 'casa': cell, 'h_de': h_from, 'h_para': h_to,
               'sigma_abort': pol['sigma_abort'], 'segmentos': []}
        ok, dt, msg = self.recuar_para_home(out)
        if not ok:
            out['resultado'] = f'could not reach home first: {msg}'
            return out
        q0 = self._q_now()
        sp = b.cfg['speeds']
        above = Line(b.point(cell, h_from), float(sp['v_pico']), f'above {cell} at {h_from * 1000:.0f} mm', 0.0)
        down = Line(b.point(cell, h_to), float(sp['v_contacto']), f'probe descent over {cell}', 0.0)
        try:
            seg_a = solve_line(b, tip_of(b, q0, fk_lw1), 0.0, above, q0, ik_lw2, policy=self.policy)
            seg_d = solve_line(b, above.to, 0.0, down, seg_a.q[-1], ik_lw2)      # not checked: probed
        except Unreachable as e:
            out['resultado'] = f'probe could not be planned: {e}'
            return out
        sig = [sigma_min(q) for q in seg_d.q]
        out['sigma_ao_longo'] = [round(v, 5) for v in sig]
        bad = next((k for k, v in enumerate(sig) if v < pol['sigma_abort']), None)
        code = self._send(self.arm, JOINT_NAMES, seg_a.q, seg_a.t, monitor=self._runtime_monitor())
        out['segmentos'].append({'acao': above.label, 'codigo': code})
        if code != 0:
            out['resultado'] = f'{above.label}: code {code}'
            return out
        if bad is None:
            out['resultado'] = (f'no abort: sigma_min along the descent stays >= {min(sig):.4f} '
                                f'(threshold {pol["sigma_abort"]}); choose a cell nearer the ring')
            return out
        k = max(0, bad - margin_points)
        mon = self._runtime_monitor(strict=True)
        if k > 0:
            t0 = seg_d.t[0]
            code = self._send(self.arm, JOINT_NAMES, seg_d.q[:k], seg_d.t[:k], monitor=mon)
            out['segmentos'].append({'acao': down.label + ' (cut before the singularity)', 'codigo': code})
        q_stop = self._q_now()
        h_stop = float((np.linalg.inv(b.T_base_tab) @ np.r_[tip_of(b, q_stop, fk_lw1), 1.0])[2])
        out.update({
            'abortado': True,
            'sigma_no_ponto_de_paragem': round(sigma_min(q_stop), 5),
            'sigma_previsto_seguinte': round(sig[bad], 5),
            'altura_paragem_mm': round(h_stop * 1000, 1),
            'q5_paragem_graus': round(math.degrees(q_stop[4]), 2),
        })
        ok, dt, msg = self.recuar_para_home(out)
        out['recuo'] = {'ok': ok, 'tempo_s': round(dt, 2), 'mensagem': msg}
        out['resultado'] = (f'aborted before the singular configuration: stopped at sigma_min '
                            f'{out["sigma_no_ponto_de_paragem"]:.4f} (threshold {pol["sigma_abort"]}, next point '
                            f'{out["sigma_previsto_seguinte"]:.4f}), {out["altura_paragem_mm"]} mm above the '
                            f'board; ' + (f'retreated to home in {dt:.1f} s' if ok else f'retreat FAILED: {msg}'))
        return out

    def fechar(self):
        """Stop the spin thread and the node cleanly (an unjoined spin thread makes the C++ side
        abort with 'terminate called without an active exception' at exit). Idempotent."""
        if getattr(self, '_fechado', False):
            return
        self._fechado = True
        if getattr(self, 'sdk', None) is not None:
            self.sdk.disconnect()
        if getattr(self, 'sdk_rec', None) is not None:
            rec, self.sdk_rec = self.sdk_rec, None      # stops the polling thread
            if getattr(self, '_rec_thread', None) is not None:
                self._rec_thread.join(timeout=1.0)
            try:
                rec.disconnect()
            except Exception:
                pass
        try:
            self._executor.shutdown(timeout_sec=1.0)
        except Exception:
            pass
        if getattr(self, '_thread', None) is not None:
            self._thread.join(timeout=2.0)
        try:
            self.node.destroy_node()
        except Exception:
            pass
        if getattr(self, '_own_rclpy', False):
            try:
                self._rclpy.try_shutdown()
            except Exception:
                pass


# --------------------------------------------------------------------------- stand-alone test
def main(args=None):
    import argparse
    p = argparse.ArgumentParser(description='One pick-and-place with the game executor: pick at ORIGIN, '
                                            'place at DESTINATION (cells a1..c3, supply x1..x5, o1..o4).')
    p.add_argument('origin')
    p.add_argument('destination')
    p.add_argument('--registration', default=None)
    p.add_argument('--board-world', nargs=4, type=float, metavar=('X', 'Y', 'Z', 'YAW'),
                   help='Gazebo world pose of the board (spawn_board arguments), when not the default')
    p.add_argument('--gripper', default='sim', choices=('sim', 'real', 'none'))
    p.add_argument('--robot-ip', default=None, help='real arm: its IP (default: $ROBOT_IP)')
    p.add_argument('--sem-sessao', action='store_true',
                   help='do not open the safe session nor go home at start-up (FR-01)')
    a = p.parse_args(args)

    from types import SimpleNamespace as Passo_
    ex = ExecutorRobo(registration=a.registration, gripper=a.gripper, board_world=a.board_world,
                      robot_ip=a.robot_ip, sessao=not a.sem_sessao)
    tipo = 'colocar' if a.origin[0] in 'xo' else 'recolher'
    marca = a.origin[0].upper() if tipo == 'colocar' else a.destination[0].upper()
    r = ex.executar([Passo_(tipo=tipo, marca=marca, origem=a.origin.lower(), destino=a.destination.lower())])
    for s in r.robo.get('segmentos', []):
        print(f"  {s['acao']}: " + (f"code {s['codigo']}" if 'codigo' in s
                                     else f"{s['garra']} {'ok' if s['ok'] else 'FAILED'}"))
    print('OK' if r.ok else f'FAILED (moved: {r.moveu}): {r.motivo}')
    if r.robo.get('home'):
        print(f"home: max deviation {r.robo['home']['desvio_max_graus']:.3f} deg from the home configuration")
    if r.robo.get('registo_juntas'):
        print(f"joint log: {r.robo['registo_juntas']} ({r.robo['amostras_juntas']} samples from "
              f"{r.robo['fonte_juntas']})")
    ex.fechar()
    return 0 if r.ok else 1


if __name__ == '__main__':
    sys.exit(main())
