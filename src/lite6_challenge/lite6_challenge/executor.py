"""
The robot executor of the tic-tac-toe game: turns the plan of lite6_galo (steps with names of
cells and supply places, `Passo('colocar', 'X', 'x3', 'b2')`) into motions of the Lite 6.

Contract (lite6_galo/plan.py, INTERFACE.md):
    executar(plano) -> Resultado(ok, moveu, motivo, passo, robo)
    * FR-07: every waypoint of the whole plan is solved with the IK BEFORE anything moves; if one
      has no solution, nothing moves: Resultado(ok=False, moveu=False).
    * FR-09: if something fails after the arm started moving, Resultado(ok=False, moveu=True):
      the real board is then uncertain.
    * FR-01: the arm ends every plan at home.
    * FR-10: `robo` carries the joint configurations and the controller's return codes.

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
import math
import os
import sys
import time
from dataclasses import dataclass, field

import numpy as np

from lite6_challenge.board import Board, rot_x_pi, rot_z, transform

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


def home_point(board):
    """Home (FR-01) in the base frame: config `home` is (x, y, h) in the board frame."""
    hm = board.cfg.get('home', {'x': -0.10, 'y': 0.0, 'h': 0.15})
    p = np.array([float(hm['x']), float(hm['y']), float(hm['h'])])
    return board.T_base_tab[:3, :3] @ p + board.T_base_tab[:3, 3]


def pick_place_actions(board, origin, destination, what='', yaw_pick=0.0, yaw_place=None):
    """The actions of one pick-and-place, origin and destination as names ('x3', 'b2'). The tool
    yaw is yaw_pick at the origin and turns to yaw_place while carrying (the mark turns with the
    gripper, which does not matter for the game)."""
    yaw_place = yaw_pick if yaw_place is None else yaw_place
    return (pick_actions(board, origin, f'{what} {origin}->{destination}'.strip(), yaw_pick)
            + place_actions(board, destination, f'{what} {origin}->{destination}'.strip(), yaw_place))


def pick_actions(board, origin, tag, yaw):
    hv, hg = board.h_voo, board.height('h_grasp')
    sp = board.cfg['speeds']
    v_fast, v_slow = float(sp['v_pico']), float(sp['v_contacto'])
    return [
        Line(board.point(origin, hv), v_fast, f'{tag}: above {origin}', yaw),
        Line(board.point(origin, hg), v_slow, f'{tag}: down to grasp {origin}', yaw),
        Grip('close', f'{tag}: close on {origin}'),
        Line(board.point(origin, hv), v_slow, f'{tag}: lift from {origin}', yaw),
    ]


def place_actions(board, destination, tag, yaw):
    hv, hr = board.h_voo, board.height('h_release')
    sp = board.cfg['speeds']
    v_fast, v_slow = float(sp['v_pico']), float(sp['v_contacto'])
    return [
        Line(board.point(destination, hv), v_fast, f'{tag}: carry to {destination}', yaw),
        Line(board.point(destination, hr), v_slow, f'{tag}: down to release {destination}', yaw),
        Grip('open', f'{tag}: release on {destination}'),
        Line(board.point(destination, hv), v_slow, f'{tag}: up from {destination}', yaw),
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
    """A solved Line: joint points and their times (s, from the start of the segment)."""
    label: str
    q: list
    t: list


class Unreachable(Exception):
    def __init__(self, label, why):
        super().__init__(f'{label}: {why}')
        self.label = label
        self.index = None


def solve_line(board, p_from, yaw_from, line, q_start, ik, step=0.005, qdot_max=0.6):
    """IK of the points of a straight line, each nearest the previous solution.

    Points start 5 mm apart; where a joint would turn more than 0.1 rad between two points (near
    the wrist singularity joints 4 and 6 turn fast and compensate each other) the interval is
    halved, down to 5/32 mm. A jump still there at the finest step is a change of IK branch (or a
    joint limit), not a fast wrist, and the line is refused."""
    p_from, p_to = np.asarray(p_from, float), np.asarray(line.to, float)
    dist = float(np.linalg.norm(p_to - p_from))
    turn = abs(line.yaw - yaw_from)
    n = max(1, int(math.ceil(max(dist / step, turn / 0.05))))
    qs, ts = [], []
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
        ds = (s1 - state['s']) * dist
        state['t'] += max(ds / line.speed, float(np.max(dq)) / qdot_max, 0.01)
        state['q'], state['s'] = q, s1
        qs.append(q)
        ts.append(state['t'])

    for k in range(1, n + 1):
        go(k / n, 0)
    return Segment(line.label, qs, ts)


def solve_actions(board, actions, q, p, yaw, ik):
    """Solve a list of actions from joint angles q, tip p, tool yaw; returns (solved, q, p, yaw)."""
    out = []
    for i, a in enumerate(actions):
        if isinstance(a, Line):
            try:
                seg = solve_line(board, p, yaw, a, q, ik)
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


def plan_program(board, steps, q0, ik, fk, yaws_deg=YAWS_DEG):
    """The whole plan solved before anything moves (FR-07), from joint angles q0 at home.

    steps: [(origin, destination, label)]. Opens the gripper first, then each pick-and-place with
    the first tool yaw of yaws_deg that the arm can do, then back home. Raises Unreachable with
    .step set (None for home) when a step has no yaw that works."""
    prog = Program()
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
                    sol_p, qa, pa, ya = solve_actions(board, pick, q_start, p, yaw, ik)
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
                            place.append(Line(home_point(board), v_fast, 'back to home', 0.0))
                        try:
                            sol_d, qb, pb, yb = solve_actions(board, place, qa_start, pa, ya, ik)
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
        acts = [Line(home_point(board), v_fast, 'back to home', 0.0)]
        sol, *_ = solve_actions(board, acts, q, p, yaw, ik)
        prog.actions += acts
        prog.solved += sol
        prog.step_of.append(None)
    return prog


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
class ExecutorRobo:
    """The executor of lite6_galo on the Lite 6 (Gazebo with `lab sim`/`lab sim-lite`, or the real arm
    with `lab real`)."""

    nome = 'robo'

    def __init__(self, registration=None, gripper='sim', config=None, board_world=None,
                 action='/lite6_traj_controller/follow_joint_trajectory', move_home_speed=0.35,
                 robot_ip=None):
        import rclpy
        from ament_index_python.packages import get_package_share_directory
        from control_msgs.action import FollowJointTrajectory
        from rclpy.action import ActionClient
        from rclpy.node import Node
        from sensor_msgs.msg import JointState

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
        self.registration, self.gripper_kind = registration, gripper
        self.move_home_speed = move_home_speed
        self.nome = f'robo ({gripper})'

        if not rclpy.ok():
            rclpy.init()
        self.node = Node('lite6_galo_executor')
        self.q, self.finger = None, None

        def on_js(msg):
            pos = dict(zip(msg.name, msg.position))
            if all(n in pos for n in JOINT_NAMES):
                self.q = np.array([pos[n] for n in JOINT_NAMES])
            if 'finger_joint1' in pos:
                self.finger = pos['finger_joint1']

        self.node.create_subscription(JointState, '/joint_states', on_js, 10)
        self.arm = ActionClient(self.node, FollowJointTrajectory, action)
        self._wait(lambda: self.q is not None, 10.0, '/joint_states')
        if not self.arm.wait_for_server(timeout_sec=15.0):
            raise SystemExit(f'no trajectory controller on {action}: is `lab sim` / `lab real` running?')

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

    # -- plumbing -----------------------------------------------------------------------------
    def _spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self._rclpy.spin_once(self.node, timeout_sec=0.02)

    def _wait(self, cond, timeout, what):
        end = time.monotonic() + timeout
        while not cond():
            if time.monotonic() > end:
                raise SystemExit(f'timed out waiting for {what}')
            self._rclpy.spin_once(self.node, timeout_sec=0.05)

    def _send(self, client, names, points, times, extra_s=10.0):
        """One FollowJointTrajectory goal; returns the controller's error_code (0 = ok)."""
        from builtin_interfaces.msg import Duration
        from trajectory_msgs.msg import JointTrajectoryPoint
        goal = self._FJT.Goal()
        goal.trajectory.joint_names = list(names)
        for q, t in zip(points, times):
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in np.atleast_1d(q)]
            sec = int(t)
            pt.time_from_start = Duration(sec=sec, nanosec=int((t - sec) * 1e9))
            goal.trajectory.points.append(pt)
        fut = client.send_goal_async(goal)
        self._rclpy.spin_until_future_complete(self.node, fut, timeout_sec=10.0)
        handle = fut.result()
        if handle is None or not handle.accepted:
            return -100
        res = handle.get_result_async()
        self._rclpy.spin_until_future_complete(self.node, res, timeout_sec=times[-1] + extra_s)
        if not res.done():
            return -101
        return int(res.result().result.error_code)

    def _gripper(self, action):
        """Open or close; returns (ok, message)."""
        g = self.board.cfg.get('gripper', {})
        if self.gripper_kind == 'none':
            return True, ''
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

    # -- the contract ---------------------------------------------------------------------------
    def executar(self, plano):
        Resultado = make_result
        t0 = time.monotonic()
        robo = {'executor': self.nome, 'registo': self.registration, 'segmentos': []}
        self._spin(0.2)
        q0 = self.q.copy()

        # FR-07: everything is solved before anything moves. When the arm is not at home (e.g.
        # after start-up) a first joint-space move takes it there, and the plan starts from home.
        q_home = ik_lw2(flange_target(self.board, home_point(self.board)), q0)
        if q_home is None:
            return Resultado(ok=False, moveu=False, motivo='home has no IK solution', robo=robo)
        far = np.linalg.norm(tip_of(self.board, q0, fk_lw1) - home_point(self.board)) > 0.01
        try:
            prog = plan_program(self.board, steps_from_plan(plano), q_home if far else q0,
                                ik_lw2, fk_lw1)
        except Unreachable as e:
            return Resultado(ok=False, moveu=False, motivo=f'unreachable: {e}',
                             passo=getattr(e, 'step', None), robo=robo)
        robo['yaw_garra_graus'] = prog.yaws
        solved = prog.solved

        moved = False
        if far:
            span = float(np.max(np.abs(q_home - q0)))
            code = self._send(self.arm, JOINT_NAMES, [q_home], [max(3.0, span / self.move_home_speed)])
            robo['segmentos'].append({'acao': 'to home', 'q_fim': [float(v) for v in q_home],
                                      'codigo': code})
            if code in REJECTED:        # refused before moving: nothing changed on the board
                return Resultado(ok=False, moveu=False, motivo=f'the controller refused the move to home '
                                 f'(code {code}): is the arm in error or the e-stop pressed?', robo=robo)
            moved = True
            if code != 0:
                return Resultado(ok=False, moveu=True, motivo=f'move to home failed (code {code})',
                                 robo=robo)
        for i, item in enumerate(solved):
            k = prog.step_of[i]
            if isinstance(item, Grip):
                ok, why = self._gripper(item.action)
                robo['segmentos'].append({'acao': item.label, 'passo': k, 'garra': item.action,
                                          'ok': ok, 'finger_joint1': self.finger})
                if not ok:
                    return Resultado(ok=False, moveu=moved, motivo=f'{item.label}: {why}', passo=k,
                                     robo=robo)
                continue
            code = self._send(self.arm, JOINT_NAMES, item.q, item.t)
            if code in REJECTED and not moved:
                return Resultado(ok=False, moveu=False, motivo=f'{item.label}: the controller refused the '
                                 f'motion (code {code}): is the arm in error or the e-stop pressed?',
                                 passo=k, robo=robo)
            moved = True
            robo['segmentos'].append({'acao': item.label, 'passo': k,
                                      'q_fim': [float(v) for v in item.q[-1]], 'codigo': code})
            if code != 0:
                return Resultado(ok=False, moveu=True, motivo=f'{item.label}: controller error {code}',
                                 passo=k, robo=robo)
        robo['tempo_s'] = round(time.monotonic() - t0, 1)
        return Resultado(ok=True, moveu=moved, robo=robo)

    def fechar(self):
        if getattr(self, 'sdk', None) is not None:
            self.sdk.disconnect()
        self.node.destroy_node()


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
    p.add_argument('--robot-ip', default=None, help='gripper real: the arm (default: $ROBOT_IP)')
    a = p.parse_args(args)

    from types import SimpleNamespace as Passo_
    ex = ExecutorRobo(registration=a.registration, gripper=a.gripper, board_world=a.board_world,
                      robot_ip=a.robot_ip)
    tipo = 'colocar' if a.origin[0] in 'xo' else 'recolher'
    marca = a.origin[0].upper() if tipo == 'colocar' else a.destination[0].upper()
    r = ex.executar([Passo_(tipo=tipo, marca=marca, origem=a.origin.lower(), destino=a.destination.lower())])
    for s in r.robo.get('segmentos', []):
        print(f"  {s['acao']}: " + (f"code {s['codigo']}" if 'codigo' in s
                                     else f"{s['garra']} {'ok' if s['ok'] else 'FAILED'}"))
    print('OK' if r.ok else f'FAILED (moved: {r.moveu}): {r.motivo}')
    ex.fechar()
    return 0 if r.ok else 1


if __name__ == '__main__':
    sys.exit(main())
