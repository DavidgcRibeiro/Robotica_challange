"""
FR-01: the safe session, and the TCP boundary of the challenge's workspace.

On the real arm (`lab real`), before anything moves, over a second connection to the controller
with the xArm SDK (the arm itself stays with ros2_control, which holds it in mode 1):

    clean_warn, clean_error          errors cleared
    motion_enable(True)              motion enabled
    reduced mode                     max TCP speed and max joint speed of config `session`,
                                     TCP boundary (safety fence) around the workspace, fence on
    set_mode(1), set_state(0)        back to the mode ros2_control streams in, ready
    read back                        error/warn codes, mode, state, get_reduced_states():
                                     the session is open only if all of it reads as set

The TCP boundary is computed, not typed: the box of every pose the game can ask for (the 9 cells
and the supply places at the grasp, release, flight and wait heights, and home), with margins.
The controller checks ITS TCP (the offset set in UFACTORY Studio, read with the SDK), so the box
is computed for that point; the planner checks the fingertip against the same box computed for
the fingertip (`software` boundary), in Gazebo as well, and refuses a plan that leaves it before
anything moves.

Pure functions (boundary, checks) are unit tested; SafeSession only talks to the SDK.
"""
import math
import time

import numpy as np

from lite6_challenge.board import all_squares


class SessionError(Exception):
    """The safe session could not be opened: nothing may move."""


def session_config(board):
    """The `session` section of the config, with defaults."""
    s = dict(board.cfg.get('session', {}))
    s.setdefault('reduced_mode', True)
    s.setdefault('reduced_tcp_speed', 0.150)          # m/s
    s.setdefault('reduced_joint_speed_deg', 60.0)     # deg/s
    s.setdefault('boundary_margin_xy', 0.050)         # m
    s.setdefault('boundary_margin_below', 0.010)      # m, below the lowest pose
    s.setdefault('boundary_margin_above', 0.080)      # m, above the highest pose
    s.setdefault('controller_tcp_offset', None)       # [x, y, z] m; None: read from the controller
    return s


def work_tips(board, home_tip):
    """Fingertip positions (base frame) of every pose of the game: each cell and supply place at
    the grasp, release, wait and flight heights, and home. (n, 3) array."""
    heights = sorted({board.height('h_grasp'), board.height('h_release'), board.height('h_wait'),
                      board.h_voo})
    pts = [board.point(name, h) for name in list(all_squares()) + list(board.supply)
           for h in heights]
    pts.append(np.asarray(home_tip, float))
    return np.array(pts)


def point_of_tcp(tips, tcp_offset_tool, offset, yaws_deg=range(0, 360, 45), base_yaw=0.0):
    """Where a point fixed in the tool (offset [x, y, z] m in the flange frame) is, for each
    fingertip position, with the tool vertical and any yaw. (n * yaws, 3) array.

    The flange is tcp_offset_tool above the fingertip; the flange frame has z pointing down and x
    turned by the yaw about the vertical."""
    off = np.asarray(offset, float)
    out = []
    for p in np.asarray(tips, float):
        for y in yaws_deg:
            a = base_yaw + math.radians(y)
            c, s = math.cos(a), math.sin(a)
            # tool pointing down: x6 = (c, s, 0), y6 = (s, -c, 0), z6 = (0, 0, -1)
            R = np.array([[c, s, 0.0], [s, -c, 0.0], [0.0, 0.0, -1.0]])
            flange = p + np.array([0.0, 0.0, tcp_offset_tool])
            out.append(flange + R @ off)
    return np.array(out)


def boundary_box(points, margin_xy, margin_below, margin_above):
    """[x_max, x_min, y_max, y_min, z_max, z_min] (m) around the points, with margins: the order
    of XArmAPI.set_reduced_tcp_boundary (which takes mm)."""
    p = np.asarray(points, float)
    lo, hi = p.min(axis=0), p.max(axis=0)
    return [float(hi[0] + margin_xy), float(lo[0] - margin_xy),
            float(hi[1] + margin_xy), float(lo[1] - margin_xy),
            float(hi[2] + margin_above), float(lo[2] - margin_below)]


def inside(box, p, tol=1e-9):
    """p inside [x_max, x_min, y_max, y_min, z_max, z_min] (same units)."""
    x_max, x_min, y_max, y_min, z_max, z_min = box
    return (x_min - tol <= p[0] <= x_max + tol and y_min - tol <= p[1] <= y_max + tol
            and z_min - tol <= p[2] <= z_max + tol)


def software_boundary(board, home_tip):
    """The boundary the planner checks the fingertip against (m)."""
    s = session_config(board)
    return boundary_box(work_tips(board, home_tip), s['boundary_margin_xy'],
                        s['boundary_margin_below'], s['boundary_margin_above'])


def controller_boundary(board, home_tip, controller_offset):
    """The boundary for the controller's own TCP (m): the same poses, seen at the controller's
    TCP offset (flange frame, m), at every yaw the tool may take."""
    s = session_config(board)
    R = board.T_base_tab[:3, :3]
    board_yaw = math.atan2(R[1, 0], R[0, 0])
    pts = point_of_tcp(work_tips(board, home_tip), board.tcp_offset, controller_offset,
                       base_yaw=board_yaw)
    return boundary_box(pts, s['boundary_margin_xy'], s['boundary_margin_below'],
                        s['boundary_margin_above'])


def check_speeds(board):
    """The commanded speeds must fit inside the reduced mode's limit: refuse the config if not."""
    s = session_config(board)
    sp = board.cfg['speeds']
    for k in ('v_pico', 'v_contacto'):
        if float(sp[k]) > float(s['reduced_tcp_speed']) + 1e-9:
            raise SessionError(f'speeds.{k} = {sp[k]} m/s is above the reduced mode limit '
                               f'session.reduced_tcp_speed = {s["reduced_tcp_speed"]} m/s')


class SafeSession:
    """Opens the safe session on the real controller through an XArmAPI (is_radian=True)."""

    def __init__(self, sdk, board, home_tip, log=print):
        self.sdk, self.board, self.home_tip, self.log = sdk, board, home_tip, log
        self.cfg = session_config(board)

    def _code(self, what, code):
        code = code[0] if isinstance(code, (tuple, list)) else code
        if code != 0:
            raise SessionError(f'{what} returned code {code}')

    def controller_offset(self):
        if self.cfg['controller_tcp_offset'] is not None:
            return [float(v) for v in self.cfg['controller_tcp_offset']], 'config'
        off = self.sdk.tcp_offset                 # [x, y, z (mm), roll, pitch, yaw]
        if off is None or len(off) < 3:
            raise SessionError('could not read the TCP offset of the controller; set '
                               'session.controller_tcp_offset in the config')
        if any(abs(float(v)) > 1e-6 for v in off[3:6]):
            raise SessionError(f'the controller TCP offset is rotated ({off[3:6]}): the boundary is '
                               'computed for a translation only; set it to a translation in '
                               'UFACTORY Studio or give session.controller_tcp_offset')
        return [float(v) / 1000.0 for v in off[:3]], 'controller'

    def tcp_now_mm(self):
        """Where the controller's TCP is now (base frame, mm), or None."""
        try:
            code, pos = self.sdk.get_position(is_radian=True)
        except Exception:
            return None
        return [float(v) for v in pos[:3]] if code == 0 else None

    def open(self):
        """Returns the report (dict); raises SessionError when anything does not read back as set.

        The TCP boundary is switched on here only if the controller's TCP is inside it now (a
        boundary that the arm is already outside of would stop it at once); otherwise the report
        has fronteira_adiada=True and ligar_fronteira() must be called once the arm is at home."""
        sdk, c = self.sdk, self.cfg
        check_speeds(self.board)
        rep = {'modo': 'real'}
        sdk.clean_warn()
        self._code('clean_error', sdk.clean_error())
        self._code('motion_enable', sdk.motion_enable(True))
        off, src = self.controller_offset()
        box = controller_boundary(self.board, self.home_tip, off)
        self.box_mm = [round(v * 1000.0, 1) for v in box]
        now = self.tcp_now_mm()
        fence_now = c['reduced_mode'] and now is not None and inside(self.box_mm, now)
        rep.update({'tcp_controlador_m': off, 'tcp_controlador_origem': src,
                    'fronteira_tcp_mm': self.box_mm, 'tcp_no_arranque_mm': now,
                    'fronteira_adiada': bool(c['reduced_mode'] and not fence_now)})
        if c['reduced_mode']:
            self._code('set_reduced_max_tcp_speed',
                       sdk.set_reduced_max_tcp_speed(float(c['reduced_tcp_speed']) * 1000.0))
            self._code('set_reduced_max_joint_speed',
                       sdk.set_reduced_max_joint_speed(float(c['reduced_joint_speed_deg']), is_radian=False))
            if fence_now:
                self._code('set_reduced_tcp_boundary', sdk.set_reduced_tcp_boundary(self.box_mm))
                self._code('set_fence_mode', sdk.set_fence_mode(True))
            self._code('set_reduced_mode', sdk.set_reduced_mode(True))
        self._code('set_mode(1)', sdk.set_mode(1))         # the mode ros2_control streams in
        self._code('set_state(0)', sdk.set_state(0))
        time.sleep(0.5)
        self._read_back(rep, fence=fence_now)
        rep['aberta'] = True
        c_ = c
        self.log(f'safe session open: errors cleared, motion enabled, mode 1, state ready, '
                 f'reduced mode {"ON" if c_["reduced_mode"] else "OFF"} '
                 f'({c_["reduced_tcp_speed"] * 1000:.0f} mm/s, {c_["reduced_joint_speed_deg"]:.0f} deg/s), '
                 + (f'TCP boundary {self.box_mm} mm' if fence_now else
                    f'TCP boundary {self.box_mm} mm switched on once at home '
                    f'(the TCP is at {None if now is None else [round(v) for v in now]} mm, outside it)'))
        return rep

    def ligar_fronteira(self):
        """Switch the TCP boundary on (after the arm reached home); returns the read-back."""
        sdk = self.sdk
        now = self.tcp_now_mm()
        if now is None or not inside(self.box_mm, now):
            raise SessionError(f'the TCP ({now} mm) is not inside the boundary {self.box_mm} mm')
        self._code('set_reduced_tcp_boundary', sdk.set_reduced_tcp_boundary(self.box_mm))
        self._code('set_fence_mode', sdk.set_fence_mode(True))
        self._code('set_reduced_mode', sdk.set_reduced_mode(True))
        self._code('set_state(0)', sdk.set_state(0))
        time.sleep(0.3)
        rep = {}
        self._read_back(rep, fence=True)
        self.log(f'TCP boundary {self.box_mm} mm switched on')
        return rep

    def _read_back(self, rep, fence):
        sdk, c = self.sdk, self.cfg
        rep['erro'], rep['aviso'] = int(sdk.error_code), int(sdk.warn_code)
        rep['modo_controlador'], rep['estado_controlador'] = int(sdk.mode), int(sdk.state)
        if rep['erro'] != 0:
            raise SessionError(f'the controller is still in error {rep["erro"]} after clean_error '
                               '(e-stop pressed? joint at a limit?)')
        if rep['modo_controlador'] != 1:
            raise SessionError(f'controller in mode {rep["modo_controlador"]}, expected 1 (servo, ros2_control)')
        if rep['estado_controlador'] not in (1, 2):
            raise SessionError(f'controller state {rep["estado_controlador"]}: not ready (1 moving, 2 ready)')
        if c['reduced_mode']:
            code, st = sdk.get_reduced_states(is_radian=False)
            self._code('get_reduced_states', code)
            on, b = bool(st[0]), [float(v) for v in st[1]]
            speed = float(st[2])
            fence = bool(st[5]) if len(st) > 5 else None
            rep.update({'reduzido': on, 'fronteira_lida_mm': b, 'vel_tcp_max_mm_s': speed,
                        'vel_junta_max_graus_s': float(st[3]), 'fronteira_ativa': fence})
            if not on:
                raise SessionError('reduced mode reads back OFF')
            if abs(speed - float(c['reduced_tcp_speed']) * 1000.0) > 1.0:
                raise SessionError(f'the reduced TCP speed reads back as {speed} mm/s')
            if fence:
                if rep['fronteira_ativa'] is False:
                    raise SessionError('the TCP boundary (fence) reads back OFF')
                if max(abs(x - y) for x, y in zip(b, self.box_mm)) > 1.0:
                    raise SessionError(f'the TCP boundary reads back as {b} mm, set {self.box_mm} mm')
