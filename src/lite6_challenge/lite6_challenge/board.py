"""
The board frame and the poses of the squares (Challenge FR-02, T-01).

Frames
------
    base  link_base, frame {0} of the Lite 6 (LW1).
    tab   the board frame: origin at the centre of the playing area, ON the playing surface;
          x from the robot outwards, y to the robot's left (towards the a-file), z up.
          Same convention as lite6_tictactoe, so a pose here is a pose in the Gazebo model.

    ^base_tab T  is the registration: it takes a point written in the board frame to the base.

Squares (cells)
---------------
    Tic-tac-toe, 3 x 3 cells of 60 mm. (i, j) = (file, rank) counted from 0; 'a1' = (0, 0),
    'c3' = (2, 2), 'b2' the centre. Centre: x = (j - 1) s, y = (1 - i) s, in the board frame.

Supply
------
    The marks start beside the board, on the table: x1..x5 in a row 140 mm to the robot's left
    of the board centre line, o1..o4 the same on its right, 45 mm apart, centred on x = 0
    (as spawn_board.py of lite6_tictactoe).

Tool
----
    The poses are given for the TIP of the closed fingers (the point that touches / pushes /
    grasps). The pose of the flange (frame 6, what the IK of LW2 takes) is the tip pose moved
    back along the tool z axis by tcp_offset. The tool points down: z_tool = -z_tab.

This module is plain numpy: no ROS, and it runs in the unit tests.
"""
import os

import numpy as np
import yaml

FILES = 'abc'
RANKS = '123'


# --------------------------------------------------------------------------- squares
def parse_square(name):
    """'a1' -> (0, 0), 'c3' -> (2, 2)."""
    name = name.strip().lower()
    if len(name) != 2 or name[0] not in FILES or name[1] not in RANKS:
        raise ValueError(f'square {name!r} is not a1..c3')
    return FILES.index(name[0]), int(name[1]) - 1


def square_name(i, j):
    return f'{FILES[i]}{j + 1}'


def all_squares():
    """The 9 cells, 'a1', 'b1', 'c1', 'a2', ... 'c3'."""
    return [square_name(i, j) for j in range(len(RANKS)) for i in range(len(FILES))]


def square_center(i, j, square_size=0.060, squares=3):
    """Centre of square (i, j) in the board frame, on the playing surface: array [x, y, 0]."""
    half = (squares - 1) / 2.0
    return np.array([(j - half) * square_size, (half - i) * square_size, 0.0])


def supply_places(offset_y=0.140, spacing=0.045, n_x=5, n_o=4):
    """{'x1': array [x, y, 0], ..., 'o4': ...}: where the marks start, in the board frame."""
    out = {}
    for kind, n, side in (('x', n_x, +1), ('o', n_o, -1)):
        for k in range(n):
            out[f'{kind}{k + 1}'] = np.array([(k - (n - 1) / 2) * spacing, side * offset_y, 0.0])
    return out


# --------------------------------------------------------------------------- rotations
def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rot_x_pi():
    return np.diag([1.0, -1.0, -1.0])


def transform(R, p):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


# --------------------------------------------------------------------------- registration
def fit_rigid(points_tab, points_base):
    """Rigid transform ^base_tab T that best maps points_tab onto points_base (least squares).

    Kabsch / SVD, with the determinant fix so that R is a rotation, not a reflection.
    Needs >= 3 points that are not on a line. Returns (T, residuals) where residuals[k] is the
    distance in metres between T @ points_tab[k] and points_base[k].
    """
    A = np.asarray(points_tab, dtype=float).reshape(-1, 3)
    B = np.asarray(points_base, dtype=float).reshape(-1, 3)
    if A.shape != B.shape:
        raise ValueError('points_tab and points_base must have the same shape')
    if len(A) < 3:
        raise ValueError('the registration needs at least 3 reference points (FR-02)')
    ca, cb = A.mean(axis=0), B.mean(axis=0)
    Ac, Bc = A - ca, B - cb
    # collinear points leave a rotation about their line undetermined
    if np.linalg.svd(Ac, compute_uv=False)[1] < 1e-3:
        raise ValueError('the reference points are (almost) collinear: pick points that span a plane')
    U, _, Vt = np.linalg.svd(Ac.T @ Bc)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    T = transform(R, cb - R @ ca)
    res = np.linalg.norm((A @ R.T + T[:3, 3]) - B, axis=1)
    return T, res


def frame_from_three_points(squares, tips_base, square_size=0.060, squares_n=3):
    """Board frame from three touched squares, by building the axes (ACT III, "Matrizes de
    ROTACAO": the columns of ^A_B R are the axes of {B} written in {A}).

        squares   (s0, s_file, s_rank): s0 is the origin square; s_file lies on the same RANK
                  as s0 (it runs along the files, the board y axis); s_rank on the same FILE
                  (it runs along the ranks, the board x axis). Ex.: ('a1', 'c1', 'a3').
        tips_base the three tool-tip positions, in the base frame.

    X = unit(p_rank - p0) (with the sign of the board x direction), Y = unit(p_file - p0)
    (with the sign of the board y direction), Z = X x Y, and Y is redone as Z x X so that the
    three axes are exactly orthonormal even though the touches are noisy. The origin of the
    BOARD frame is the centre of the playing area, so it is p0 minus the position of s0 in
    that frame, rotated into the base. Returns (T, residuals) like fit_rigid.
    """
    s0, s_f, s_r = squares
    P = np.asarray(tips_base, dtype=float).reshape(3, 3)
    c0, cf, cr = (square_center(*parse_square(s), square_size, squares_n) for s in (s0, s_f, s_r))
    dx, dy = cr - c0, cf - c0           # the same directions, written in the board frame
    if abs(dx[1]) > 1e-9 or abs(dy[0]) > 1e-9 or abs(dx[0]) < 1e-9 or abs(dy[1]) < 1e-9:
        raise ValueError('squares must be (origin, same rank / other file, same file / other rank), '
                         "e.g. ('a1', 'c1', 'a3')")
    sx, sy = np.sign(dx[0]), np.sign(dy[1])
    u, v = P[2] - P[0], P[1] - P[0]
    if min(np.linalg.norm(u), np.linalg.norm(v)) < 1e-3 or \
            np.linalg.norm(np.cross(u, v)) < 1e-3 * np.linalg.norm(u) * np.linalg.norm(v):
        raise ValueError('the three points are (almost) collinear: pick squares that span a plane')
    X = sx * u / np.linalg.norm(u)
    Y0 = sy * v / np.linalg.norm(v)
    Z = np.cross(X, Y0)
    Z /= np.linalg.norm(Z)
    Y = np.cross(Z, X)
    R = np.column_stack([X, Y, Z])
    T = transform(R, P[0] - R @ c0)
    pts_tab = np.array([c0, cf, cr])
    res = np.linalg.norm((pts_tab @ R.T + T[:3, 3]) - P, axis=1)
    return T, res


def tip_position(T_base_flange, tcp_offset):
    """Tip of the closed fingers in the base frame, from ^0_6 T (the forward kinematics)."""
    return T_base_flange[:3, 3] + T_base_flange[:3, :3] @ np.array([0.0, 0.0, tcp_offset])


# --------------------------------------------------------------------------- the board
class Board:
    """Board geometry + registration: square -> poses in the base frame."""

    def __init__(self, cfg, T_base_tab=None, registered=False):
        self.cfg = cfg
        b = cfg['board']
        self.squares = int(b['squares'])
        self.square_size = float(b['square_size'])
        self.tcp_offset = float(cfg['tool']['tcp_offset'])
        self.tool_yaw = float(cfg['tool'].get('yaw', 0.0))
        self.h = dict(cfg['heights'])
        self.piece = dict(cfg['piece'])
        sup = cfg.get('supply', {})
        self.supply = supply_places(float(sup.get('offset_y', 0.140)), float(sup.get('spacing', 0.045)),
                                    int(sup.get('n_x', 5)), int(sup.get('n_o', 4)))
        self.registered = registered
        self.method = None
        if T_base_tab is None:
            n = b['nominal_T_base_tab']
            T_base_tab = transform(rot_z(float(n['yaw'])), n['xyz'])
        self.T_base_tab = np.asarray(T_base_tab, dtype=float)

    # -- construction -------------------------------------------------------
    @classmethod
    def load(cls, config_path, registration_path=None):
        """Board from the config; if a registration file exists it replaces the nominal pose."""
        with open(config_path) as f:
            cfg = yaml.safe_load(f)
        if registration_path and os.path.exists(registration_path):
            with open(registration_path) as f:
                reg = yaml.safe_load(f)
            return cls(cfg, np.array(reg['T_base_tab'], dtype=float), registered=True)
        return cls(cfg)

    # -- heights ------------------------------------------------------------
    @property
    def h_voo(self):
        """Flight height of the tool tip (derived, see config/challenge.yaml): the carried piece
        has to clear the top of the marks already played (25 mm) by fly_clearance (PR-07, >= 10 mm)."""
        return self.h['h_grasp'] + self.piece['height'] + self.h['fly_clearance']

    def height(self, name):
        return self.h_voo if name == 'h_voo' else float(self.h[name])

    # -- poses --------------------------------------------------------------
    def center_tab(self, square, h=0.0):
        """Centre of a cell ('a1'..'c3') or of a supply place ('x1'..'x5', 'o1'..'o4'), h above
        the table, in the board frame."""
        name = square.strip().lower()
        if name in self.supply:
            p = self.supply[name].copy()
        else:
            i, j = parse_square(name)
            p = square_center(i, j, self.square_size, self.squares)
        p[2] = h
        return p

    def point(self, square, h=0.0):
        """Position of a point h above the centre of the square, in the base frame."""
        p = self.center_tab(square, h)
        return self.T_base_tab[:3, :3] @ p + self.T_base_tab[:3, 3]

    def tip_pose(self, square, h=0.0, yaw=None):
        """Pose of the tool tip over the square, tool pointing down, in the base frame (4x4)."""
        yaw = self.tool_yaw if yaw is None else yaw
        R_tab_tool = rot_z(yaw) @ rot_x_pi()
        return transform(self.T_base_tab[:3, :3] @ R_tab_tool, self.point(square, h))

    def flange_pose(self, square, h=0.0, yaw=None):
        """Same pose for the flange (frame 6): what the IK of LW2 takes as target."""
        T = self.tip_pose(square, h, yaw)
        return transform(T[:3, :3], T[:3, 3] - T[:3, :3] @ np.array([0.0, 0.0, self.tcp_offset]))

    # -- registration -------------------------------------------------------
    def register(self, squares, tips_base, method='axes'):
        """Set ^base_tab T from the tool-tip positions measured on the given squares (centres,
        on the playing surface). Returns the residuals in metres.

        method='axes': the frame is built from the axes of the board (exactly 3 squares, in the
                       order origin, same rank, same file: see frame_from_three_points).
        method='svd' : least squares over 3 or more squares, any squares (fit_rigid).
        """
        if method == 'axes':
            T, res = frame_from_three_points(squares, tips_base, self.square_size, self.squares)
        elif method == 'svd':
            T, res = fit_rigid([self.center_tab(s) for s in squares], tips_base)
        else:
            raise ValueError("method must be 'axes' or 'svd'")
        self.T_base_tab = T
        self.registered = True
        self.method = method
        return res

    def check_error(self, square, tip_base):
        """Distance in metres between the measured tip and the position the registration predicts
        for the centre of the square (T-01: not a square used in the fit)."""
        return float(np.linalg.norm(np.asarray(tip_base, dtype=float) - self.point(square)))

    def save_registration(self, path, squares, tips_base, residuals):
        data = {
            'T_base_tab': [[float(v) for v in row] for row in self.T_base_tab],
            'method': self.method,
            'reference_squares': list(squares),
            'tips_base': [[float(v) for v in p] for p in tips_base],
            'residuals_m': [float(r) for r in residuals],
            'rms_m': float(np.sqrt(np.mean(np.square(residuals)))),
        }
        with open(path, 'w') as f:
            yaml.safe_dump(data, f, sort_keys=False)