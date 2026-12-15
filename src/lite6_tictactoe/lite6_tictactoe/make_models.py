"""
The tic-tac-toe board of the challenge and its marks, X and O, as SDF models.

    3 x 3 cells of 60 mm  ->  a 180 mm x 180 mm grid, made only of its four lines

This file is the single source of every dimension: models/*/model.sdf are its output, and
make_cad.py builds the printable parts (print/*.step and print/*.stl, and the marks' visual meshes)
from the same numbers, with build123d, and make_paper.py the board to print on paper. To change a
dimension, change it here and regenerate all three:

    python3 -m lite6_tictactoe.make_models models/
    python3 -m lite6_tictactoe.make_cad .          # needs: pip install build123d
    python3 -m lite6_tictactoe.make_paper .        # needs: matplotlib

The board
---------
No plate: the board is its four grid lines, bars 6 mm wide and 4 mm high crossing at right angles,
one piece that lies on the table (little filament, 180 mm fits a 220 mm print bed). The marks
stand on the table, in the 54 mm left inside each cell. The same grid can be printed on paper.

The marks
---------
Both marks are grasped on the same handle, a cylinder of D 25 mm whose top is 25 mm above the
board, so one grasp serves both. The lab's Lite gripper does not close enough to hold 11 mm and
holds 25 mm (tested on the real arm, 2026-12-10); its stroke is 16 mm. The fingertips reach about
6 mm beyond link_tcp, so with link_tcp 17 mm above the board they are 11 mm above it, 5 mm over the
X's bars at any yaw of the gripper, and hold 14 mm of handle:

    O   a tube, D 25 mm outside and D 15 mm inside, 25 mm high: the handle is the whole mark.
    X   two bars 50 mm long, 8 mm wide, 6 mm high, crossed at right angles, with the handle (solid)
        at the crossing.

Frames (the model origins)
--------------------------
    board   centre of the grid, ON the playing surface, the table (z = 0); the bars stand on it.
            x from the robot's side to the far side, y to the robot's left, z up: the board can be
            laid with the yaw of a robot facing it. Cells are named a1 .. c3: file a..c (y
            decreasing, a on the robot's left), rank 1..3 (x increasing, 1 nearest the robot).
    mark    centre of the underside, z up along the handle. An X's bars lie along the diagonals of
            its frame (+-45 deg from x).
"""
import math
import pathlib
import sys

# --- the board ----------------------------------------------------------------------------------
CELLS = 3
CELL = 0.060            # m, cell side
LINE_W = 0.006          # m, width of a grid line, a bar of the printed board
LINE_H = 0.004          # m, height of that bar above the table

# --- the marks ----------------------------------------------------------------------------------
GRIP_D = 0.025          # m, handle diameter: the real gripper holds 25 mm, not 11 mm
GRIP_TOP = 0.025        # m, top of the handle above the board
O_BORE = 0.015          # m, inside diameter of the O tube
BASE_H = 0.006          # m, height of the X's bars
X_LEN = 0.050           # m, each bar, tip to tip
X_W = 0.008             # m, bar width
DENSITY = 1240.0        # kg/m^3, PLA (a print with infill is lighter; it does not matter for a grasp)
MU = 0.5                # friction coefficient mark/board

LIGHT = (0.93, 0.90, 0.82)
LINE = (0.15, 0.15, 0.15)
COLOURS = {'mark_x': (0.75, 0.10, 0.10), 'mark_o': (0.10, 0.25, 0.70)}

FILES = 'abc'


# --- geometry helpers ---------------------------------------------------------------------------
def cell_centre(file_index, rank_index):
    """(x, y) of the centre of cell (file, rank), counted from 0, in the board frame."""
    half = (CELLS - 1) / 2.0
    return (rank_index - half) * CELL, (half - file_index) * CELL


def footprint_radius(name):
    """Radius of the circle around a mark's axis that holds its whole outline, seen from above."""
    if name == 'mark_o':
        return GRIP_D / 2
    return math.hypot(X_LEN / 2, X_W / 2)


def line_offsets():
    """Board-frame offsets of the grid lines: the cell boundaries inside the grid (+-30 mm)."""
    half = CELLS * CELL / 2
    return [-half + k * CELL for k in range(1, CELLS)]


def _cyl(m, r, h, z0):
    """(mass, z of centre, Ixx about own centre, Izz) of a solid cylinder."""
    return m, z0 + h / 2, m * (3 * r * r + h * h) / 12, m * r * r / 2


def _cyl_part(r_out, r_in, h, z0):
    v = math.pi * (r_out ** 2 - r_in ** 2) * h
    m = DENSITY * v
    return m, z0 + h / 2, m * (3 * (r_out ** 2 + r_in ** 2) + h * h) / 12, m * (r_out ** 2 + r_in ** 2) / 2


def _combine(parts):
    """Parts are (m, zc, Ixx, Izz) with Ixx = Iyy (symmetric enough): total about the common centre."""
    m = sum(p[0] for p in parts)
    zc = sum(p[0] * p[1] for p in parts) / m
    ixx = sum(p[2] + p[0] * (p[1] - zc) ** 2 for p in parts)
    izz = sum(p[3] for p in parts)
    return m, zc, ixx, izz


def mass_properties(name):
    """(mass, z of the centre of mass, Ixx = Iyy, Izz) of a mark, from its solid parts."""
    rg = GRIP_D / 2
    if name == 'mark_o':
        return _combine([_cyl_part(rg, O_BORE / 2, GRIP_TOP, 0)])  # the tube
    # X: the handle, full height, and four arms from its surface outwards (Ixx = Iyy by symmetry)
    arm = X_LEN / 2 - rg
    ma = DENSITY * arm * X_W * BASE_H
    rc = rg + arm / 2                                               # arm centre from the axis
    arms_izz = 4 * (ma * (arm ** 2 + X_W ** 2) / 12 + ma * rc ** 2)
    arms_ixx = 4 * ma * (BASE_H ** 2) / 12 + arms_izz / 2           # perpendicular axis, in-plane half
    arms = (4 * ma, BASE_H / 2, arms_ixx, arms_izz)
    return _combine([_cyl_part(rg, 0, GRIP_TOP, 0), arms])


# --- SDF ----------------------------------------------------------------------------------------
def _material(rgb, spec=0.1):
    r, g, b = rgb
    return (f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
            f'<specular>{spec} {spec} {spec} 1</specular></material>')


def _friction():
    return f'        <surface><friction><ode><mu>{MU}</mu><mu2>{MU}</mu2></ode></friction></surface>\n'


def _box(kind, name, size, pose, rgb=None, extra=''):
    sx, sy, sz = size
    x, y, z, yaw = pose
    mat = f'        {_material(rgb, 0.05)}\n' if rgb else ''
    return (f'      <{kind} name="{name}">\n'
            f'        <pose>{x:.6f} {y:.6f} {z:.6f} 0 0 {yaw:.6f}</pose>\n'
            f'        <geometry><box><size>{sx:.6f} {sy:.6f} {sz:.6f}</size></box></geometry>\n'
            f'{mat}{extra}'
            f'      </{kind}>\n')


def _cylinder(kind, name, d, h, z, extra=''):
    return (f'      <{kind} name="{name}">\n'
            f'        <pose>0 0 {z:.6f} 0 0 0</pose>\n'
            f'        <geometry><cylinder><radius>{d / 2:.6f}</radius><length>{h:.6f}</length></cylinder></geometry>\n'
            f'{extra}'
            f'      </{kind}>\n')


def board_bars():
    """[(size, centre)] of the four bars of the grid, (sx, sy) and (x, y) in the board frame (m)."""
    grid = CELLS * CELL
    out = []
    for off in line_offsets():
        out.append(((grid, LINE_W), (0.0, off)))      # along x
        out.append(((LINE_W, grid), (off, 0.0)))      # along y
    return out


def board_sdf():
    # The bars are the whole board: collision and visual alike, standing on z = 0 (the table).
    parts = []
    for k, ((sx, sy), (x, y)) in enumerate(board_bars()):
        pose = (x, y, LINE_H / 2, 0)
        parts.append(_box('collision', f'bar{k}', (sx, sy, LINE_H), pose,
                          extra='        <surface><friction><ode><mu>0.6</mu><mu2>0.6</mu2></ode></friction></surface>\n'))
        parts.append(_box('visual', f'bar{k}', (sx, sy, LINE_H), pose, LINE))
    return (
        '<?xml version="1.0"?>\n'
        '<!-- GENERATED by lite6_tictactoe.make_models: edit that file, not this one. -->\n'
        '<sdf version="1.9">\n'
        '  <model name="tictactoe_board">\n'
        '    <static>true</static>\n'
        '    <link name="board">\n'
        + ''.join(parts) +
        '    </link>\n'
        '  </model>\n'
        '</sdf>\n')


def mark_sdf(name):
    m, zc, ixx, izz = mass_properties(name)
    rgb = COLOURS[name]
    if name == 'mark_o':
        # The tube is solid in the collision model: nothing ever reaches inside it, and a solid
        # cylinder gives the physics engine simpler contacts (the mass is the tube's).
        coll = _cylinder('collision', 'grip', GRIP_D, GRIP_TOP, GRIP_TOP / 2, _friction())
    else:
        coll = ''.join(_box('collision', f'bar{k}', (X_LEN, X_W, BASE_H), (0, 0, BASE_H / 2, yaw),
                            extra=_friction())
                       for k, yaw in enumerate((math.pi / 4, -math.pi / 4)))
        coll += _cylinder('collision', 'grip', GRIP_D, GRIP_TOP - BASE_H, BASE_H + (GRIP_TOP - BASE_H) / 2,
                          _friction())
    # The visual is the printable mesh itself (mm, hence the scale), so what is seen is what is printed.
    visual = ('      <visual name="body">\n'
              f'        <geometry><mesh><uri>meshes/{name}.stl</uri><scale>0.001 0.001 0.001</scale></mesh></geometry>\n'
              f'        {_material(rgb, 0.2)}\n'
              '      </visual>\n')
    return (
        '<?xml version="1.0"?>\n'
        '<!-- GENERATED by lite6_tictactoe.make_models: edit that file, not this one. -->\n'
        '<sdf version="1.9">\n'
        f'  <model name="{name}">\n'
        '    <link name="mark">\n'
        '      <inertial>\n'
        f'        <pose>0 0 {zc:.6f} 0 0 0</pose>\n'
        f'        <mass>{m:.6f}</mass>\n'
        f'        <inertia><ixx>{ixx:.4e}</ixx><iyy>{ixx:.4e}</iyy><izz>{izz:.4e}</izz>'
        '<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>\n'
        '      </inertial>\n'
        + coll + visual +
        '    </link>\n'
        '  </model>\n'
        '</sdf>\n')


def model_config(name, description):
    return ('<?xml version="1.0"?>\n'
            '<model>\n'
            f'  <name>{name}</name>\n'
            '  <version>1.0</version>\n'
            '  <sdf version="1.9">model.sdf</sdf>\n'
            '  <author>\n    <name>cazevedo</name>\n    <email>cazevedo@ipn.pt</email>\n  </author>\n'
            f'  <description>{description}</description>\n'
            '</model>\n')


def models():
    """{model name: (model.sdf text, model.config text)}."""
    grip = f'handle D {GRIP_D * 1000:.0f} mm, {GRIP_TOP * 1000:.0f} mm high'
    return {
        'tictactoe_board': (board_sdf(), model_config(
            'tictactoe_board', f'Tic-tac-toe board: {CELLS} x {CELLS} cells of {CELL * 1000:.0f} mm, only the grid lines, '
                               f'bars {LINE_W * 1000:.0f} mm wide and {LINE_H * 1000:.0f} mm high.')),
        'mark_x': (mark_sdf('mark_x'), model_config(
            'mark_x', f'Tic-tac-toe X: two crossed bars {X_LEN * 1000:.0f} x {X_W * 1000:.0f} mm, {grip}.')),
        'mark_o': (mark_sdf('mark_o'), model_config(
            'mark_o', f'Tic-tac-toe O: tube D {GRIP_D * 1000:.0f} mm outside, D {O_BORE * 1000:.0f} mm inside, '
                      f'{GRIP_TOP * 1000:.0f} mm high, grasped on its outside.')),
    }


def main():
    if len(sys.argv) != 2:
        sys.exit('usage: python3 -m lite6_tictactoe.make_models MODELS_DIR')
    root = pathlib.Path(sys.argv[1])
    for name, (sdf, config) in models().items():
        d = root / name
        d.mkdir(parents=True, exist_ok=True)
        (d / 'model.sdf').write_text(sdf, newline='\n')
        (d / 'model.config').write_text(config, newline='\n')
        print(f'wrote {d}')


if __name__ == '__main__':
    main()
