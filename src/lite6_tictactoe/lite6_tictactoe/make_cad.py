"""
The printable parts of the board and the marks, from the dimensions in make_models.py, with build123d.

    pip install build123d                          # once; not in the lab image, not needed to run
    python3 -m lite6_tictactoe.make_cad .          # from the package folder

Writes, in millimetres, each part one closed solid lying on z = 0 (the print bed):

    print/<part>.step     exact geometry, to open and edit in a CAD tool (FreeCAD, Fusion, Onshape)
    print/<part>.stl      the mesh to slice and print
    models/mark_x/meshes/mark_x.stl, models/mark_o/meshes/mark_o.stl
                          the same marks, as the visual meshes of the Gazebo models

for <part> = tictactoe_board, mark_x, mark_o. Change a dimension in make_models.py, never in the
STEP file, so that the simulation and the print stay the same.
"""
import pathlib
import sys

from lite6_tictactoe import make_models as mm

STL_TOLERANCE = 0.01        # mm, chord deviation of the mesh from the exact surface
STL_ANGULAR = 0.1           # rad


def _mm(v):
    return v * 1000.0


def parts():
    """{name: build123d solid} in millimetres, standing on z = 0."""
    from build123d import Align, Box, Cylinder, Pos, Rot   # only needed here

    bottom = (Align.CENTER, Align.CENTER, Align.MIN)

    def cylinder(d, h, z0=0.0):
        return Pos(0, 0, _mm(z0)) * Cylinder(_mm(d) / 2, _mm(h), align=bottom)

    grip = cylinder(mm.GRIP_D, mm.GRIP_TOP)

    # O: a tube, the handle with a bore through it.
    mark_o = grip - cylinder(mm.O_BORE, mm.GRIP_TOP)

    # X: two bars crossed at right angles, along the diagonals of the mark frame, and the handle.
    bar = Box(_mm(mm.X_LEN), _mm(mm.X_W), _mm(mm.BASE_H), align=bottom)
    mark_x = Rot(0, 0, 45) * bar + Rot(0, 0, -45) * bar + grip

    # Board: no plate, only the four grid lines, as bars crossing at right angles (one piece).
    board = None
    for (sx, sy), (x, y) in mm.board_bars():
        bar = Pos(_mm(x), _mm(y), 0) * Box(_mm(sx), _mm(sy), _mm(mm.LINE_H), align=bottom)
        board = bar if board is None else board + bar

    return {'tictactoe_board': board, 'mark_x': mark_x, 'mark_o': mark_o}


def main():
    from build123d import export_step, export_stl

    if len(sys.argv) != 2:
        sys.exit('usage: python3 -m lite6_tictactoe.make_cad PACKAGE_DIR')
    root = pathlib.Path(sys.argv[1])
    for name, part in parts().items():
        assert part.is_valid and len(part.solids()) == 1, f'{name}: not one valid solid'
        out = root / 'print'
        out.mkdir(parents=True, exist_ok=True)
        export_step(part, str(out / f'{name}.step'))
        stls = [out / f'{name}.stl']
        if name.startswith('mark_'):
            stls.append(root / 'models' / name / 'meshes' / f'{name}.stl')
        for t in stls:
            t.parent.mkdir(parents=True, exist_ok=True)
            export_stl(part, str(t), tolerance=STL_TOLERANCE, angular_tolerance=STL_ANGULAR)
        print(f'wrote {name}: STEP and STL ({part.volume:.0f} mm^3)')


if __name__ == '__main__':
    main()
