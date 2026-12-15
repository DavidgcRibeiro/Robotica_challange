# lite6_tictactoe

The tic-tac-toe board of the Final Challenge and its marks, X and O: as Gazebo models, as files to
3D print for the real cell, and the node that puts them in the simulation.

`lab sim` and `lab sim-lite` start the board and the 9 marks for you: they appear a few seconds
after Gazebo opens, and the camera of the Gazebo window moves to look at the robot and the board.

## The board

**3 × 3 cells of 60 mm: a 180 mm × 180 mm grid**, and nothing else: no plate. The board is its
four grid lines, bars 6 mm wide and 4 mm high crossing at right angles, one piece lying on the
table; the marks stand on the table, in the 54 mm left inside each cell. The same grid can be
printed on paper instead (`print/tictactoe_board_paper.pdf`). Cells are named **a1 .. c3**: file a..c from the robot's left to its right, rank 1..3
from the robot outwards (b2 is the centre).

## The marks

Both marks are grasped the same way, on a **cylinder of Ø 25 mm whose top is 25 mm above the
board**. The lab's Lite gripper does not close enough to hold 11 mm and holds 25 mm (tested on the
real arm); the simulated gripper is widened to match (see `src/xarm_gazebo/LAB.md`).

| Model | Shape | Mass (PLA, solid) |
|---|---|---|
| `mark_o` | a tube, Ø 25 mm outside, Ø 15 mm bore, 25 mm high: the whole mark is the handle | 9.7 g |
| `mark_x` | two bars 50 mm × 8 mm, 6 mm high, crossed at right angles, with a solid Ø 25 mm cylinder at the crossing | 18.2 g |

**Grasping.** Tool vertical, `link_tcp` **17 mm above the surface** the mark stands on, gripper
open (`finger_joint1` = 0.0089), then closed (0). The fingertips reach about 6 mm beyond
`link_tcp`, so they are then 11 mm above the surface: 5 mm over the X's bars at any yaw of the
gripper, with 14 mm of cylinder between the fingers. Lower than about 15 mm, the fingertips land on
the bars. Closed on a mark, `finger_joint1` stops at about 2.2-3 mm (0 means it closed on
nothing), and the action still reports success: read `/joint_states` to know whether a mark is
held. **Release with the mark resting on the surface** (`link_tcp` back at 17 mm): released 1 mm
above it, the mark drops and the opening fingers drag it up to about 3 mm.

Measured in Gazebo (`lab sim`, 2026-12-11, the board of grid lines only, the fingers set to the real
gripper's gap): X and O picked from the supply rows and placed on a1, a2, b1, b2, c2, c3, with no
slip while lifted and, released on the table, within 3.1 mm of the cell centre (five within 2 mm).
Cylinders of 22, 25 and 30 mm are held, 18 mm is not. Earlier, released 1 mm above the surface, up to 3.4 mm. Every
cell and every supply place has an inverse kinematic solution with the
tool vertical at 17 mm and at 60 mm, the nearest joint limit 30° away.

## Where things are

| | World frame |
|---|---|
| Table | top at z = 1.015 |
| Robot base | (−0.2, −0.5, 1.021), yaw −90°: it faces −y, onto the table |
| Board | centre (−0.20, −0.74), playing surface the table, z = 1.015, yaw −90°: on the robot's axis, centre 0.24 m from the base axis, the grid from 0.15 m to 0.33 m |
| X supply | `x1` .. `x5`, on the table, a row 140 mm to the robot's left of the board centre line, 45 mm apart |
| O supply | `o1` .. `o4`, the same on the robot's right |

The board frame (model origin) is the centre of the grid on the playing surface (the table): `x` from the
robot outwards, `y` to the robot's left, `z` up. Cell (file `i`, rank `j`), counted from 0, has
its centre at `x = (j − 1)·0.06`, `y = (1 − i)·0.06`. A mark's origin is the centre of its
underside, `z` up along the handle.

```bash
ros2 run lite6_tictactoe spawn_mark mark_x b2        # one more mark, on a cell
ros2 run lite6_tictactoe spawn_board --x -0.2 --y -0.74 --z 1.015 --yaw -1.5708   # another pose
```

`spawn_board` takes `--no-marks` and `--no-camera`. To try another pose, start the simulation
with `spawn_board:=false` (for example `lab sim-lite spawn_board:=false`) and run it by hand.

## Printing (real cell)

The files are in `print/`: `tictactoe_board` (once), `mark_x` (5), `mark_o` (4), each as `.stl`
to slice and `.step` to open in a CAD tool, in millimetres, each one closed solid, flat side down;
and `tictactoe_board_paper.pdf`, the grid on A4 for an ordinary printer instead of the printed
board. See `print/README.md`.

## Changing a dimension

Every dimension is in `lite6_tictactoe/make_models.py`. Change it there, then regenerate the
models, the parts (drawn with build123d, a Python CAD library) and the paper board, and `lab build`:

```bash
cd ~/dev_ws/src/lite6_tictactoe
python3 -m lite6_tictactoe.make_models models/
pip install build123d && python3 -m lite6_tictactoe.make_cad .
python3 -m lite6_tictactoe.make_paper .
```

The tests in `test/` fail if a file and the generator disagree, or if the handle no longer fits
the gripper.
