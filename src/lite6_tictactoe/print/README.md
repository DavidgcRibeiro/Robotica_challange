# Printing the tic-tac-toe set

Each part comes as `.stl` (to slice) and `.step` (exact geometry, to open in FreeCAD, Fusion or
Onshape and measure).

| Part | How many | Size (mm) | Notes |
|---|---|---|---|
| `tictactoe_board` | 1 | 180 × 180 × 4 | only the four grid lines, bars 6 mm wide and 4 mm high, one piece (about 17 cm³ of filament); lies on the table |
| `mark_x` | 5 | 41 × 41 × 25 (two 50 × 8 mm bars, crossed, and a Ø 25 cylinder) | one colour |
| `mark_o` | 4 | Ø 25 × 25, Ø 15 bore | another colour |

**Or on paper:** `tictactoe_board_paper.pdf` is the same grid on A4. Print it at 100 % (actual
size, no "fit to page"); the bar at the bottom measures 100 mm when the scale is right. The robot's
side is the bottom of the page. Tape it to the table.

Units are millimetres; every part lies flat side down, no supports needed. PLA, 0.2 mm layers,
3 walls and about 20 % infill are enough.

What must hold after printing, because the grasp depends on it:

- **gripped cylinder Ø 25 mm** (X and O): the gripper holds 25 mm and not 11 mm;
- **X's bars at most 6 mm high**: the fingertips pass 5 mm above them;
- **top 25 mm** above the underside;
- **board bars at most 4 mm high**: the fingertips pass above them, 11 mm over the table.

The files are generated with build123d by `lite6_tictactoe/make_cad.py` (the PDF by
`make_paper.py`) from the dimensions in
`lite6_tictactoe/make_models.py`: change a dimension there, not in a CAD tool, so that the
simulation and the print stay the same.
