# archive

Packages kept for reference, **not built**: `lab build` only builds `src/`.

| Folder | What it was |
|---|---|
| `lite6_checkers/` | the draughts board (8 × 8 squares of 30 mm) and its 24 men, of the Final Challenge until 2026-12-10, when the Challenge became tic-tac-toe (`src/lite6_tictactoe`). Its README is as it was. |

To use one again, move it back into `src/` and run `lab build`, then open a new shell. A board
spawner of its own would then compete with `lite6_tictactoe`'s, which the simulation launch file
starts: launch with `spawn_board:=false` and run the other one by hand.
