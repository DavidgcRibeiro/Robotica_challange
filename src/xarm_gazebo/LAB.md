# xarm_gazebo: the lab's copy

This is a copy of `xarm_gazebo` from `xarm_ros2` (branch `jazzy`, as built into the image), kept
here so that it shadows the image's package once it is built (`lab build`). Everything is upstream
except these:

| File | Change |
|---|---|
| `launch/_robot_beside_table_gazebo.launch.py` | the Gazebo spawn yaw of the robot, `-Y 1.571` → `-Y -1.571` |
| `worlds/table_gz.world` | gravity, `0 0 0` → `0 0 -9.81` |
| `launch/lite6_beside_table_gazebo.launch.py` | `add_gripper` defaults to `true` (upstream `false`) |
| `launch/_robot_beside_table_gazebo.launch.py` | `lab_fix_lite_gripper()`: the Lite gripper can move in Gazebo Harmonic, and its fingers sit 8 mm further out (`lab_widen_lite_gripper()`) |
| `config/lite_gripper_controllers.yaml`, `CMakeLists.txt` | the gripper's controller (new file, installed with `config/`) |
| `launch/_robot_beside_table_gazebo.launch.py` | starts `lite6_tictactoe`'s `spawn_board` (`spawn_board:=false` leaves the table empty) |

**The yaw.** Upstream spawns the Lite 6 on the edge of the table, facing off it. With the yaw changed
it faces −y, onto the table, where `lite6_tictactoe` puts the tic-tac-toe board (`-0.2, -0.74`: 0.24 m
in front of the base axis). Both `lab sim` and `lab sim-lite` use this launch file. Only the `gz` branch
of the launch file is changed; the `ignition` and classic Gazebo branches are not used here.

**The gravity.** Upstream turned it off in 2022 (`humble: change gravity from [0 0 -9.81] to
[0 0 0]`), presumably so that the arm does not sag. With it off, nothing rests on the board: a piece
pushed would keep sliding, because friction needs a weight to act on. With it on, the position
controller of the arm still holds its pose: 0.1 mrad of drift after ten idle seconds, and 0.2 mrad
of error at the end of a move. If you ever see the arm sag in your own controller, this is the
first thing to suspect.

**The board.** The upstream world is hard-coded, so the launch file starts `lite6_tictactoe`'s
`spawn_board`, which waits for Gazebo, puts the board and its marks into the running world, and
exits (until 2026-12-10 `docker/lab` did this for the checkerboard of `lite6_checkers`, now in
`archive/`). If `lite6_tictactoe` is not built, the simulation starts without the board and says so.

**The gripper.** The lab's arms carry the Lite gripper, so the simulation does too: `lab sim-lite`
and `lab sim` fit it by default (`lab sim` through the lab's copy of `xarm_moveit_config`, see its
`LAB.md`); `add_gripper:=false` gives the bare arm. The gripper is attached to `link_eef`, which
does not move, so frame {6} and every result of Labworks 1 to 3 stay as they were; it adds
`link_tcp`, 83.6 mm further along the tool axis, and a joint `finger_joint1` on `/joint_states`
(read the arm's joints by name, as the labworks do). Upstream loads the gripper but cannot move it
in Gazebo Harmonic, for two reasons, both fixed in the robot description by `lab_fix_lite_gripper()`:
`xarm_controller` has no `lite_gripper_controllers.yaml`, so the controller that the launch file
starts has no type (the lab's file is merged in); and the URDF names the mimic plugin of
`finger_joint2` in a way gz-sim refuses (renamed to the plugin's registered alias, so the second
finger mirrors the first). Open and close it with the action
`/lite_gripper_traj_controller/follow_joint_trajectory` on `finger_joint1`: 0 is closed,
0.0089 m is open (each finger moves 8.9 mm, 17.8 mm in all). Measured in Gazebo: both fingers at
±8.9 mm open, ±4.0 mm for 0.004, 0 closed.

**The finger gap.** Upstream, the gap between the fingers runs from about 4.8 mm (closed) to 22.6 mm
(open), measured by grasping cylinders in Gazebo. The lab's real gripper closes to a gap of about
21 mm (measured fully closed, 2026-12-11) and holds 25 mm, so `lab_widen_lite_gripper()` moves each
finger 8 mm outwards (the origins of `finger_joint1` and `finger_joint2`): the simulated gap runs
from about 20.8 mm to 38.6 mm, with the same travel. The value is `LITE_GRIPPER_FINGER_SHIFT` in the
launch file. MoveIt's own model of the gripper (`lab sim`) is not
widened: it only draws the fingers in RViz and checks them for collisions.

To go back to upstream, delete this folder and run `lab build`; to see what differs from the image:

```bash
diff -r /opt/xarm_ws/src/xarm_ros2/xarm_gazebo ~/dev_ws/src/xarm_gazebo
```
