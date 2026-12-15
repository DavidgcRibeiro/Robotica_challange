# xarm_moveit_config: the lab's copy

This is a copy of `xarm_moveit_config` from `xarm_ros2` (branch `jazzy`, as built into the image),
kept here so that it shadows the image's package once it is built (`lab build`). Everything is
upstream except one thing:

| File | Change |
|---|---|
| `launch/lite6_moveit_gazebo.launch.py` | `add_gripper` defaults to `true` (upstream: not passed, so `false`) |

**Why.** The lab's arms carry the Lite gripper, so `lab sim` (which runs this launch file) fits it
in the simulation by default, as `lab sim-lite` does through the lab's copy of `xarm_gazebo`.
`lab sim add_gripper:=false` gives the bare arm. MoveIt then plans with the gripper's geometry and
drives it through `lite_gripper_traj_controller`. What makes the gripper move in Gazebo Harmonic is
in `xarm_gazebo` (see its `LAB.md`). `lab moveit` and `lab real` use the other launch files of this
package, which are unchanged.

To go back to upstream, delete this folder and run `lab build`; to see what differs from the image:

```bash
diff -r /opt/xarm_ws/src/xarm_ros2/xarm_moveit_config ~/dev_ws/src/xarm_moveit_config
```
