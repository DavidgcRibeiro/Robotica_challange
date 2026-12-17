"""
Send the arm to a cell (or a supply place) of the board: the tip of the closed fingers on its
centre, tool pointing down. A helper to run the registration (FR-02) and T-01 in Gazebo, where
the arm cannot be moved by hand.

    ros2 run lite6_challenge goto_square [--board-world X Y Z YAW] [--registration FILE] [--real]

Where the board is (the board frame in link_base), in this order of priority:
    --board-world X Y Z YAW   the board pose in the Gazebo WORLD, the same numbers as given to
                              `ros2 run lite6_tictactoe spawn_board --x X --y Y --z Z --yaw YAW`
                              (for T-01 in Gazebo: the TRUE pose, which the registration has
                              to find; the config keeps the nominal one)
    --registration FILE       a registration file written by register_board
    (nothing)                 the nominal pose of config/challenge.yaml

At the prompt:
    a1            tip to the centre of a1, on the surface (h = 0): ready for `touch a1`
    a1 50         tip 50 mm above the centre of a1
    x3            the same for a supply place (x1..x5, o1..o4)
    ab12          tip on a crossing or a line end of the grid (ab12 bc12 ab23 bc23, ab1 ab3 bc1 bc3
                  12a 12c 23a 23c: see register_board), ON TOP of the line (line_height) when no
                  height is given
    erro          T-01 in the session: after nudging the tip exactly onto the point, the error
                  between where it is (forward kinematics) and where the registration predicts
                  the point; appended to ~/shared/logs/t01_sessao.jsonl
    n 2 -1 0      nudge the tip by (2, -1, 0) mm from where it is now, in the BOARD frame
                  (x away from the robot, y to its left, z up); at most 10 mm per nudge
    up            tip back to h_wait above the last target
    quit

On the real arm (--real): every move waits for Enter, the speed is lower, a cell command with
h < 0 is refused, and nudges stop 10 mm below the predicted surface (the real table may be a
few mm off the nominal pose: come down 1 mm at a time).
Go to `a1 10`, centre the tip over a1 with nudges in x and y, then come down with `n 0 0 -1`
until the closed fingers just touch the table, and `touch a1` in register_board.

Every move goes first to h_wait above the target, then straight down. The joint angles come
from inverse_kinematics() of lite6_ik (the same function the ik_node of LW2 runs), so the
ik_node does not need to be running. After each move the tip is also read from tf
(link_base -> link_eef, i.e. the robot model, not our forward kinematics) and compared with
the target: a few mm or more there means the forward kinematics or tcp_offset is wrong.
"""
import argparse
import math
import os
import sys

import numpy as np

from lite6_challenge.board import Board, grid_point, rot_z, transform

# Gazebo world pose of link_base (lite6_tictactoe README): (-0.2, -0.5, 1.021), yaw -90 deg
BASE_WORLD = (-0.2, -0.5, 1.021, -math.pi / 2)
JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']


def board_in_base_from_world(x, y, z, yaw, base_world=BASE_WORLD):
    """^base_tab T from the board pose in the Gazebo world (spawn_board's --x --y --z --yaw)."""
    bx, by, bz, byaw = base_world
    T_w_base = transform(rot_z(byaw), [bx, by, bz])
    T_w_tab = transform(rot_z(yaw), [x, y, z])
    return np.linalg.inv(T_w_base) @ T_w_tab


def solve(flange_T, q_now):
    """Joint angles for a flange pose with the IK of LW2, the solution nearest q_now, or None."""
    from lite6_ik.inverse_kinematics import inverse_kinematics, select_solution
    sols = inverse_kinematics(flange_T)
    if not sols:
        return None
    q = select_solution(sols, q_now)
    return None if q is None else np.asarray(q, dtype=float)


def main(args=None):
    try:
        import rclpy
        from ament_index_python.packages import get_package_share_directory
        from builtin_interfaces.msg import Duration
        from control_msgs.action import FollowJointTrajectory
        from rclpy.action import ActionClient
        from rclpy.node import Node
        from rclpy.time import Time
        from sensor_msgs.msg import JointState
        from tf2_ros import Buffer, TransformListener
        from trajectory_msgs.msg import JointTrajectoryPoint
    except ImportError:
        raise SystemExit('ROS 2 is not available here: run this inside the container.')

    rclpy.init(args=args)
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', default=None)
    p.add_argument('--board-world', nargs=4, type=float, metavar=('X', 'Y', 'Z', 'YAW'))
    p.add_argument('--registration', default=None)
    p.add_argument('--real', action='store_true', help='the real arm: confirm every move, slower')
    p.add_argument('--max-speed', type=float, default=None,
                   help='rad/s, the slowest joint sets the time (default 0.35, 0.2 with --real)')
    p.add_argument('--action', default='/lite6_traj_controller/follow_joint_trajectory')
    a = p.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if a.max_speed is None:
        a.max_speed = 0.2 if a.real else 0.35

    config = a.config or os.path.join(get_package_share_directory('lite6_challenge'),
                                      'config', 'challenge.yaml')
    if a.board_world:
        board = Board.load(config)
        board.T_base_tab = board_in_base_from_world(*a.board_world)
        source = f'Gazebo world pose {a.board_world}'
    elif a.registration:
        board = Board.load(config, a.registration)
        if not board.registered:
            raise SystemExit(f'{a.registration} not found')
        source = f'registration {a.registration}'
    else:
        board = Board.load(config)
        source = 'nominal pose of the config'
    xyz = board.T_base_tab[:3, 3]
    yaw = math.atan2(board.T_base_tab[1, 0], board.T_base_tab[0, 0])
    print(f'board frame in link_base ({source}): xyz = [{xyz[0]:.4f}, {xyz[1]:.4f}, {xyz[2]:.4f}] m, '
          f'yaw = {yaw:.4f} rad')
    h_wait = board.height('h_wait')

    class Mover(Node):
        def __init__(self):
            super().__init__('goto_square')
            self.q = None
            self.create_subscription(JointState, '/joint_states', self._on_js, 10)
            self.action = ActionClient(self, FollowJointTrajectory, a.action)
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, self)

        def _on_js(self, msg):
            pos = dict(zip(msg.name, msg.position))
            if all(n in pos for n in JOINT_NAMES):
                self.q = np.array([pos[n] for n in JOINT_NAMES])

        def move(self, q_target):
            span = float(np.max(np.abs(q_target - self.q)))
            duration = max(3.0, span / a.max_speed)
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = JOINT_NAMES
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q_target]
            pt.velocities = [0.0] * 6
            sec = int(duration)
            pt.time_from_start = Duration(sec=sec, nanosec=int((duration - sec) * 1e9))
            goal.trajectory.points = [pt]
            fut = self.action.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
            handle = fut.result()
            if handle is None or not handle.accepted:
                raise RuntimeError('trajectory goal rejected by the controller')
            res = handle.get_result_async()
            rclpy.spin_until_future_complete(self, res, timeout_sec=duration + 15.0)
            for _ in range(20):                         # settle, and fresh joint states
                rclpy.spin_once(self, timeout_sec=0.05)

        def tip_from_tf(self):
            try:
                ts = self.tf.lookup_transform('link_base', 'link_eef', Time())
            except Exception:
                return None
            t, r = ts.transform.translation, ts.transform.rotation
            x, y, z, w = r.x, r.y, r.z, r.w
            z_axis = np.array([2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)])
            return np.array([t.x, t.y, t.z]) + board.tcp_offset * z_axis

    node = Mover()
    print('waiting for /joint_states and the trajectory controller ...')
    while rclpy.ok() and node.q is None:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not node.action.wait_for_server(timeout_sec=15.0):
        raise SystemExit(f'no trajectory controller on {a.action}: is the simulation running?')
    print(__doc__.split('At the prompt:')[1].split('Every move')[0])

    def confirm(text):
        """On the real arm nothing moves without Enter."""
        if not a.real:
            return True
        ans = input(f'  {text}  Workspace clear, hand on the e-stop? Enter to move, anything else to skip: ')
        return ans.strip() == ''

    def tab_offset_to_base(d_tab):
        return board.T_base_tab[:3, :3] @ np.asarray(d_tab, dtype=float)

    def go(name, h, off):
        """Tip to centre(name) + h up + off (board frame, m). True if it moved."""
        F = board.flange_pose(name, h)
        F[:3, 3] += tab_offset_to_base(off)
        q = solve(F, node.q)
        if q is None:
            print(f'  {name} at {h * 1000:.0f} mm: no IK solution within the joint limits')
            return False
        dq = np.degrees(np.max(np.abs(q - node.q)))
        if not confirm(f'-> {name}, h = {h * 1000:.1f} mm, offset = {np.round(np.array(off) * 1000, 1)} mm '
                       f'(largest joint change {dq:.1f} deg).'):
            print('  skipped')
            return False
        node.move(q)
        return True

    def report(name, h, off):
        target = board.point(name, h) + tab_offset_to_base(off)
        tip = node.tip_from_tf()
        if tip is not None:
            err = (tip - target) * 1000
            print(f'  tip (tf) - target = [{err[0]:+.1f}, {err[1]:+.1f}, {err[2]:+.1f}] mm, '
                  f'|e| = {np.linalg.norm(err):.1f} mm')

    last = None
    last_h = 0.0
    off = np.zeros(3)
    try:
        while rclpy.ok():
            try:
                cmd = input('goto> ').split()
            except EOFError:
                break
            if not cmd:
                continue
            if cmd[0] in ('quit', 'exit', 'q'):
                break
            if cmd[0] == 'n':
                if last is None:
                    print('  no target yet: go to a cell first')
                    continue
                try:
                    d = np.array([float(v) for v in cmd[1:4]]) / 1000.0
                    assert len(d) == 3
                except (ValueError, AssertionError):
                    print('  usage: n dx dy dz   (mm, board frame)')
                    continue
                if np.max(np.abs(d)) > 0.010:
                    print('  at most 10 mm per nudge')
                    continue
                new_off = off + d
                if a.real and last_h + new_off[2] < -0.010:
                    print('  refused: more than 10 mm below the table surface the board pose predicts')
                    continue
                if go(last, last_h, new_off):
                    off = new_off
                    print(f'  tip at h = {(last_h + off[2]) * 1000:.1f} mm, offset x {off[0] * 1000:+.1f} '
                          f'y {off[1] * 1000:+.1f} mm from the centre of {last}')
                    report(last, last_h, off)
                continue
            if cmd[0] == 'erro':
                if last is None:
                    print('  no target yet: go to a point first')
                    continue
                from lite6_kinematics.forward_kinematics import forward_kinematics
                from lite6_challenge.board import tip_position
                tip = tip_position(forward_kinematics(node.q), board.tcp_offset)
                pred = board.reference_point(last)
                d_tab = board.T_base_tab[:3, :3].T @ (tip - pred)
                err = float(np.linalg.norm(tip - pred))
                tol = float(board.cfg['board']['check_tolerance'])
                print(f'  T-01 {last}: error {err * 1000:.2f} mm (board x {d_tab[0] * 1000:+.1f}, '
                      f'y {d_tab[1] * 1000:+.1f}, z {d_tab[2] * 1000:+.1f})  ->  {"OK" if err < tol else "FAIL"} '
                      f'(< {tol * 1000:.0f} mm)')
                import json
                from datetime import datetime
                logs = os.path.expanduser('~/shared/logs')
                os.makedirs(logs, exist_ok=True)
                with open(os.path.join(logs, 't01_sessao.jsonl'), 'a') as f:
                    f.write(json.dumps({'data': datetime.now().isoformat(timespec='seconds'), 'ponto': last,
                                        'erro_mm': round(err * 1000, 2),
                                        'erro_xyz_tab_mm': [round(v * 1000, 2) for v in d_tab],
                                        'empurroes_mm': [round(v * 1000, 1) for v in off],
                                        'registo': a.registration, 'ok': err < tol}) + '\n')
                continue
            if cmd[0] == 'up':
                if last is None:
                    print('  no target yet')
                    continue
                name = last
                plan = [h_wait]
                keep = off * np.array([1, 1, 0])
            else:
                name = cmd[0].lower()
                try:
                    on_line = grid_point(name, board.square_size) is not None
                    h = float(cmd[1]) / 1000.0 if len(cmd) > 1 else (board.line_height if on_line else 0.0)
                    board.center_tab(name)
                except (ValueError, IndexError) as e:
                    print(f'  {e}' if str(e) else '  usage: a1 [height_mm]')
                    continue
                if a.real and h < 0:
                    print('  refused on the real arm: h < 0 is below the table')
                    continue
                plan = [h_wait, h] if h < h_wait else [h]
                keep = np.zeros(3)
            ok = True
            for hh in plan:
                if not go(name, hh, keep):
                    ok = False
                    break
            if not ok:
                continue
            off = keep
            last_h = plan[-1]
            report(name, last_h, off)
            last = name
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())