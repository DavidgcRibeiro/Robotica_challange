"""
Board registration (FR-02, T-01): touch reference squares with the tip of the closed gripper,
fit ^base_tab T, then verify on squares that were NOT used in the fit.

    ros2 run lite6_challenge register_board [--out board_registration.yaml] [--config PATH]

Move the robot by hand / jog until the tip of the closed fingers touches the CENTRE of a square
(on the playing surface), then type at the prompt:

    touch a1      record the tip position (forward kinematics of /joint_states) on a1
    fit           board frame from the three reference squares of the config, built from the
                  axes (origin, same rank, same file: a1, g1, a7); saves --out
    fit svd       least-squares fit over every square touched so far (>= 3); saves --out
    check h8      with the registration fitted: tip-to-prediction error on h8 (T-01: < 4 mm)
    list          what has been recorded
    quit

The reference and check squares proposed in config/challenge.yaml are printed at the start.
Run it in the lab container. The maths is in board.py and is covered by the unit tests; this
node only reads joint states and the keyboard.
"""
import argparse
import os
import sys
import threading

import numpy as np

from lite6_challenge.board import Board, tip_position

try:
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
except ImportError:
    rclpy = None
    Node = object

JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']


def default_config():
    return os.path.join(get_package_share_directory('lite6_challenge'), 'config', 'challenge.yaml')


class Touch(Node):
    def __init__(self):
        super().__init__('register_board')
        self.q = None
        self.create_subscription(JointState, '/joint_states', self._on_js, 10)

    def _on_js(self, msg):
        pos = dict(zip(msg.name, msg.position))
        try:
            self.q = [pos[n] for n in JOINT_NAMES]      # by name, never by index
        except KeyError:
            pass


def main(args=None):
    if rclpy is None:
        raise SystemExit('ROS 2 is not available here: run this inside the container.')
    from lite6_kinematics.forward_kinematics import forward_kinematics
    rclpy.init(args=args)
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--out', default='board_registration.yaml')
    p.add_argument('--config', default=None)
    a = p.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    board = Board.load(a.config or default_config())
    node = Touch()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    ref = board.cfg['board']['reference_squares']
    chk = board.cfg['board']['check_squares']
    tol = float(board.cfg['board']['check_tolerance'])
    print(f'reference squares (config): {ref}    check squares: {chk}    tolerance {tol*1000:.1f} mm')
    touched = {}
    fitted = False
    while True:
        try:
            cmd = input('> ').split()
        except EOFError:
            break
        if not cmd:
            continue
        op = cmd[0]
        if op == 'quit':
            break
        if op == 'list':
            for s, t in touched.items():
                print(f'  {s}: tip = {np.round(t, 4)} m')
        elif op in ('touch', 'check') and len(cmd) == 2:
            if node.q is None:
                print('no /joint_states yet')
                continue
            tip = tip_position(forward_kinematics(node.q), board.tcp_offset)
            if op == 'touch':
                touched[cmd[1].lower()] = tip
                print(f'  {cmd[1]}: tip = {np.round(tip, 4)} m')
            elif not fitted:
                print('fit first')
            else:
                err = board.check_error(cmd[1], tip)
                print(f'  {cmd[1]}: error {err*1000:.2f} mm  ->  {"OK" if err < tol else "FAIL"}')
        elif op == 'fit':
            method = cmd[1] if len(cmd) == 2 else 'axes'
            if method == 'axes':
                sq = list(ref)
            else:
                sq = list(touched)
            missing = [q for q in sq if q not in touched]
            if missing or len(sq) < 3:
                print(f'  touch first: {missing or "at least 3 squares"}')
                continue
            tips = [touched[q] for q in sq]
            try:
                res = board.register(sq, tips, method=method)
            except ValueError as e:
                print(f'  {e}')
                continue
            board.save_registration(a.out, sq, tips, res)
            fitted = True
            print(f'  [{method}] on {sq}: residuals {np.round(res*1000, 2)} mm  (saved to {a.out})')
        else:
            print('touch <sq> | fit [axes|svd] | check <sq> | list | quit')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
