"""
Board registration (FR-02, T-01): touch the reference points with the tip of the closed gripper,
fit ^base_tab T, then touch the four inner crossings of the grid, which were NOT used in the fit,
and compare each with the position the registration predicts (T-01: < 4 mm on all four).

    ros2 run lite6_challenge register_board [--out FILE] [--config PATH]

The official board has no frame, only the four inner lines (board.py): the points that can be
touched are the ends of the lines and their crossings, ON TOP of the line (board.line_height):

    line ends    ab1 ab3 bc1 bc3   the line between files a/b (b/c), at its end on the rank-1
                                   (rank-3) side
                 12a 12c 23a 23c   the line between ranks 1/2 (2/3), at its end on the a (c) side
    crossings    ab12 bc12 ab23 bc23
    cells        a1 .. c3 (centre, on the table), as before

Bring the tip of the closed fingers onto the point (goto_square in another terminal, with nudges,
or by hand), then type at the prompt:

    touch ab1     record the tip position (forward kinematics of /joint_states) on ab1
    fit           the board frame from the reference points of the config (reference_points, by
                  default ab1 ab3 12c) with its method (registration_method, by default `axes`:
                  the three-point method, the axes built from the touches); saves --out
    fit svd       the same points, least squares instead
    fit all       least squares over every point touched so far (>= 3); saves --out
    check ab12    with the registration fitted: tip-to-prediction error on ab12 (< 4 mm)
    t01           the T-01 table: residuals of the fit, error on every point checked, pass/fail;
                  saved to ~/shared/logs/t01_<date>.json
    list          what has been recorded
    quit

Run it in the lab container. The maths is in board.py and is covered by the unit tests; this
node only reads joint states and the keyboard.
"""
import argparse
import json
import os
import sys
import threading
from datetime import datetime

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


def registration_settings(board):
    """(reference points, method, check points, tolerance) from the config; the older keys
    reference_squares / check_squares (cells, axes method) are still understood."""
    b = board.cfg['board']
    if 'reference_points' in b:
        ref, method = list(b['reference_points']), b.get('registration_method', 'svd')
    else:
        ref, method = list(b['reference_squares']), 'axes'
    chk = list(b.get('check_points', b.get('check_squares', [])))
    return ref, method, chk, float(b['check_tolerance'])


def t01_report(board, ref, method, residuals, checks, tol, out_file=None):
    """The T-01 record: dict (written as JSON) and the lines to print."""
    rep = {
        'teste': 'T-01', 'data': datetime.now().isoformat(timespec='seconds'),
        'square_size': board.square_size, 'line_height': board.line_height,
        'metodo': method, 'pontos_referencia': list(ref),
        'residuos_mm': [round(float(r) * 1000, 2) for r in residuals],
        'registo': out_file,
        'tolerancia_mm': tol * 1000,
        'verificacao': [{'ponto': k, 'erro_mm': round(e * 1000, 2),
                         'erro_xyz_tab_mm': [round(v * 1000, 2) for v in d],
                         'ok': bool(e < tol)} for k, (e, d) in checks.items()],
    }
    rep['aprovado'] = bool(checks) and all(c['ok'] for c in rep['verificacao'])
    lines = [f'T-01  fit [{method}] on {ref}: residuals {rep["residuos_mm"]} mm']
    for c in rep['verificacao']:
        dx, dy, dz = c['erro_xyz_tab_mm']
        lines.append(f'  {c["ponto"]:5s} error {c["erro_mm"]:5.2f} mm   (board x {dx:+.1f}, y {dy:+.1f}, '
                     f'z {dz:+.1f})   {"OK" if c["ok"] else "FAIL"}')
    lines.append(f'  {"PASSED" if rep["aprovado"] else "NOT passed"}: {len(checks)} point(s) checked, '
                 f'tolerance {tol * 1000:.1f} mm')
    return rep, lines


def main(args=None):
    if rclpy is None:
        raise SystemExit('ROS 2 is not available here: run this inside the container.')
    from lite6_kinematics.forward_kinematics import forward_kinematics
    rclpy.init(args=args)
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--out', default='board_registration.yaml')
    p.add_argument('--config', default=None)
    p.add_argument('--logs', default=os.path.expanduser('~/shared/logs'))
    a = p.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    board = Board.load(a.config or default_config())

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

    node = Touch()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    ref, method, chk, tol = registration_settings(board)
    print(f'square size {board.square_size * 1000:.0f} mm, line height {board.line_height * 1000:.1f} mm')
    print(f'reference points: {ref} ({method})    check points: {chk}    tolerance {tol * 1000:.1f} mm')
    touched, checks = {}, {}
    fit = None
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
            for s, (e, _) in checks.items():
                print(f'  check {s}: {e * 1000:.2f} mm')
        elif op in ('touch', 'check') and len(cmd) == 2:
            name = cmd[1].lower()
            try:
                board.reference_tab(name)
            except ValueError as e:
                print(f'  {e}')
                continue
            if node.q is None:
                print('no /joint_states yet')
                continue
            tip = tip_position(forward_kinematics(node.q), board.tcp_offset)
            if op == 'touch':
                touched[name] = tip
                print(f'  {name}: tip = {np.round(tip, 4)} m')
            elif fit is None:
                print('fit first')
            else:
                err = board.check_error(name, tip)
                d_tab = board.T_base_tab[:3, :3].T @ (tip - board.reference_point(name))
                checks[name] = (err, d_tab)
                print(f'  {name}: error {err * 1000:.2f} mm (board x {d_tab[0] * 1000:+.1f}, '
                      f'y {d_tab[1] * 1000:+.1f}, z {d_tab[2] * 1000:+.1f})  ->  {"OK" if err < tol else "FAIL"}')
        elif op == 'fit':
            if len(cmd) == 2 and cmd[1] == 'all':
                pts, m = list(touched), 'svd'
            elif len(cmd) == 2:
                pts, m = list(ref), cmd[1]
            else:
                pts, m = list(ref), method
            missing = [q for q in pts if q not in touched]
            if missing or len(pts) < 3:
                print(f'  touch first: {missing or "at least 3 points"}')
                continue
            tips = [touched[q] for q in pts]
            try:
                res = board.register(pts, tips, method=m)
            except ValueError as e:
                print(f'  {e}')
                continue
            board.save_registration(a.out, pts, tips, res)
            fit = (pts, m, res)
            checks.clear()
            print(f'  [{m}] on {pts}: residuals {np.round(res * 1000, 2)} mm  (saved to {a.out})')
        elif op == 't01':
            if fit is None:
                print('fit first')
                continue
            rep, lines = t01_report(board, fit[0], fit[1], fit[2], checks, tol, os.path.abspath(a.out))
            print('\n'.join(lines))
            os.makedirs(a.logs, exist_ok=True)
            path = os.path.join(a.logs, datetime.now().strftime('t01_%Y%m%d_%H%M%S.json'))
            with open(path, 'w') as f:
                json.dump(rep, f, indent=2)
            print(f'  saved to {path}')
        else:
            print('touch <point> | fit [axes|svd|all] | check <point> | t01 | list | quit')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
