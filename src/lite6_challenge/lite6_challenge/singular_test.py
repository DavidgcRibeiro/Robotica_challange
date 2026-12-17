"""T-08(b): singularity abort. Commands a vertical Cartesian descent over a cell that crosses the
wrist-singularity ring of the Lite 6 (tool vertical) and shows that the motion is aborted BEFORE
sigma_min reaches the configured threshold (config safety.sigma_abort), then retreats to home.

    ros2 run lite6_challenge singular_test [--cell auto|b1|...] [--from-h 80] [--to-h 11]
                                           [--registration FILE] [--board-world X Y Z YAW]

Run it in Gazebo first; on the arm only in reduced mode and with the teacher's authorisation.
The result (sigma along the probe, where it stopped, the retreat) is printed and written to
~/shared/logs/singular_test_<time>.json.
"""
import argparse
import json
import os
import sys
import time


def main(args=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--cell', default='auto',
                   help="a cell, or 'auto': the one whose descent gets closest to the ring")
    p.add_argument('--from-h', type=float, default=80.0, help='start height of the tip, mm')
    p.add_argument('--to-h', type=float, default=None, help='end height of the tip, mm (default h_grasp)')
    p.add_argument('--registration', default=None)
    p.add_argument('--board-world', nargs=4, type=float, metavar=('X', 'Y', 'Z', 'YAW'))
    p.add_argument('--logs', default=os.path.expanduser('~/shared/logs'))
    a = p.parse_args(args)

    from lite6_challenge.executor import ExecutorRobo
    ex = ExecutorRobo(registration=a.registration, gripper='none', board_world=a.board_world)
    try:
        out = ex.teste_singularidade(a.cell, a.from_h / 1000.0, None if a.to_h is None else a.to_h / 1000.0)
    except KeyboardInterrupt:
        ex.parar('Ctrl+C')
        out = {'resultado': 'stopped by the operator'}
    if out.get('casa'):
        print(f"cell probed: {out['casa']}")
    print(out.get('resultado'))
    for k in ('sigma_no_ponto_de_paragem', 'sigma_previsto_seguinte', 'altura_paragem_mm', 'q5_paragem_graus'):
        if k in out:
            print(f'  {k}: {out[k]}')
    os.makedirs(a.logs, exist_ok=True)
    path = os.path.join(a.logs, time.strftime('singular_test_%Y%m%d_%H%M%S.json'))
    with open(path, 'w') as f:
        json.dump(out, f, indent=1, default=str)
    print(f'log: {path}')
    ex.fechar()
    return 0 if out.get('abortado') else 1


if __name__ == '__main__':
    sys.exit(main())
