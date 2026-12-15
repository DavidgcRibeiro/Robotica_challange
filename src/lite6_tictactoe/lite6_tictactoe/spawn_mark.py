"""
Put one mark on a cell of the tic-tac-toe board in the running Gazebo world.

    ros2 run lite6_tictactoe spawn_mark mark_x b2
    ros2 run lite6_tictactoe spawn_mark mark_o a3 --name o_extra

KIND is mark_x or mark_o; the cell is a1 .. c3 (a on the robot's left, 1 nearest the robot). The
board is assumed where `spawn_board` puts it; pass --x, --y, --z and --yaw if you moved it. Use it
to set up a position, or to put a mark back after it was knocked off.
"""
import argparse
import sys
import time

from lite6_tictactoe import spawn_board as sb
from lite6_tictactoe.make_models import cell_centre


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('kind', choices=sb.KINDS)
    ap.add_argument('cell')
    ap.add_argument('--name', help='the name of the entity (default: <x|o>_<cell>)')
    sb.add_pose_arguments(ap)
    args = ap.parse_args()
    try:
        f, r = sb.parse_cell(args.cell)
    except ValueError as e:
        sys.exit(f'spawn_mark: {e}')
    board = (args.x, args.y, args.z, args.yaw)
    name = args.name or f'{args.kind[-1]}_{args.cell.lower()}'
    bx, by = cell_centre(f, r)
    request = sb.mark_entity(board, args.kind, bx, by, name)
    ok, last = sb.retry(time.monotonic() + args.timeout, lambda: sb.try_create(args.world, request))
    if not ok:
        sys.exit(f'spawn_mark: not created. Last answer: {last or "(none)"}')
    print(f'spawn_mark: {args.kind} "{name}" on {args.cell.lower()}', flush=True)


if __name__ == '__main__':
    main()
