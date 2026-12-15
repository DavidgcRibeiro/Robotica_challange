"""
The tic-tac-toe board on paper: an A4 PDF to print with an ordinary printer, from the dimensions in
make_models.py, the same grid as the printed board (the same lines, the same width).

    python3 -m lite6_tictactoe.make_paper .        # from the package folder; needs matplotlib

Writes print/tictactoe_board_paper.pdf. Print it at 100 % (actual size, no "fit to page"): the
bar at the bottom of the page measures 100 mm when the scale is right. The robot's side is the
bottom of the page: rank 1 nearest the robot, file a on the robot's left.
"""
import pathlib
import sys

from lite6_tictactoe import make_models as mm

A4 = (210.0, 297.0)             # mm, portrait
GRID_CENTRE = (105.0, 160.0)    # mm from the bottom-left corner of the page
SCALE_BAR = 100.0               # mm
LABEL_GREY = '0.6'


def _mm(v):
    return v * 1000.0


def draw(path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import FancyArrow, Rectangle

    fig = plt.figure(figsize=(A4[0] / 25.4, A4[1] / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, A4[0])
    ax.set_ylim(0, A4[1])
    ax.set_aspect('equal')
    ax.axis('off')

    cx, cy = GRID_CENTRE
    grid = _mm(mm.CELLS * mm.CELL)
    w = _mm(mm.LINE_W)
    # The board frame has x from the robot outwards (up the page) and y to the robot's left (to the
    # left of the page): page (u, v) = (cx - y, cy + x).
    for (sx, sy), (x, y) in mm.board_bars():
        su, sv = _mm(sy), _mm(sx)
        u, v = cx - _mm(y), cy + _mm(x)
        ax.add_patch(Rectangle((u - su / 2, v - sv / 2), su, sv, facecolor='black', edgecolor='none'))

    # Cell names, small and grey, in the corner of each cell nearest the robot and its left.
    for f in range(mm.CELLS):
        for r in range(mm.CELLS):
            x, y = mm.cell_centre(f, r)
            u, v = cx - _mm(y), cy + _mm(x)
            half = _mm(mm.CELL) / 2 - w / 2
            ax.text(u - half + 2, v - half + 2, f'{mm.FILES[f]}{r + 1}', fontsize=9,
                    color=LABEL_GREY, ha='left', va='bottom')

    bottom = cy - grid / 2
    ax.text(cx, bottom - 12, 'lado do robô  /  robot side', fontsize=12, ha='center', va='top')
    ax.add_patch(FancyArrow(cx, bottom - 22, 0, 8, width=1.0, head_width=5, head_length=4,
                            color='black', length_includes_head=True))

    # Scale check.
    y0 = 30.0
    x0 = (A4[0] - SCALE_BAR) / 2
    ax.add_patch(Rectangle((x0, y0), SCALE_BAR, 3, facecolor='black', edgecolor='none'))
    for k in range(11):
        ax.plot([x0 + 10 * k] * 2, [y0 - 2, y0 + 5], color='black', lw=0.6)
    ax.text(A4[0] / 2, y0 - 5, 'Imprimir a 100 % (tamanho real): esta barra mede 100 mm.\n'
            'Print at 100 % (actual size): this bar measures 100 mm.', fontsize=9, ha='center', va='top')
    ax.text(A4[0] / 2, A4[1] - 15,
            f'Jogo do galo / Tic-tac-toe: {mm.CELLS} × {mm.CELLS} casas de {_mm(mm.CELL):.0f} mm, '
            f'linhas de {_mm(mm.LINE_W):.0f} mm', fontsize=11, ha='center', va='top')

    fig.savefig(path, format='pdf')
    plt.close(fig)


def main():
    if len(sys.argv) != 2:
        sys.exit('usage: python3 -m lite6_tictactoe.make_paper PACKAGE_DIR')
    out = pathlib.Path(sys.argv[1]) / 'print'
    out.mkdir(parents=True, exist_ok=True)
    path = out / 'tictactoe_board_paper.pdf'
    draw(path)
    print(f'wrote {path}')


if __name__ == '__main__':
    main()
