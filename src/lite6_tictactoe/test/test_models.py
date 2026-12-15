"""The board and the marks are the challenge's, the files agree with their generator, and the marks
can be grasped by the Lite gripper."""
import pathlib
import struct
import xml.etree.ElementTree as ET

import pytest

from lite6_tictactoe import make_models as mm
from lite6_tictactoe import spawn_board as sb

ROOT = pathlib.Path(__file__).resolve().parents[1]
# The simulated Lite gripper, as the lab's xarm_gazebo widens it to match the real one (which holds
# 25 mm and not 11 mm): gap between the fingers, closed and open (provisional, see its LAB.md).
GRIPPER_CLOSED = 0.0128         # m
GRIPPER_OPEN = 0.0306           # m
FINGERTIP_BEYOND_TCP = 0.006    # m, the fingertips reach about 6 mm beyond link_tcp (measured in Gazebo)
GRASP_TCP_HEIGHT = 0.017        # m, link_tcp above the board when grasping


def test_grid_is_3_by_3_cells_of_60_mm():
    assert mm.CELLS == 3
    assert mm.CELL == pytest.approx(0.060)
    assert mm.cell_centre(0, 0) == pytest.approx((-0.060, 0.060))
    assert mm.line_offsets() == pytest.approx([-0.030, 0.030])


def test_the_handle_fits_the_gripper_and_the_fingertips_clear_the_bars():
    assert mm.GRIP_D < GRIPPER_OPEN - 0.004                  # 2 mm or more each side when open
    assert mm.GRIP_D > GRIPPER_CLOSED + 0.004                # and the fingers still squeeze it
    fingertips = GRASP_TCP_HEIGHT - FINGERTIP_BEYOND_TCP
    assert fingertips > mm.BASE_H + 0.003                    # over the X's bars at any yaw
    assert mm.GRIP_TOP - fingertips > 0.010                  # and 10 mm or more of handle to hold
    assert mm.O_BORE < mm.GRIP_D - 0.008                     # the O's wall is 5 mm or more


def test_the_marks_fit_a_cell():
    for name in sb.KINDS:
        assert 2 * mm.footprint_radius(name) < mm.CELL - mm.LINE_W - 0.002   # inside the bars


@pytest.mark.parametrize('name', ['tictactoe_board', 'mark_x', 'mark_o'])
def test_the_installed_models_are_what_the_generator_produces(name):
    sdf, config = mm.models()[name]
    assert (ROOT / 'models' / name / 'model.sdf').read_text() == sdf, \
        'models/*/model.sdf is stale: python3 -m lite6_tictactoe.make_models models/'
    assert (ROOT / 'models' / name / 'model.config').read_text() == config


def _stl_bounds(path):
    d = path.read_bytes()
    n = struct.unpack('<I', d[80:84])[0]
    assert len(d) == 84 + 50 * n
    pts = [struct.unpack('<3f', d[84 + 50 * i + 12 + 12 * k: 84 + 50 * i + 24 + 12 * k])
           for i in range(n) for k in range(3)]
    return [(min(p[a] for p in pts), max(p[a] for p in pts)) for a in range(3)]


@pytest.mark.parametrize('name,size', [
    ('mark_o', (mm.GRIP_D, mm.GRIP_D, mm.GRIP_TOP)),
    ('mark_x', (None, None, mm.GRIP_TOP)),
    ('tictactoe_board', (mm.CELLS * mm.CELL,) * 2 + (mm.LINE_H,)),
])
def test_the_printable_meshes_have_the_dimensions_in_mm(name, size):
    b = _stl_bounds(ROOT / 'print' / f'{name}.stl')
    assert b[2][0] == pytest.approx(0.0, abs=1e-3)           # on the print bed
    for axis, s in enumerate(size):
        if s is not None:
            assert b[axis][1] - b[axis][0] == pytest.approx(s * 1000, abs=0.05)
    assert (ROOT / 'print' / f'{name}.step').is_file()
    if name.startswith('mark_'):
        assert (ROOT / 'models' / name / 'meshes' / f'{name}.stl').read_bytes() == \
            (ROOT / 'print' / f'{name}.stl').read_bytes()


def test_the_marks_have_a_few_grams_and_a_low_centre_of_mass():
    for name in sb.KINDS:
        m, zc, ixx, izz = mm.mass_properties(name)
        assert 0.003 < m < 0.030                             # tens of grams, light for 5 N of grip
        assert 0 < zc <= mm.GRIP_TOP / 2 + 1e-9
        assert ixx > 0 and izz > 0


def test_supply_is_5_x_and_4_o_off_the_board():
    s = sb.supply()
    assert sum(k == 'mark_x' for k, _, _ in s.values()) == 5
    assert sum(k == 'mark_o' for k, _, _ in s.values()) == 4
    grid_half = mm.CELLS * mm.CELL / 2
    for kind, x, y in s.values():
        assert abs(y) - mm.footprint_radius(kind) > grid_half + 0.010   # clear of the grid
    # neighbours in a row do not touch: an X's bars lie at 45 deg to the row
    x_half_width = (mm.X_LEN / 2 + mm.X_W / 2) / 2 ** 0.5
    assert sb.SUPPLY_PITCH > 2 * x_half_width + 0.002
    assert sb.SUPPLY_PITCH > mm.GRIP_D + 0.002
    names = sorted(s)
    assert names == ['o1', 'o2', 'o3', 'o4', 'x1', 'x2', 'x3', 'x4', 'x5']


def test_cells_parse():
    assert sb.parse_cell('a1') == (0, 0)
    assert sb.parse_cell('C3') == (2, 2)
    with pytest.raises(ValueError):
        sb.parse_cell('d1')


def test_the_board_is_only_its_lines_and_the_paper_board_exists():
    assert len(mm.board_bars()) == 2 * (mm.CELLS - 1)
    assert mm.LINE_W >= 0.005 and mm.LINE_H >= 0.003          # sturdy once printed
    fingertips = GRASP_TCP_HEIGHT - FINGERTIP_BEYOND_TCP
    assert fingertips > mm.LINE_H + 0.003                    # the fingers pass over the bars
    pdf = ROOT / 'print' / 'tictactoe_board_paper.pdf'
    assert pdf.read_bytes()[:5] == b'%PDF-'
