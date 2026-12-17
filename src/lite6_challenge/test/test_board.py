"""Board frame, square poses and registration (pure numpy)."""
import pathlib

import numpy as np
import pytest

from lite6_challenge import board as B

CFG = pathlib.Path(__file__).resolve().parents[1] / 'config' / 'challenge.yaml'


def test_square_names():
    assert B.parse_square('a1') == (0, 0) and B.parse_square('c3') == (2, 2)
    assert B.parse_square('B2') == (1, 1)
    sq = B.all_squares()
    assert len(sq) == 9 and sq[0] == 'a1' and sq[-1] == 'c3'
    for bad in ('d1', 'a4', 'h8', 'a', 'a10'):
        with pytest.raises(ValueError):
            B.parse_square(bad)


def test_centres_match_lite6_tictactoe():
    # README of lite6_tictactoe: x = (j - 1) 0.06, y = (1 - i) 0.06
    assert B.square_center(0, 0) == pytest.approx([-0.06, 0.06, 0.0])
    assert B.square_center(1, 1) == pytest.approx([0.0, 0.0, 0.0])
    assert B.square_center(2, 2) == pytest.approx([0.06, -0.06, 0.0])
    # neighbouring cells are 60 mm apart
    assert np.linalg.norm(B.square_center(1, 0) - B.square_center(0, 0)) == pytest.approx(0.06)


def test_supply_places_match_spawn_board():
    s = B.supply_places()
    assert sorted(s) == ['o1', 'o2', 'o3', 'o4', 'x1', 'x2', 'x3', 'x4', 'x5']
    assert s['x3'] == pytest.approx([0.0, 0.140, 0.0])                         # middle of 5
    assert s['x1'] == pytest.approx([-0.090, 0.140, 0.0])
    assert s['o1'] == pytest.approx([-0.0675, -0.140, 0.0])
    assert s['o4'] == pytest.approx([0.0675, -0.140, 0.0])
    b = B.Board.load(CFG)
    assert b.point('x3') == pytest.approx([0.24, 0.140, -0.006])


def test_fit_rigid_recovers_a_known_pose():
    rng = np.random.default_rng(1)
    T_true = B.transform(B.rot_z(0.4) @ np.array([[1, 0, 0], [0, np.cos(.1), -np.sin(.1)],
                                                  [0, np.sin(.1), np.cos(.1)]]), [0.3, -0.05, 0.02])
    pts = np.array([B.square_center(*B.parse_square(s)) for s in ('a1', 'c1', 'a3', 'b2')])
    meas = pts @ T_true[:3, :3].T + T_true[:3, 3]
    T, res = B.fit_rigid(pts, meas)
    assert T == pytest.approx(T_true, abs=1e-9) and res.max() < 1e-9
    assert np.linalg.det(T[:3, :3]) == pytest.approx(1.0)
    # with 0.5 mm of noise the fit stays within about a millimetre
    T2, res2 = B.fit_rigid(pts, meas + rng.normal(0, 5e-4, meas.shape))
    assert res2.max() < 2e-3


def test_fit_rigid_rejects_bad_input():
    with pytest.raises(ValueError):
        B.fit_rigid([[0, 0, 0], [1, 0, 0]], [[0, 0, 0], [1, 0, 0]])           # only 2 points
    line = [[0, 0, 0], [0.1, 0, 0], [0.2, 0, 0]]
    with pytest.raises(ValueError):
        B.fit_rigid(line, line)                                                # collinear


def test_poses_in_the_base_frame():
    b = B.Board.load(CFG)
    # nominal: board centre 0.24 m in front of the base, table 6 mm below the base origin
    sq = b.square_size
    assert b.point('a1') == pytest.approx([0.24 - sq, sq, -0.006])
    T = b.tip_pose('b2', 0.05)
    assert T[:3, :3] @ [0, 0, 1] == pytest.approx([0, 0, -1])                  # tool points down
    assert np.linalg.det(T[:3, :3]) == pytest.approx(1.0)
    F = b.flange_pose('b2', 0.05)
    assert F[2, 3] == pytest.approx(T[2, 3] + b.tcp_offset)                    # flange above the tip
    assert F[:2, 3] == pytest.approx(T[:2, 3])


def test_flight_height_is_derived_and_clears_pr07():
    b = B.Board.load(CFG)
    assert b.h_voo == pytest.approx(0.051)
    carried_bottom = b.h_voo - b.h['h_grasp']
    assert carried_bottom - b.piece['height'] >= 0.010                         # PR-07
    assert b.h['h_grasp'] - b.piece['x_bar_height'] >= 0.004                   # dedos acima das barras do X


def test_register_then_check_with_a_rotated_board():
    nominal = B.Board.load(CFG)
    truth = B.Board(nominal.cfg, B.transform(B.rot_z(0.05), [0.25, 0.01, 0.002]))
    ref = ('a1', 'c1', 'a3')
    tips = [truth.point(s) for s in ref]
    res = nominal.register(ref, tips)
    assert max(res) < 1e-9 and nominal.registered
    for s in ('c3', 'b2', 'a2', 'c2'):
        assert nominal.check_error(s, truth.point(s)) < 1e-9
    # a tip 5 mm off the prediction fails the 4 mm acceptance of T-01
    off = truth.point('c3') + [0.005, 0, 0]
    assert nominal.check_error('c3', off) > nominal.cfg['board']['check_tolerance']


def test_registration_file_round_trip(tmp_path):
    b = B.Board.load(CFG)
    ref = ('a1', 'c1', 'a3')
    tips = [b.point(s) for s in ref]
    res = b.register(ref, tips)
    out = tmp_path / 'reg.yaml'
    b.save_registration(out, ref, tips, res)
    b2 = B.Board.load(CFG, out)
    assert b2.registered and b2.T_base_tab == pytest.approx(b.T_base_tab)
    assert B.Board.load(CFG, tmp_path / 'missing.yaml').registered is False


# ---------------------------------------------------------------- three-point frame (axes)
def _truth():
    nominal = B.Board.load(CFG)
    return B.Board(nominal.cfg, B.transform(B.rot_z(0.05), [0.25, 0.01, 0.002]))


def test_axes_frame_recovers_the_pose_without_noise():
    truth = _truth()
    ref = ('a1', 'c1', 'a3')
    T, res = B.frame_from_three_points(ref, [truth.point(s) for s in ref], truth.square_size)
    assert T == pytest.approx(truth.T_base_tab, abs=1e-9) and res.max() < 1e-9
    R = T[:3, :3]
    assert R.T @ R == pytest.approx(np.eye(3), abs=1e-12) and np.linalg.det(R) == pytest.approx(1.0)


def test_axes_frame_orientation_convention():
    truth = _truth()
    ref = ('a1', 'c1', 'a3')
    T, _ = B.frame_from_three_points(ref, [truth.point(s) for s in ref], truth.square_size)
    p = lambda s: T[:3, :3].T @ (truth.point(s) - T[:3, 3])        # square in the board frame
    assert p('a3')[0] > p('a1')[0]            # x grows with the rank
    assert p('c1')[1] < p('a1')[1]            # y decreases with the file
    sq = truth.square_size
    assert p('a1') == pytest.approx([-sq, sq, 0.0])


def test_axes_frame_is_orthonormal_even_with_noisy_touches():
    truth = _truth()
    ref = ('a1', 'c1', 'a3')
    rng = np.random.default_rng(3)
    P = np.array([truth.point(s) for s in ref]) + rng.normal(0, 1e-3, (3, 3))
    T, _ = B.frame_from_three_points(ref, P, truth.square_size)
    R = T[:3, :3]
    assert R.T @ R == pytest.approx(np.eye(3), abs=1e-12) and np.linalg.det(R) == pytest.approx(1.0)


def test_axes_frame_rejects_bad_input():
    truth = _truth()
    good = [truth.point(s) for s in ('a1', 'c1', 'a3')]
    with pytest.raises(ValueError):
        B.frame_from_three_points(('a1', 'c1', 'b2'), good, truth.square_size)            # b2 is not on a1's file
    with pytest.raises(ValueError):
        B.frame_from_three_points(('a1', 'c1', 'a3'), [good[0], good[0] + [0.1, 0, 0], good[0] + [0.2, 0, 0]])


def test_axes_and_svd_meet_t01_with_realistic_noise():
    """0.5 mm of noise on every coordinate of every touch (the platform's repeatability). For the
    worst of the four check squares, 95 % of the trials are inside the 4 mm of T-01 with either
    method, and the axes method is within 1.5x of the least-squares one (3x3 board, a1-c1-a3:
    95th percentile 2.4 mm vs 1.8 mm). Run with -s to see the numbers."""
    truth = _truth()
    cfg = truth.cfg
    ref, chk = ('a1', 'c1', 'a3'), ('c3', 'b2', 'a2', 'c2')
    rng = np.random.default_rng(7)
    err = {'axes': [], 'svd': []}
    for _ in range(500):
        tips = [truth.point(s) + rng.normal(0, 5e-4, 3) for s in ref]
        for m in err:
            b = B.Board.load(CFG)
            b.register(ref, tips, method=m)
            err[m].append(max(b.check_error(s, truth.point(s)) for s in chk))
    p95 = {m: float(np.percentile(v, 95)) for m, v in err.items()}
    print('95th percentile of the worst check error (mm):', {m: round(v * 1000, 2) for m, v in p95.items()})
    tol = cfg['board']['check_tolerance']
    assert p95['axes'] < tol and p95['svd'] < tol
    assert p95['axes'] < 1.5 * p95['svd']


def test_register_method_is_saved(tmp_path):
    b = B.Board.load(CFG)
    ref = ('a1', 'c1', 'a3')
    tips = [b.point(s) for s in ref]
    res = b.register(ref, tips)                       # default method: axes
    out = tmp_path / 'r.yaml'
    b.save_registration(out, ref, tips, res)
    import yaml
    assert yaml.safe_load(open(out))['method'] == 'axes'


def test_goto_square_board_pose_from_the_gazebo_world():
    from lite6_challenge.goto_square import board_in_base_from_world
    # the default spawn of lite6_tictactoe is the nominal pose of the config
    T = board_in_base_from_world(-0.2, -0.74, 1.015, -1.5708)
    assert T[:3, 3] == pytest.approx([0.24, 0.0, -0.006], abs=1e-6)
    # a moved board: 10 mm further, 10 mm to the robot's right, turned 0.0208 rad
    T = board_in_base_from_world(-0.21, -0.75, 1.015, -1.55)
    assert T[:3, 3] == pytest.approx([0.25, -0.01, -0.006], abs=1e-6)
    assert np.arctan2(T[1, 0], T[0, 0]) == pytest.approx(-1.55 + np.pi / 2)

# ---------------------------------------------------------------- grid points (official board)
def test_grid_points_are_on_the_lines():
    s = 0.060
    assert B.grid_point('ab12', s) == pytest.approx([-0.03, 0.03])     # between a/b and 1/2
    assert B.grid_point('bc23', s) == pytest.approx([0.03, -0.03])
    assert B.grid_point('ab1', s) == pytest.approx([-0.09, 0.03])      # end of the a/b line, rank-1 side
    assert B.grid_point('bc3', s) == pytest.approx([0.09, -0.03])
    assert B.grid_point('12a', s) == pytest.approx([-0.03, 0.09])      # end of the 1/2 line, a side
    assert B.grid_point('23c', s) == pytest.approx([0.03, -0.09])
    for bad in ('a1', 'x1', 'ab', 'ab13', 'ac12', '12b', 'ab2'):
        assert B.grid_point(bad, s) is None
    # a crossing lies half-way between the centres of the four cells around it
    c = np.mean([B.square_center(*B.parse_square(q), s) for q in ('a1', 'b1', 'a2', 'b2')], axis=0)
    assert B.grid_point('ab12', s) == pytest.approx(c[:2])


def test_grid_points_are_touched_on_top_of_the_line():
    b = B.Board.load(CFG)
    b.square_size, b.line_height = 0.060, 0.004
    assert b.reference_tab('ab12') == pytest.approx([-0.03, 0.03, 0.004])
    assert b.reference_tab('b2') == pytest.approx([0.0, 0.0, 0.0])         # cells: on the table
    assert b.center_tab('ab12', 0.05) == pytest.approx([-0.03, 0.03, 0.05])  # goto above it


def test_t01_with_line_ends_and_crossings():
    """The official procedure: three line ends touched, fit, the four crossings checked."""
    cfg = B.Board.load(CFG).cfg

    def mk(T=None):
        b = B.Board(cfg, T)
        b.square_size, b.line_height = 0.060, 0.004
        return b
    truth = mk(B.transform(B.rot_z(0.05), [0.25, 0.01, 0.002]))
    ref, chk = cfg['board']['reference_points'], cfg['board']['check_points']
    assert all(r in B.LINE_ENDS for r in ref) and sorted(chk) == sorted(B.CROSSINGS)
    for m in ('axes', 'svd'):
        b = mk()
        res = b.register(ref, [truth.reference_point(r) for r in ref], method=m)
        assert max(res) < 1e-9
        assert max(b.check_error(c, truth.reference_point(c)) for c in chk) < 1e-9
    # realistic noise: 0.5 mm per coordinate, 1 mm more along the line at the line ends
    rng = np.random.default_rng(5)
    worst = {'axes': [], 'svd': []}
    for _ in range(400):
        tips = []
        for r in ref:
            along = np.array([1.0, 0, 0]) if r[:2] in ('ab', 'bc') else np.array([0, 1.0, 0])
            tips.append(truth.reference_point(r) + rng.normal(0, 5e-4, 3)
                        + truth.T_base_tab[:3, :3] @ along * rng.normal(0, 1e-3))
        for m in worst:
            bb = mk()
            bb.register(ref, tips, method=m)
            worst[m].append(max(bb.check_error(c, truth.reference_point(c)) for c in chk))
    p95 = {m: np.percentile(v, 95) for m, v in worst.items()}
    print('T-01, 95th percentile of the worst crossing (mm):', {m: round(v * 1000, 2) for m, v in p95.items()})
    tol = cfg['board']['check_tolerance']
    assert p95['axes'] < 0.75 * tol and p95['svd'] < 0.5 * tol
    # a touch 4 mm high (on the line, predicted on the table) would already fail: the line height counts
    flat = mk(truth.T_base_tab)
    flat.line_height = 0.0
    assert flat.check_error('ab12', truth.reference_point('ab12')) == pytest.approx(0.004)


def test_t01_report_and_settings():
    from lite6_challenge.register_board import registration_settings, t01_report
    b = B.Board.load(CFG)
    ref, method, chk, tol = registration_settings(b)
    assert method == 'axes' and len(ref) == 3 and len(chk) == 4 and tol == pytest.approx(0.004)
    checks = {'ab12': (0.0012, np.array([0.001, -0.0005, 0.0004])),
              'bc23': (0.0051, np.array([0.005, 0.0, 0.001]))}
    rep, lines = t01_report(b, ref, method, np.array([0.0003, 0.0002, 0.0004]), checks, tol)
    assert rep['verificacao'][0]['ok'] and not rep['verificacao'][1]['ok'] and not rep['aprovado']
    assert rep['residuos_mm'] == [0.3, 0.2, 0.4] and 'FAIL' in lines[2] and 'NOT passed' in lines[-1]
    # the older config keys still work (cells, axes method)
    b.cfg['board'] = {k: v for k, v in b.cfg['board'].items()
                      if k not in ('reference_points', 'check_points', 'registration_method')}
    b.cfg['board'].update(reference_squares=['a1', 'c1', 'a3'], check_squares=['c3'])
    assert registration_settings(b)[:3] == (['a1', 'c1', 'a3'], 'axes', ['c3'])


def test_frame_from_axes_orthonormal_and_checks_its_input():
    b = B.Board.load(CFG)
    b.square_size, b.line_height = 0.060, 0.004
    truth = B.Board(b.cfg, B.transform(B.rot_z(-0.3), [0.2, -0.02, 0.01]))
    truth.square_size, truth.line_height = 0.060, 0.004
    C = [b.reference_tab(n) for n in ('12a', '12c', 'ab3')]         # first two along board y
    T, res = B.frame_from_axes(C, [truth.reference_point(n) for n in ('12a', '12c', 'ab3')])
    assert T == pytest.approx(truth.T_base_tab, abs=1e-9)
    rng = np.random.default_rng(9)
    P = np.array([truth.reference_point(n) for n in ('ab1', 'ab3', '12c')]) + rng.normal(0, 1e-3, (3, 3))
    T, _ = B.frame_from_axes([b.reference_tab(n) for n in ('ab1', 'ab3', '12c')], P)
    R = T[:3, :3]
    assert R.T @ R == pytest.approx(np.eye(3), abs=1e-12) and np.linalg.det(R) == pytest.approx(1.0)
    with pytest.raises(ValueError, match='parallel'):
        B.frame_from_axes([b.reference_tab(n) for n in ('ab1', 'bc3', '12c')], P)   # not on one line
    with pytest.raises(ValueError, match='line of the first two'):
        B.frame_from_axes([b.reference_tab(n) for n in ('ab1', 'ab3', 'ab12')], P)
