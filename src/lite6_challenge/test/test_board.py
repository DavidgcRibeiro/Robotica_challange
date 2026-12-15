"""Board frame, square poses and registration (pure numpy)."""
import pathlib

import numpy as np
import pytest

from lite6_challenge import board as B

CFG = pathlib.Path(__file__).resolve().parents[1] / 'config' / 'challenge.yaml'


def test_square_names_and_colours():
    assert B.parse_square('a1') == (0, 0) and B.parse_square('h8') == (7, 7)
    assert B.is_dark(0, 0) and B.is_dark(7, 7) and not B.is_dark(7, 0)
    d = B.dark_squares()
    assert len(d) == 32 and 'a1' in d and 'h8' in d and 'h1' not in d
    with pytest.raises(ValueError):
        B.parse_square('i9')


def test_centres_match_lite6_checkers():
    # README of lite6_checkers: x = (j - 3.5) 0.03, y = (3.5 - i) 0.03
    assert B.square_center(0, 0) == pytest.approx([-0.105, 0.105, 0.0])
    assert B.square_center(7, 7) == pytest.approx([0.105, -0.105, 0.0])
    # diagonal neighbours are 30 sqrt(2) = 42.4 mm apart (Challenge Sec. 2.1)
    assert np.linalg.norm(B.square_center(1, 1) - B.square_center(0, 0)) == pytest.approx(0.03 * 2 ** 0.5)


def test_fit_rigid_recovers_a_known_pose():
    rng = np.random.default_rng(1)
    T_true = B.transform(B.rot_z(0.4) @ np.array([[1, 0, 0], [0, np.cos(.1), -np.sin(.1)],
                                                  [0, np.sin(.1), np.cos(.1)]]), [0.3, -0.05, 0.02])
    pts = np.array([B.square_center(*B.parse_square(s)) for s in ('a1', 'g1', 'a7', 'd4')])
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
    # nominal: board centre 0.24 m in front of the base, surface 4 mm above the base origin
    assert b.point('a1') == pytest.approx([0.24 - 0.105, 0.105, 0.004])
    T = b.tip_pose('d4', 0.05)
    assert T[:3, :3] @ [0, 0, 1] == pytest.approx([0, 0, -1])                  # tool points down
    assert np.linalg.det(T[:3, :3]) == pytest.approx(1.0)
    F = b.flange_pose('d4', 0.05)
    assert F[2, 3] == pytest.approx(T[2, 3] + b.tcp_offset)                    # flange above the tip
    assert F[:2, 3] == pytest.approx(T[:2, 3])


def test_flight_height_is_derived_and_clears_pr07():
    b = B.Board.load(CFG)
    assert b.h_voo == pytest.approx(0.057)
    carried_bottom = b.h_voo - b.h['h_grasp']
    captured_top = b.piece['base_height'] + b.piece['peg_height']
    assert carried_bottom - captured_top >= 0.010                              # PR-07 threshold
    assert b.h['h_push'] < b.piece['com_height']                               # push below the CoM


def test_register_then_check_with_a_rotated_board():
    nominal = B.Board.load(CFG)
    truth = B.Board(nominal.cfg, B.transform(B.rot_z(0.05), [0.25, 0.01, 0.002]))
    ref = nominal.cfg['board']['reference_squares']
    tips = [truth.point(s) for s in ref]
    res = nominal.register(ref, tips)
    assert max(res) < 1e-9 and nominal.registered
    for s in nominal.cfg['board']['check_squares']:
        assert nominal.check_error(s, truth.point(s)) < 1e-9
    # a tip 5 mm off the prediction fails the 4 mm acceptance of T-01
    off = truth.point('h8') + [0.005, 0, 0]
    assert nominal.check_error('h8', off) > nominal.cfg['board']['check_tolerance']


def test_registration_file_round_trip(tmp_path):
    b = B.Board.load(CFG)
    ref = b.cfg['board']['reference_squares']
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
    ref = ('a1', 'g1', 'a7')
    T, res = B.frame_from_three_points(ref, [truth.point(s) for s in ref])
    assert T == pytest.approx(truth.T_base_tab, abs=1e-9) and res.max() < 1e-9
    R = T[:3, :3]
    assert R.T @ R == pytest.approx(np.eye(3), abs=1e-12) and np.linalg.det(R) == pytest.approx(1.0)


def test_axes_frame_orientation_convention():
    truth = _truth()
    ref = ('a1', 'g1', 'a7')
    T, _ = B.frame_from_three_points(ref, [truth.point(s) for s in ref])
    p = lambda s: T[:3, :3].T @ (truth.point(s) - T[:3, 3])        # square in the board frame
    assert p('a7')[0] > p('a1')[0]            # x grows with the rank
    assert p('g1')[1] < p('a1')[1]            # y decreases with the file
    assert p('a1') == pytest.approx([-0.105, 0.105, 0.0])


def test_axes_frame_is_orthonormal_even_with_noisy_touches():
    truth = _truth()
    ref = ('a1', 'g1', 'a7')
    rng = np.random.default_rng(3)
    P = np.array([truth.point(s) for s in ref]) + rng.normal(0, 1e-3, (3, 3))
    T, _ = B.frame_from_three_points(ref, P)
    R = T[:3, :3]
    assert R.T @ R == pytest.approx(np.eye(3), abs=1e-12) and np.linalg.det(R) == pytest.approx(1.0)


def test_axes_frame_rejects_bad_input():
    truth = _truth()
    good = [truth.point(s) for s in ('a1', 'g1', 'a7')]
    with pytest.raises(ValueError):
        B.frame_from_three_points(('a1', 'g1', 'c3'), good)            # c3 is not on a1's file
    with pytest.raises(ValueError):
        B.frame_from_three_points(('a1', 'g1', 'a7'), [good[0], good[0] + [0.1, 0, 0], good[0] + [0.2, 0, 0]])


def test_axes_and_svd_meet_t01_with_realistic_noise():
    """0.5 mm of noise on every coordinate of every touch (the platform's repeatability). For the
    worst of the four check squares, 95 % of the trials are inside the 4 mm of T-01 with either
    method, and the axes method is within 1.5x of the least-squares one (measured: median 1.3 mm
    vs 1.1 mm, 95th percentile 2.7 vs 2.2). Run with -s to see the numbers."""
    truth = _truth()
    cfg = truth.cfg
    ref, chk = ('a1', 'g1', 'a7'), cfg['board']['check_squares']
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
    ref = ('a1', 'g1', 'a7')
    tips = [b.point(s) for s in ref]
    res = b.register(ref, tips)                       # default method: axes
    out = tmp_path / 'r.yaml'
    b.save_registration(out, ref, tips, res)
    import yaml
    assert yaml.safe_load(open(out))['method'] == 'axes'
