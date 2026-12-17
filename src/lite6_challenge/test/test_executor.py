"""The game executor's planning (no ROS): every pick-and-place of the game, on the simulated board and
on the registered real board, solved along straight lines with the IK of LW2."""
import math
import pathlib

import numpy as np
import pytest

pytest.importorskip('lite6_ik.inverse_kinematics')
pytest.importorskip('lite6_kinematics.forward_kinematics')

from lite6_challenge import executor as E        # noqa: E402
from lite6_challenge.board import Board, all_squares  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parents[1]
CFG = HERE / 'config' / 'challenge.yaml'
REG = HERE / 'registrations' / 'reg_real_T01_ok.yaml'


def boards():
    sim = Board.load(CFG)
    sim.square_size = 0.060                       # the Gazebo board of lite6_tictactoe
    out = [('gazebo', sim)]
    if REG.exists():
        out.append(('real', Board.load(CFG, REG)))   # the lab board, 56 mm, as registered
    return out


def at_home(b):
    return E.ik_lw2(E.flange_target(b, E.home_point(b)), np.zeros(6))


@pytest.mark.parametrize('name,b', boards())
def test_home_is_reachable_and_off_the_grid(name, b):
    q = at_home(b)
    assert q is not None
    hm = b.cfg['home']
    assert abs(hm['x']) > 1.5 * b.square_size     # not over the grid
    assert np.linalg.norm(E.tip_of(b, q, E.fk_lw1) - E.home_point(b)) < 1e-6


def test_one_pick_and_place_has_the_right_sequence():
    b = boards()[0][1]
    acts = E.pick_place_actions(b, 'x1', 'b2', 'colocar X')
    kinds = [type(a).__name__ for a in acts]
    assert kinds == ['Line', 'Line', 'Grip', 'Line', 'Line', 'Line', 'Grip', 'Line']
    assert [a.action for a in acts if isinstance(a, E.Grip)] == ['close', 'open']
    above_x1, grasp, _, lift, carry, release, _, up = acts
    h = lambda p, name: float((np.linalg.inv(b.T_base_tab) @ np.r_[p, 1])[2])
    assert h(above_x1.to, 'x1') == pytest.approx(b.h_voo)
    assert h(grasp.to, 'x1') == pytest.approx(b.height('h_grasp'))
    assert h(carry.to, 'b2') == pytest.approx(b.h_voo)
    assert h(release.to, 'b2') == pytest.approx(b.height('h_release'))
    # slow near contact, fast in transit (FR-04)
    assert grasp.speed == release.speed == lift.speed == b.cfg['speeds']['v_contacto']
    assert above_x1.speed == carry.speed == b.cfg['speeds']['v_pico']


@pytest.mark.parametrize('name,b', boards())
def test_every_move_of_the_game_is_planned(name, b):
    """Every supply place to every cell and back (the moves of 'colocar' and 'arrumar'):
    solved, along straight lines, tool vertical, ending exactly on each waypoint."""
    qh = at_home(b)
    down = np.array([0.0, 0.0, -1.0])
    for src in b.supply:
        for dst in all_squares():
            prog = E.plan_program(b, [(src, dst, 'colocar'), (dst, src, 'recolher')], qh,
                                  E.ik_lw2, E.fk_lw1)
            p = E.tip_of(b, qh, E.fk_lw1)
            for a, seg in zip(prog.actions, prog.solved):
                if not isinstance(a, E.Line):
                    continue
                d = np.asarray(a.to) - p
                for q in seg.q:
                    F = E.fk_lw1(q)
                    tip = F[:3, 3] + F[:3, :3] @ [0, 0, b.tcp_offset]
                    if np.linalg.norm(d) > 1e-9:                     # on the straight line
                        u = d / np.linalg.norm(d)
                        r = tip - p
                        assert np.linalg.norm(r - u * (r @ u)) < 1e-4
                    assert F[:3, 2] @ down > math.cos(math.radians(0.1))   # tool vertical
                assert np.linalg.norm(E.tip_of(b, seg.q[-1], E.fk_lw1) - a.to) < 1e-6
                assert all(t1 > t0 for t0, t1 in zip([0.0] + seg.t[:-1], seg.t))
                p = np.asarray(a.to)
            assert np.linalg.norm(E.tip_of(b, prog.solved[-1].q[-1], E.fk_lw1) - E.home_point(b)) < 1e-6


def test_an_unreachable_cell_is_refused_before_moving():
    b = boards()[0][1]
    far = Board(b.cfg, b.T_base_tab.copy())
    far.T_base_tab[0, 3] = 0.60                    # board 60 cm away: out of reach
    with pytest.raises(E.Unreachable) as e:
        E.plan_program(far, [('x1', 'c3', 'colocar')], at_home(b), E.ik_lw2, E.fk_lw1)
    assert e.value.step == 0


def test_wrist_twin_is_the_same_pose():
    b = boards()[0][1]
    q = E.ik_lw2(E.flange_target(b, b.point('b2', 0.05)), np.zeros(6))
    t = E.wrist_twin(q)
    assert t is not None and abs(t[3] - q[3]) == pytest.approx(math.pi, abs=1e-9) or t is None
    if t is not None:
        assert E.fk_lw1(t) == pytest.approx(E.fk_lw1(q), abs=1e-9)


# ---------------------------------------------------------------- FR-07: conditioning
from lite6_challenge import conditioning as C            # noqa: E402


def _policy(kind):
    return {'sigma_abort': 0.02, 'singular_policy': kind, 'max_singular_projection': 0.2}


def test_sigma_min_vanishes_at_the_wrist_singularity():
    b = boards()[0][1]
    q = E.ik_lw2(E.flange_target(b, b.point('b2', 0.05)), np.zeros(6))
    assert C.sigma_min(q) > 0.02
    q_sing = q.copy()
    q_sing[4] = 0.0                                         # joints 4 and 6 aligned
    assert C.sigma_min(q_sing) < 1e-6
    assert C.manipulability(q_sing) < 1e-6 < C.manipulability(q)


def test_vertical_descent_through_the_ring_directional_ok_strict_refused():
    """The descent over a cell of the middle row crosses q5 = 0 with joint 4 constant: the
    directional policy lets it through (the motion never asks for the lost tilt), the strict one
    refuses it before moving."""
    b = boards()[0][1]
    qh = at_home(b)
    above = E.Line(b.point('b1', b.h_voo), 0.1, 'above', 0.0)
    seg = E.solve_line(b, E.home_point(b), 0.0, above, qh, E.ik_lw2)
    down = E.Line(b.point('b1', b.height('h_grasp')), 0.02, 'down', 0.0)
    ok = E.solve_line(b, above.to, 0.0, down, seg.q[-1], E.ik_lw2, policy=_policy('direcional'))
    assert min(ok.sigma) < 0.02                              # it does pass close to the ring
    assert max(abs(q[3] - ok.q[0][3]) for q in ok.q) < 0.05  # joint 4 does not spin
    with pytest.raises(E.Unreachable) as e:
        E.solve_line(b, above.to, 0.0, down, seg.q[-1], E.ik_lw2, policy=_policy('estrito'))
    assert e.value.singular


def test_directional_policy_refuses_a_motion_along_the_lost_direction():
    b = boards()[0][1]
    q0 = E.ik_lw2(E.flange_target(b, b.point('b2', 0.05)), np.zeros(6))
    q0[4] = 0.001                                           # practically singular
    U, S, _ = np.linalg.svd(C.jacobian(q0))
    T0 = E.fk_lw1(q0)
    w = U[3:, -1] * 0.01 / np.linalg.norm(U[:, -1])          # a twist along the lost direction
    v = U[:3, -1] * 0.01 / np.linalg.norm(U[:, -1])
    th = np.linalg.norm(w)
    k = w / th if th > 0 else np.array([0.0, 0.0, 1.0])
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    R = np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K
    T1 = T0.copy()
    T1[:3, :3] = R @ T0[:3, :3]
    T1[:3, 3] = T0[:3, 3] + v
    fk = lambda q: T0 if q is q0 else T1
    with pytest.raises(C.SingularMotion):
        C.check_step(q0, q0 + 1e-3, fk, _policy('direcional'))


@pytest.mark.parametrize('name,b', boards())
def test_game_moves_pass_the_directional_policy(name, b):
    qh = at_home(b)
    for src in ('x1', 'o1', 'x3'):
        for dst in all_squares():
            prog = E.plan_program(b, [(src, dst, 'colocar')], qh, E.ik_lw2, E.fk_lw1,
                                  policy=_policy('direcional'))
            assert all(s.sigma for s in prog.solved if isinstance(s, E.Segment))


def test_retreat_from_a_low_pose_goes_straight_up_then_home():
    b = boards()[0][1]
    ex = E.ExecutorRobo.__new__(E.ExecutorRobo)
    ex.board, ex.policy = b, E.safety_policy(b)
    q = E.ik_lw2(E.flange_target(b, b.point('c2', 0.015)), at_home(b))
    up, home = ex._retreat_program(q)
    p_low = E.tip_of(b, q, E.fk_lw1)
    for qq in up.q:                                         # vertical: x, y unchanged
        tip = E.tip_of(b, qq, E.fk_lw1)
        assert np.linalg.norm((tip - p_low)[:2]) < 1e-4
    assert np.linalg.norm(E.tip_of(b, home.q[-1], E.fk_lw1) - E.home_point(b)) < 1e-6
