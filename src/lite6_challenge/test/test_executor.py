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
