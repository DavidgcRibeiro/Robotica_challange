"""T-05 analysis (velocity_check.py) on synthetic joint logs built from planned moves."""
import pathlib

import numpy as np
import pytest

pytest.importorskip('lite6_ik.inverse_kinematics')
pytest.importorskip('lite6_kinematics.forward_kinematics')
pytest.importorskip('lite6_velocity.velocity_control')

from lite6_challenge import executor as E  # noqa: E402
from lite6_challenge import velocity_check as V  # noqa: E402
from lite6_challenge.board import Board  # noqa: E402

CFG = pathlib.Path(__file__).resolve().parents[1] / 'config' / 'challenge.yaml'


def fake_log(board, speed_scale_final=1.0, dt=0.01):
    """A joint log as the executor writes it, the 'measured' samples being the commanded
    trajectory sampled every dt (Gazebo-like: no qd, the analysis differentiates the angles).
    speed_scale_final > 1 makes the final approaches faster than allowed."""
    prog = E.plan_program(board, [('x1', 'b2', 't')], E.home_q(board), E.ik_lw2, E.fk_lw1)
    law = E.apply_velocity_law(prog, board)
    segs, ts, qs = [], [], []
    T0, q_prev = 0.0, np.asarray(law.q0, float)
    for a, s in zip(law.actions, law.solved):
        if isinstance(a, E.Grip):
            T0 += 1.0
            continue
        T = np.r_[0.0, s.t]
        Q = np.vstack([q_prev, np.array(s.q)])
        if isinstance(a, E.Chain) and speed_scale_final != 1.0:
            # compress the time of the final approaches: they run faster
            T2 = T.copy()
            for p in a.parts:
                if p['contacto']:
                    m = (T > p['t0']) & (T <= p['t1'])
                    T2[m] = p['t0'] + (T[m] - p['t0']) / speed_scale_final
                    T2[T > p['t1']] -= (p['t1'] - p['t0']) * (1 - 1 / speed_scale_final)
            for p in a.parts:
                p['t0'] = float(np.interp(p['t0'], T, T2))
                p['t1'] = float(np.interp(p['t1'], T, T2))
            T = T2
        entry = {'acao': s.label, 't_inicio': T0, 'comandado': {'t': list(T[1:]), 'q': [list(q) for q in Q[1:]]}}
        if isinstance(a, E.Chain):
            entry['partes'] = [{k: p[k] for k in ('acao', 'contacto', 'v_max', 't0', 't1')} for p in a.parts]
        segs.append(entry)
        tt = np.arange(0.0, T[-1], dt)
        ts += list(T0 + tt)
        qs += [[np.interp(x, T, Q[:, j]) for j in range(6)] for x in tt]
        T0 += T[-1]
        q_prev = Q[-1]
    sp = board.cfg['speeds']
    return {'tcp_offset': board.tcp_offset, 'velocidades': dict(sp), 'segmentos': segs,
            'amostras': {'t': ts, 'q': qs, 'n': len(ts)}}


@pytest.fixture(scope='module')
def board():
    return Board.load(CFG)


def test_a_move_that_follows_the_law_passes(board):
    res, _ = V.analyse(fake_log(board), window=0.1)
    assert [r['tipo'] for r in res] == ['preensao', 'pousar']
    for r in res:
        assert r['passa_alvo'], r
        assert r['pico_fracao_v_pico'] >= 0.95
        assert r['max_final_fracao_v_contacto'] <= 1.0
        assert r['subida_max_apos_pico_mm_s'] < 1.0


def test_a_too_fast_final_approach_fails(board):
    res, _ = V.analyse(fake_log(board, speed_scale_final=1.5), window=0.1)
    assert all(not r['alvo']['final'] for r in res)
    assert all(r['max_final_fracao_v_contacto'] > 1.2 for r in res)


def test_smooth_and_max_rise():
    t = np.arange(0, 1, 0.01)
    v = np.where(np.arange(100) % 2, 1.0, 3.0)
    assert np.allclose(V.smooth(t, v, 0.1)[10:-10], 2.0, atol=0.2)
    assert V.max_rise([5, 4, 3, 2]) == 0.0
    assert V.max_rise([5, 3, 4, 2]) == pytest.approx(1.0)
