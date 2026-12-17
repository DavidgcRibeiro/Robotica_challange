"""The game executor's planning (no ROS): every pick-and-place of the game, on the simulated board and
on the registered real board, solved along straight lines with the IK of LW2."""
import math
import pathlib
import time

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
    tip_tab = np.linalg.inv(b.T_base_tab) @ np.r_[E.home_point(b), 1.0]
    assert tip_tab[0] < -1.5 * b.square_size       # behind the grid, on the robot's side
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
    assert grasp.speed == release.speed == b.cfg['speeds']['v_contacto']
    assert above_x1.speed == carry.speed == b.cfg['speeds']['v_pico']
    assert lift.speed == up.speed == E.v_lift(b)          # lifts: not approaches, fast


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
            assert all(s.sigma for s in prog.solved
                       if isinstance(s, E.Segment) and s.label != E.HOME_LABEL)


def test_retreat_from_a_low_pose_goes_straight_up_then_home():
    b = boards()[0][1]
    ex = E.ExecutorRobo.__new__(E.ExecutorRobo)
    ex.board, ex.policy = b, E.safety_policy(b)
    q = E.ik_lw2(E.flange_target(b, b.point('c2', 0.015)), at_home(b))
    (chain,) = ex._retreat_program(q)                       # one motion: up, then to home
    up = chain.parts[0]
    assert 'straight up' in up['acao'] and 'to home' in chain.parts[1]['acao']
    p_low = E.tip_of(b, q, E.fk_lw1)
    for qq in chain.q[:up['i1']]:                           # vertical: x, y unchanged
        tip = E.tip_of(b, qq, E.fk_lw1)
        assert np.linalg.norm((tip - p_low)[:2]) < 1e-4
    assert np.linalg.norm(E.tip_of(b, chain.q[-1], E.fk_lw1) - E.home_point(b)) < 1e-6


# --------------------------------------------------------------------------- FR-01, T-06: home
@pytest.mark.parametrize('name,b', boards())
def test_home_is_a_fixed_configuration_with_the_tool_vertical(name, b):
    q = E.home_q(b)
    assert q is not None and len(q) == 6
    T = E.fk_lw1(q)
    assert T[:3, 2] @ np.array([0.0, 0.0, -1.0]) > math.cos(math.radians(0.05))   # tool down
    from lite6_challenge.conditioning import sigma_min
    assert sigma_min(q) > 3 * b.cfg['safety']['sigma_abort']      # far from the singularity


@pytest.mark.parametrize('name,b', boards())
def test_every_plan_ends_exactly_at_the_home_configuration(name, b):
    """T-06: the spread of the home configuration must be < 0.5 deg per joint, so every plan
    ends with the very same joint angles, whatever wrist solution the last line ended on."""
    qh = E.home_q(b)
    for q0 in (qh, qh + np.radians([0.3, -0.2, 0.2, 0.4, -0.3, 0.4])):   # also from near home
        for o, d in (('x1', 'a1'), ('o4', 'c3'), ('x5', 'b2')):
            prog = E.plan_program(b, [(o, d, 't')], q0, E.ik_lw2, E.fk_lw1,
                                  policy=E.safety_policy(b))
            last = [x for x in prog.solved if isinstance(x, E.Segment)][-1]
            assert np.max(np.abs(last.q[-1] - qh)) < 1e-9


def test_home_config_segment():
    qh = np.radians([0, -39.81, 8.65, 0, 48.45, 0])
    assert E.home_config_segment(qh, qh) is None
    seg = E.home_config_segment(qh + 1e-4, qh)
    assert seg.label == E.HOME_LABEL and np.allclose(seg.q[-1], qh) and seg.t[-1] >= 0.3
    big = E.home_config_segment(qh + np.array([0, 0, 0, 1.2, 0, 0]), qh)
    assert big.t[-1] == pytest.approx(1.2 / 0.6)                   # at 0.6 rad/s


@pytest.mark.parametrize('name,b', boards())
def test_every_plan_stays_inside_the_tcp_boundary(name, b):
    from lite6_challenge.session import software_boundary
    box = software_boundary(b, E.home_point(b))
    for o, d in (('x1', 'a1'), ('o4', 'c3'), ('x5', 'c1'), ('o1', 'a3')):
        prog = E.plan_program(b, [(o, d, 't')], E.home_q(b), E.ik_lw2, E.fk_lw1)
        assert E.outside_boundary(b, prog, box, E.fk_lw1) is None
    # a boundary that cuts the supply off refuses the plan, naming the segment
    small = list(box)
    small[2] = 0.05 + b.T_base_tab[1, 3]            # y_max: the X supply (y = +140 mm) is out
    prog = E.plan_program(b, [('x1', 'a1', 't')], E.home_q(b), E.ik_lw2, E.fk_lw1)
    label, step, p = E.outside_boundary(b, prog, small, E.fk_lw1)
    assert 'x1' in label and step == 0 and p[1] > small[2]


# --------------------------------------------------------------------------- T-03, T-05: joint log
def test_joint_log_format():
    import json
    samples = [(10.0, np.zeros(6), 0.008), (10.01, np.full(6, 0.1234567), None)]
    trace = [{'acao': 'down', 'tipo': 'linha', 't_inicio': 0.0, 't_fim': 0.01, 'codigo': 0,
              'comandado': {'t': [0.01], 'q': [[0.1] * 6]}}]
    d = E.joint_log({'formato': 'x'}, samples, 10.0, trace)
    assert d['amostras']['t'] == [0.0, 0.01] and d['amostras']['n'] == 2
    assert d['amostras']['q'][1] == [0.123457] * 6
    assert d['amostras']['garra'] == [0.008, None]
    assert d['segmentos'] is trace and d['formato'] == 'x'
    json.dumps(d)                                   # all of it is JSON


def test_joint_moves_to_home_respect_the_reduced_tcp_speed():
    b = boards()[0][1]
    qh = E.home_q(b)
    q_far = np.radians([90, 30, 60, 0, 30, 0])          # arm turned to the side, stretched out
    t = E.joint_move_time(b, q_far, qh, E.fk_lw1, v_tip_max=0.075)
    n = 200
    tips = [E.tip_of(b, q_far + (qh - q_far) * k / n, E.fk_lw1) for k in range(n + 1)]
    length = sum(np.linalg.norm(tips[k + 1] - tips[k]) for k in range(n))
    assert length / t <= 0.075 * 1.01                   # mean fingertip speed within the limit
    assert t >= np.max(np.abs(qh - q_far)) / 0.35 - 1e-9
    assert E.joint_move_time(b, qh, qh, E.fk_lw1, 0.075) == 3.0


def test_joint_log_keeps_both_sources_on_the_real_arm():
    sdk = [(1.0 + k * 0.01, np.full(6, k * 0.001), None, np.full(6, 0.1)) for k in range(101)]
    ros = [(1.0 + k * 0.1, np.full(6, k * 0.01), None) for k in range(11)]      # 10 Hz
    d = E.joint_log({}, sdk, 1.0, [], samples_ros=ros, source='sdk_get_joint_states')
    assert d['amostras']['fonte'] == 'sdk_get_joint_states' and d['amostras']['n'] == 101
    assert d['amostras']['qd'][0] == [0.1] * 6                  # measured velocities kept
    assert d['amostras_joint_states']['n'] == 11 and 'qd' not in d['amostras_joint_states']
    assert d['amostras']['t'][-1] == 1.0



# --------------------------------------------------------------------------- a mark left in the gripper
@pytest.mark.parametrize('name,b', boards())
def test_plan_return_puts_the_mark_back_and_ends_at_home(name, b):
    qh = E.home_q(b)
    for place in list(b.supply) + ['b2']:
        prog = E.plan_return(b, place, qh, E.ik_lw2, E.fk_lw1, policy=E.safety_policy(b))
        acts = [a for a in prog.actions if not isinstance(a, E.Turn)]
        assert [type(a).__name__ for a in acts] == ['Line', 'Line', 'Grip', 'Line', 'Line']
        assert acts[2].action == 'open'
        down = acts[1]
        assert down.speed == b.cfg['speeds']['v_contacto']                    # slow near contact
        assert np.linalg.norm(down.to - b.point(place, b.height('h_release'))) < 1e-9
        last = [x for x in prog.solved if isinstance(x, E.Segment)][-1]
        assert np.allclose(last.q[-1], qh)


def _fake_executor(b, stop_on=None):
    """An ExecutorRobo without ROS: every segment 'moves' to its last point; the one whose label
    contains stop_on returns STOPPED (an operator stop there)."""
    import threading
    ex = E.ExecutorRobo.__new__(E.ExecutorRobo)
    ex.board, ex.policy = b, E.safety_policy(b)
    ex.log_cfg = {'joints': False, 'folder': '/tmp'}
    ex.nome, ex.registration, ex.gripper_kind = 'fake', None, 'none'
    ex._stop, ex._lock = threading.Event(), threading.Lock()
    ex._rec = ex._trace = ex._t_stop = ex.sdk_rec = ex._rec_sdk = ex.set_state = ex.sdk = None
    ex.finger, ex.move_home_speed, ex.real = None, 0.35, False
    ex.q_home, ex.home_tip = E.home_q(b), E.home_point(b)
    from lite6_challenge.session import software_boundary
    ex.fronteira = software_boundary(b, ex.home_tip)
    ex.q = ex.q_home.copy()
    ex.marca_na_garra = None
    ex.labels = []

    def send(client, names, points, times, extra_s=10.0, monitor=None, info=None, velocities=None):
        ex.labels.append(None)
        if ex._stop_next:
            ex._stop_next = False
            ex._stop.set()
            if info is not None:
                info['parado_em_s'] = 0.05
            return E.STOPPED
        ex.q = np.array(points[-1], float)
        return 0
    ex._send, ex.arm, ex._stop_next = send, None, False
    ex._wait_still = lambda timeout, tol=0.002: time.monotonic()
    orig_move = ex._move

    once = {'label': stop_on}

    def move(seg, kind='linha', step=None, monitor='default', info=None):
        if once['label'] and once['label'] in seg.label:
            ex._stop_next, once['label'] = True, None       # one stop only
        return orig_move(seg, kind, step, monitor, info)
    ex._move = move
    return ex


def test_a_stop_while_carrying_keeps_the_mark_until_it_is_put_back():
    from types import SimpleNamespace as P
    b = boards()[0][1]
    ex = _fake_executor(b, stop_on='carry to')
    r = ex.executar([P(tipo='colocar', marca='X', origem='x2', destino='b2')])
    assert not r.ok and r.moveu and 'holds the mark' in r.motivo
    assert ex.marca_na_garra == {'origem': 'x2', 'destino': 'b2', 'passo': 0, 'marca': 'X'}
    ex.reativar()
    # no new plan while the mark is in the gripper: it would be dropped at home
    r2 = ex.executar([P(tipo='colocar', marca='O', origem='o1', destino='a1')])
    assert not r2.ok and not r2.moveu and 'x2' in r2.motivo
    # put it back on x2: home first (the arm stopped over the board), then down slowly and open
    r3 = ex.devolver_marca()
    acts = [s['acao'] for s in r3.robo['segmentos']]
    assert r3.ok and r3.moveu and ex.marca_na_garra is None, r3.motivo
    assert acts[0].startswith('retreat') and any('release on x2' in a for a in acts)
    assert ex.na_home()
    r4 = ex.executar([P(tipo='colocar', marca='O', origem='o1', destino='a1')])
    assert r4.ok


def test_mark_taken_out_by_hand():
    from types import SimpleNamespace as P
    b = boards()[0][1]
    ex = _fake_executor(b, stop_on='lift from')
    ex.executar([P(tipo='colocar', marca='O', origem='o3', destino='c1')])
    assert ex.marca_na_garra['origem'] == 'o3'
    ex.reativar()
    assert ex.garra_esvaziada()['origem'] == 'o3' and ex.marca_na_garra is None
    assert ex.devolver_marca().motivo == 'no mark in the gripper'
    assert ex.executar([P(tipo='colocar', marca='O', origem='o4', destino='c1')]).ok


# --------------------------------------------------------------------------- FR-04: the velocity law
def _speeds(b, seg):
    """Fingertip speed in each commanded interval of a chain (what T-05 does with the measured
    joints): FK of the points, distance / time."""
    from lite6_challenge.trajectory import tip_speed_profile
    tips = np.array([E.tip_of(b, qq, E.fk_lw1) for qq in seg.q])
    return tip_speed_profile(tips, seg.t)


@pytest.mark.parametrize('name,b', boards())
def test_velocity_law_on_every_approach(name, b):
    """Transit up to v_pico, monotonic decrease to v_contacto before the contact, never above
    v_contacto on the final approach, no stop at the corner above the place (FR-04, PR-04)."""
    vs = E.velocity_settings(b)
    vp, vc = vs['v_pico'], vs['v_contacto']
    for o, d in (('x1', 'a1'), ('o4', 'c3'), ('x5', 'b2'), ('o1', 'a3')):
        prog = E.plan_program(b, [(o, d, 't')], E.home_q(b), E.ik_lw2, E.fk_lw1,
                              policy=E.safety_policy(b))
        law = E.apply_velocity_law(prog, b)
        chains = [(a, s) for a, s in zip(law.actions, law.solved) if isinstance(a, E.Chain)]
        # home->above->down, lift->carry->down, up->home: three motions, two of them end in contact
        assert sum(any(p['contacto'] for p in a.parts) for a, _ in chains) == 2
        for a, seg in chains:
            tm, v = _speeds(b, seg)
            assert seg.qd[-1] is not None and np.allclose(seg.qd[-1], 0)         # ends at rest
            for k, p in enumerate(a.parts):
                inside = (tm > p['t0']) & (tm < p['t1'])
                assert np.all(v[inside] <= p['v_max'] * 1.001)
                if p['contacto']:
                    assert np.all(v[inside] <= vc * 1.001)                     # final approach
                    prev = a.parts[k - 1]
                    trans = (tm > prev['t0']) & (tm < p['t0'])
                    vt = v[trans]
                    peak = int(np.argmax(vt))
                    assert vt[peak] >= 0.95 * vp, (o, d, vt[peak])                # PR-04 peak
                    assert np.all(np.diff(vt[peak:]) <= 1e-9)                    # monotonic
                    corner = int(np.searchsorted(seg.t, p['t0'] - 1e-9))
                    assert v[max(corner - 1, 0)] >= 0.5 * vc                     # no stop on top


def test_speed_profile_is_a_trapezoid():
    from lite6_challenge.trajectory import interval_times, speed_limits_profile
    s = np.linspace(0, 0.2, 401)                   # 200 mm in 0.5 mm steps
    lim = np.where(s < 0.15, 0.1, 0.02)            # transit, then a final approach
    v = speed_limits_profile(s, lim, 0.25)
    assert v[0] == 0 and v[-1] == 0
    assert v.max() == pytest.approx(0.1)
    i150 = np.searchsorted(s, 0.15)
    assert v[i150] == pytest.approx(0.02, rel=1e-6)     # arrives at v_contacto, does not stop
    assert np.all(v[i150:-5] <= 0.02 + 1e-12)
    # ramps of constant acceleration: v^2 grows linearly with s
    acc = np.diff(v[:40] ** 2) / np.diff(s[:40]) / 2
    assert acc == pytest.approx(0.25)
    dt = interval_times(s, v)
    assert dt.sum() == pytest.approx(0.15 / 0.1 + 0.05 / 0.02, rel=0.1)


def test_joint_speed_cap_keeps_the_decrease_monotonic():
    from lite6_challenge.trajectory import enforce_monotonic_decrease
    s = np.linspace(0, 0.1, 11)
    dt = np.full(10, 0.1)                    # 0.1 m/s ...
    dt[3] = 0.5                              # ... a slow interval (a fast wrist) after the peak
    dt2 = enforce_monotonic_decrease(s, dt, [(0, 10)])
    v = np.diff(s) / dt2
    assert np.all(np.diff(v) <= 1e-12) and v[3] == pytest.approx(0.02)


def test_transit_reaches_v_contacto_before_the_corner():
    """The real arm lags ~0.1 s: the commanded speed is already v_contacto `settle` before the top
    of every final approach."""
    from lite6_challenge.trajectory import tip_speed_profile
    b = boards()[0][1]
    vs = E.velocity_settings(b)
    prog = E.plan_program(b, [('x1', 'b2', 't')], E.home_q(b), E.ik_lw2, E.fk_lw1)
    law = E.apply_velocity_law(prog, b)
    for a, seg in zip(law.actions, law.solved):
        if not isinstance(a, E.Chain):
            continue
        tips = np.array([E.tip_of(b, q, E.fk_lw1) for q in seg.q])
        tm, v = tip_speed_profile(tips, seg.t)
        S = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(tips, axis=0), axis=1))]
        for k, p in enumerate(a.parts):
            if p['contacto'] and k > 0:
                corner = tips[np.searchsorted(seg.t, p['t0'] - 1e-9)]
                dist = np.linalg.norm(0.5 * (tips[1:] + tips[:-1]) - corner, axis=1)
                before = (tm < p['t0']) & (dist <= vs['settle'])
                assert before.any() and np.all(v[before] <= vs['v_contacto'] * 1.001)


def test_fast_lifts_and_slow_corners():
    """The lifts accelerate (they are not approaches) but every change of direction is taken at
    v_canto at most, so the path keeps its shape (PR-03)."""
    from lite6_challenge.trajectory import tip_speed_profile
    b = boards()[0][1]
    vs = E.velocity_settings(b)
    prog = E.plan_program(b, [('x1', 'b2', 't')], E.home_q(b), E.ik_lw2, E.fk_lw1)
    law = E.apply_velocity_law(prog, b)
    lifts = 0
    for a, seg in zip(law.actions, law.solved):
        if not isinstance(a, E.Chain):
            continue
        tips = np.array([E.tip_of(b, q, E.fk_lw1) for q in seg.q])
        tm, v = tip_speed_profile(tips, seg.t)
        for k, p in enumerate(a.parts):
            if 'lift from' in p['acao'] or 'up from' in p['acao']:
                inside = (tm > p['t0']) & (tm < p['t1'])
                assert v[inside].max() > 2.5 * vs['v_contacto']           # faster than before
                lifts += 1
            if k > 0:                          # the corner: planned speed at that point
                assert seg.v[p['i0'] - 1] <= vs['v_canto'] + 1e-9, (p['acao'], seg.v[p['i0'] - 1])
    assert lifts == 2


def test_open_at_home_is_skipped_when_the_gripper_is_known_open():
    from types import SimpleNamespace as P
    b = boards()[0][1]
    ex = _fake_executor(b)
    ex.garra_aberta = None
    r1 = ex.executar([P(tipo='colocar', marca='X', origem='x1', destino='a1')])
    r2 = ex.executar([P(tipo='colocar', marca='O', origem='o1', destino='b2')])
    first = lambda r: r.robo['segmentos'][0]
    assert r1.ok and r2.ok
    assert first(r1)['acao'] == 'open at home' and 'saltado' not in first(r1)   # unknown: opens
    assert first(r2).get('saltado') == 'already open'                           # open after release
    ex.garra_aberta = False                     # e.g. closed, then the mark taken out by hand
    r3 = ex.executar([P(tipo='colocar', marca='O', origem='o2', destino='c1')])
    assert 'saltado' not in first(r3)


@pytest.mark.parametrize('v_contacto', [0.02, 0.04])
def test_law_holds_for_a_faster_contact_speed(v_contacto):
    """v_contacto is a parameter: with 40 mm/s the corner on top of the descent is taken at the
    final speed (not at the lower v_canto), so the speed never rises again after the peak."""
    from lite6_challenge.trajectory import tip_speed_profile
    b = Board.load(CFG)
    b.cfg['speeds'].update(v_contacto=v_contacto, v_canto=0.02)
    vs = E.velocity_settings(b)
    prog = E.plan_program(b, [('x1', 'b2', 't')], E.home_q(b), E.ik_lw2, E.fk_lw1)
    law = E.apply_velocity_law(prog, b)
    for a, seg in zip(law.actions, law.solved):
        if not isinstance(a, E.Chain):
            continue
        tips = np.array([E.tip_of(b, q, E.fk_lw1) for q in seg.q])
        tm, v = tip_speed_profile(tips, seg.t)
        for k, p in enumerate(a.parts):
            if p['contacto'] and k > 0:
                prev = a.parts[k - 1]
                span = (tm > prev['t0']) & (tm < p['t1'])
                vv = v[span]
                peak = int(np.argmax(vv))
                tail = vv[peak:]
                tail = tail[:np.argmax(tm[span][peak:] > p['t1'] - 0.3)] if np.any(tm[span][peak:] > p['t1'] - 0.3) else tail
                assert np.all(np.diff(tail) <= 1e-9)                       # monotonic to contact
                fin = v[(tm > p['t0']) & (tm < p['t1'])]
                assert fin.max() <= v_contacto * vs['fator_contacto'] * 1.001
                assert fin.max() >= v_contacto * vs['fator_contacto'] * 0.99   # and it uses it
