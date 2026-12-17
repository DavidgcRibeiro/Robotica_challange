"""FR-01: the safe session (with a stand-in for the xArm SDK) and the TCP boundary."""
import pathlib

import numpy as np
import pytest

from lite6_challenge import session as S
from lite6_challenge.board import Board, all_squares

HERE = pathlib.Path(__file__).resolve().parents[1]
CFG = HERE / 'config' / 'challenge.yaml'
HOME_TIP = np.array([0.10, 0.0, 0.16])


def board():
    return Board.load(CFG)


class FakeSDK:
    """What SafeSession uses of XArmAPI, recording the calls; settings read back as set."""

    def __init__(self, tcp_mm=(150.0, 0.0, 250.0), error_after_clean=0, offset=(0, 0, 0, 0, 0, 0)):
        self.calls, self.error_code, self.warn_code = [], 9, 0
        self.mode, self.state = 0, 4
        self._tcp, self._err_after = list(tcp_mm), error_after_clean
        self.tcp_offset = list(offset)
        self.red = {'on': False, 'box': [0] * 6, 'tcp': 0.0, 'joint': 0.0, 'fence': False}

    def _c(self, name, *a):
        self.calls.append((name,) + a)
        return 0

    def clean_warn(self): return self._c('clean_warn')

    def clean_error(self):
        self.error_code = self._err_after
        return self._c('clean_error')

    def motion_enable(self, on): return self._c('motion_enable', on)

    def get_position(self, is_radian=True): return 0, self._tcp + [3.14, 0, 0]

    def set_reduced_max_tcp_speed(self, v):
        self.red['tcp'] = v
        return self._c('tcp_speed', v)

    def set_reduced_max_joint_speed(self, v, is_radian=None):
        self.red['joint'] = v
        return self._c('joint_speed', v)

    def set_reduced_tcp_boundary(self, b):
        self.red['box'] = list(b)
        return self._c('boundary', list(b))

    def set_fence_mode(self, on):
        self.red['fence'] = on
        return self._c('fence', on)

    def set_reduced_mode(self, on):
        self.red['on'] = on
        return self._c('reduced', on)

    def set_mode(self, m):
        self.mode = m
        return self._c('mode', m)

    def set_state(self, s):
        self.state = 2 if s == 0 else s
        return self._c('state', s)

    def get_reduced_states(self, is_radian=None):
        r = self.red
        return 0, [int(r['on']), r['box'], r['tcp'], r['joint'], [0] * 14, int(r['fence']), 0]


def test_boundary_holds_every_pose_of_the_game_with_margins():
    b = board()
    box = S.software_boundary(b, HOME_TIP)
    tips = S.work_tips(b, HOME_TIP)
    heights = {b.height('h_grasp'), b.height('h_release'), b.height('h_wait'), b.h_voo}
    assert len(tips) == (9 + len(b.supply)) * len(heights) + 1
    assert all(S.inside(box, p) for p in tips)
    lowest = min(b.point(c, b.height('h_grasp'))[2] for c in all_squares())
    assert box[5] == pytest.approx(lowest - S.session_config(b)['boundary_margin_below'])
    assert not S.inside(box, np.array([box[0] + 0.001, 0.0, 0.1]))


def test_controller_boundary_follows_the_controllers_tcp():
    b = board()
    tip_box = S.software_boundary(b, HOME_TIP)
    flange = S.controller_boundary(b, HOME_TIP, [0.0, 0.0, 0.0])      # controller TCP = flange
    assert flange[:4] == pytest.approx(tip_box[:4])
    assert flange[4] == pytest.approx(tip_box[4] + b.tcp_offset)
    assert flange[5] == pytest.approx(tip_box[5] + b.tcp_offset)
    same = S.controller_boundary(b, HOME_TIP, [0.0, 0.0, b.tcp_offset])  # TCP at the fingertips
    assert same == pytest.approx(tip_box)
    side = S.controller_boundary(b, HOME_TIP, [0.02, 0.0, b.tcp_offset])  # off-axis: any yaw
    assert side[0] == pytest.approx(tip_box[0] + 0.02) and side[3] == pytest.approx(tip_box[3] - 0.02)


def test_speeds_must_fit_the_reduced_mode():
    b = board()
    S.check_speeds(b)
    b.cfg['speeds']['v_pico'] = 0.5
    with pytest.raises(S.SessionError, match='v_pico'):
        S.check_speeds(b)


def test_session_opens_and_reads_everything_back():
    b, sdk = board(), FakeSDK(tcp_mm=(150.0, 0.0, 250.0))
    rep = S.SafeSession(sdk, b, HOME_TIP, log=lambda *_: None).open()
    names = [c[0] for c in sdk.calls]
    assert names.index('clean_error') < names.index('motion_enable') < names.index('reduced') \
        < names.index('mode') < names.index('state')
    assert ('mode', 1) in sdk.calls                       # ros2_control streams in mode 1
    assert rep['aberta'] and rep['reduzido'] and rep['fronteira_ativa'] and not rep['fronteira_adiada']
    assert rep['erro'] == 0 and rep['modo_controlador'] == 1
    assert rep['vel_tcp_max_mm_s'] == pytest.approx(150.0)
    assert rep['fronteira_lida_mm'] == rep['fronteira_tcp_mm']


def test_boundary_waits_for_home_when_the_arm_starts_outside_it():
    b, sdk = board(), FakeSDK(tcp_mm=(0.0, 0.0, 400.0))   # e.g. arm folded over its base
    ss = S.SafeSession(sdk, b, HOME_TIP, log=lambda *_: None)
    rep = ss.open()
    assert rep['fronteira_adiada'] and 'boundary' not in [c[0] for c in sdk.calls]
    with pytest.raises(S.SessionError, match='not inside'):
        ss.ligar_fronteira()                              # still outside
    sdk._tcp = [100.0, 0.0, 250.0]                        # at home (flange 90 mm above the tip)
    back = ss.ligar_fronteira()
    assert back['fronteira_ativa'] and back['fronteira_lida_mm'] == ss.box_mm


def test_session_refuses_when_the_error_does_not_clear():
    b = board()
    with pytest.raises(S.SessionError, match='still in error 2'):
        S.SafeSession(FakeSDK(error_after_clean=2), b, HOME_TIP, log=lambda *_: None).open()


def test_session_refuses_a_rotated_controller_tcp():
    b = board()
    with pytest.raises(S.SessionError, match='rotated'):
        S.SafeSession(FakeSDK(offset=(0, 0, 50, 0, 0, 1.0)), b, HOME_TIP, log=lambda *_: None).open()


def test_session_refuses_when_reduced_mode_reads_back_off():
    b, sdk = board(), FakeSDK()
    sdk.set_reduced_mode = lambda on: sdk._c('reduced', on)       # accepted but not applied
    with pytest.raises(S.SessionError, match='reduced mode reads back OFF'):
        S.SafeSession(sdk, b, HOME_TIP, log=lambda *_: None).open()
