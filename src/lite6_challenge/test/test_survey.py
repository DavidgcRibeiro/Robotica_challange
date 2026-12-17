"""T-02 survey (survey.py): every pose of the game solved within the joint ranges, or refused
with a reason; manipulability reported as a fraction of the best pose."""
import pathlib

import numpy as np
import pytest

pytest.importorskip('lite6_ik.inverse_kinematics')
pytest.importorskip('lite6_kinematics.forward_kinematics')
pytest.importorskip('lite6_velocity.velocity_control')

from lite6_challenge import survey as S  # noqa: E402
from lite6_challenge.board import Board  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parents[1]
CFG = HERE / 'config' / 'challenge.yaml'
REG = HERE / 'registrations' / 'reg_real_T01_ok.yaml'


@pytest.mark.parametrize('reg', [None, REG])
def test_every_pose_of_the_game_is_solved_within_the_ranges(reg):
    b = Board.load(CFG, reg)
    rows = S.survey(b)
    assert len(rows) == 18 * 3
    assert all(r['ok'] for r in rows), [r for r in rows if not r['ok']]
    for r in rows:
        assert r['erro_fk_mm'] < 1e-3                         # the solution reaches the pose
        assert min(r['margem_graus']) >= 0 and 0 < r['mu_fracao'] <= 1
    s = S.summary(rows)
    assert s['resolvidas'] == 54 and s['mu_min_fracao'] == min(r['mu_fracao'] for r in rows)
    assert max(r['mu_fracao'] for r in rows) == 1.0


def test_refusals_say_why():
    b = Board.load(CFG)
    far = S.survey(b, ['xy:0.6,0.0'])                         # 0.84 m from the base
    assert not far[0]['ok'] and 'fronteira' in far[0]['motivo']
    huge = [10, -10, 10, -10, 10, -10]
    far = S.survey(b, ['xy:0.6,0.0'], box=huge)               # without the boundary: no IK
    assert not far[0]['ok'] and 'alcance' in far[0]['motivo']


def test_reduced_form_only_the_chosen_points():
    b = Board.load(CFG)
    rows = S.survey(b, ['b2', 'x3'])
    assert [(r['posicao'], r['altura']) for r in rows] == [
        ('b2', 'preensao'), ('b2', 'voo'), ('b2', 'espera'),
        ('x3', 'preensao'), ('x3', 'voo'), ('x3', 'espera')]
    assert all(len(r['q_graus']) == 6 for r in rows)
