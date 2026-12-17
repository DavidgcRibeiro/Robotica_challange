"""
T-02: reachability and conditioning survey (FR-05 b, PR-07). Nothing moves.

For the 9 cells and the 9 supply places, at the grasp, flight and wait heights (18 positions x 3
heights), the inverse kinematics of LW2 is solved as the executor solves it: the tool vertical,
the tool yaws of the executor tried in its order, the solution within the joint ranges nearest
the home configuration. For the solution chosen it records

    the joint angles and, per joint, the margin to its range (deg), and the joint nearest a limit
    the manipulability  mu = sqrt(det(J J^T))  and the smallest singular value of J (LW3)
    mu / mu_max, mu_max the best-conditioned pose of the survey (PR-07: reported, no threshold)

or refuses the pose with the reason: out of reach (no IK solution), outside the joint ranges
(which joint), or outside the TCP boundary of the safe session.

    ros2 run lite6_challenge levantamento [--registo-tabuleiro FILE] [--pontos b2 x3 ...]
                                          [--velocidades] [--saida DIR]

--pontos     only these positions (the reduced form of T-02 in the session: the teacher picks a
             cell and a supply place); also xy:X,Y for any point of the board frame (m)
--velocidades  also plans the 81 moves supply -> cell with the velocity law and reports the
             largest commanded joint speed as a fraction of the joint speed limit in force (PR-07)

Writes ~/shared/logs/t02_<date>.json and .csv.
"""
import argparse
import csv
import json
import math
import os
import sys
from datetime import datetime

import numpy as np

from lite6_challenge.board import Board, all_squares

HEIGHTS = (('preensao', 'h_grasp'), ('voo', 'h_voo'), ('espera', 'h_wait'))
JOINTS = ('J1', 'J2', 'J3', 'J4', 'J5', 'J6')


def point_tab(board, name):
    """Board-frame point of a cell / supply place / grid point, or 'xy:X,Y' (m)."""
    if name.startswith('xy:'):
        x, y = (float(v) for v in name[3:].split(','))
        return np.array([x, y, 0.0])
    return board.center_tab(name)


def solve_pose(board, tip, q_ref, yaws_deg, ik_all, select, limits):
    """The executor's choice for a fingertip position: (q, yaw_deg, None) or (None, None, why)."""
    from lite6_challenge.executor import flange_target
    any_solution = False
    out_of_range = {}
    for y in yaws_deg:
        T = flange_target(board, tip, math.radians(y))
        sols = ik_all(T)
        if not sols:
            continue
        any_solution = True
        sols = list(sols) + [np.array([s[0], s[1], s[2], s[3] + math.pi, -s[4], s[5] + math.pi])
                             for s in sols]
        q = select(sols, q_ref)
        if q is not None:
            return np.asarray(q, float), y, None
        for s in sols:                      # which joint keeps every solution out of range
            for j in range(6):
                lo, hi = limits[j]
                a = (s[j] - lo) % (2 * math.pi) + lo if j in (0, 3, 5) else s[j]
                if not lo <= a <= hi:
                    out_of_range[JOINTS[j]] = out_of_range.get(JOINTS[j], 0) + 1
    if not any_solution:
        return None, None, 'fora do alcance: a cinematica inversa nao tem solucao'
    worst = max(out_of_range, key=out_of_range.get) if out_of_range else '?'
    return None, None, f'fora das gamas das juntas (todas as solucoes violam a gama de {worst})'


def survey(board, names=None, q_ref=None, box=None, sigma_abort=0.02):
    """One row per position x height (dicts); see the module docstring."""
    from lite6_challenge.conditioning import manipulability, sigma_min
    from lite6_challenge.executor import YAWS_DEG, home_point, home_q, ik_lw2, tip_of, fk_lw1
    from lite6_challenge.session import inside, software_boundary
    from lite6_ik.inverse_kinematics import JOINT_LIMITS, inverse_kinematics, select_solution
    names = list(names) if names else list(all_squares()) + list(board.supply)
    q_ref = home_q(board) if q_ref is None else q_ref
    if q_ref is None:                       # an old config with a Cartesian home
        from lite6_challenge.executor import flange_target
        q_ref = ik_lw2(flange_target(board, home_point(board)), np.zeros(6))
    box = software_boundary(board, home_point(board)) if box is None else box
    rows = []
    for n in names:
        kind = 'casa' if n in all_squares() else 'reserva' if n in board.supply else 'ponto'
        for hname, hkey in HEIGHTS:
            h = board.height(hkey)
            p_tab = point_tab(board, n)
            p_tab[2] = h
            tip = board.T_base_tab[:3, :3] @ p_tab + board.T_base_tab[:3, 3]
            r = {'posicao': n, 'tipo': kind, 'altura': hname, 'h_mm': round(h * 1000, 1),
                 'tcp_base_mm': [round(float(v) * 1000, 1) for v in tip]}
            if not inside(box, tip):
                r.update(ok=False, motivo='fora da fronteira do TCP da sessao segura')
                rows.append(r)
                continue
            q, yaw, why = solve_pose(board, tip, q_ref, YAWS_DEG, inverse_kinematics,
                                     select_solution, JOINT_LIMITS)
            if q is None:
                r.update(ok=False, motivo=why)
                rows.append(r)
                continue
            check = np.linalg.norm(tip_of(board, q, fk_lw1) - tip)
            margins = np.degrees(np.minimum(q - JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1] - q))
            jmin = int(np.argmin(margins))
            mu, smin = manipulability(q), sigma_min(q)
            r.update(ok=True, yaw_graus=yaw, q_graus=[round(float(v), 2) for v in np.degrees(q)],
                     margem_graus=[round(float(v), 1) for v in margins],
                     junta_mais_perto=JOINTS[jmin], margem_min_graus=round(float(margins[jmin]), 1),
                     manipulabilidade=round(mu, 6), sigma_min=round(smin, 5),
                     perto_singular=bool(smin < sigma_abort), erro_fk_mm=round(check * 1000, 4))
            rows.append(r)
    ok = [r for r in rows if r['ok']]
    if ok:
        mu_max = max(r['manipulabilidade'] for r in ok)
        for r in ok:
            r['mu_fracao'] = round(r['manipulabilidade'] / mu_max, 4)
    return rows


def summary(rows):
    ok = [r for r in rows if r['ok']]
    s = {'poses': len(rows), 'resolvidas': len(ok), 'recusadas': len(rows) - len(ok)}
    if ok:
        worst = min(ok, key=lambda r: r['manipulabilidade'])
        best = max(ok, key=lambda r: r['manipulabilidade'])
        tight = min(ok, key=lambda r: r['margem_min_graus'])
        s.update({
            'mu_max': best['manipulabilidade'], 'mu_max_em': f"{best['posicao']} ({best['altura']})",
            'mu_min': worst['manipulabilidade'], 'mu_min_em': f"{worst['posicao']} ({worst['altura']})",
            'mu_min_fracao': worst['mu_fracao'],
            'sigma_min_min': min(r['sigma_min'] for r in ok),
            'perto_singular': [f"{r['posicao']} ({r['altura']})" for r in ok if r['perto_singular']],
            'margem_min_graus': tight['margem_min_graus'],
            'margem_min_em': f"{tight['posicao']} ({tight['altura']}), {tight['junta_mais_perto']}",
        })
    return s


def joint_speed_survey(board, limit_rad_s):
    """PR-07: the largest commanded joint speed over the 81 moves supply -> cell, planned with the
    velocity law, as a fraction of the joint speed limit in force."""
    from lite6_challenge.executor import (Segment, apply_velocity_law, fk_lw1, home_q, ik_lw2,
                                          plan_program, safety_policy, Unreachable)
    worst = (0.0, None, None)
    refused = []
    for src in board.supply:
        for dst in all_squares():
            try:
                prog = plan_program(board, [(src, dst, 't')], home_q(board), ik_lw2, fk_lw1,
                                    policy=safety_policy(board))
            except Unreachable as e:
                refused.append(f'{src}->{dst}: {e}')
                continue
            law = apply_velocity_law(prog, board)
            q_prev = np.asarray(law.q0, float)
            for a, sg in zip(law.actions, law.solved):
                if not isinstance(sg, Segment):
                    continue
                Q = np.vstack([q_prev, np.array(sg.q)])
                T = np.r_[0.0, sg.t]
                v = np.max(np.abs(np.diff(Q, axis=0)) / np.diff(T)[:, None], axis=0)
                j = int(np.argmax(v))
                if v[j] > worst[0]:
                    worst = (float(v[j]), f'{src}->{dst}', JOINTS[j])
                q_prev = Q[-1]
    return {'vel_junta_max_rad_s': round(worst[0], 3), 'em': worst[1], 'junta': worst[2],
            'limite_rad_s': round(limit_rad_s, 3), 'fracao_do_limite': round(worst[0] / limit_rad_s, 3),
            'jogadas': 9 * len(board.supply), 'recusadas': refused}


def main(args=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--registo-tabuleiro', default=None)
    p.add_argument('--config', default=None)
    p.add_argument('--pontos', nargs='*', default=None)
    p.add_argument('--velocidades', action='store_true')
    p.add_argument('--saida', default=os.path.expanduser('~/shared/logs'))
    a = p.parse_args(args)
    config = a.config
    if config is None:
        from ament_index_python.packages import get_package_share_directory
        config = os.path.join(get_package_share_directory('lite6_challenge'), 'config', 'challenge.yaml')
    board = Board.load(config, a.registo_tabuleiro)
    if a.registo_tabuleiro and not board.registered:
        raise SystemExit(f'{a.registo_tabuleiro} not found')
    rows = survey(board, a.pontos)
    print(f"T-02  tabuleiro: {'registo ' + a.registo_tabuleiro if board.registered else 'pose nominal do config'}"
          f"   (nada se mexe)")
    print(f"{'posicao':8s} {'altura':9s} {'yaw':>4s}  {'juntas (graus)':45s} {'margem min':>15s} "
          f"{'mu':>8s} {'mu/max':>6s} {'smin':>6s}")
    for r in rows:
        if not r['ok']:
            print(f"{r['posicao']:8s} {r['altura']:9s}  RECUSADA: {r['motivo']}")
            continue
        q = ' '.join(f'{v:7.1f}' for v in r['q_graus'])
        flag = '  perto da singularidade' if r['perto_singular'] else ''
        print(f"{r['posicao']:8s} {r['altura']:9s} {r['yaw_graus']:4d}  {q:45s} "
              f"{r['junta_mais_perto']} {r['margem_min_graus']:6.1f} gr  {r['manipulabilidade']:8.5f} "
              f"{r['mu_fracao']:6.3f} {r['sigma_min']:6.4f}{flag}")
    s = summary(rows)
    print(f"\n{s['resolvidas']}/{s['poses']} poses resolvidas dentro das gamas, {s['recusadas']} recusadas.")
    if s['resolvidas']:
        print(f"manipulabilidade minima {s['mu_min']:.5f} em {s['mu_min_em']} = {s['mu_min_fracao'] * 100:.1f} % "
              f"da pose mais bem condicionada ({s['mu_max_em']}); sigma_min minimo {s['sigma_min_min']:.4f}")
        print(f"margem minima a uma gama: {s['margem_min_graus']} graus em {s['margem_min_em']}")
        if s['perto_singular']:
            print(f"perto da singularidade do punho (sigma_min < sigma_abort): {', '.join(s['perto_singular'])}")
    out = {'teste': 'T-02', 'data': datetime.now().isoformat(timespec='seconds'),
           'registo_tabuleiro': a.registo_tabuleiro, 'resumo': s, 'poses': rows}
    if a.velocidades:
        sess = board.cfg.get('session', {})
        lim = math.radians(float(sess.get('reduced_joint_speed_deg', 60.0)))
        print('\na planear as jogadas reserva -> casa com a lei de velocidade ...')
        v = joint_speed_survey(board, lim)
        out['velocidade_junta'] = v
        print(f"velocidade de junta comandada maxima {v['vel_junta_max_rad_s']} rad/s ({v['junta']}, {v['em']}) = "
              f"{v['fracao_do_limite'] * 100:.0f} % do limite em vigor ({v['limite_rad_s']} rad/s, modo reduzido); "
              f"{len(v['recusadas'])} jogadas recusadas")
    os.makedirs(a.saida, exist_ok=True)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    path = os.path.join(a.saida, f't02_{stamp}')
    with open(path + '.json', 'w') as f:
        json.dump(out, f, indent=2)
    with open(path + '.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['posicao', 'tipo', 'altura', 'h_mm', 'ok', 'motivo', 'yaw_graus'] + list(JOINTS)
                   + [f'margem_{j}' for j in JOINTS] + ['manipulabilidade', 'mu_fracao', 'sigma_min'])
        for r in rows:
            w.writerow([r['posicao'], r['tipo'], r['altura'], r['h_mm'], r['ok'], r.get('motivo', ''),
                        r.get('yaw_graus', '')] + (r.get('q_graus') or [''] * 6)
                       + (r.get('margem_graus') or [''] * 6)
                       + [r.get('manipulabilidade', ''), r.get('mu_fracao', ''), r.get('sigma_min', '')])
    print(f'saved to {path}.json and .csv')
    return 0


if __name__ == '__main__':
    sys.exit(main())
