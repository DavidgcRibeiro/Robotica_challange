#!/usr/bin/env python3
"""LW3 - Parte C: analise de uma execucao gravada por lw3_recorder.py (FORA do pacote lite6_velocity).

Le <dir>/<nome>_{pose,joints,ref,status}.csv e calcula as metricas da Tabela 3 durante 'running':
    e_r  = sqrt((x-cx)^2 + (y-cy)^2) - r
    e_z  = z - cz
    e_th = angulo da rotacao R_d^T R                (R_d = diag(1,-1,-1))
    e_s  = ||p(t) - p_d(t)||                        (p_d interpolada da referencia publicada)
    qdot_i medida                                    (coluna velocity, ou derivada de q se vier vazia)

Imprime os maximos contra P3.1/P3.2 (Gazebo) ou P3.3 (robo), os erros no fim de cada volta (E.1),
sigma(J), a maior |qdot_i| e o estado final (C.3), e grava graficos PNG + <nome>_summary.json.

Uso:
    python3 lw3_analyze.py C1_closed_3laps --circle C1
    python3 lw3_analyze.py C1_closed_3laps_robot --circle C1 --robot
    python3 lw3_analyze.py own_closed_3laps --center 0.22 0.05 0.22 --radius 0.04
    python3 lw3_analyze.py C3_closed --circle C3 --sigma        # sigma(J) com o jacobian() do grupo
"""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np

R_D = np.diag([1.0, -1.0, -1.0])
THRESH = {   # (|e_r| mm, |e_z| mm, e_th deg, e_s mm)
    'sim': (2.0, 2.0, 0.5, 10.0),
    'robot': (4.0, 4.0, 1.0, None),
}
TARGET = {
    'sim': (1.0, 1.0, 0.2, 7.0),
    'robot': (2.0, 2.0, 0.5, None),
}


# ----------------------------------------------------------------------------- carregar
def load_csv(path):
    with open(path) as f:
        rows = list(csv.reader(f))
    header, data = rows[0], rows[1:]
    if not data:
        return header, np.empty((0, len(header)))
    return header, np.array(data, dtype=float)


def load_status(path):
    with open(path) as f:
        r = list(csv.reader(f))[1:]
    return [(float(t), s) for t, s in r]


def load_circle(name, yaml_path):
    import yaml
    candidates = [yaml_path] if yaml_path else [
        'src/lite6_velocity/config/lw3_circles.yaml',
        '../src/lite6_velocity/config/lw3_circles.yaml',
        os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'lite6_velocity',
                     'config', 'lw3_circles.yaml'),
    ]
    for p in candidates:
        if p and os.path.exists(p):
            with open(p) as f:
                c = yaml.safe_load(f)['circles'][name]
            return np.array(c['center'], dtype=float), float(c['radius'])
    sys.exit(f'lw3_circles.yaml nao encontrado ({candidates}); usa --yaml ou --center/--radius')


# ----------------------------------------------------------------------------- contas
def quat_to_R(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def angle_of(R):
    v = 0.5 * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return math.atan2(np.linalg.norm(v), 0.5 * (np.trace(R) - 1.0))


def joint_velocity(t, q, v):
    """Velocidade medida: coluna velocity se existir, senao derivada numerica de q."""
    if not np.all(np.isnan(v)):
        return v, 'joint_states.velocity'
    t = np.asarray(t)
    keep = np.concatenate(([True], np.diff(t) > 1e-6))      # tira carimbos repetidos
    tt, qq = t[keep], q[keep]
    qd = np.column_stack([np.gradient(qq[:, i], tt) for i in range(6)])
    return np.column_stack([np.interp(t, tt, qd[:, i]) for i in range(6)]), 'derivada numerica de q'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('name')
    ap.add_argument('--dir', default='runs')
    ap.add_argument('--circle', help='C1, C2, C3 (config/lw3_circles.yaml)')
    ap.add_argument('--yaml', help='caminho do lw3_circles.yaml')
    ap.add_argument('--center', type=float, nargs=3, help='centro de um circulo proprio (m)')
    ap.add_argument('--radius', type=float, help='raio de um circulo proprio (m)')
    ap.add_argument('--alpha-dot', type=float, default=math.pi / 2)
    ap.add_argument('--laps', type=int, default=None, help='voltas (por omissao, deduzidas)')
    ap.add_argument('--robot', action='store_true', help='usa os limiares P3.3 (robo) em vez de P3.1/P3.2')
    ap.add_argument('--sigma', action='store_true', help='calcula sigma(J) com o jacobian() do grupo')
    ap.add_argument('--qdot-max', type=float, default=1.0, help='QDOT_MAX do grupo (rad/s)')
    ap.add_argument('--out', default=None, help='pasta dos graficos (por omissao --dir)')
    ap.add_argument('--no-plots', action='store_true')
    a = ap.parse_args()

    if a.center is not None and a.radius is not None:
        c, r = np.array(a.center), a.radius
    elif a.circle:
        c, r = load_circle(a.circle, a.yaml)
    else:
        sys.exit('indica --circle Cn ou --center cx cy cz --radius r')

    base = os.path.join(a.dir, a.name)
    _, pose = load_csv(f'{base}_pose.csv')
    _, joints = load_csv(f'{base}_joints.csv')
    _, ref = load_csv(f'{base}_ref.csv')
    status = load_status(f'{base}_status.csv')
    final_state = status[-1][1] if status else '?'
    mode = 'robot' if a.robot else 'sim'

    print(f'== {a.name}  |  c={c.tolist()}  r={r}  |  estados: {[s for _, s in status]}')
    if len(ref) < 5:
        sys.exit(f'sem referencia suficiente (so {len(ref)} amostras): o vel_node chegou a "running"?')

    # --- janela 'running' = do primeiro ao ultimo T_d publicado
    t_a, t_b = ref[0, 0], ref[-1, 0]
    # t0 do circulo, estimado da referencia: alpha(t) = alpha_dot (t - t0)
    alpha = np.unwrap(np.arctan2(ref[:, 2] - c[1], ref[:, 1] - c[0]))
    slope, icpt = np.polyfit(ref[:, 0], alpha, 1)
    t0 = -icpt / slope
    T_lap = 2 * math.pi / abs(a.alpha_dot)
    laps = a.laps or max(1, int(round((t_b - t0) / T_lap)))
    print(f'janela running: {t_a:.3f} .. {t_b:.3f} s | alpha_dot ajustado = {slope:.4f} rad/s '
          f'(esperado {a.alpha_dot:.4f}) | t0 = {t0:.3f} s | voltas = {laps}')

    m = (pose[:, 0] >= t_a) & (pose[:, 0] <= t_b)
    P = pose[m]
    if len(P) < 5:
        sys.exit('poucas amostras de pose na janela running (relogio do gravador != relogio do no?)')
    t = P[:, 0]

    # --- metricas
    e_r = np.hypot(P[:, 1] - c[0], P[:, 2] - c[1]) - r
    e_z = P[:, 3] - c[2]
    e_th = np.array([angle_of(R_D.T @ quat_to_R(q)) for q in P[:, 4:8]])
    pd = np.column_stack([np.interp(t, ref[:, 0], ref[:, i]) for i in (1, 2, 3)])
    e_s = np.linalg.norm(P[:, 1:4] - pd, axis=1)

    J = joints[(joints[:, 0] >= t_a) & (joints[:, 0] <= t_b)]
    tj, q, vraw = J[:, 0], J[:, 1:7], J[:, 7:13]
    qd, qd_src = joint_velocity(tj, q, vraw)

    mm, deg = 1e3, 180 / math.pi
    res = {
        'max_abs_e_r_mm': float(np.max(np.abs(e_r)) * mm),
        'max_abs_e_z_mm': float(np.max(np.abs(e_z)) * mm),
        'max_e_theta_deg': float(np.max(e_th) * deg),
        'max_e_s_mm': float(np.max(e_s) * mm),
        'max_abs_qdot_per_joint': np.max(np.abs(qd), axis=0).tolist(),
        'max_abs_qdot': float(np.max(np.abs(qd))),
        'qdot_source': qd_src,
        'final_state': final_state,
        'n_pose': int(len(P)), 'n_joints': int(len(J)),
    }

    # --- tabela contra limiares
    th, tg = THRESH[mode], TARGET[mode]
    def verdict(val, lim, tgt):
        if lim is None:
            return '-'
        return 'ALVO' if val < tgt else ('OK' if val < lim else 'FALHA')
    print(f'\nMaximos ({"P3.3 robo" if a.robot else "P3.1/P3.2 Gazebo"}):')
    print(f'  max|e_r| = {res["max_abs_e_r_mm"]:7.3f} mm   limiar < {th[0]}  alvo < {tg[0]}   '
          f'{verdict(res["max_abs_e_r_mm"], th[0], tg[0])}')
    print(f'  max|e_z| = {res["max_abs_e_z_mm"]:7.3f} mm   limiar < {th[1]}  alvo < {tg[1]}   '
          f'{verdict(res["max_abs_e_z_mm"], th[1], tg[1])}')
    print(f'  max e_th = {res["max_e_theta_deg"]:7.3f} deg  limiar < {th[2]}  alvo < {tg[2]}   '
          f'{verdict(res["max_e_theta_deg"], th[2], tg[2])}')
    print(f'  max e_s  = {res["max_e_s_mm"]:7.3f} mm   limiar < {th[3]}  alvo < {tg[3]}   '
          f'{verdict(res["max_e_s_mm"], th[3], tg[3])}' + ('   (P3.2 so no Gazebo)' if a.robot else ''))
    print(f'  max|qdot_i| por junta (rad/s) [{qd_src}]: ' + ' '.join(f'{v:.3f}' for v in res['max_abs_qdot_per_joint']))
    print(f'  max|qdot| = {res["max_abs_qdot"]:.3f} rad/s  (QDOT_MAX = {a.qdot_max}: '
          f'{"OK" if res["max_abs_qdot"] <= a.qdot_max else "ACIMA"})   estado final: {final_state}')

    # --- E.1: erros no fim de cada volta
    print('\nFim de cada volta (E.1):')
    laps_tbl = []
    for k in range(1, laps + 1):
        tk = t0 + k * T_lap
        i = int(np.argmin(np.abs(t - tk)))
        laps_tbl.append({'volta': k, 'e_r_mm': float(e_r[i] * mm), 'e_z_mm': float(e_z[i] * mm)})
        print(f'  volta {k}: e_r = {e_r[i] * mm:+7.3f} mm   e_z = {e_z[i] * mm:+7.3f} mm   (t={t[i]:.2f})')
    res['laps'] = laps_tbl

    # --- C.3: sigma(J) com o jacobian() do grupo
    sig = None
    if a.sigma:
        try:
            from lite6_velocity.velocity_control import jacobian
            sig = np.array([np.linalg.svd(jacobian(qi), compute_uv=False)[-1] for qi in q])
            res['sigma_min_seen'] = float(sig.min())
            print(f'\nsigma(J): minimo ao longo da execucao = {sig.min():.4f}  (em t={tj[int(np.argmin(sig))]:.2f})')
        except Exception as ex:
            print(f'\n--sigma: nao consegui importar o jacobian() ({ex}). Corre dentro do "lab shell" com o '
                  'workspace carregado (source install/setup.bash).')

    out = a.out or a.dir
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, f'{a.name}_summary.json'), 'w') as f:
        json.dump(res, f, indent=2)

    if a.no_plots:
        return
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    ts, tjs = t - t0, tj - t0
    fig, ax = plt.subplots(figsize=(5.5, 5.5))
    ang = np.linspace(0, 2 * np.pi, 400)
    ax.plot(c[0] + r * np.cos(ang), c[1] + r * np.sin(ang), 'k--', lw=1, label='desejada')
    ax.plot(P[:, 1], P[:, 2], 'r', lw=1, label='medida')
    ax.plot(*c[:2], 'k+')
    ax.set_aspect('equal'); ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)')
    ax.set_title(f'{a.name}: vista de cima'); ax.legend(); ax.grid(alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(out, f'{a.name}_topview.png'), dpi=150); plt.close(fig)

    fig, axs = plt.subplots(4, 1, figsize=(8, 8), sharex=True)
    for ax_, y, lab in zip(axs, (e_r * mm, e_z * mm, e_th * deg, e_s * mm),
                           ('e_r (mm)', 'e_z (mm)', 'e_theta (deg)', 'e_s (mm)')):
        ax_.plot(ts, y, lw=1); ax_.set_ylabel(lab); ax_.grid(alpha=.3)
    axs[-1].set_xlabel('t (s)'); axs[0].set_title(f'{a.name}: erros')
    fig.tight_layout(); fig.savefig(os.path.join(out, f'{a.name}_errors.png'), dpi=150); plt.close(fig)

    fig, ax = plt.subplots(figsize=(8, 4))
    for i in range(6):
        ax.plot(tjs, qd[:, i], lw=1, label=f'qdot{i + 1}')
    ax.axhline(a.qdot_max, color='k', ls=':', lw=1); ax.axhline(-a.qdot_max, color='k', ls=':', lw=1)
    ax.set_xlabel('t (s)'); ax.set_ylabel('rad/s'); ax.set_title(f'{a.name}: velocidades de junta ({qd_src})')
    ax.legend(ncol=6, fontsize=7); ax.grid(alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(out, f'{a.name}_qdot.png'), dpi=150); plt.close(fig)

    if sig is not None:
        fig, ax = plt.subplots(figsize=(8, 3))
        ax.plot(tjs, sig, lw=1); ax.set_xlabel('t (s)'); ax.set_ylabel('sigma_min(J)')
        ax.set_title(f'{a.name}: menor valor singular'); ax.grid(alpha=.3)
        fig.tight_layout(); fig.savefig(os.path.join(out, f'{a.name}_sigma.png'), dpi=150); plt.close(fig)

    print(f'\nGraficos e {a.name}_summary.json em {out}/')


if __name__ == '__main__':
    main()