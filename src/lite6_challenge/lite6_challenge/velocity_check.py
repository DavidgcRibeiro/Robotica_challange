"""
T-05: the velocity law checked on what the arm DID (FR-04, PR-04).

From the joint logs of the executor (one JSON per plan, ~/shared/logs/juntas): the fingertip speed
is rebuilt from the measured joint angles and the Jacobian of LW3,

    v_tip = J_v(q) q_dot + (J_w(q) q_dot) x r,   r = R_06(q) [0, 0, tcp_offset]

with q_dot the measured joint velocities (real arm: get_joint_states of the controller) or the
derivative of the measured angles (Gazebo: /joint_states), smoothed over a short window (the
measured speed carries a few mm/s of noise). Then, for every approach that ends in contact (down
to grasp, down to release), the command tells where the corner above the place and the contact
point are; the measured tip says WHEN it passed them (the real arm follows ~0.1 s late, so the
final segment is found by position, not by the commanded clock):

    transit         the line before the final approach, up to the corner
    final approach  from the corner to the contact point

and PR-04 is checked:
    peak in transit           >= 0.95 v_pico (target), >= 0.8 v_pico (threshold)
    final approach            <= v_contacto + 5 % (target), + 20 % (threshold)
    monotonic decrease        the largest rise of the speed between the transit peak and the
                              corner (0 for a strictly decreasing speed; a few % is noise)

    ros2 run lite6_challenge analisar_velocidade [FILES ...] [--ultimos N] [--janela 0.1]
                                                 [--grafico] [--registo-tabuleiro FILE]

Without FILES, the N most recent logs of ~/shared/logs/juntas. Writes ~/shared/logs/t05_<date>.json
(and with --grafico one PNG per log in ~/shared/logs/t05_<date>/).
"""
import argparse
import glob
import json
import os
import sys
from datetime import datetime

import numpy as np


def tip_speeds(q, qd, tcp_offset, fk=None, jac=None):
    """Fingertip speed (m/s) at each sample from joint angles and joint velocities."""
    if fk is None:
        from lite6_kinematics.forward_kinematics import forward_kinematics as fk
    if jac is None:
        from lite6_velocity.velocity_control import jacobian as jac
    out = np.empty(len(q))
    off = np.array([0.0, 0.0, tcp_offset])
    for k, (qq, dd) in enumerate(zip(q, qd)):
        J = np.asarray(jac(qq))
        r = fk(qq)[:3, :3] @ off
        out[k] = np.linalg.norm(J[:3] @ dd + np.cross(J[3:] @ dd, r))
    return out


def tips(q, tcp_offset, fk=None):
    if fk is None:
        from lite6_kinematics.forward_kinematics import forward_kinematics as fk
    off = np.array([0.0, 0.0, tcp_offset])
    out = []
    for qq in q:
        T = fk(qq)
        out.append(T[:3, 3] + T[:3, :3] @ off)
    return np.array(out)


def smooth(t, v, window):
    """Centred moving average over `window` seconds (samples need not be evenly spaced)."""
    t, v = np.asarray(t, float), np.asarray(v, float)
    if window <= 0 or len(t) < 3:
        return v.copy()
    c = np.concatenate([[0.0], np.cumsum(v)])
    lo = np.searchsorted(t, t - window / 2, side='left')
    hi = np.searchsorted(t, t + window / 2, side='right')
    return (c[hi] - c[lo]) / np.maximum(hi - lo, 1)


def max_rise(v):
    """Largest increase of v after any earlier lower value (0 when v never increases)."""
    v = np.asarray(v, float)
    if len(v) < 2:
        return 0.0
    run_min = np.minimum.accumulate(v)
    return float(np.max(v - run_min))


def _commanded_point(entry, t_rel, tcp_offset, fk=None):
    """Commanded tip at commanded time t_rel of a segment of the log (the start of the goal = 0)."""
    Q = entry['comandado']['q']
    k = int(np.argmin(np.abs(np.asarray(entry['comandado']['t']) - t_rel)))
    return tips([Q[k]], tcp_offset, fk)[0], None


def approaches(log):
    """The approaches that end in contact in a joint log: [(segment entry, index of the part)]."""
    out = []
    for e in log.get('segmentos', []):
        for k, p in enumerate(e.get('partes') or []):
            if p.get('contacto') and k > 0:
                out.append((e, k))
    return out


def analyse(log, window=0.1, fk=None, jac=None, measured=None):
    """PR-04 on every approach of one joint log. Returns a list of dicts (one per approach)."""
    tcp = float(log['tcp_offset'])
    vp = float(log['velocidades']['v_pico'])
    vc = float(log['velocidades']['v_contacto'])
    A = log['amostras']
    t, q = np.asarray(A['t'], float), np.asarray(A['q'], float)
    if measured is None:
        if A.get('qd') is not None:
            qd, source = np.asarray(A['qd'], float), 'qd medido (controlador)'
        else:
            qd, source = np.gradient(q, t, axis=0), 'derivada das juntas medidas'
        v_raw = tip_speeds(q, qd, tcp, fk, jac)
    else:
        v_raw, source = measured, 'dado'
    v = smooth(t, v_raw, window)
    P = tips(q, tcp, fk)
    results = []
    for e, k in approaches(log):
        p, prev = e['partes'][k], e['partes'][k - 1]
        t_goal = float(e['t_inicio'])
        corner, _ = _commanded_point(e, p['t0'], tcp, fk)
        contact, _ = _commanded_point(e, p['t1'], tcp, fk)
        L = float(np.linalg.norm(contact - corner))
        u = (contact - corner) / max(L, 1e-9)
        win = (t >= t_goal + prev['t0'] - 0.2) & (t <= t_goal + p['t1'] + 1.5)
        s = (P - corner) @ u                              # progress along the final line
        d = np.linalg.norm((P - corner) - np.outer(s, u), axis=1)     # distance from that line
        # past the corner: on the final line (within 2 mm of it) and 0.3 mm along it, so that a
        # transit arriving level with the corner (horizontal, the arm sagging a tenth of a mm) is
        # not taken for the descent
        in_final = win & (s >= 0.3e-3) & (s <= L + 0.5e-3) & (d < 0.002)
        if not in_final.any():
            results.append({'acao': p['acao'], 'erro': 'not found in the samples'})
            continue
        i_final0 = int(np.argmax(in_final))               # the first sample past the corner
        # ... up to the contact (the lift that follows goes back up the same line)
        reached = np.where((np.arange(len(t)) >= i_final0) & win & (s >= L - 1e-3))[0]
        if len(reached):
            in_final &= t <= t[reached[0]]
        # transit: the preceding line, from its start to the moment the tip passes the corner
        in_transit = win & (t >= t_goal + prev['t0'] - 0.05) & (t < t[i_final0])
        tr_idx = np.where(in_transit)[0]
        if len(tr_idx) == 0:
            results.append({'acao': p['acao'], 'erro': 'no transit samples before the corner'})
            continue
        vt = v[tr_idx]
        i_peak = int(np.argmax(vt))
        peak = float(vt[i_peak])
        rise = max_rise(vt[i_peak:])
        fin = v[in_final]
        fin_raw = v_raw[in_final]
        tipo = 'preensao' if 'grasp' in p['acao'] else 'pousar' if 'release' in p['acao'] else 'contacto'
        r = {
            'acao': p['acao'], 'tipo': tipo,
            't_pico_s': round(float(t[tr_idx[i_peak]]), 3),
            'pico_transito_mm_s': round(peak * 1000, 1),
            'pico_fracao_v_pico': round(peak / vp, 3),
            'subida_max_apos_pico_mm_s': round(rise * 1000, 1),
            't_inicio_final_s': round(float(t[i_final0]), 3),
            'comprimento_final_mm': round(L * 1000, 1),
            'max_final_mm_s': round(float(fin.max()) * 1000, 1),
            'max_final_bruto_mm_s': round(float(fin_raw.max()) * 1000, 1),
            'max_final_fracao_v_contacto': round(float(fin.max()) / vc, 3),
        }
        r['alvo'] = {'pico': bool(peak >= 0.95 * vp), 'final': bool(fin.max() <= 1.05 * vc)}
        r['limiar'] = {'pico': bool(peak >= 0.8 * vp), 'final': bool(fin.max() <= 1.20 * vc)}
        r['passa_alvo'] = bool(all(r['alvo'].values()))
        r['passa_limiar'] = bool(all(r['limiar'].values()))
        results.append(r)
    for r in results:
        r['fonte_velocidade'] = source
        r['janela_s'] = window
    return results, (t, v_raw, v)


def summary(all_results, vp, vc):
    ok = [r for r in all_results if 'erro' not in r]
    s = {'aproximacoes': len(ok),
         'preensoes': sum(r['tipo'] == 'preensao' for r in ok),
         'pousos': sum(r['tipo'] == 'pousar' for r in ok)}
    if ok:
        s.update({
            'pico_min_mm_s': min(r['pico_transito_mm_s'] for r in ok),
            'max_final_mm_s': max(r['max_final_mm_s'] for r in ok),
            'subida_max_apos_pico_mm_s': max(r['subida_max_apos_pico_mm_s'] for r in ok),
            'passam_alvo': sum(r['passa_alvo'] for r in ok),
            'passam_limiar': sum(r['passa_limiar'] for r in ok),
            'v_pico_mm_s': vp * 1000, 'v_contacto_mm_s': vc * 1000,
        })
    return s


def plot(path_png, log, curves, results):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    t, v_raw, v = curves
    vp, vc = log['velocidades']['v_pico'] * 1000, log['velocidades']['v_contacto'] * 1000
    fig, ax = plt.subplots(figsize=(11, 4))
    ax.plot(t, v_raw * 1000, color='0.75', lw=0.8, label='medida')
    ax.plot(t, v * 1000, color='C0', lw=1.5, label='medida, media 0.1 s')
    ax.axhline(vp, color='C2', ls='--', lw=0.8, label='v_pico')
    ax.axhline(vc * 1.05, color='C3', ls='--', lw=0.8, label='v_contacto + 5 %')
    for r in results:
        if 'erro' in r:
            continue
        ax.axvline(r['t_inicio_final_s'], color='C3', lw=0.6, alpha=0.6)
        ax.plot([r['t_pico_s']], [r['pico_transito_mm_s']], 'o', color='C2', ms=4)
    ax.set_xlabel('t (s)')
    ax.set_ylabel('velocidade da ponta (mm/s)')
    plano = ', '.join(f"{p.get('origem')}->{p.get('destino')}" for p in log.get('plano', []))
    ax.set_title(f"T-05  {os.path.basename(log.get('_ficheiro', ''))}  {plano}")
    ax.legend(loc='upper right', fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path_png, dpi=110)
    plt.close(fig)


def main(args=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('ficheiros', nargs='*')
    p.add_argument('--ultimos', type=int, default=1, help='without files: the N most recent logs')
    p.add_argument('--pasta', default=os.path.expanduser('~/shared/logs/juntas'))
    p.add_argument('--janela', type=float, default=0.1, help='smoothing window (s)')
    p.add_argument('--grafico', action='store_true')
    p.add_argument('--saida', default=os.path.expanduser('~/shared/logs'))
    a = p.parse_args(args)
    files = a.ficheiros or sorted(glob.glob(os.path.join(a.pasta, 'jogada_*.json')))[-a.ultimos:]
    if not files:
        raise SystemExit(f'no joint logs in {a.pasta}')
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    all_res, per_file = [], []
    vp = vc = None
    for f in files:
        with open(f) as fh:
            log = json.load(fh)
        log['_ficheiro'] = f
        vp, vc = log['velocidades']['v_pico'], log['velocidades']['v_contacto']
        res, curves = analyse(log, a.janela)
        per_file.append({'ficheiro': f, 'resultados': res})
        all_res += res
        print(f'{os.path.basename(f)}')
        for r in res:
            if 'erro' in r:
                print(f"  {r['acao']}: {r['erro']}")
                continue
            print(f"  {r['tipo']:9s} pico em transito {r['pico_transito_mm_s']:6.1f} mm/s "
                  f"({r['pico_fracao_v_pico'] * 100:3.0f} % de v_pico)  subida apos o pico "
                  f"{r['subida_max_apos_pico_mm_s']:4.1f}  descida final max {r['max_final_mm_s']:5.1f} mm/s "
                  f"({r['max_final_fracao_v_contacto'] * 100:3.0f} % de v_contacto)  ->  "
                  f"{'ALVO' if r['passa_alvo'] else 'limiar' if r['passa_limiar'] else 'FALHA'}")
        if a.grafico:
            d = os.path.join(a.saida, f't05_{stamp}')
            os.makedirs(d, exist_ok=True)
            png = os.path.join(d, os.path.basename(f).replace('.json', '.png'))
            plot(png, log, curves, res)
            print(f'  grafico: {png}')
    s = summary(all_res, vp, vc)
    print(f"\nT-05: {s.get('preensoes', 0)} preensoes, {s.get('pousos', 0)} pousos; "
          f"pico minimo {s.get('pico_min_mm_s')} mm/s, maximo na descida final {s.get('max_final_mm_s')} mm/s; "
          f"passam o alvo {s.get('passam_alvo')}/{s['aproximacoes']}, o limiar {s.get('passam_limiar')}/{s['aproximacoes']}")
    os.makedirs(a.saida, exist_ok=True)
    out = os.path.join(a.saida, f't05_{stamp}.json')
    with open(out, 'w') as fh:
        json.dump({'teste': 'T-05', 'data': stamp, 'janela_s': a.janela, 'resumo': s,
                   'registos': per_file}, fh, indent=2)
    print(f'saved to {out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
