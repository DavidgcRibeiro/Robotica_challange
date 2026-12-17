"""Lê um registo de sessão (logs/sessao_*.jsonl) e reconstrói-o: T-08 (d) e T-06.

T-08 (d)  "o registo permite reconstruir a sessão jogada a jogada": mostra, por ordem,
          cada jogada (quem, o comando recebido, aceite ou recusada e porquê, o plano),
          o que o robô fez (cada movimento com o código de retorno do controlador e a
          configuração de juntas final, a garra, sigma_min, paragens e recuos) e o
          tabuleiro depois de cada jogada.
T-06      tempos de ciclo das jogadas do robô (da entrada da jogada da pessoa até home,
          PR-06: < 30 s, alvo < 12 s) e a dispersão da configuração home entre jogadas
          (< 0.5 graus por junta).

    ros2 run lite6_galo analisar_registo                       # o registo mais recente de logs/
    ros2 run lite6_galo analisar_registo ~/shared/logs          # o mais recente dessa pasta
    ros2 run lite6_galo analisar_registo logs/sessao_X.jsonl --breve
    ros2 run lite6_galo analisar_registo F.jsonl --csv tempos.csv   # tabela para o relatório

Sem ROS: python -m lite6_galo.analisar_registo ...
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import sys
from pathlib import Path

from lite6_galo.rules import Tabuleiro

PR06_LIMIAR, PR06_ALVO = 30.0, 12.0
HOME_DISPERSAO = 0.5            # graus por junta (T-06)


# --------------------------------------------------------------------------- leitura

def encontrar(caminho: str | Path | None) -> Path:
    """Um ficheiro, ou o registo mais recente de uma pasta (por defeito, logs/)."""
    p = Path(caminho) if caminho else Path('logs')
    if p.is_dir():
        registos = sorted(p.glob('sessao_*.jsonl'))
        if not registos:
            raise FileNotFoundError(f'não há registos sessao_*.jsonl em {p}')
        return registos[-1]
    if not p.exists():
        raise FileNotFoundError(f'{p} não existe')
    return p


def ler(caminho: Path) -> list[dict]:
    eventos = []
    with open(caminho, encoding='utf-8') as f:
        for n, linha in enumerate(f, 1):
            linha = linha.strip()
            if not linha:
                continue
            try:
                eventos.append(json.loads(linha))
            except json.JSONDecodeError:
                eventos.append({'evento': 'linha_invalida', 'linha': n})
    return eventos


# --------------------------------------------------------------------------- ajudas

def graus(q) -> list[float]:
    return [round(math.degrees(v), 2) for v in q]


def movimentos(ev: dict) -> list[dict]:
    """Segmentos do executor do robô (lite6_challenge) guardados na jogada."""
    return ((ev.get('resultado') or {}).get('robo') or {}).get('segmentos') or []


def q_home(ev: dict) -> list[float] | None:
    """Juntas em home no fim da jogada, em graus. Usa as MEDIDAS pelo executor com o braço
    parado em home (robo['home']['q_graus']); em registos antigos, as do último movimento."""
    medido = (((ev.get('resultado') or {}).get('robo') or {}).get('home') or {}).get('q_graus')
    if medido:
        return [float(v) for v in medido]
    for s in reversed(movimentos(ev)):
        if s.get('q_fim') is not None:
            return [math.degrees(v) for v in s['q_fim']]
    return None


def tabuleiro(estado: dict | None) -> str | None:
    if not estado:
        return None
    try:
        return Tabuleiro.de_dict(estado).desenhar().rsplit('\n', 1)[0]   # sem a legenda
    except ValueError:
        return None


def _ind(texto: str, n=6) -> str:
    return '\n'.join(' ' * n + l for l in texto.splitlines())


# --------------------------------------------------------------------------- T-08 (d)

def reconstruir(eventos: list[dict], breve: bool = False) -> list[str]:
    out, n = [], 0
    for ev in eventos:
        tipo, t = ev.get('evento'), ev.get('t', '')[11:23]
        if tipo == 'inicio':
            out.append(f'{t}  INÍCIO  executor={ev.get("executor")}  modo={ev.get("modo")}'
                       + (f'  teste={ev["teste"]}' if 'teste' in ev else ''))
        elif tipo == 'comando' and ev.get('comando') == 'modo':
            if ev.get('modo') == 1:
                out.append(f'{t}  MODO 1: robô contra pessoa; robô={ev.get("robo")}, '
                           f'pessoa={ev.get("pessoa")}')
            else:
                out.append(f'{t}  MODO 2: o robô executa as duas marcas')
        elif tipo == 'reserva':
            out.append(f'{t}  RESERVA: {ev.get("comando")} {", ".join(ev.get("lugares", []))}  '
                       f'-> {ev.get("reserva")}')
        elif tipo == 'estado':
            out.append(f'{t}  ESTADO definido ({ev.get("origem")}): {ev.get("estado")}')
        elif tipo == 'jogada':
            n += 1
            out += _jogada(n, t, ev, breve)
        elif tipo == 'arrumar':
            ok = 'OK' if ev.get('aceite') else f'RECUSADO: {ev.get("motivo")}'
            out.append(f'{t}  ARRUMAR  {ok}')
            if not breve:
                for p in ev.get('plano') or []:
                    out.append(f'      {p["tipo"]} {p["marca"]}: {p["origem"]} -> {p["destino"]}')
        elif tipo in ('anuncio',):
            out.append(f'{t}  ANÚNCIO: {ev.get("anuncio")}')
        elif tipo == 'placar':
            out.append(f'{t}  FIM DE JOGO: {ev.get("resultado")}  placar={ev.get("placar")}')
        elif tipo == 'resultado_caso':
            out.append(f'{t}  CASO {ev.get("caso")}: {"PASSOU" if ev.get("passou") else "FALHOU"}')
        elif tipo == 'fim':
            out.append(f'{t}  FIM DA SESSÃO')
    return out


def _jogada(n: int, t: str, ev: dict, breve: bool) -> list[str]:
    quem = ev.get('quem', 'operador')
    verbo = 'escolheu' if quem == 'robô' else 'escreveu'
    linha = f'{t}  #{n:<2} {quem:<8} {verbo} "{ev.get("texto")}"  (vez de {ev.get("vez")})'
    if ev.get('aceite'):
        linha += f'  ->  ACEITE: {ev.get("jogada")}'
        if ev.get('manual'):
            linha += ' (posta à mão)'
    else:
        mexeu = (ev.get('resultado') or {}).get('moveu')
        linha += f'  ->  RECUSADA: {ev.get("motivo")}'
        linha += '  [o robô mexeu-se: estado INCERTO]' if ev.get('incerto') else \
                 ('  [sem movimento]' if not mexeu else '')
    out = [linha]
    tempos = []
    if 'ciclo_s' in ev:
        tempos.append(f'ciclo {ev["ciclo_s"]:.1f} s')
    if 'execucao_s' in ev:
        tempos.append(f'execução {ev["execucao_s"]:.1f} s')
    if tempos:
        out.append(f'      tempos: {", ".join(tempos)}')
    if breve:
        return out
    for p in ev.get('plano') or []:
        out.append(f'      plano: {p["tipo"]} {p["marca"]}: {p["origem"]} -> {p["destino"]}')
    robo = (ev.get('resultado') or {}).get('robo') or {}
    if robo.get('executor') and robo.get('executor') != 'simulado':
        extra = [f'{k}={robo[k]}' for k in ('politica_singular', 'sigma_abort', 'sigma_min_planeado',
                                             'tempo_s') if k in robo]
        out.append(f'      robô: {", ".join(extra)}')
    for s in robo.get('segmentos') or []:
        if 'garra' in s:
            out.append(f'        garra {s["garra"]:<6} {"ok" if s.get("ok") else "FALHOU"}'
                       + (f'  (finger_joint1={s["finger_joint1"]})' if s.get('finger_joint1') is not None
                          else '') + f'   [{s.get("acao")}]')
        else:
            q = graus(s['q_fim']) if s.get('q_fim') is not None else None
            sig = s.get('sigma_min_medido', s.get('sigma_min_planeado'))
            out.append(f'        código {s.get("codigo")!s:>4}  q_fim(°)={q}'
                       + (f'  σmin={sig}' if sig is not None else '') + f'   [{s.get("acao")}]')
    if robo.get('paragem'):
        out.append(f'      PARAGEM do operador: {robo["paragem"]}')
    if robo.get('recuo'):
        out.append(f'      RECUO para home: {robo["recuo"]}')
    home = robo.get('home')
    if home:
        out.append(f'      home medido (°): {home.get("q_graus")}  '
                   f'desvio máx {home.get("desvio_max_graus")}° da configuração home')
    if robo.get('registo_juntas'):
        out.append(f'      juntas ao longo do movimento: {robo["registo_juntas"]} '
                   f'({robo.get("amostras_juntas")} amostras)')
    desenho = tabuleiro(ev.get('estado_depois'))
    if desenho and ev.get('aceite'):
        out.append(_ind(desenho))
    if ev.get('fim'):
        out.append(f'      fim do jogo: {ev["fim"]}')
    return out


# --------------------------------------------------------------------------- T-06

def jogadas_do_robo(eventos: list[dict]) -> list[dict]:
    """Jogadas executadas pelo robô com sucesso (no modo 2, todas as aceites com plano)."""
    return [e for e in eventos if e.get('evento') == 'jogada' and e.get('aceite')
            and not e.get('manual') and e.get('plano')]


def tempos_t06(eventos: list[dict]) -> dict:
    robo = jogadas_do_robo(eventos)
    ciclos = [e['ciclo_s'] for e in robo if 'ciclo_s' in e]
    execs = [e['execucao_s'] for e in robo if 'execucao_s' in e]
    homes = [q for q in (q_home(e) for e in robo) if q]

    def resumo(v):
        if not v:
            return None
        return {'n': len(v), 'media': round(statistics.mean(v), 2), 'min': round(min(v), 2),
                'max': round(max(v), 2), 'desvio': round(statistics.pstdev(v), 2)}

    dispersao = None
    if len(homes) >= 2:
        dispersao = [round(max(c) - min(c), 3) for c in zip(*homes)]
    return {'jogadas_do_robo': len(robo), 'ciclo_s': resumo(ciclos), 'execucao_s': resumo(execs),
            'homes_graus': [[round(v, 3) for v in q] for q in homes],
            'dispersao_home_graus': dispersao}


def relatorio_t06(r: dict) -> list[str]:
    out = [f'Jogadas do robô executadas: {r["jogadas_do_robo"]}']
    c, x = r['ciclo_s'], r['execucao_s']
    if c:
        estado = ('cumpre o alvo' if c['max'] < PR06_ALVO else
                  'cumpre o limiar' if c['max'] < PR06_LIMIAR else 'NÃO cumpre o limiar')
        out.append(f'Tempo de ciclo (jogada da pessoa -> home, n={c["n"]}): média {c["media"]} s, '
                   f'mín {c["min"]} s, máx {c["max"]} s, desvio {c["desvio"]} s  '
                   f'-> PR-06 (< {PR06_LIMIAR:.0f} s, alvo < {PR06_ALVO:.0f} s): {estado}')
        out.append('  (inclui a pausa de segurança antes do robô; com --espera N ela é fixa)')
    else:
        out.append('Tempo de ciclo: sem jogadas da pessoa seguidas de jogadas do robô (modo 1)')
    if x:
        out.append(f'Execução do robô (só o movimento, n={x["n"]}): média {x["media"]} s, '
                   f'mín {x["min"]} s, máx {x["max"]} s')
    d = r['dispersao_home_graus']
    if d:
        ok = all(v < HOME_DISPERSAO for v in d)
        out.append(f'Dispersão da configuração home (graus, por junta): {d}  -> '
                   f'{"< 0.5° em todas: OK" if ok else "acima de 0.5° em alguma junta"}')
    elif r['homes_graus']:
        out.append('Configuração home: só uma jogada com juntas registadas')
    else:
        out.append('Configuração home: o registo não tem juntas (executor simulado?)')
    return out


def escrever_csv(eventos: list[dict], caminho: str | Path):
    with open(caminho, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['n', 'hora', 'quem', 'jogada', 'origem', 'ciclo_s', 'execucao_s',
                    *[f'home_q{i}_graus' for i in range(1, 7)]])
        for i, e in enumerate(jogadas_do_robo(eventos), 1):
            q = q_home(e)
            home = [round(v, 3) for v in q] if q else [''] * 6
            w.writerow([i, e.get('t', ''), e.get('quem', ''), e.get('jogada', ''),
                        (e.get('plano') or [{}])[0].get('origem', ''),
                        e.get('ciclo_s', ''), e.get('execucao_s', ''), *home])


# --------------------------------------------------------------------------- main

def main(argv=None) -> int:
    p = argparse.ArgumentParser(prog='analisar_registo', description=__doc__.splitlines()[0],
                                formatter_class=argparse.RawDescriptionHelpFormatter,
                                epilog=__doc__.split('\n\n', 1)[1])
    p.add_argument('registo', nargs='?', default=None,
                   help='ficheiro sessao_*.jsonl, ou uma pasta (usa o mais recente); por defeito logs/')
    p.add_argument('--breve', action='store_true', help='uma linha por jogada, sem os movimentos')
    p.add_argument('--csv', default=None, metavar='F', help='tabela das jogadas do robô (T-06)')
    args = p.parse_args(argv)
    try:
        caminho = encontrar(args.registo)
    except FileNotFoundError as e:
        print(e, file=sys.stderr)
        return 2
    eventos = ler(caminho)
    print(f'Registo: {caminho}  ({len(eventos)} eventos)\n')
    print('== Sessão, jogada a jogada (T-08 d) ==')
    print('\n'.join(reconstruir(eventos, args.breve)))
    print('\n== Tempos e home (T-06) ==')
    print('\n'.join(relatorio_t06(tempos_t06(eventos))))
    if args.csv:
        escrever_csv(eventos, args.csv)
        print(f'\nTabela escrita em {args.csv}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
