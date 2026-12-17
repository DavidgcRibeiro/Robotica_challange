"""T-07 — Interface, regras e reservas (FR-05 (a, c), FR-06).

Corre os casos de ``casos_t07/*.json`` pelas MESMAS funções da interface
(``processar_jogada`` do play) e verifica o critério de aceitação do enunciado:

  (a) 10 jogadas da pessoa: as 6 legais aceites e respondidas com uma jogada
      legal do robô; as 4 ilegais (casa ocupada, inexistente, fora de vez,
      depois do fim) recusadas com motivo e sem qualquer movimento;
  (b) a partir de posições a uma jogada do fim, o anúncio correto de vitória,
      derrota e empate;
  (c) jogar até esgotar a reserva da marca do robô, com lugares deixados vazios
      à mão: nenhuma preensão num lugar vazio, um pedido de preensão num lugar
      vazio recusado, e a reserva vazia reportada sem movimento.

"Sem movimento" verifica-se contando as chamadas ao executor.

    ros2 run lite6_galo run_t07                               # executor simulado
    ros2 run lite6_galo run_t07 --robo --garra sim --preparar # no Gazebo, com pausas
    python -m lite6_galo.run_t07                             # sem ROS

Com --preparar, antes de cada caso mostra a posição e espera Enter, para que o
tabuleiro e as reservas reais (ou do Gazebo) fiquem iguais ao caso.
O registo da campanha fica em logs/ (evidência para o relatório).
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from lite6_galo.ia import melhor_jogada
from lite6_galo.play import anuncio_fim, criar_executor, ler_estado, processar_jogada
from lite6_galo.reserva import Reserva
from lite6_galo.rules import Tabuleiro, outra
from lite6_galo.session_log import SessionLog


class Contador:
    """Embrulha o executor e conta as chamadas: 0 chamadas = nenhum movimento."""

    def __init__(self, executor):
        self.executor, self.chamadas, self.origens = executor, 0, []
        self.nome = executor.nome

    def executar(self, plano):
        self.chamadas += 1
        self.origens += [p.origem for p in plano]
        return self.executor.executar(plano)


def pasta_dos_casos() -> Path:
    fonte = Path(__file__).resolve().parents[1] / 'casos_t07'
    if fonte.is_dir():
        return fonte
    try:                                              # pacote instalado com colcon
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('lite6_galo')) / 'casos_t07'
    except Exception:                                 # noqa: BLE001
        return fonte


# --------------------------------------------------------------------------- as três partes

def caso_a(caso, executor, log) -> dict:
    tab = Tabuleiro.de_dict(caso)
    pessoa = outra(caso['robo'])
    reserva = Reserva.para(tab, caso.get('vazios'))
    robo = Contador(executor)
    d = processar_jogada(tab, caso['jogada'], robo, log, quem='pessoa', manual=True,
                         reserva=reserva, pessoa=pessoa)
    if caso['esperado'] == 'recusado':
        ok = (not d.aceite and robo.chamadas == 0
              and caso.get('motivo', '') in d.motivo)
        return {'passou': ok, 'obtido': f'recusada: {d.motivo}',
                'movimento': robo.chamadas > 0}
    if not d.aceite:
        return {'passou': False, 'obtido': f'recusada: {d.motivo}', 'movimento': False}
    tab = d.tabuleiro
    casa = melhor_jogada(tab)
    livre = casa not in tab.casas
    r = processar_jogada(tab, casa, robo, log, quem='robô', reserva=reserva)
    ok = r.aceite and livre and robo.chamadas == 1
    return {'passou': ok, 'obtido': f'aceite; robô respondeu {casa}'
            + ('' if r.aceite else f' mas falhou: {r.motivo}'), 'movimento': True}


def caso_b(caso, executor, log) -> dict:
    tab = Tabuleiro.de_dict(caso)
    pessoa = outra(caso['robo'])
    reserva = Reserva.para(tab, caso.get('vazios'))
    if caso['quem'] == 'robô':
        d = processar_jogada(tab, melhor_jogada(tab), executor, log, quem='robô',
                             reserva=reserva)
    else:
        d = processar_jogada(tab, caso['jogada'], executor, log, quem='pessoa', manual=True,
                             reserva=reserva, pessoa=pessoa)
    anuncio = anuncio_fim(d.tabuleiro, pessoa) if d.aceite else None
    log.registar('anuncio', caso=caso.get('descricao'), anuncio=anuncio)
    return {'passou': anuncio == caso['anuncio'],
            'obtido': f'{d.jogada}: "{anuncio}"' if d.aceite else f'falhou: {d.motivo}',
            'movimento': caso['quem'] == 'robô'}


def caso_c(caso, executor, log) -> dict:
    tab = Tabuleiro.de_dict(caso)
    robo_marca, pessoa = caso['robo'], outra(caso['robo'])
    vazios = {v.strip() for v in caso['vazios'].split(',')}
    reserva = Reserva.para(tab, caso['vazios'])
    robo = Contador(executor)
    notas, pedido_recusado, reserva_reportada = [], None, False
    while not tab.terminado():
        if tab.vez == pessoa:
            d = processar_jogada(tab, melhor_jogada(tab), robo, log, quem='pessoa',
                                 manual=True, reserva=reserva, pessoa=pessoa)
            tab = d.tabuleiro
            continue
        if pedido_recusado is None:                 # pedido explícito num lugar vazio
            antes = robo.chamadas
            d = processar_jogada(tab, melhor_jogada(tab), robo, log, quem='robô',
                                 reserva=reserva, origem=caso['pedido_vazio'])
            pedido_recusado = (not d.aceite and robo.chamadas == antes and 'vazio' in d.motivo)
            notas.append(f'pegar {caso["pedido_vazio"]}: {d.motivo or "aceite"}')
        antes = robo.chamadas
        d = processar_jogada(tab, melhor_jogada(tab), robo, log, quem='robô', reserva=reserva)
        if d.aceite:
            notas.append(f'{d.jogada} de {d.plano[0].origem}')
            tab = d.tabuleiro
            continue
        reserva_reportada = 'reserva vazia' in d.motivo and robo.chamadas == antes
        notas.append(d.motivo)
        break
    sem_vazios = not (set(robo.origens) & vazios)
    ok = bool(pedido_recusado) and reserva_reportada and sem_vazios
    return {'passou': ok, 'obtido': '; '.join(notas),
            'detalhe': {'preensoes_em_lugares_vazios': len(set(robo.origens) & vazios),
                        'pedido_vazio_recusado': bool(pedido_recusado),
                        'reserva_vazia_reportada_sem_movimento': reserva_reportada},
            'movimento': robo.chamadas > 0}


PARTES = {'a': caso_a, 'b': caso_b, 'c': caso_c}


def correr(pasta: Path, executor, log: SessionLog, preparar=None) -> list[dict]:
    linhas = []
    for ficheiro in sorted(pasta.glob('*.json')):
        caso = ler_estado(ficheiro)
        if preparar:
            preparar(ficheiro.stem, caso)
        log.registar('caso', teste='T-07', caso=ficheiro.stem, dados=caso)
        r = PARTES[caso['parte']](caso, executor, log)
        linhas.append({'caso': ficheiro.stem, 'parte': caso['parte'], **r})
        log.registar('resultado_caso', teste='T-07', caso=ficheiro.stem, **r)
    return linhas


def resumo(linhas: list[dict]) -> list[str]:
    def conta(filtro):
        sel = [l for l in linhas if filtro(l)]
        return f"{sum(l['passou'] for l in sel)}/{len(sel)}"
    a_legais = lambda l: l['parte'] == 'a' and 'legal_' in l['caso'] and 'ilegal' not in l['caso']
    return [
        f"(a) legais aceites e respondidas pelo robô:   {conta(a_legais)}",
        f"(a) ilegais recusadas, com motivo, sem mexer: {conta(lambda l: 'ilegal' in l['caso'])}",
        f"(b) desfechos anunciados corretamente:       {conta(lambda l: l['parte'] == 'b')}",
        f"(c) reserva: sem preensão em lugar vazio, pedido recusado, vazia reportada: "
        f"{conta(lambda l: l['parte'] == 'c')}",
    ]


def main(argv=None) -> int:
    p = argparse.ArgumentParser(prog='run_t07', description=__doc__.splitlines()[0])
    p.add_argument('--casos', type=Path, default=None)
    p.add_argument('--logs', default='logs')
    p.add_argument('--robo', action='store_true', help='usa o executor do robô (Gazebo ou real)')
    p.add_argument('--garra', default='sim', choices=('sim', 'real', 'nenhuma'))
    p.add_argument('--registo-tabuleiro', default=None, metavar='FICH')
    p.add_argument('--preparar', action='store_true',
                   help='antes de cada caso, mostra a posição e espera Enter')
    args = p.parse_args(argv)
    pasta = args.casos or pasta_dos_casos()
    executor = criar_executor(args)

    def preparar(nome, caso):
        t = Tabuleiro.de_dict(caso)
        print(f'\n== {nome}: {caso.get("descricao", "")}\n{t.desenhar()}')
        print(Reserva.para(t, caso.get('vazios')).descricao())
        input('Prepara o tabuleiro e as reservas assim e carrega em Enter > ')

    with SessionLog(args.logs) as log:
        log.registar('inicio', teste='T-07', casos=str(pasta), executor=executor.nome)
        linhas = correr(pasta, executor, log, preparar if args.preparar else None)
        log.registar('resumo', teste='T-07', resultados=linhas, resumo=resumo(linhas))

    print()
    for l in linhas:
        marca = 'PASSOU' if l['passou'] else 'FALHOU'
        print(f"{marca}  ({l['parte']}) {l['caso']:<30} {l['obtido']}")
    print()
    print('\n'.join(resumo(linhas)))
    print(f'Executor: {executor.nome}.  Registo: {log.caminho}')
    return 0 if linhas and all(l['passou'] for l in linhas) else 1


if __name__ == '__main__':
    sys.exit(main())
