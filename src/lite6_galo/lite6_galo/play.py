"""Interface do jogo do galo por linha de comandos (FR-08).

Dois modos de jogo (pergunta-se ao arrancar, ou --modo 1 / --modo 2):

  1  robô contra pessoa: a pessoa escolhe se é X (começa) ou O, põe as marcas
     dela À MÃO e escreve a casa; na vez do robô, ele escolhe a melhor jogada
     (minimax, ia.py) e coloca a marca dele.
  2  o robô executa as jogadas das duas marcas: o utilizador escreve a casa
     e o robô põe lá a marca de quem tem a vez.

Modo interativo:
    ros2 run lite6_galo play                         # pergunta o modo; tabuleiro vazio
    ros2 run lite6_galo play --modo 1 --pessoa X     # robô contra pessoa, a pessoa é X
    ros2 run lite6_galo play --modo 2 --estado posicao.json

Segurança no modo 1: antes de cada jogada do robô o programa pede para tirar as
mãos do tabuleiro e carregar em Enter. Com --espera N faz antes uma contagem de
N segundos (Ctrl+C durante a contagem volta a pedir o Enter); --espera 0 não
espera (só para testes em simulação).

Modo de uma só jogada (testes, scripts):
    ros2 run lite6_galo play --estado caso.json --jogada b2
    ros2 run lite6_galo play --X a1,b2 --O c3 --jogada a3
    ros2 run lite6_galo play --X a1,b2 --O c3 --arrumar     # devolve as marcas à reserva
  Código de saída: 0 aceite e executada, 1 recusada, 2 entrada inválida,
  3 falha na execução.

Sem ROS também funciona (a partir de src/lite6_galo):  python -m lite6_galo.play ...

Formato do estado (JSON):
    {"X": ["a1", "b2"], "O": ["c3"]}
  De quem é a vez deduz-se das contagens. Pode ter ainda "jogada": "a3"
  (modo de uma só jogada) e, nos casos de teste, "esperado": "aceite" | "recusado".
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path

from lite6_galo.plan import (Executor, ExecutorSimulado, Passo, Resultado, planear,
                             planear_arrumacao)
from lite6_galo.ia import melhor_jogada
from lite6_galo.rules import MARCAS, Jogada, JogadaRecusada, Tabuleiro, outra
from lite6_galo.session_log import SessionLog

AJUDA = """\
Jogada:   escreve a casa (a1 .. c3), por exemplo b2. A marca é a de quem tem a vez.
          No modo 1, põe primeiro a tua marca no tabuleiro e depois escreve a casa.
Comandos:
  legais            casas livres onde se pode jogar
  mostrar           desenha o tabuleiro
  guardar F.json    guarda o estado atual
  carregar F.json   substitui o estado (por exemplo depois de uma falha)
  arrumar           o robô devolve todas as marcas à reserva e começa outro jogo
  novo              começa outro jogo (as marcas já foram repostas à mão)
  ajuda             esta mensagem
  sair              termina a sessão"""


# --------------------------------------------------------------------------- núcleo

@dataclass
class Desfecho:
    aceite: bool                       # legal E executada com sucesso
    motivo: str = ''
    jogada: Jogada | None = None
    plano: list[Passo] | None = None
    resultado: Resultado | None = None
    tabuleiro: Tabuleiro | None = None    # estado depois; None se ficou incerto
    incerto: bool = False


def processar_jogada(tab: Tabuleiro, texto: str, executor: Executor,
                     log: SessionLog, quem: str = 'operador', manual: bool = False) -> Desfecho:
    """Valida -> planeia -> executa -> atualiza. Uma jogada ilegal NUNCA chega
    ao executor, por isso o robô não se mexe (FR-08).

    quem:    'operador' (modo 2), 'pessoa' ou 'robô' (modo 1); só para o registo
    manual:  a marca já foi posta À MÃO pela pessoa (modo 1): valida-se e
             atualiza-se o tabuleiro, sem plano e sem chamar o executor
    """
    registo = {'texto': texto, 'quem': quem, 'vez': tab.vez, 'estado_antes': tab.para_dict()}
    try:
        jogada = tab.validar(texto)
    except JogadaRecusada as e:
        log.registar('jogada', **registo, aceite=False, motivo=e.motivo)
        return Desfecho(False, e.motivo, tabuleiro=tab)

    if manual:
        novo = tab.aplicar(jogada)
        log.registar('jogada', **registo, aceite=True, motivo='', jogada=str(jogada),
                     manual=True, plano=[], resultado=None, estado_depois=novo.para_dict(),
                     incerto=False, fim=novo.resultado())
        return Desfecho(True, '', jogada, [], None, novo)

    plano = planear(tab, jogada)
    resultado = executor.executar(plano)

    if resultado.ok:
        novo, incerto, motivo = tab.aplicar(jogada), False, ''
    elif not resultado.moveu:          # recusada antes de mexer (FR-07): nada mudou
        novo, incerto, motivo = tab, False, resultado.motivo
    else:                              # falhou a meio (FR-09): estado real desconhecido
        novo, incerto = None, True
        motivo = f'{resultado.motivo} (no passo {resultado.passo})'

    log.registar('jogada', **registo, aceite=resultado.ok, motivo=motivo,
                 jogada=str(jogada), plano=[p.para_dict() for p in plano],
                 resultado=asdict(resultado),
                 estado_depois=novo.para_dict() if novo else None, incerto=incerto,
                 fim=novo.resultado() if novo else None)
    return Desfecho(resultado.ok, motivo, jogada, plano, resultado, novo, incerto)


def processar_arrumacao(tab: Tabuleiro, executor: Executor, log: SessionLog) -> Desfecho:
    """Devolve todas as marcas à reserva. Se correr bem, o tabuleiro fica vazio
    (jogo novo). Pode ser pedida a qualquer momento, também a meio de um jogo."""
    registo = {'estado_antes': tab.para_dict()}
    if not tab.casas:
        log.registar('arrumar', **registo, aceite=False, motivo='o tabuleiro já está vazio')
        return Desfecho(False, 'o tabuleiro já está vazio', tabuleiro=tab)

    plano = planear_arrumacao(tab)
    resultado = executor.executar(plano)

    if resultado.ok:
        novo, incerto, motivo = Tabuleiro(), False, ''
    elif not resultado.moveu:
        novo, incerto, motivo = tab, False, resultado.motivo
    else:   # algumas marcas podem já ter voltado à reserva: não se sabe o estado real
        novo, incerto = None, True
        motivo = f'{resultado.motivo} (no passo {resultado.passo})'

    log.registar('arrumar', **registo, aceite=resultado.ok, motivo=motivo,
                 plano=[p.para_dict() for p in plano], resultado=asdict(resultado),
                 estado_depois=novo.para_dict() if novo else None, incerto=incerto)
    return Desfecho(resultado.ok, motivo, None, plano, resultado, novo, incerto)


def mostrar_arrumacao(d: Desfecho, executor: Executor):
    if d.aceite:
        print(f'OK  tabuleiro arrumado ({len(d.plano)} marcas)  ({executor.nome})')
        for i, passo in enumerate(d.plano, 1):
            print(f'   {i}. {passo}')
        print('Jogo novo: começa X.')
    elif d.incerto:
        print(f'FALHA a arrumar: {d.motivo}.')
        print('   O estado real do tabuleiro é INCERTO: confirma-o e usa "carregar F.json".')
    elif d.plano is None:
        print(f'Nada a arrumar: {d.motivo}.')
    else:
        print(f'RECUSADO pelo planeamento: {d.motivo}. Robô não se moveu.')


# --------------------------------------------------------------------------- entrada

def ler_estado(caminho: str | Path) -> dict:
    with open(caminho, encoding='utf-8') as f:
        return json.load(f)


def guardar_estado(tab: Tabuleiro, caminho: str | Path):
    with open(caminho, 'w', encoding='utf-8') as f:
        json.dump(tab.para_dict(), f, ensure_ascii=False, indent=2)


def _lista(texto: str | None) -> list[str]:
    return [c for c in (texto or '').replace(' ', '').split(',') if c]


def estado_dos_argumentos(args) -> dict | None:
    if args.estado:
        return ler_estado(args.estado)
    if args.X or args.O:
        return {'X': _lista(args.X), 'O': _lista(args.O)}
    return None


def criar_executor(args) -> Executor:
    """Ponto de ligação ao robô: com --robo, o executor do lite6_challenge (David).

    --registo-tabuleiro FICH   registo do tabuleiro (register_board); sem ele, a pose nominal
                               do challenge.yaml (a do Gazebo)
    --garra sim|real|nenhuma   Gazebo (lab sim-lite), robô real (lab real), ou sem garra
    """
    if args.robo:
        from lite6_challenge.executor import ExecutorRobo
        garra = {'nenhuma': 'none'}.get(args.garra, args.garra)
        return ExecutorRobo(registration=args.registo_tabuleiro, gripper=garra)
    return ExecutorSimulado()


# --------------------------------------------------------------------------- saída

def mostrar_desfecho(d: Desfecho, executor: Executor):
    if d.aceite:
        print(f'OK  {d.jogada}  ({executor.nome if d.plano else "posta à mão"})')
        for i, passo in enumerate(d.plano, 1):
            print(f'   {i}. {passo}')
        fim = d.tabuleiro.mensagem_fim()
        if fim:
            print(f'Fim de jogo: {fim}')
        return
    if d.jogada is None:
        print(f'RECUSADA: {d.motivo}. Robô não se moveu.')
    elif d.incerto:
        print(f'FALHA durante a execução: {d.motivo}.')
        print('   O estado real do tabuleiro é INCERTO: confirma-o e usa "carregar F.json".')
    else:
        print(f'RECUSADA pelo planeamento: {d.motivo}. Robô não se moveu.')


# --------------------------------------------------------------------------- modos

def uma_jogada(tab: Tabuleiro, texto: str, executor: Executor, log: SessionLog) -> int:
    d = processar_jogada(tab, texto, executor, log)
    mostrar_desfecho(d, executor)
    if d.aceite:
        return 0
    return 3 if d.incerto else 1


DICA_FIM = ('Escreve "arrumar" para o robô repor as marcas e começar outro jogo, '
            '"novo" se já as repuseste à mão, ou "sair".')
AVISO_NOVO = ('Jogo novo. Antes de continuar, retira as marcas do tabuleiro e repõe-nas na '
              'reserva (x1..x5, o1..o4): o robô assume que o tabuleiro está vazio.')


MENU_MODO = """Escolhe o modo:
  1 - robô contra pessoa (o robô escolhe as jogadas dele)
  2 - o robô executa as jogadas das duas marcas (tu escreves todas as casas)"""
PARADO = 'O robô não conseguiu jogar: usa "novo", "arrumar" ou "carregar F.json".'
VEZ_DO_ROBO = 'É a vez do robô: carrega só em Enter para ele jogar (ou escreve um comando).'
dormir = time.sleep           # substituído nos testes


def antes_do_robo(tab: Tabuleiro, casa: str, entrada, espera: int | None) -> str | None:
    """Pausa de segurança antes de o robô se mexer (modo 1).

    espera None: pede Enter.  espera N > 0: contagem de N segundos (Ctrl+C
    durante a contagem passa a pedir Enter).  espera 0: não espera.
    Devolve '' para o robô jogar, o texto escrito se a pessoa escreveu outra
    coisa em vez de Enter (tratado como comando; o robô não joga), ou None
    para terminar (fim da entrada).
    """
    aviso = f'Robô ({tab.vez}) vai jogar {casa}.'
    if espera == 0:
        print(f'Robô ({tab.vez}) joga: {casa}')
        return ''
    if espera:
        try:
            print(f'{aviso} Mãos fora do tabuleiro!', end=' ', flush=True)
            for n in range(espera, 0, -1):
                print(f'{n}...', end=' ', flush=True)
                dormir(1)
            print()
            return ''
        except KeyboardInterrupt:
            print('cancelado.')
    try:
        return entrada(f'{aviso} Tira as mãos do tabuleiro e carrega em Enter > ').strip()
    except (EOFError, KeyboardInterrupt):
        print()
        return None


def perguntar_modo(entrada=None) -> int | None:
    entrada = entrada or input
    print(MENU_MODO)
    while True:
        resposta = entrada('modo [1/2] > ').strip().lower()
        if resposta in ('1', '2'):
            return int(resposta)
        if resposta == 'sair':
            return None
        print('Escreve 1 ou 2 (ou "sair").')


def perguntar_marca(entrada=None) -> str | None:
    """Modo 1: a marca da pessoa. X começa."""
    entrada = entrada or input
    while True:
        resposta = entrada('Queres ser X (começas) ou O? [X/O] > ').strip().upper()
        if resposta in MARCAS:
            print(f'Tu és {resposta}, o robô é {outra(resposta)}. '
                  'Põe as tuas marcas à mão e escreve a casa onde as puseste.')
            return resposta
        if resposta == 'SAIR':
            return None
        print('Escreve X ou O (ou "sair").')


def _prompt(tab: Tabuleiro, incerto: bool, pessoa: str | None = None,
            parado: bool = False) -> str:
    if incerto:
        return '[INCERTO] > '
    if parado:
        return '[PARADO] > '
    if tab.terminado():
        return '[FIM] > '
    return f'[{tab.vez}, tu] > ' if pessoa else f'[{tab.vez}] > '


def interativo(tab: Tabuleiro, executor: Executor, log: SessionLog, entrada=None,
               modo: int = 2, pessoa: str | None = None, espera: int | None = None):
    """Ciclo do jogo. ``modo`` 1 = robô contra pessoa (``pessoa`` é a marca dela;
    pergunta-se se for None), 2 = o robô executa as jogadas das duas marcas.
    ``espera``: pausa antes de cada jogada do robô (ver ``antes_do_robo``)."""
    entrada = entrada or input
    if modo == 1 and pessoa is None:
        pessoa = perguntar_marca(entrada)
        if pessoa is None:
            return tab
    if modo != 1:
        pessoa = None
    log.registar('comando', comando='modo', modo=modo, pessoa=pessoa,
                 robo=outra(pessoa) if pessoa else None)
    print(tab.desenhar())
    if tab.terminado():
        print(f'Fim de jogo: {tab.mensagem_fim()}')
        print(DICA_FIM)
    else:
        print('Escreve uma casa (por exemplo b2) ou "ajuda".')
    incerto = parado = False
    while True:
        linha = None
        # ---- modo 1: na vez do robô, ele joga sozinho (depois da pausa de segurança)
        if pessoa and not (incerto or parado) and not tab.terminado() and tab.vez != pessoa:
            casa = melhor_jogada(tab)
            resposta = antes_do_robo(tab, casa, entrada, espera)
            if resposta is None:
                break
            linha = resposta or None
        if pessoa and linha is None and not (incerto or parado) and not tab.terminado() \
                and tab.vez != pessoa:
            d = processar_jogada(tab, casa, executor, log, quem='robô')
            mostrar_desfecho(d, executor)
            if d.aceite:
                tab = d.tabuleiro
                print(tab.desenhar())
                if tab.terminado():
                    print(DICA_FIM)
            elif d.incerto:
                incerto = True
            else:
                parado = True
                print(PARADO)
            continue

        if linha is None:
            try:
                linha = entrada(_prompt(tab, incerto, pessoa, parado)).strip()
            except (EOFError, KeyboardInterrupt):
                print()
                break
        if not linha:
            continue
        cmd, _, arg = linha.partition(' ')
        cmd, arg = cmd.lower(), arg.strip()

        if cmd == 'sair':
            break
        if cmd == 'ajuda':
            print(AJUDA)
        elif cmd == 'arrumar':
            if incerto:
                print('Estado incerto depois de uma falha: usa "carregar F.json" primeiro.')
                continue
            d = processar_arrumacao(tab, executor, log)
            mostrar_arrumacao(d, executor)
            if d.aceite:
                tab, parado = d.tabuleiro, False
                if pessoa:
                    pessoa = perguntar_marca(entrada)
                    if pessoa is None:
                        break
                    log.registar('comando', comando='modo', modo=1, pessoa=pessoa,
                                 robo=outra(pessoa))
                print(tab.desenhar())
            elif d.incerto:
                incerto = True
        elif cmd == 'novo':
            tab, incerto, parado = Tabuleiro(), False, False
            log.registar('estado', origem='novo', estado=tab.para_dict())
            print(AVISO_NOVO)
            if pessoa:
                pessoa = perguntar_marca(entrada)
                if pessoa is None:
                    break
                log.registar('comando', comando='modo', modo=1, pessoa=pessoa,
                             robo=outra(pessoa))
            print(tab.desenhar())
        elif cmd == 'mostrar':
            print(tab.desenhar())
        elif cmd == 'legais':
            legais = tab.legais()
            print('  ' + (' '.join(j.casa for j in legais) if legais
                          else f'(nenhuma: {tab.mensagem_fim()})'))
        elif cmd == 'guardar' and arg:
            guardar_estado(tab, arg)
            log.registar('comando', comando='guardar', ficheiro=arg)
            print(f'guardado em {arg}')
        elif cmd == 'carregar' and arg:
            try:
                tab = Tabuleiro.de_dict(ler_estado(arg))
            except (OSError, ValueError) as e:
                print(f'não foi possível carregar: {e}')
                continue
            incerto = parado = False
            log.registar('estado', origem=arg, estado=tab.para_dict())
            print(tab.desenhar())
        elif incerto:
            print('Estado incerto depois de uma falha: usa "carregar F.json" primeiro.')
        elif parado:
            print(PARADO)
        elif pessoa and not tab.terminado() and tab.vez != pessoa:
            print(VEZ_DO_ROBO)
        else:
            if pessoa:          # modo 1: a pessoa já pôs a marca à mão
                d = processar_jogada(tab, linha, executor, log, quem='pessoa', manual=True)
            else:
                d = processar_jogada(tab, linha, executor, log)
            mostrar_desfecho(d, executor)
            if d.aceite:
                tab = d.tabuleiro
                print(tab.desenhar())
                if tab.terminado():
                    print(DICA_FIM)
            elif d.incerto:
                incerto = True
            elif tab.terminado():
                print(DICA_FIM)
    return tab


# --------------------------------------------------------------------------- main

def construir_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog='play', description='Jogo do galo com o Lite 6 (FR-08).',
                                formatter_class=argparse.RawDescriptionHelpFormatter,
                                epilog=AJUDA)
    p.add_argument('--modo', type=int, choices=(1, 2),
                   help='1 = robô contra pessoa, 2 = o robô executa as duas marcas '
                        '(sem isto, pergunta ao arrancar)')
    p.add_argument('--pessoa', type=str.upper, choices=MARCAS,
                   help='modo 1: a marca da pessoa (sem isto, pergunta)')
    p.add_argument('--espera', type=int, default=None, metavar='N',
                   help='modo 1: contagem de N segundos antes de cada jogada do robô, em vez '
                        'de pedir Enter (0 = não espera, só para simulação)')
    p.add_argument('--estado', help='ficheiro JSON com o estado do tabuleiro')
    p.add_argument('--jogada', help='executa só esta jogada (por exemplo b2) e termina')
    p.add_argument('--X', help='casas com X, ex.: a1,b2')
    p.add_argument('--O', help='casas com O, ex.: c3')
    p.add_argument('--arrumar', action='store_true',
                   help='devolve todas as marcas do estado dado à reserva e termina')
    p.add_argument('--logs', default='logs', help='pasta dos registos (por defeito: logs)')
    p.add_argument('--sem-registo', action='store_true', help='não escreve registo')
    p.add_argument('--robo', action='store_true',
                   help='executa no robô (Gazebo ou real), com o executor do lite6_challenge')
    p.add_argument('--registo-tabuleiro', default=None, metavar='FICH',
                   help='com --robo: registo do tabuleiro (register_board); sem ele, a pose nominal')
    p.add_argument('--garra', default='sim', choices=('sim', 'real', 'nenhuma'),
                   help='com --robo: garra do Gazebo (sim), do robô real (real) ou nenhuma')
    return p


def main(argv=None) -> int:
    args = construir_parser().parse_args(argv)
    try:
        dados = estado_dos_argumentos(args)
        tab = Tabuleiro.de_dict(dados) if dados else Tabuleiro()
    except (OSError, ValueError) as e:
        print(f'Estado inválido: {e}', file=sys.stderr)
        return 2
    texto = args.jogada or (dados or {}).get('jogada')
    executor = criar_executor(args)

    with SessionLog(None if args.sem_registo else args.logs) as log:
        modo = 'arrumar' if args.arrumar else 'uma_jogada' if texto else 'interativo'
        log.registar('inicio', executor=executor.nome, modo=modo, estado=tab.para_dict())
        if log.caminho:
            print(f'registo: {log.caminho}')
        if args.arrumar:
            d = processar_arrumacao(tab, executor, log)
            mostrar_arrumacao(d, executor)
            return 0 if d.aceite or d.plano is None else (3 if d.incerto else 1)
        if texto:
            return uma_jogada(tab, texto, executor, log)
        modo = args.modo or perguntar_modo()
        if modo is None:
            return 0
        interativo(tab, executor, log, modo=modo, pessoa=args.pessoa, espera=args.espera)
        return 0


if __name__ == '__main__':
    sys.exit(main())
