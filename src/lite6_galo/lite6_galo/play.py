"""Interface do jogo do galo por linha de comandos (FR-06).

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
from lite6_galo.reserva import Reserva, ReservaVazia, ler_lugares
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
  reserva           mostra que lugares das reservas têm marca
  vazio x2,o1       declara lugares deixados vazios à mão (o robô não pega lá)
  repor x2          declara que um lugar voltou a ter marca
  pegar x3 b2       jogada do robô tirando a marca do lugar x3 (recusada se estiver vazio)
  recuperar         depois de uma paragem ou falha a meio de uma jogada: diz onde ficou a marca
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
    tempos: dict | None = None            # execucao_s, ciclo_s (T-06)


def processar_jogada(tab: Tabuleiro, texto: str, executor: Executor,
                     log: SessionLog, quem: str = 'operador', manual: bool = False,
                     reserva: Reserva | None = None, pessoa: str | None = None,
                     origem: str | None = None, t_inicio: float | None = None) -> Desfecho:
    """Valida -> planeia -> executa -> atualiza. Uma jogada ilegal NUNCA chega
    ao executor, por isso o robô não se mexe (FR-06).

    quem:     'operador' (modo 2), 'pessoa' ou 'robô' (modo 1); para o registo
    manual:   a marca já foi posta À MÃO pela pessoa (modo 1): valida-se e
              atualiza-se o tabuleiro, sem plano e sem chamar o executor
    reserva:  registo dos lugares ocupados (FR-05); é atualizado se a jogada
              for feita. Sem ele assume-se a reserva cheia, usada por ordem.
    pessoa:   modo 1, a marca da pessoa: uma jogada dela fora de vez é recusada
    origem:   lugar da reserva pedido explicitamente (comando ``pegar``)
    t_inicio: time.monotonic() de quando entrou a jogada da pessoa: regista o
              tempo de ciclo até o robô chegar a home (T-06, PR-06)
    """
    t0 = time.monotonic()
    registo = {'texto': texto, 'quem': quem, 'vez': tab.vez, 'estado_antes': tab.para_dict()}
    if reserva is not None:
        registo['reserva_antes'] = reserva.para_dict()

    def recusar(motivo: str) -> Desfecho:
        log.registar('jogada', **registo, aceite=False, motivo=motivo, movimento=False)
        return Desfecho(False, motivo, tabuleiro=tab)

    if quem == 'pessoa' and pessoa and not tab.terminado() and tab.vez != pessoa:
        return recusar(f'fora de vez: é a vez do robô ({tab.vez})')
    try:
        jogada = tab.validar(texto)
    except JogadaRecusada as e:
        return recusar(e.motivo)

    if manual:
        novo = tab.aplicar(jogada)
        if reserva is not None:          # a pessoa tira a próxima marca da sua fila
            livres = reserva.livres(jogada.marca)
            if livres:
                reserva.retirar(livres[0])
        log.registar('jogada', **registo, aceite=True, motivo='', jogada=str(jogada),
                     manual=True, plano=[], resultado=None, estado_depois=novo.para_dict(),
                     reserva_depois=reserva.para_dict() if reserva else None,
                     incerto=False, fim=novo.resultado())
        return Desfecho(True, '', jogada, [], None, novo)

    try:
        plano = planear(tab, jogada, reserva, origem)
    except ReservaVazia as e:            # FR-05 (c): nada se mexe
        return recusar(e.motivo)
    resultado = executor.executar(plano)
    t1 = time.monotonic()

    if resultado.ok:
        novo, incerto, motivo = tab.aplicar(jogada), False, ''
        if reserva is not None:
            for p in plano:
                reserva.retirar(p.origem)
    elif not resultado.moveu:          # recusada antes de mexer (FR-05 b): nada mudou
        novo, incerto, motivo = tab, False, resultado.motivo
    else:                              # falhou a meio (FR-07): estado real desconhecido
        novo, incerto = None, True
        motivo = f'{resultado.motivo} (no passo {resultado.passo})'

    tempos = {'execucao_s': round(t1 - t0, 3)}
    if t_inicio is not None:
        tempos['ciclo_s'] = round(t1 - t_inicio, 3)
    log.registar('jogada', **registo, aceite=resultado.ok, motivo=motivo,
                 jogada=str(jogada), plano=[p.para_dict() for p in plano],
                 resultado=asdict(resultado), movimento=resultado.moveu, **tempos,
                 estado_depois=novo.para_dict() if novo else None,
                 reserva_depois=reserva.para_dict() if reserva else None, incerto=incerto,
                 fim=novo.resultado() if novo else None)
    d = Desfecho(resultado.ok, motivo, jogada, plano, resultado, novo, incerto)
    d.tempos = tempos
    return d


def processar_arrumacao(tab: Tabuleiro, executor: Executor, log: SessionLog,
                        reserva: Reserva | None = None) -> Desfecho:
    """Devolve todas as marcas à reserva. Se correr bem, o tabuleiro fica vazio
    (jogo novo). Pode ser pedida a qualquer momento, também a meio de um jogo."""
    registo = {'estado_antes': tab.para_dict()}
    if not tab.casas:
        log.registar('arrumar', **registo, aceite=False, motivo='o tabuleiro já está vazio')
        return Desfecho(False, 'o tabuleiro já está vazio', tabuleiro=tab)

    try:
        plano = planear_arrumacao(tab, reserva)
    except ReservaVazia as e:
        log.registar('arrumar', **registo, aceite=False, motivo=e.motivo, movimento=False)
        return Desfecho(False, e.motivo, None, [], None, tab)
    resultado = executor.executar(plano)

    if resultado.ok:
        novo, incerto, motivo = Tabuleiro(), False, ''
        if reserva is not None:
            for p in plano:
                reserva.repor(p.destino)
    elif not resultado.moveu:
        novo, incerto, motivo = tab, False, resultado.motivo
    else:   # algumas marcas podem já ter voltado à reserva: não se sabe o estado real
        novo, incerto = None, True
        motivo = f'{resultado.motivo} (no passo {resultado.passo})'

    log.registar('arrumar', **registo, aceite=resultado.ok, motivo=motivo,
                 plano=[p.para_dict() for p in plano], resultado=asdict(resultado),
                 estado_depois=novo.para_dict() if novo else None, incerto=incerto,
                 reserva_depois=reserva.para_dict() if reserva else None)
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


# --------------------------------------------------------------------------- recuperar

RECUPERAR = {
    'reserva': 'a marca está no lugar da reserva de onde ia sair (o robô não chegou a levá-la)',
    'destino': 'a marca ficou pousada na casa de destino (a jogada chegou a ser feita)',
    'fora':    'a marca estava na garra ou caiu: tirei-a à mão e pus de lado (fora do jogo)',
}
AVISO_GARRA = ('Antes de continuar, a garra tem de estar VAZIA: se a marca ainda lá estiver, '
               'tira-a à mão com o robô parado. Se não, o robô deixa-a cair em home quando '
               'abrir a garra no início do próximo movimento.')


def pode_recuperar(plano: list[Passo] | None) -> bool:
    """Só uma jogada (um 'colocar') tem recuperação guiada; o resto corrige-se à mão."""
    return bool(plano) and len(plano) == 1 and plano[0].tipo == 'colocar'


def recuperar(tab: Tabuleiro, plano: list[Passo], reserva: Reserva, escolha: str,
              log: SessionLog | None = None) -> Tabuleiro:
    """Depois de uma paragem ou falha A MEIO de uma jogada do robô (estado incerto), o
    operador diz onde ficou a marca e o tabuleiro e a reserva ficam outra vez certos.

    tab é o tabuleiro de ANTES da jogada interrompida (não foi atualizado). ``reserva`` é
    alterada no próprio objeto. Devolve o tabuleiro certo."""
    if not pode_recuperar(plano):
        raise ValueError('só uma jogada interrompida tem recuperação guiada: corrige à mão')
    if escolha not in RECUPERAR:
        raise ValueError(f"escolha inválida '{escolha}' ({', '.join(RECUPERAR)})")
    passo = plano[0]
    novo = tab
    if escolha == 'reserva':
        reserva.repor(passo.origem)
    elif escolha == 'destino':
        novo = tab.aplicar(Jogada(passo.marca, passo.destino))
        reserva.retirar(passo.origem)
    else:
        reserva.retirar(passo.origem)
    if log is not None:
        log.registar('recuperar', escolha=escolha, descricao=RECUPERAR[escolha],
                     passo=passo.para_dict(), estado=novo.para_dict(),
                     reserva=reserva.para_dict())
    return novo


def perguntar_recuperacao(plano: list[Passo], entrada) -> str | None:
    passo = plano[0]
    print(f'Jogada interrompida: {passo}.')
    print(AVISO_GARRA)
    opcoes = list(RECUPERAR)
    for i, k in enumerate(opcoes, 1):
        print(f'  {i} - {RECUPERAR[k]}')
    while True:
        r = entrada('Onde ficou a marca? [1/2/3, ou "cancelar"] > ').strip().lower()
        if r in ('1', '2', '3'):
            return opcoes[int(r) - 1]
        if r in ('cancelar', 'sair', ''):
            return None
        print('Escreve 1, 2 ou 3.')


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

def anuncio_fim(tab: Tabuleiro, pessoa: str | None = None) -> str | None:
    """Anúncio do fim do jogo (FR-06). No modo 1, do ponto de vista do robô."""
    if not tab.terminado():
        return None
    if pessoa is None:
        return tab.mensagem_fim()
    v = tab.vencedor()
    if v is None:
        return 'Empate!'
    return 'O robô ganhou!' if v != pessoa else 'Ganhaste! O robô perdeu.'


def mostrar_desfecho(d: Desfecho, executor: Executor, pessoa: str | None = None):
    if d.aceite:
        print(f'OK  {d.jogada}  ({executor.nome if d.plano else "posta à mão"})')
        for i, passo in enumerate(d.plano, 1):
            print(f'   {i}. {passo}')
        if d.tempos and 'ciclo_s' in d.tempos:
            print(f'   tempo de ciclo: {d.tempos["ciclo_s"]:.1f} s desde a tua jogada '
                  f'(robô: {d.tempos["execucao_s"]:.1f} s)')
        fim = anuncio_fim(d.tabuleiro, pessoa)
        if fim:
            print(f'Fim de jogo: {fim}')
        return
    if d.jogada is None:
        print(f'RECUSADA: {d.motivo}. Robô não se moveu.')
    elif d.incerto:
        print(f'FALHA durante a execução: {d.motivo}.')
        print('   O estado real do tabuleiro é INCERTO.')
    else:
        print(f'RECUSADA pelo planeamento: {d.motivo}. Robô não se moveu.')


# --------------------------------------------------------------------------- modos

def uma_jogada(tab: Tabuleiro, texto: str, executor: Executor, log: SessionLog,
               reserva: Reserva | None = None) -> int:
    d = processar_jogada(tab, texto, executor, log, reserva=reserva)
    mostrar_desfecho(d, executor)
    if d.aceite:
        return 0
    return 3 if d.incerto else 1


DICA_FIM = ('Escreve "arrumar" para o robô repor as marcas e começar outro jogo, '
            '"novo" se já as repuseste à mão, ou "sair".')
AVISO_NOVO = ('Jogo novo. Antes de continuar, retira as marcas do tabuleiro e repõe-nas na '
              'reserva (x1..x5, o1..o4): o robô assume que o tabuleiro está vazio e a '
              'reserva cheia (usa "vazio x2,..." para lugares que fiquem vazios).')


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
    """Modo 1: pergunta com que marca joga o robô (§1.2) e devolve a marca da PESSOA."""
    entrada = entrada or input
    while True:
        resposta = entrada('Com que marca joga o robô? X começa. [X/O] > ').strip().upper()
        if resposta in MARCAS:
            pessoa = outra(resposta)
            print(f'O robô joga com {resposta}, tu com {pessoa}. '
                  'Põe as tuas marcas à mão (a próxima da tua fila) e escreve a casa.')
            return pessoa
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
    if pessoa:
        return f'[{tab.vez}, tu] > ' if tab.vez == pessoa else f'[{tab.vez}, robô] > '
    return f'[{tab.vez}] > '


def interativo(tab: Tabuleiro, executor: Executor, log: SessionLog, entrada=None,
               modo: int = 2, pessoa: str | None = None, espera: int | None = None,
               reserva: Reserva | None = None):
    """Ciclo do jogo. ``modo`` 1 = robô contra pessoa (``pessoa`` é a marca dela;
    pergunta-se se for None), 2 = o robô executa as jogadas das duas marcas.
    ``espera``: pausa antes de cada jogada do robô (ver ``antes_do_robo``).
    ``reserva``: lugares ocupados das reservas (FR-05); por defeito, coerente com o tabuleiro."""
    entrada = entrada or input
    reserva = reserva or Reserva.para(tab)
    if modo == 1 and pessoa is None:
        pessoa = perguntar_marca(entrada)
        if pessoa is None:
            return tab
    if modo != 1:
        pessoa = None

    def registar_modo():
        log.registar('comando', comando='modo', modo=modo, pessoa=pessoa,
                     robo=outra(pessoa) if pessoa else None, reserva=reserva.para_dict())

    def nova_marca() -> bool:
        nonlocal pessoa
        pessoa = perguntar_marca(entrada)
        if pessoa is None:
            return False
        registar_modo()
        return True

    def depois(d: Desfecho):
        """Atualiza o estado depois de uma jogada; devolve o tabuleiro novo."""
        nonlocal incerto, interrompida
        mostrar_desfecho(d, executor, pessoa)
        if d.incerto:
            interrompida = d.plano if pode_recuperar(d.plano) else None
            print('   Usa "recuperar" para dizer onde ficou a marca'
                  if interrompida else '   Usa "carregar F.json" para dar o estado certo.')
        if d.aceite:
            print(d.tabuleiro.desenhar())
            if d.tabuleiro.terminado():
                print(DICA_FIM)
            return d.tabuleiro
        if d.incerto:
            incerto = True
        elif tab.terminado():
            print(DICA_FIM)
        return tab

    registar_modo()
    print(tab.desenhar())
    if reserva.vazios('X') or reserva.vazios('O'):
        print(reserva.descricao())
    if tab.terminado():
        print(f'Fim de jogo: {anuncio_fim(tab, pessoa)}')
        print(DICA_FIM)
    else:
        print('Escreve uma casa (por exemplo b2) ou "ajuda".')
    incerto = parado = False
    interrompida = None                  # plano da jogada que ficou a meio (para "recuperar")
    t_pessoa = None                      # quando entrou a última jogada da pessoa (T-06)
    while True:
        linha = None
        vez_do_robo = (pessoa and not (incerto or parado) and not tab.terminado()
                       and tab.vez != pessoa)
        # ---- modo 1: na vez do robô, ele joga sozinho (depois da pausa de segurança)
        if vez_do_robo:
            casa = melhor_jogada(tab)
            if not reserva.livres(tab.vez):        # nada para pegar: recusa já, sem pausa
                resposta = ''
            else:
                resposta = antes_do_robo(tab, casa, entrada, espera)
            if resposta is None:
                break
            if resposta == '':
                d = processar_jogada(tab, casa, executor, log, quem='robô', reserva=reserva,
                                     t_inicio=t_pessoa)
                tab = depois(d)
                if not d.aceite and not d.incerto:
                    parado = True
                    print(PARADO)
                continue
            linha = resposta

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
        elif cmd == 'reserva':
            print(reserva.descricao())
        elif cmd in ('vazio', 'repor'):
            try:
                nomes = ler_lugares(arg)
            except ValueError as e:
                print(e)
                continue
            if not nomes:
                print(f'uso: {cmd} x2,o1')
                continue
            for n in nomes:
                (reserva.retirar if cmd == 'vazio' else reserva.repor)(n)
            log.registar('reserva', comando=cmd, lugares=nomes, reserva=reserva.para_dict())
            print(reserva.descricao())
        elif cmd == 'arrumar':
            if incerto:
                print('Estado incerto depois de uma falha: usa "carregar F.json" primeiro.')
                continue
            d = processar_arrumacao(tab, executor, log, reserva)
            mostrar_arrumacao(d, executor)
            if d.aceite:
                tab, parado = d.tabuleiro, False
                if pessoa and not nova_marca():
                    break
                print(tab.desenhar())
            elif d.incerto:
                incerto = True
        elif cmd == 'novo':
            tab, incerto, parado = Tabuleiro(), False, False
            reserva = Reserva.para(tab)
            log.registar('estado', origem='novo', estado=tab.para_dict(),
                         reserva=reserva.para_dict())
            print(AVISO_NOVO)
            if pessoa and not nova_marca():
                break
            print(tab.desenhar())
        elif cmd == 'mostrar':
            print(tab.desenhar())
            print(reserva.descricao())
        elif cmd == 'legais':
            legais = tab.legais()
            print('  ' + (' '.join(j.casa for j in legais) if legais
                          else f'(nenhuma: {anuncio_fim(tab, pessoa)})'))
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
            interrompida = None
            reserva = Reserva.para(tab)
            log.registar('estado', origem=arg, estado=tab.para_dict(),
                         reserva=reserva.para_dict())
            print(tab.desenhar())
            print(reserva.descricao())
        elif cmd == 'recuperar':
            if not incerto or not interrompida:
                print('Não há nenhuma jogada interrompida para recuperar.')
                continue
            escolha = perguntar_recuperacao(interrompida, entrada)
            if escolha is None:
                continue
            tab = recuperar(tab, interrompida, reserva, escolha, log)
            incerto, interrompida, parado = False, None, False
            print(tab.desenhar())
            print(reserva.descricao())
        elif incerto:
            print('Estado incerto depois de uma falha: usa "recuperar" ou "carregar F.json" primeiro.')
        elif parado:
            print(PARADO)
        elif cmd == 'pegar':
            # pedido explícito de preensão: "pegar x3 b2" = jogada do robô tirando de x3
            partes = arg.split()
            if len(partes) != 2:
                print('uso: pegar LUGAR CASA   (por exemplo: pegar x3 b2)')
                continue
            if pessoa and tab.vez == pessoa and not tab.terminado():
                print(f'Agora é a tua vez ({pessoa}): o pedido de preensão é para a vez do robô.')
                continue
            d = processar_jogada(tab, partes[1], executor, log,
                                 quem='robô' if pessoa else 'operador', reserva=reserva,
                                 origem=partes[0], t_inicio=t_pessoa)
            tab = depois(d)
        elif pessoa:
            # modo 1: a pessoa já pôs a marca à mão (fora de vez é recusado e registado)
            d = processar_jogada(tab, linha, executor, log, quem='pessoa', manual=True,
                                 reserva=reserva, pessoa=pessoa)
            if d.aceite:
                t_pessoa = time.monotonic()
            tab = depois(d)
            if not d.aceite and not tab.terminado() and tab.vez != pessoa:
                print(VEZ_DO_ROBO)
        else:
            d = processar_jogada(tab, linha, executor, log, reserva=reserva)
            tab = depois(d)
    return tab


# --------------------------------------------------------------------------- main

def construir_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog='play', description='Jogo do galo com o Lite 6 (FR-06).',
                                formatter_class=argparse.RawDescriptionHelpFormatter,
                                epilog=AJUDA)
    p.add_argument('--modo', type=int, choices=(1, 2),
                   help='1 = robô contra pessoa, 2 = o robô executa as duas marcas '
                        '(sem isto, pergunta ao arrancar)')
    p.add_argument('--marca-robo', type=str.upper, choices=MARCAS,
                   help='modo 1: com que marca joga o robô (sem isto, pergunta)')
    p.add_argument('--pessoa', type=str.upper, choices=MARCAS,
                   help='modo 1: a marca da pessoa (alternativa a --marca-robo)')
    p.add_argument('--vazios', default=None, metavar='LUGARES',
                   help='lugares das reservas deixados vazios à mão antes de começar, '
                        'ex.: x2,x4 (FR-05)')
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
        reserva = Reserva.para(tab, args.vazios or (dados or {}).get('vazios'))
    except (OSError, ValueError) as e:
        print(f'Estado inválido: {e}', file=sys.stderr)
        return 2
    texto = args.jogada or (dados or {}).get('jogada')
    executor = criar_executor(args)

    with SessionLog(None if args.sem_registo else args.logs) as log:
        modo = 'arrumar' if args.arrumar else 'uma_jogada' if texto else 'interativo'
        log.registar('inicio', executor=executor.nome, modo=modo, estado=tab.para_dict(),
                     reserva=reserva.para_dict())
        if log.caminho:
            print(f'registo: {log.caminho}')
        if args.arrumar:
            d = processar_arrumacao(tab, executor, log, reserva)
            mostrar_arrumacao(d, executor)
            return 0 if d.aceite or d.plano is None else (3 if d.incerto else 1)
        if texto:
            return uma_jogada(tab, texto, executor, log, reserva)
        modo = args.modo or perguntar_modo()
        if modo is None:
            return 0
        pessoa = args.pessoa or (outra(args.marca_robo) if args.marca_robo else None)
        interativo(tab, executor, log, modo=modo, pessoa=pessoa, espera=args.espera,
                   reserva=reserva)
        return 0


if __name__ == '__main__':
    sys.exit(main())
