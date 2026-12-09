"""Interface de jogo por linha de comandos (FR-08).

Modo interativo (jogo e sessão de validação):
    ros2 run lite6_checkers play                        # posição inicial
    ros2 run lite6_checkers play --estado posicao.json   # posição dada pelo docente

Modo de um só lance (testes, scripts):
    ros2 run lite6_checkers play --estado caso.json --lance c3xe5
    ros2 run lite6_checkers play --vez brancas --brancas c3,e3 --pretas d4 --lance c3xe5
  Código de saída: 0 aceite e executado, 1 recusado, 2 entrada inválida,
  3 falha na execução.

Sem ROS também funciona:  python -m lite6_checkers.play ...

Formato do estado (JSON):
    {"vez": "brancas", "brancas": ["a1", "c3"], "pretas": ["d4"], "damas": ["c3"]}
  Pode ter ainda "lance": "c3xe5" (modo de um só lance) e, nos casos de teste,
  "esperado": "aceite" | "recusado".
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict, dataclass
from pathlib import Path

from lite6_checkers.plan import Executor, ExecutorSimulado, Passo, Resultado, planear
from lite6_checkers.rules import (BRANCAS, CORES, LanceRecusado, Lance, Tabuleiro)
from lite6_checkers.session_log import SessionLog

AJUDA = """\
Lances:   c3-d4 (simples)   c3xe5 (captura)   c3xe5xg7 (cadeia: cada aterragem)
Comandos:
  legais            lista os lances legais de quem tem a vez
  mostrar           desenha o tabuleiro
  guardar F.json    guarda o estado atual
  carregar F.json   substitui o estado (por exemplo depois de uma falha)
  ajuda             esta mensagem
  sair              termina a sessão"""


# --------------------------------------------------------------------------- núcleo

@dataclass
class Desfecho:
    """O que aconteceu a um pedido de lance."""
    aceite: bool                    # legal E executado com sucesso
    motivo: str = ''                # porque não foi aceite
    lance: Lance | None = None
    plano: list[Passo] | None = None
    resultado: Resultado | None = None
    tabuleiro: Tabuleiro | None = None   # estado depois; None se ficou incerto
    incerto: bool = False


def processar_lance(tab: Tabuleiro, texto: str, executor: Executor,
                    log: SessionLog) -> Desfecho:
    """Valida -> planeia -> executa -> atualiza. Um lance ilegal NUNCA chega
    ao executor, por isso o robô não se mexe (FR-08)."""
    registo = {'texto': texto, 'vez': tab.vez, 'estado_antes': tab.para_dict()}
    try:
        lance = tab.validar(texto)
    except LanceRecusado as e:
        log.registar('lance', **registo, aceite=False, motivo=e.motivo)
        return Desfecho(False, e.motivo, tabuleiro=tab)

    plano = planear(tab, lance)
    resultado = executor.executar(plano)

    if resultado.ok:
        novo, incerto, motivo = tab.aplicar(lance), False, ''
    elif not resultado.moveu:          # recusado antes de mexer (FR-07): nada mudou
        novo, incerto, motivo = tab, False, resultado.motivo
    else:                              # falhou a meio (FR-09): não sabemos o estado real
        novo, incerto = None, True
        motivo = f'{resultado.motivo} (no passo {resultado.passo})'

    log.registar('lance', **registo, aceite=resultado.ok, motivo=motivo,
                 lance=str(lance), capturadas=list(lance.capturadas), coroa=lance.coroa,
                 plano=[p.para_dict() for p in plano], resultado=asdict(resultado),
                 estado_depois=novo.para_dict() if novo else None, incerto=incerto)
    return Desfecho(resultado.ok, motivo, lance, plano, resultado, novo, incerto)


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
    if args.brancas or args.pretas:
        return {'vez': args.vez, 'brancas': _lista(args.brancas),
                'pretas': _lista(args.pretas), 'damas': _lista(args.damas)}
    return None


def criar_executor(args) -> Executor:
    """Ponto de ligação ao robô. Quando o executor do David existir:
        if args.robo:
            from lite6_<pacote_do_david> import ExecutorRobo
            return ExecutorRobo(...)
    """
    if args.robo:
        raise SystemExit('o executor do robô ainda não existe: corre sem --robo')
    return ExecutorSimulado()


# --------------------------------------------------------------------------- saída

def mostrar_desfecho(d: Desfecho, executor: Executor):
    if d.aceite:
        print(f'OK  {d.lance}  ({executor.nome})')
        for i, passo in enumerate(d.plano, 1):
            print(f'   {i}. {passo}')
        return
    if d.lance is None:
        print(f'RECUSADO: {d.motivo}. Robô não se moveu.')
    elif d.incerto:
        print(f'FALHA durante a execução: {d.motivo}.')
        print('   O estado real do tabuleiro é INCERTO: confirma-o e usa "carregar F.json".')
    else:
        print(f'RECUSADO pelo planeamento: {d.motivo}. Robô não se moveu.')


# --------------------------------------------------------------------------- modos

def um_lance(tab: Tabuleiro, texto: str, executor: Executor, log: SessionLog) -> int:
    d = processar_lance(tab, texto, executor, log)
    mostrar_desfecho(d, executor)
    if d.aceite:
        return 0
    return 3 if d.incerto else 1


def interativo(tab: Tabuleiro, executor: Executor, log: SessionLog, entrada=input):
    print(tab.desenhar())
    print('Escreve um lance ou "ajuda".')
    incerto = False
    while True:
        vencedor = None if incerto else tab.fim_de_jogo()
        if vencedor:
            print(f'Fim de jogo: as {tab.vez} não têm lances. Ganham as {vencedor}.')
        try:
            linha = entrada(f'[{"INCERTO" if incerto else tab.vez}] > ').strip()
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
        elif cmd == 'mostrar':
            print(tab.desenhar())
        elif cmd == 'legais':
            legais = tab.lances_legais()
            for l in legais:
                extra = f'   ({len(l.capturadas)} peças)' if l.captura else ''
                print(f'  {l}{extra}{"   coroa" if l.coroa else ""}')
            if not legais:
                print('  (nenhum)')
        elif cmd == 'guardar' and arg:
            guardar_estado(tab, arg)
            log.registar('comando', comando='guardar', ficheiro=arg)
            print(f'guardado em {arg}')
        elif cmd == 'carregar' and arg:
            try:
                tab = Tabuleiro.de_dict(ler_estado(arg), tab.dama_voadora)
            except (OSError, ValueError) as e:
                print(f'não foi possível carregar: {e}')
                continue
            incerto = False
            log.registar('estado', origem=arg, estado=tab.para_dict())
            print(tab.desenhar())
        elif incerto:
            print('Estado incerto depois de uma falha: usa "carregar F.json" primeiro.')
        else:
            d = processar_lance(tab, linha, executor, log)
            mostrar_desfecho(d, executor)
            if d.aceite:
                tab = d.tabuleiro
                print(tab.desenhar())
            elif d.incerto:
                incerto = True
    return tab


# --------------------------------------------------------------------------- main

def construir_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog='play', description='Damas com o Lite 6 (FR-08).',
                                formatter_class=argparse.RawDescriptionHelpFormatter,
                                epilog=AJUDA)
    p.add_argument('--estado', help='ficheiro JSON com o estado do tabuleiro')
    p.add_argument('--lance', help='executa só este lance e termina')
    p.add_argument('--vez', choices=CORES, default=BRANCAS)
    p.add_argument('--brancas', help='casas das brancas, ex.: a1,c3,e3')
    p.add_argument('--pretas', help='casas das pretas, ex.: d4,f6')
    p.add_argument('--damas', help='quais dessas casas têm damas')
    p.add_argument('--dama', choices=('voadora', 'uma_casa'), default='voadora',
                   help='tipo de dama (por defeito: voadora)')
    p.add_argument('--logs', default='logs', help='pasta dos registos (por defeito: logs)')
    p.add_argument('--sem-registo', action='store_true', help='não escreve registo')
    p.add_argument('--robo', action='store_true', help='executa no robô (ainda não ligado)')
    return p


def main(argv=None) -> int:
    args = construir_parser().parse_args(argv)
    try:
        dados = estado_dos_argumentos(args)
        voadora = args.dama == 'voadora'
        tab = Tabuleiro.de_dict(dados, voadora) if dados else Tabuleiro.inicial(voadora)
    except (OSError, ValueError) as e:
        print(f'Estado inválido: {e}', file=sys.stderr)
        return 2
    texto = args.lance or (dados or {}).get('lance')
    executor = criar_executor(args)

    with SessionLog(None if args.sem_registo else args.logs) as log:
        log.registar('inicio', executor=executor.nome, dama=args.dama,
                     modo='um_lance' if texto else 'interativo', estado=tab.para_dict())
        if log.caminho:
            print(f'registo: {log.caminho}')
        if texto:
            return um_lance(tab, texto, executor, log)
        interativo(tab, executor, log)
        return 0


if __name__ == '__main__':
    sys.exit(main())
