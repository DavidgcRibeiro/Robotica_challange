"""Casos de validação da interface do modo 2 (do enunciado antigo; o teste atual é o run_t07).

Corre cada caso de ``casos/*.json`` PELA INTERFACE (a mesma função que
``play --estado caso.json``) e compara com o campo "esperado".

    ros2 run lite6_galo run_casos                  # casos instalados com o pacote
    ros2 run lite6_galo run_casos --casos pasta/   # outra pasta
    python -m lite6_galo.run_casos                # sem ROS, a partir de src/lite6_galo

Escreve o registo em logs/ (evidência para o relatório) e termina com código 0
só se todos os casos derem o esperado.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from lite6_galo.plan import ExecutorSimulado
from lite6_galo.play import ler_estado, processar_jogada
from lite6_galo.rules import Tabuleiro
from lite6_galo.session_log import SessionLog


def pasta_dos_casos() -> Path:
    fonte = Path(__file__).resolve().parents[1] / 'casos'
    if fonte.is_dir():
        return fonte
    try:                                              # pacote instalado com colcon
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('lite6_galo')) / 'casos'
    except Exception:                                 # noqa: BLE001
        return fonte


def correr(pasta: Path, log: SessionLog, executor=None) -> list[dict]:
    executor = executor or ExecutorSimulado()
    linhas = []
    for ficheiro in sorted(pasta.glob('*.json')):
        caso = ler_estado(ficheiro)
        d = processar_jogada(Tabuleiro.de_dict(caso), caso['jogada'], executor, log)
        obtido = 'aceite' if d.aceite else 'recusado'
        linhas.append({'caso': ficheiro.stem, 'jogada': caso['jogada'],
                       'esperado': caso['esperado'], 'obtido': obtido,
                       'passou': obtido == caso['esperado'],
                       'detalhe': str(d.plano[0]) if d.aceite else d.motivo})
    return linhas


def main(argv=None) -> int:
    p = argparse.ArgumentParser(prog='run_casos', description=__doc__.splitlines()[0])
    p.add_argument('--casos', type=Path, default=None)
    p.add_argument('--logs', default='logs')
    args = p.parse_args(argv)
    pasta = args.casos or pasta_dos_casos()

    with SessionLog(args.logs) as log:
        log.registar('inicio', teste='casos da interface', casos=str(pasta))
        linhas = correr(pasta, log)
        log.registar('resumo', resultados=linhas)

    for l in linhas:
        marca = 'PASSOU' if l['passou'] else 'FALHOU'
        print(f"{marca}  {l['caso']:<30} {l['jogada']:<5} esperado={l['esperado']:<9} "
              f"obtido={l['obtido']:<9} {l['detalhe']}")
    legais = [l for l in linhas if l['esperado'] == 'aceite']
    ilegais = [l for l in linhas if l['esperado'] == 'recusado']
    print(f"\nLegais aceites:    {sum(l['passou'] for l in legais)}/{len(legais)}")
    print(f"Ilegais recusados: {sum(l['passou'] for l in ilegais)}/{len(ilegais)}")
    print(f'Registo: {log.caminho}')
    return 0 if linhas and all(l['passou'] for l in linhas) else 1


if __name__ == '__main__':
    sys.exit(main())
