"""T-12 — Interface e validação de regras.

Corre cada caso de ``casos_t12/*.json`` PELA INTERFACE (o mesmo caminho que
``play --estado caso.json``) e compara com o campo "esperado" do caso.

    ros2 run lite6_checkers run_t12                 # casos instalados com o pacote
    ros2 run lite6_checkers run_t12 --casos pasta/  # outra pasta
    python -m lite6_checkers.run_t12               # sem ROS, a partir de src/lite6_checkers

Escreve o registo da campanha em logs/ (evidência para o relatório) e termina
com código 0 só se todos os casos derem o esperado.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from lite6_checkers.plan import ExecutorSimulado
from lite6_checkers.play import ler_estado, processar_lance
from lite6_checkers.rules import Tabuleiro
from lite6_checkers.session_log import SessionLog


def pasta_dos_casos() -> Path:
    fonte = Path(__file__).resolve().parents[1] / 'casos_t12'
    if fonte.is_dir():
        return fonte
    try:                                              # pacote instalado com colcon
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('lite6_checkers')) / 'casos_t12'
    except Exception:                                 # noqa: BLE001
        return fonte


def correr(pasta: Path, log: SessionLog, executor=None) -> list[dict]:
    executor = executor or ExecutorSimulado()
    linhas = []
    for ficheiro in sorted(pasta.glob('*.json')):
        caso = ler_estado(ficheiro)
        tab = Tabuleiro.de_dict(caso, caso.get('dama', 'voadora') == 'voadora')
        d = processar_lance(tab, caso['lance'], executor, log)
        obtido = 'aceite' if d.aceite else 'recusado'
        linhas.append({'caso': ficheiro.stem, 'lance': caso['lance'],
                       'esperado': caso['esperado'], 'obtido': obtido,
                       'passou': obtido == caso['esperado'],
                       'detalhe': str(d.lance) if d.aceite else d.motivo})
    return linhas


def main(argv=None) -> int:
    p = argparse.ArgumentParser(prog='run_t12', description=__doc__.splitlines()[0])
    p.add_argument('--casos', type=Path, default=None)
    p.add_argument('--logs', default='logs')
    args = p.parse_args(argv)
    pasta = args.casos or pasta_dos_casos()

    with SessionLog(args.logs) as log:
        log.registar('inicio', teste='T-12', casos=str(pasta))
        linhas = correr(pasta, log)
        log.registar('resumo', teste='T-12', resultados=linhas)

    for l in linhas:
        marca = 'PASSOU' if l['passou'] else 'FALHOU'
        print(f"{marca}  {l['caso']:<32} {l['lance']:<10} esperado={l['esperado']:<9} "
              f"obtido={l['obtido']:<9} {l['detalhe']}")
    legais = [l for l in linhas if l['esperado'] == 'aceite']
    ilegais = [l for l in linhas if l['esperado'] == 'recusado']
    print(f"\nLegais aceites:    {sum(l['passou'] for l in legais)}/{len(legais)}")
    print(f"Ilegais recusados: {sum(l['passou'] for l in ilegais)}/{len(ilegais)}")
    print(f'Registo: {log.caminho}')
    return 0 if linhas and all(l['passou'] for l in linhas) else 1


if __name__ == '__main__':
    sys.exit(main())
