"""Registo dos lugares das reservas (FR-05 (a) e (c), T-07 (c)).

O robô não vê a reserva: é o programa que sabe que lugares ainda têm marca.

  * No início, cada cor tem a sua fila cheia (x1..x5, o1..o4), menos:
      - os lugares de onde já saíram as marcas que estão no tabuleiro (por ordem:
        com 2 X no tabuleiro, x1 e x2 estão vazios), e
      - os lugares que o operador declarou vazios à mão (``--vazios x2,x4`` ou o
        comando ``vazio x2,x4``).
  * O robô tira sempre do primeiro lugar AINDA OCUPADO da sua cor (FR-05 (a)).
  * Uma preensão num lugar vazio é recusada com o motivo, sem movimento (FR-05 (c)).
  * Quando a cor do robô não tem mais lugares ocupados, a jogada é recusada com
    "reserva vazia", sem movimento.

A pessoa (modo 1) tira as marcas dela À MÃO, pela ordem da sua fila; o registo
assume essa ordem, para que ``arrumar`` saiba para onde devolver cada marca.
"""

from __future__ import annotations

from lite6_galo.rules import MARCAS, RESERVA, Tabuleiro


def lugares(marca: str) -> list[str]:
    return [f'{marca.lower()}{k}' for k in range(1, RESERVA[marca] + 1)]


TODOS = tuple(l for m in MARCAS for l in lugares(m))


class ReservaVazia(Exception):
    """Pedido impossível na reserva. ``motivo`` é a explicação para o operador."""

    def __init__(self, motivo: str):
        super().__init__(motivo)
        self.motivo = motivo


def ler_lugares(texto: str | list[str] | None) -> list[str]:
    """'x2, x4' -> ['x2', 'x4'], validando os nomes."""
    if not texto:
        return []
    itens = texto if isinstance(texto, list) else texto.replace(' ', '').split(',')
    nomes = [i.strip().lower() for i in itens if i.strip()]
    errados = [n for n in nomes if n not in TODOS]
    if errados:
        raise ValueError(f"lugar de reserva inexistente: {', '.join(errados)} "
                         f"(X: x1..x{RESERVA['X']}, O: o1..o{RESERVA['O']})")
    return nomes


class Reserva:
    def __init__(self, ocupados: set[str] | None = None):
        self.ocupados = set(TODOS if ocupados is None else ocupados)

    @classmethod
    def para(cls, tabuleiro: Tabuleiro, vazios: list[str] | str | None = None) -> 'Reserva':
        """Reserva coerente com um tabuleiro: os primeiros lugares de cada cor
        estão vazios (são as marcas que estão em jogo) e também os ``vazios``."""
        r = cls()
        for marca in MARCAS:
            em_jogo = tabuleiro.contar(marca)
            for lugar in lugares(marca)[:em_jogo]:
                r.ocupados.discard(lugar)
        for lugar in ler_lugares(vazios):
            r.ocupados.discard(lugar)
        return r

    def copia(self) -> 'Reserva':
        return Reserva(set(self.ocupados))

    # ----------------------------------------------------------------- consultas

    def livres(self, marca: str) -> list[str]:
        """Lugares ocupados (com marca) de uma cor, por ordem."""
        return [l for l in lugares(marca) if l in self.ocupados]

    def vazios(self, marca: str) -> list[str]:
        return [l for l in lugares(marca) if l not in self.ocupados]

    def proxima(self, marca: str) -> str:
        """Primeiro lugar ainda ocupado da cor (FR-05 (a)), ou ReservaVazia."""
        livres = self.livres(marca)
        if not livres:
            raise ReservaVazia(f'reserva vazia: não há mais marcas {marca} '
                               f'(lugares {", ".join(lugares(marca))} todos vazios)')
        return livres[0]

    def verificar_pegar(self, lugar: str, marca: str):
        """Recusa pegar num lugar vazio ou de outra cor (FR-05 (c))."""
        lugar = lugar.lower()
        if lugar not in TODOS:
            raise ReservaVazia(f"'{lugar}' não é um lugar de reserva")
        if lugar[0].upper() != marca:
            raise ReservaVazia(f'{lugar} é da reserva de {lugar[0].upper()}, '
                               f'não de {marca}')
        if lugar not in self.ocupados:
            raise ReservaVazia(f'o lugar {lugar} da reserva está vazio: '
                               'não se tenta a preensão')

    # ----------------------------------------------------------------- alterações

    def retirar(self, lugar: str):
        self.ocupados.discard(lugar)

    def repor(self, lugar: str):
        self.ocupados.add(lugar)

    def ajustar(self, antes: Tabuleiro, depois: Tabuleiro):
        """Depois de o operador corrigir o tabuleiro à mão: as marcas que apareceram no
        tabuleiro saíram dos primeiros lugares ocupados da sua cor, as que desapareceram
        voltaram aos primeiros lugares vazios. Os lugares declarados vazios mantêm-se."""
        for marca in MARCAS:
            dif = depois.contar(marca) - antes.contar(marca)
            for lugar in (self.livres(marca)[:dif] if dif > 0 else self.vazios(marca)[:-dif]):
                (self.retirar if dif > 0 else self.repor)(lugar)

    def descricao(self) -> str:
        linhas = []
        for marca in MARCAS:
            cel = [l if l in self.ocupados else '--' for l in lugares(marca)]
            linhas.append(f'  reserva {marca}: {" ".join(cel)}   '
                          f'({len(self.livres(marca))} marcas)')
        return '\n'.join(linhas)

    def para_dict(self) -> dict:
        return {m: self.livres(m) for m in MARCAS}
