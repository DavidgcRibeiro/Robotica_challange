"""Regras do jogo do galo (FR-08).

Python puro: não depende de ROS nem do robô.

Casas a1 .. c3, como no pacote lite6_tictactoe do professor:
  * coluna a..c  da esquerda para a direita do robô
  * fila   1..3  a partir do robô para fora (b2 é o centro)

Regras:
  * X joga primeiro; X e O alternam;
  * joga-se numa casa vazia;
  * ganha quem fizer 3 em linha (fila, coluna ou diagonal);
  * com as 9 casas cheias e sem vencedor, é empate;
  * depois de o jogo terminar não se aceitam mais jogadas.

De quem é a vez não se escreve no estado: deduz-se das contagens
(tantos X como O -> joga X; um X a mais -> joga O). Assim o estado nunca
fica inconsistente.

Notação de uma jogada: só a casa (``b2``). Aceita-se também a marca à frente
(``X b2``, ``o c3``), que tem de ser a de quem tem a vez.
"""

from __future__ import annotations

import re
from dataclasses import dataclass

X, O = 'X', 'O'
MARCAS = (X, O)
COLUNAS = 'abc'
FILAS = '123'
CASAS = tuple(c + f for f in FILAS for c in COLUNAS)        # a1 b1 c1 a2 ... c3
LINHAS = (
    ('a1', 'b1', 'c1'), ('a2', 'b2', 'c2'), ('a3', 'b3', 'c3'),   # filas
    ('a1', 'a2', 'a3'), ('b1', 'b2', 'b3'), ('c1', 'c2', 'c3'),   # colunas
    ('a1', 'b2', 'c3'), ('c1', 'b2', 'a3'),                       # diagonais
)
RESERVA = {X: 5, O: 4}            # x1..x5 e o1..o4 (README do lite6_tictactoe)


def outra(marca: str) -> str:
    return O if marca == X else X


@dataclass(frozen=True)
class Jogada:
    marca: str          # 'X' ou 'O'
    casa: str           # 'a1' .. 'c3'

    def __str__(self) -> str:
        return f'{self.marca} em {self.casa}'


class JogadaRecusada(Exception):
    """Jogada ilegal. ``motivo`` é a explicação para o operador."""

    def __init__(self, motivo: str):
        super().__init__(motivo)
        self.motivo = motivo


class Tabuleiro:
    """Estado do jogo: que marca está em cada casa. ``aplicar`` devolve um
    tabuleiro novo e não altera o atual."""

    def __init__(self, casas: dict[str, str] | None = None):
        casas = {c.strip().lower(): m.strip().upper() for c, m in (casas or {}).items()}
        for casa, marca in casas.items():
            if casa not in CASAS:
                raise ValueError(f"'{casa}' não é uma casa (a1 .. c3)")
            if marca not in MARCAS:
                raise ValueError(f"'{marca}' não é uma marca (X ou O)")
        self.casas = casas
        self._verificar()

    # ----------------------------------------------------------------- estado

    def contar(self, marca: str) -> int:
        return sum(m == marca for m in self.casas.values())

    def _verificar(self):
        nx, no = self.contar(X), self.contar(O)
        if nx not in (no, no + 1):
            raise ValueError(f'estado impossível: {nx} X e {no} O '
                             '(X começa, por isso tem de haver tantos X como O, ou mais um X)')
        ganha_x, ganha_o = self._ganhou(X), self._ganhou(O)
        if ganha_x and ganha_o:
            raise ValueError('estado impossível: X e O têm os dois 3 em linha')
        if ganha_x and nx != no + 1:
            raise ValueError('estado impossível: X ganhou mas O jogou depois')
        if ganha_o and nx != no:
            raise ValueError('estado impossível: O ganhou mas X jogou depois')

    @property
    def vez(self) -> str:
        return X if self.contar(X) == self.contar(O) else O

    def _ganhou(self, marca: str) -> bool:
        return any(all(self.casas.get(c) == marca for c in linha) for linha in LINHAS)

    def vencedor(self) -> str | None:
        for marca in MARCAS:
            if self._ganhou(marca):
                return marca
        return None

    def terminado(self) -> bool:
        return self.vencedor() is not None or len(self.casas) == len(CASAS)

    def resultado(self) -> str | None:
        """'ganhou X', 'ganhou O', 'empate', ou None se o jogo continua."""
        v = self.vencedor()
        if v:
            return f'ganhou {v}'
        return 'empate' if len(self.casas) == len(CASAS) else None

    def mensagem_fim(self) -> str | None:
        """Frase para o operador: 'A peça X ganhou!', 'Empatou!' ou None."""
        v = self.vencedor()
        if v:
            return f'A peça {v} ganhou!'
        return 'Empatou!' if len(self.casas) == len(CASAS) else None

    def proxima_da_reserva(self, marca: str) -> str:
        """Lugar da reserva de onde sai a próxima marca: x1, x2, ... por ordem."""
        n = self.contar(marca) + 1
        if n > RESERVA[marca]:
            raise ValueError(f'a reserva de {marca} está vazia')
        return f'{marca.lower()}{n}'

    # ----------------------------------------------------------------- JSON

    @classmethod
    def de_dict(cls, d: dict) -> 'Tabuleiro':
        """{"X": ["b2", "a1"], "O": ["c3"]}"""
        casas: dict[str, str] = {}
        for marca in MARCAS:
            for casa in d.get(marca, d.get(marca.lower(), [])):
                casa = casa.strip().lower()
                if casa in casas:
                    raise ValueError(f'{casa} aparece duas vezes')
                casas[casa] = marca
        return cls(casas)

    def para_dict(self) -> dict:
        return {m: sorted(c for c, x in self.casas.items() if x == m) for m in MARCAS}

    # ----------------------------------------------------------------- jogadas

    def legais(self) -> list[Jogada]:
        if self.terminado():
            return []
        return [Jogada(self.vez, c) for c in CASAS if c not in self.casas]

    def validar(self, texto: str) -> Jogada:
        texto = texto.strip()
        m = re.fullmatch(r'(?:([xXoO])\s*)?([a-zA-Z]\d+)', texto)
        if not m:
            raise JogadaRecusada(f"notação inválida '{texto}': escreve só a casa, por exemplo b2")
        marca, casa = (m.group(1) or '').upper(), m.group(2).lower()
        if self.terminado():
            raise JogadaRecusada(f'o jogo já terminou ({self.mensagem_fim()})')
        if casa not in CASAS:
            raise JogadaRecusada(f"'{casa}' não existe: as casas vão de a1 a c3")
        if marca and marca != self.vez:
            raise JogadaRecusada(f'é a vez de {self.vez}, não de {marca}')
        if casa in self.casas:
            raise JogadaRecusada(f'{casa} está ocupada por {self.casas[casa]}')
        return Jogada(self.vez, casa)

    def aplicar(self, jogada: Jogada) -> 'Tabuleiro':
        """Tabuleiro depois da jogada. Chamar só depois de o robô terminar com sucesso."""
        return Tabuleiro({**self.casas, jogada.casa: jogada.marca})

    # ----------------------------------------------------------------- desenho

    def desenhar(self) -> str:
        linhas = ['     a   b   c']
        for fila in reversed(FILAS):
            celulas = [self.casas.get(c + fila, '.') for c in COLUNAS]
            linhas.append(f' {fila}   ' + '   '.join(celulas))
        linhas.append(' (a..c: esquerda -> direita do robô; fila 1 = a mais perto do robô)')
        return '\n'.join(linhas)
