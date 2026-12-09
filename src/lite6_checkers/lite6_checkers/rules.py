"""Regras das damas clássicas portuguesas, com as adaptações da UC (FR-08).

Este módulo não depende de ROS nem do robô: é Python puro e testa-se sozinho
(``pytest src/lite6_checkers/test/test_rules.py``).

Regras implementadas (Desafio, §1.1 e §1.2):
  * jogo só nas casas escuras; a1 é escura, do lado esquerdo das brancas;
  * as brancas jogam primeiro e sobem (fila 1 -> 8), as pretas descem;
  * a pedra anda uma casa na diagonal, para a frente;
  * a captura é obrigatória; as pedras capturam para a frente e para trás;
  * captura em cadeia: a peça continua enquanto puder; as capturadas ficam no
    tabuleiro até ao fim da cadeia (não se podem saltar duas vezes nem se
    pode aterrar em cima delas);
  * lei da quantidade: só são legais as sequências que capturam mais peças;
  * coroação só se o lance TERMINAR na última fila;
  * dama voadora (configurável: ``dama_voadora=False`` dá a dama de uma casa).

Simplificação declarada: das regras de prioridade da FPD só se implementa a lei
da quantidade (o enunciado só exige esta); empates de quantidade são todos legais.

Notação dos lances: ``c3-d4`` (simples), ``c3xe5`` (captura), ``c3xe5xg7``
(cadeia: a origem e cada casa onde a peça aterra).
"""

from __future__ import annotations

import re
from dataclasses import dataclass

BRANCAS = 'brancas'
PRETAS = 'pretas'
CORES = (BRANCAS, PRETAS)
DIRECOES = ((1, 1), (-1, 1), (1, -1), (-1, -1))   # (coluna, fila)
FILAS_INICIAIS = {BRANCAS: (1, 2, 3), PRETAS: (6, 7, 8)}


# --------------------------------------------------------------------------- casas

def para_coord(casa: str) -> tuple[int, int]:
    """'c3' -> (2, 2). Colunas a..h e filas 1..8 passam a 0..7."""
    if not re.fullmatch(r'[a-h][1-8]', casa):
        raise ValueError(f"'{casa}' não é uma casa (exemplo: c3)")
    return ord(casa[0]) - ord('a'), int(casa[1]) - 1


def para_casa(col: int, fila: int) -> str:
    return f"{chr(ord('a') + col)}{fila + 1}"


def dentro(col: int, fila: int) -> bool:
    return 0 <= col < 8 and 0 <= fila < 8


def escura(casa: str) -> bool:
    col, fila = para_coord(casa)
    return (col + fila) % 2 == 0          # a1 = (0, 0) é escura


def adversario(cor: str) -> str:
    return PRETAS if cor == BRANCAS else BRANCAS


# --------------------------------------------------------------------------- tipos

@dataclass(frozen=True)
class Peca:
    cor: str
    dama: bool = False


@dataclass(frozen=True)
class Lance:
    """Um lance completo.

    caminho:    origem seguida de cada casa onde a peça para (2 casas num lance simples)
    capturadas: casas das peças capturadas, pela ordem dos saltos
    coroa:      True se uma pedra termina na última fila
    """
    caminho: tuple[str, ...]
    capturadas: tuple[str, ...] = ()
    coroa: bool = False

    @property
    def origem(self) -> str:
        return self.caminho[0]

    @property
    def destino(self) -> str:
        return self.caminho[-1]

    @property
    def captura(self) -> bool:
        return bool(self.capturadas)

    def __str__(self) -> str:
        return ('x' if self.captura else '-').join(self.caminho)


class LanceRecusado(Exception):
    """Lance ilegal. ``motivo`` é a explicação para mostrar ao operador."""

    def __init__(self, motivo: str):
        super().__init__(motivo)
        self.motivo = motivo


# --------------------------------------------------------------------------- tabuleiro

class Tabuleiro:
    """Estado do jogo: peças por casa e quem tem a vez. É imutável na prática:
    ``aplicar`` devolve um tabuleiro novo e não altera o atual."""

    def __init__(self, pecas: dict[str, Peca], vez: str = BRANCAS,
                 dama_voadora: bool = True):
        if vez not in CORES:
            raise ValueError(f"vez tem de ser '{BRANCAS}' ou '{PRETAS}', não '{vez}'")
        for casa in pecas:
            if not escura(casa):
                raise ValueError(f'{casa} é uma casa clara: o jogo só usa casas escuras')
        self.pecas = dict(pecas)
        self.vez = vez
        self.dama_voadora = dama_voadora

    # ----------------------------------------------------------------- construção

    @classmethod
    def inicial(cls, dama_voadora: bool = True) -> 'Tabuleiro':
        pecas = {}
        for cor, filas in FILAS_INICIAIS.items():
            for fila in filas:
                for col in range(8):
                    casa = para_casa(col, fila - 1)
                    if escura(casa):
                        pecas[casa] = Peca(cor)
        return cls(pecas, BRANCAS, dama_voadora)

    @classmethod
    def de_dict(cls, d: dict, dama_voadora: bool = True) -> 'Tabuleiro':
        """Lê o formato da interface:
        {"vez": "brancas", "brancas": ["c3", ...], "pretas": [...], "damas": [...]}"""
        pecas: dict[str, Peca] = {}
        damas = {c.strip().lower() for c in d.get('damas', [])}
        for cor in CORES:
            for casa in d.get(cor, []):
                casa = casa.strip().lower()
                para_coord(casa)                       # valida o nome
                if casa in pecas:
                    raise ValueError(f'{casa} aparece duas vezes')
                pecas[casa] = Peca(cor, casa in damas)
        sobra = damas - set(pecas)
        if sobra:
            raise ValueError(f"damas sem peça: {', '.join(sorted(sobra))}")
        return cls(pecas, d.get('vez', BRANCAS), dama_voadora)

    def para_dict(self) -> dict:
        return {
            'vez': self.vez,
            BRANCAS: sorted(c for c, p in self.pecas.items() if p.cor == BRANCAS),
            PRETAS: sorted(c for c, p in self.pecas.items() if p.cor == PRETAS),
            'damas': sorted(c for c, p in self.pecas.items() if p.dama),
        }

    # ----------------------------------------------------------------- geração de lances

    def _livre(self, col: int, fila: int, origem: str) -> bool:
        """Casa dentro do tabuleiro e vazia. A origem conta como vazia porque
        a peça que joga já saiu de lá (pode passar por ela numa cadeia)."""
        if not dentro(col, fila):
            return False
        casa = para_casa(col, fila)
        return casa == origem or casa not in self.pecas

    def _saltos(self, pos: str, peca: Peca, origem: str, ja_capturadas: set[str]):
        """Saltos possíveis a partir de ``pos``: lista de (capturada, aterragem)."""
        col0, fila0 = para_coord(pos)
        voadora = peca.dama and self.dama_voadora
        saltos = []
        for dc, df in DIRECOES:
            c, f = col0 + dc, fila0 + df
            if voadora:                                  # avança por casas livres
                while self._livre(c, f, origem):
                    c, f = c + dc, f + df
            if not dentro(c, f):
                continue
            alvo = para_casa(c, f)
            alvo_peca = self.pecas.get(alvo)
            if (alvo_peca is None or alvo == origem or alvo_peca.cor == peca.cor
                    or alvo in ja_capturadas):
                continue                                 # nada para capturar nesta direção
            c, f = c + dc, f + df
            while self._livre(c, f, origem):             # casas de aterragem
                saltos.append((alvo, para_casa(c, f)))
                if not voadora:
                    break                                # pedra: só a casa logo a seguir
                c, f = c + dc, f + df
        return saltos

    def _coroa(self, peca: Peca, destino: str) -> bool:
        ultima = 7 if peca.cor == BRANCAS else 0
        return not peca.dama and para_coord(destino)[1] == ultima

    def todas_as_capturas(self) -> list[Lance]:
        """Todas as cadeias completas (a peça só para quando já não pode capturar),
        ANTES de aplicar a lei da quantidade."""
        lances = []
        for origem, peca in self.pecas.items():
            if peca.cor != self.vez:
                continue

            def procurar(pos, caminho, capturadas):
                saltos = self._saltos(pos, peca, origem, set(capturadas))
                if not saltos and capturadas:
                    lances.append(Lance(tuple(caminho), tuple(capturadas),
                                        self._coroa(peca, pos)))
                for alvo, aterragem in saltos:
                    procurar(aterragem, caminho + [aterragem], capturadas + [alvo])

            procurar(origem, [origem], [])
        return lances

    def lances_simples(self) -> list[Lance]:
        lances = []
        for origem, peca in self.pecas.items():
            if peca.cor != self.vez:
                continue
            col0, fila0 = para_coord(origem)
            frente = 1 if peca.cor == BRANCAS else -1
            for dc, df in DIRECOES:
                if not peca.dama and df != frente:
                    continue                             # pedra só anda para a frente
                c, f = col0 + dc, fila0 + df
                while self._livre(c, f, origem):
                    destino = para_casa(c, f)
                    lances.append(Lance((origem, destino), (), self._coroa(peca, destino)))
                    if not (peca.dama and self.dama_voadora):
                        break
                    c, f = c + dc, f + df
        return lances

    def lances_legais(self) -> list[Lance]:
        """Captura obrigatória + lei da quantidade; sem capturas, os lances simples."""
        capturas = self.todas_as_capturas()
        if capturas:
            maximo = max(len(l.capturadas) for l in capturas)
            return [l for l in capturas if len(l.capturadas) == maximo]
        return self.lances_simples()

    def fim_de_jogo(self) -> str | None:
        """Devolve a cor vencedora se quem tem a vez não pode jogar, senão None."""
        return None if self.lances_legais() else adversario(self.vez)

    # ----------------------------------------------------------------- validação

    def validar(self, texto: str) -> Lance:
        """Converte o texto num Lance legal, ou levanta LanceRecusado com o motivo."""
        texto = texto.strip().lower().replace(' ', '')
        m = re.fullmatch(r'([a-h][1-8])(?:-([a-h][1-8])|((?:x[a-h][1-8])+))', texto)
        if not m:
            raise LanceRecusado(
                f"notação inválida '{texto}': usa c3-d4 (simples) ou c3xe5xg7 (captura)")
        if m.group(2):
            caminho, e_captura = (m.group(1), m.group(2)), False
        else:
            caminho, e_captura = (m.group(1), *m.group(3)[1:].split('x')), True

        origem = caminho[0]
        peca = self.pecas.get(origem)
        if peca is None:
            raise LanceRecusado(f'não há nenhuma peça em {origem}')
        if peca.cor != self.vez:
            raise LanceRecusado(f'{origem} é uma peça das {peca.cor}; é a vez das {self.vez}')

        legais = self.lances_legais()
        for lance in legais:
            if lance.caminho == caminho:
                return lance

        obrigatorios = ', '.join(str(l) for l in legais)
        capturas = self.todas_as_capturas()

        if capturas and not e_captura:
            raise LanceRecusado(f'há captura obrigatória. Lances obrigatórios: {obrigatorios}')

        if e_captura:
            if any(l.caminho == caminho for l in capturas):
                n = len(legais[0].capturadas)
                raise LanceRecusado(
                    f'a lei da quantidade obriga a capturar {n} peças. '
                    f'Lances obrigatórios: {obrigatorios}')
            if any(l.caminho[:len(caminho)] == caminho for l in capturas):
                raise LanceRecusado(
                    f'cadeia incompleta: em {caminho[-1]} a peça ainda pode capturar e tem de '
                    f'continuar. Lances obrigatórios: {obrigatorios}')
            if capturas:
                raise LanceRecusado(f'captura inválida. Lances obrigatórios: {obrigatorios}')
            raise LanceRecusado('não há nenhuma captura possível nesta posição')

        raise LanceRecusado(self._porque_simples_invalido(peca, *caminho))

    def _porque_simples_invalido(self, peca: Peca, origem: str, destino: str) -> str:
        if not escura(destino):
            return f'{destino} é uma casa clara: só se joga nas escuras'
        if destino in self.pecas:
            return f'{destino} está ocupada'
        (c0, f0), (c1, f1) = para_coord(origem), para_coord(destino)
        if abs(c1 - c0) != abs(f1 - f0):
            return 'o lance tem de ser na diagonal'
        frente = 1 if peca.cor == BRANCAS else -1
        if not peca.dama:
            if (f1 - f0) * frente < 0:
                return 'a pedra só anda para a frente (só captura para trás)'
            return 'a pedra só anda uma casa'
        if not self.dama_voadora:
            return 'a dama (de uma casa) só anda uma casa'
        return 'o caminho da dama está bloqueado'

    # ----------------------------------------------------------------- aplicar

    def aplicar(self, lance: Lance) -> 'Tabuleiro':
        """Tabuleiro depois do lance (peça movida, capturadas retiradas, coroação,
        vez passada). Chamar só depois de o robô ter terminado com sucesso."""
        pecas = dict(self.pecas)
        peca = pecas.pop(lance.origem)
        for casa in lance.capturadas:
            del pecas[casa]
        pecas[lance.destino] = Peca(peca.cor, peca.dama or lance.coroa)
        return Tabuleiro(pecas, adversario(self.vez), self.dama_voadora)

    # ----------------------------------------------------------------- desenho

    def desenhar(self) -> str:
        simbolo = {(BRANCAS, False): 'b', (PRETAS, False): 'p',
                   (BRANCAS, True): 'B', (PRETAS, True): 'P'}
        linhas = ['    a b c d e f g h']
        for fila in range(7, -1, -1):
            celulas = []
            for col in range(8):
                casa = para_casa(col, fila)
                if not escura(casa):
                    celulas.append(' ')
                elif casa in self.pecas:
                    p = self.pecas[casa]
                    celulas.append(simbolo[(p.cor, p.dama)])
                else:
                    celulas.append('.')
            linhas.append(f' {fila + 1}  {" ".join(celulas)}   {fila + 1}')
        linhas.append('    a b c d e f g h')
        linhas.append(' b/p = pedra branca/preta   B/P = dama   . = casa escura vazia')
        return '\n'.join(linhas)
