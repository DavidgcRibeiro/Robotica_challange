"""A jogada do robô no modo 1 (robô contra pessoa): minimax.

O minimax experimenta todas as continuações do jogo a partir da posição atual,
supondo que os dois jogam o melhor possível, e escolhe a jogada com o melhor
resultado garantido. No jogo do galo há no máximo 9! continuações, por isso a
procura completa é instantânea (com memória das posições já vistas).

Pontuação de uma posição terminal, do ponto de vista do robô:
    vitória do robô   +10 - jogadas feitas   (ganhar mais cedo é melhor)
    derrota          -10 + jogadas feitas   (perder mais tarde é melhor)
    empate             0
Com jogo perfeito o robô nunca perde: ganha se a pessoa errar, senão empata.

Entre jogadas com a mesma pontuação escolhe sempre pela mesma ordem (centro,
cantos, lados), para o comportamento ser previsível nos testes e na demonstração.
"""

from __future__ import annotations

from functools import lru_cache

from lite6_galo.rules import CASAS, Tabuleiro, outra

PREFERENCIA = ('b2', 'a1', 'c1', 'a3', 'c3', 'b1', 'a2', 'c2', 'b3')


def melhor_jogada(tabuleiro: Tabuleiro) -> str:
    """Casa onde quem tem a vez deve jogar. O jogo não pode ter terminado."""
    if tabuleiro.terminado():
        raise ValueError('o jogo já terminou: não há jogada a escolher')
    robo = tabuleiro.vez
    livres = [c for c in PREFERENCIA if c not in tabuleiro.casas]
    return max(livres, key=lambda casa: _valor(_chave(tabuleiro.casas, casa, robo), outra(robo), robo))


def _chave(casas: dict[str, str], casa: str, marca: str) -> str:
    """Posição depois de pôr ``marca`` em ``casa``, como texto de 9 letras (memória)."""
    novo = {**casas, casa: marca}
    return ''.join(novo.get(c, '.') for c in CASAS)


@lru_cache(maxsize=None)
def _valor(posicao: str, vez: str, robo: str) -> int:
    t = Tabuleiro({c: m for c, m in zip(CASAS, posicao) if m != '.'})
    feitas = len(t.casas)
    vencedor = t.vencedor()
    if vencedor == robo:
        return 10 - feitas
    if vencedor is not None:
        return -10 + feitas
    if feitas == len(CASAS):
        return 0
    valores = [_valor(_chave(t.casas, c, vez), outra(vez), robo)
               for c in CASAS if c not in t.casas]
    return max(valores) if vez == robo else min(valores)
