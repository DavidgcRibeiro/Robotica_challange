"""A jogada do robô no modo 1 (minimax)."""
import pytest

from lite6_galo.ia import melhor_jogada
from lite6_galo.rules import CASAS, MARCAS, O, X, Tabuleiro, outra


def tab(x=(), o=()):
    return Tabuleiro.de_dict({'X': list(x), 'O': list(o)})


def test_primeira_jogada_e_o_centro():
    assert melhor_jogada(Tabuleiro()) == 'b2'


def test_ganha_quando_pode():
    assert melhor_jogada(tab(x=['a1', 'b1'], o=['a2', 'b2'])) == 'c1'          # X fecha a fila 1
    assert melhor_jogada(tab(x=['a1', 'b1', 'c3'], o=['a2', 'b2'])) == 'c2'    # O fecha a fila 2


def test_ganhar_vem_antes_de_bloquear():
    # O pode bloquear c1 ou ganhar em c2: ganha
    assert melhor_jogada(tab(x=['a1', 'b1', 'a3'], o=['a2', 'b2'])) == 'c2'


def test_bloqueia_a_pessoa():
    assert melhor_jogada(tab(x=['a1', 'b1'], o=['b2'])) == 'c1'
    assert melhor_jogada(tab(x=['b2', 'a1'], o=['c3', 'a3'])) == 'b3'          # O ameaça a3-b3-c3


def test_responde_ao_canto_com_o_centro():
    assert melhor_jogada(tab(x=['a1'])) == 'b2'


def test_nao_ha_jogada_com_o_jogo_terminado():
    with pytest.raises(ValueError, match='terminou'):
        melhor_jogada(tab(x=['a1', 'b1', 'c1'], o=['a2', 'b2']))


def _robo_nunca_perde(t, robo):
    """Percorre TODAS as jogadas possíveis da pessoa; o robô responde com melhor_jogada."""
    if t.terminado():
        assert t.vencedor() != outra(robo), t.desenhar()
        return 1
    if t.vez == robo:
        return _robo_nunca_perde(t.aplicar(t.validar(melhor_jogada(t))), robo)
    return sum(_robo_nunca_perde(t.aplicar(t.validar(c)), robo)
               for c in CASAS if c not in t.casas)


@pytest.mark.parametrize('robo', MARCAS)
def test_robo_nunca_perde_contra_nenhuma_sequencia(robo):
    jogos = _robo_nunca_perde(Tabuleiro(), robo)
    assert jogos > 0
