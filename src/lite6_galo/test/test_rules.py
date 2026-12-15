"""Regras do jogo do galo (FR-08)."""
import pytest

from lite6_galo.rules import O, X, JogadaRecusada, Jogada, Tabuleiro


def tab(x=(), o=()):
    return Tabuleiro.de_dict({'X': list(x), 'O': list(o)})


# --------------------------------------------------------------------------- vez e estado

def test_tabuleiro_vazio_comeca_X_com_9_casas():
    t = Tabuleiro()
    assert t.vez == X and len(t.legais()) == 9 and not t.terminado()


def test_vez_alterna_pelas_contagens():
    assert tab(x=['b2']).vez == O
    assert tab(x=['b2'], o=['a1']).vez == X


@pytest.mark.parametrize('x, o, motivo', [
    (['a1', 'b1', 'c3'], [], 'impossível'),                      # 3 X e 0 O
    (['a1'], ['b1', 'c1'], 'impossível'),                        # mais O que X
    (['a1', 'b1', 'c1'], ['a3', 'b3', 'c3'], 'os dois'),          # ambos ganham
    (['a1', 'b1', 'c1'], ['a2', 'b2', 'c3'], 'O jogou depois'),   # X ganhou e O continuou
    (['a1', 'b1', 'c3', 'a3'], ['a2', 'b2', 'c2'], 'X jogou depois'),
    (['d4'], [], 'não é uma casa'),
])
def test_estados_impossiveis(x, o, motivo):
    with pytest.raises(ValueError, match=motivo):
        tab(x, o)


def test_casa_repetida_no_json():
    with pytest.raises(ValueError, match='duas vezes'):
        Tabuleiro.de_dict({'X': ['b2'], 'O': ['b2']})


def test_json_ida_e_volta():
    t = tab(x=['a1', 'b2'], o=['c3'])
    assert Tabuleiro.de_dict(t.para_dict()).casas == t.casas


# --------------------------------------------------------------------------- jogadas

def test_jogada_simples():
    assert Tabuleiro().validar('b2') == Jogada(X, 'b2')
    assert Tabuleiro().validar(' B2 ') == Jogada(X, 'b2')


def test_marca_escrita_tem_de_ser_a_da_vez():
    assert tab(x=['b2']).validar('o c3') == Jogada(O, 'c3')
    with pytest.raises(JogadaRecusada, match='vez de O'):
        tab(x=['b2']).validar('X a1')


@pytest.mark.parametrize('texto, motivo', [
    ('b2', 'ocupada'),
    ('d4', 'não existe'),
    ('a0', 'não existe'),
    ('centro', 'notação inválida'),
    ('', 'notação inválida'),
])
def test_recusas(texto, motivo):
    with pytest.raises(JogadaRecusada, match=motivo):
        tab(x=['b2']).validar(texto)


def test_aplicar_nao_altera_o_original():
    t = Tabuleiro()
    depois = t.aplicar(t.validar('b2'))
    assert t.casas == {} and depois.casas == {'b2': X} and depois.vez == O


# --------------------------------------------------------------------------- fim de jogo

@pytest.mark.parametrize('linha', [
    ('a1', 'b1', 'c1'), ('a3', 'b3', 'c3'), ('b1', 'b2', 'b3'), ('a1', 'b2', 'c3'), ('c1', 'b2', 'a3'),
])
def test_tres_em_linha_ganha(linha):
    livres = [c for c in ('a2', 'c2', 'a3', 'c1', 'a1', 'b1', 'b3', 'c3', 'b2') if c not in linha]
    t = tab(x=linha, o=livres[:2])
    assert t.vencedor() == X and t.resultado() == 'ganhou X' and t.legais() == []
    assert t.mensagem_fim() == 'A peça X ganhou!'


def test_vitoria_ao_jogar():
    t = tab(x=['a1', 'b1'], o=['a2', 'b2'])
    assert t.aplicar(t.validar('c1')).resultado() == 'ganhou X'


def test_empate():
    t = tab(x=['a3', 'c3', 'a2', 'b1'], o=['b3', 'b2', 'c2', 'a1'])
    final = t.aplicar(t.validar('c1'))
    assert final.resultado() == 'empate' and final.terminado()
    assert final.mensagem_fim() == 'Empatou!'


def test_vitoria_de_O():
    t = tab(x=['a1', 'b1', 'c3'], o=['a2', 'b2'])
    assert t.aplicar(t.validar('c2')).mensagem_fim() == 'A peça O ganhou!'


def test_nao_se_joga_depois_do_fim():
    with pytest.raises(JogadaRecusada, match=r'já terminou \(A peça X ganhou!\)'):
        tab(x=['a1', 'b1', 'c1'], o=['a2', 'b2']).validar('c3')


# --------------------------------------------------------------------------- reserva

def test_reserva_sai_por_ordem():
    assert Tabuleiro().proxima_da_reserva(X) == 'x1'
    assert tab(x=['a1', 'b1'], o=['a2']).proxima_da_reserva(X) == 'x3'
    assert tab(x=['a1', 'b1'], o=['a2']).proxima_da_reserva(O) == 'o2'
