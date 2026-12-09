"""Regras das damas (FR-08). Os testes T12_* são os 10 casos do T-12:
6 lances legais aceites e 4 ilegais recusados com motivo."""
import pytest

from lite6_checkers.rules import (BRANCAS, PRETAS, LanceRecusado, Peca, Tabuleiro, escura)


def tab(brancas=(), pretas=(), damas=(), vez=BRANCAS, dama_voadora=True):
    return Tabuleiro.de_dict({'vez': vez, 'brancas': list(brancas), 'pretas': list(pretas),
                              'damas': list(damas)}, dama_voadora)


def nomes(lances):
    return sorted(str(l) for l in lances)


# Posição do exemplo explicado: c3xe5xg7 (2 peças) obriga; e3xc5 só captura 1.
EXEMPLO = dict(brancas=['a1', 'c3', 'e3', 'g3'], pretas=['b8', 'd4', 'f6', 'h8'])


# --------------------------------------------------------------------------- tabuleiro

def test_a1_e_escura_e_h1_e_clara():
    assert escura('a1') and escura('h8') and not escura('h1') and not escura('a8')


def test_posicao_inicial_tem_12_pecas_de_cada_cor():
    t = Tabuleiro.inicial()
    assert sum(p.cor == BRANCAS for p in t.pecas.values()) == 12
    assert sum(p.cor == PRETAS for p in t.pecas.values()) == 12
    assert t.pecas['a1'] == Peca(BRANCAS) and t.pecas['h8'] == Peca(PRETAS)


def test_casa_clara_no_estado_e_recusada():
    with pytest.raises(ValueError, match='clara'):
        tab(brancas=['b1'])


def test_para_dict_e_de_dict_sao_inversos():
    t = tab(brancas=['c3', 'e3'], pretas=['d6'], damas=['e3'], vez=PRETAS)
    assert Tabuleiro.de_dict(t.para_dict()).para_dict() == t.para_dict()


# --------------------------------------------------------------------------- T-12: legais

def test_T12_1_lance_simples_na_posicao_inicial():
    t = Tabuleiro.inicial()
    assert nomes(t.lances_legais()) == ['a3-b4', 'c3-b4', 'c3-d4', 'e3-d4',
                                        'e3-f4', 'g3-f4', 'g3-h4']
    assert str(t.validar('c3-d4')) == 'c3-d4'


def test_T12_2_captura_obrigatoria_simples():
    t = tab(brancas=['c3', 'g3'], pretas=['d4'])
    assert nomes(t.lances_legais()) == ['c3xe5']
    lance = t.validar('c3xe5')
    assert lance.capturadas == ('d4',)


def test_T12_3_lei_da_quantidade_obriga_a_cadeia():
    t = tab(**EXEMPLO)
    assert nomes(t.lances_legais()) == ['c3xe5xg7']
    lance = t.validar('c3xe5xg7')
    assert lance.capturadas == ('d4', 'f6')


def test_T12_4_pedra_captura_para_tras():
    t = tab(brancas=['e5'], pretas=['d4'])
    assert nomes(t.lances_legais()) == ['e5xc3']


def test_T12_5_coroacao():
    t = tab(brancas=['e7'], pretas=['a5'])
    lance = t.validar('e7-d8')
    assert lance.coroa
    assert t.aplicar(lance).pecas['d8'] == Peca(BRANCAS, dama=True)


def test_T12_6_pretas_jogam_para_baixo():
    t = tab(brancas=['a1'], pretas=['d6'], vez=PRETAS)
    assert nomes(t.lances_legais()) == ['d6-c5', 'd6-e5']


# --------------------------------------------------------------------------- T-12: ilegais

def test_T12_7_simples_quando_ha_captura():
    with pytest.raises(LanceRecusado, match='captura obrigatória'):
        tab(**EXEMPLO).validar('c3-b4')


def test_T12_8_captura_menor_que_a_maxima():
    with pytest.raises(LanceRecusado, match='lei da quantidade.*2 peças'):
        tab(**EXEMPLO).validar('e3xc5')


def test_T12_9_pedra_para_tras():
    with pytest.raises(LanceRecusado, match='só anda para a frente'):
        tab(brancas=['d4'], pretas=['h8']).validar('d4-c3')


def test_T12_10_peca_do_adversario():
    with pytest.raises(LanceRecusado, match='é a vez das brancas'):
        Tabuleiro.inicial().validar('b6-a5')


# --------------------------------------------------------------------------- outros motivos

@pytest.mark.parametrize('texto, motivo', [
    ('c3d4', 'notação inválida'),
    ('d4-e5', 'não há nenhuma peça'),
    ('c3-c4', 'casa clara'),
    ('c3-e5', 'só anda uma casa'),
])
def test_motivos_de_recusa(texto, motivo):
    with pytest.raises(LanceRecusado, match=motivo):
        Tabuleiro.inicial().validar(texto)


def test_cadeia_incompleta_e_recusada():
    with pytest.raises(LanceRecusado, match='cadeia incompleta'):
        tab(**EXEMPLO).validar('c3xe5')


def test_casa_ocupada():
    with pytest.raises(LanceRecusado, match='ocupada'):
        tab(brancas=['c3', 'd4'], pretas=['h8']).validar('c3-d4')


# --------------------------------------------------------------------------- cadeias

def test_nao_salta_a_mesma_peca_duas_vezes():
    t = tab(brancas=['c3'], pretas=['d4', 'f4', 'd6', 'f6'])
    legais = t.lances_legais()
    assert nomes(legais) == ['c3xe5xc7', 'c3xe5xg3', 'c3xe5xg7']
    assert all(len(set(l.capturadas)) == len(l.capturadas) for l in legais)


def test_passar_pela_ultima_fila_a_meio_da_cadeia_nao_coroa():
    t = tab(brancas=['b6'], pretas=['c7', 'e7'])
    (lance,) = t.lances_legais()
    assert str(lance) == 'b6xd8xf6' and not lance.coroa


def test_capturadas_so_saem_no_fim():
    t = tab(**EXEMPLO)
    depois = t.aplicar(t.validar('c3xe5xg7'))
    assert 'd4' not in depois.pecas and 'f6' not in depois.pecas
    assert depois.pecas['g7'] == Peca(BRANCAS) and 'c3' not in depois.pecas
    assert depois.vez == PRETAS


# --------------------------------------------------------------------------- damas

def test_dama_voadora_anda_varias_casas():
    t = tab(brancas=['c1'], pretas=['h8'], damas=['c1'])
    assert nomes(t.lances_legais()) == ['c1-a3', 'c1-b2', 'c1-d2', 'c1-e3',
                                        'c1-f4', 'c1-g5', 'c1-h6']


def test_dama_voadora_escolhe_onde_aterra():
    t = tab(brancas=['a1'], pretas=['c3'], damas=['a1'])
    assert nomes(t.lances_legais()) == ['a1xd4', 'a1xe5', 'a1xf6', 'a1xg7', 'a1xh8']


def test_dama_voadora_nao_salta_duas_pecas_seguidas():
    t = tab(brancas=['a1'], pretas=['c3', 'd4'], damas=['a1'])
    assert all(not l.captura for l in t.lances_legais())


def test_dama_de_uma_casa():
    t = tab(brancas=['c1'], pretas=['h8'], damas=['c1'], dama_voadora=False)
    assert nomes(t.lances_legais()) == ['c1-b2', 'c1-d2']
    with pytest.raises(LanceRecusado, match='uma casa'):
        t.validar('c1-e3')


# --------------------------------------------------------------------------- fim

def test_fim_de_jogo_sem_lances():
    t =tab(brancas=['h8'], pretas=['a1'], vez=BRANCAS)   # pedra branca na fila 8 sem lances
    assert t.fim_de_jogo() == PRETAS
