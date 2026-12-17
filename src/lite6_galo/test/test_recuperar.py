"""Recuperação depois de uma paragem ou falha a meio de uma jogada do robô (estado incerto)."""
import pytest

from lite6_galo import play
from lite6_galo.plan import Passo, Resultado
from lite6_galo.reserva import Reserva
from lite6_galo.rules import O, X, Tabuleiro
from lite6_galo.session_log import SessionLog


class ParaAMeio:
    """Como o executor quando o operador carrega em PARAR com a marca na garra."""
    nome = 'robo'

    def __init__(self):
        self.planos = []

    def executar(self, plano):
        self.planos.append(plano)
        if len(self.planos) == 1:
            return Resultado(ok=False, moveu=True, motivo='stopped by the operator', passo=0)
        return Resultado(ok=True, moveu=True)


def tab(x=(), o=()):
    return Tabuleiro.de_dict({'X': list(x), 'O': list(o)})


PLANO = [Passo('colocar', O, 'o1', 'b2')]


@pytest.mark.parametrize('escolha, casas, livres_o', [
    ('reserva', {'a1': X}, ['o1', 'o2', 'o3', 'o4']),            # a marca não saiu do lugar
    ('destino', {'a1': X, 'b2': O}, ['o2', 'o3', 'o4']),         # a jogada chegou a ser feita
    ('fora', {'a1': X}, ['o2', 'o3', 'o4']),                     # tirada à mão: o1 fica vazio
])
def test_recuperar(escolha, casas, livres_o, tmp_path):
    t = tab(x=['a1'])
    r = Reserva.para(t)
    with SessionLog(tmp_path) as log:
        novo = play.recuperar(t, PLANO, r, escolha, log)
    assert novo.casas == casas and r.livres(O) == livres_o
    assert 'recuperar' in log.caminho.read_text(encoding='utf-8')


def test_recuperar_so_jogadas():
    with pytest.raises(ValueError, match='à mão'):
        play.recuperar(tab(), [Passo('recolher', X, 'a1', 'x1'), Passo('recolher', X, 'b1', 'x2')],
                       Reserva(), 'fora')
    with pytest.raises(ValueError, match='escolha inválida'):
        play.recuperar(tab(x=['a1']), PLANO, Reserva(), 'outra')


def test_ajustar_mantem_os_vazios():
    antes = tab(x=['a1'], o=['b2'])
    r = Reserva.para(antes, 'o3')                 # o1 em jogo, o3 vazio à mão
    depois = tab(x=['a1', 'c3'], o=['b2', 'c1'])  # o operador corrigiu: +1 X, +1 O
    r.ajustar(antes, depois)
    assert r.livres(X) == ['x3', 'x4', 'x5'] and r.livres(O) == ['o4']
    r.ajustar(depois, antes)                      # e ao contrário repõe um lugar vazio
    assert r.livres(O) == ['o1', 'o4'] and r.livres(X) == ['x1', 'x3', 'x4', 'x5']


def test_interativo_paragem_e_recuperar(capsys):
    robo = ParaAMeio()
    it = iter(['a1', 'c3', 'recuperar', '3', 'sair'])
    final = play.interativo(Tabuleiro(), robo, SessionLog(None), entrada=lambda _: next(it),
                            modo=1, pessoa=X, espera=0)
    saida = capsys.readouterr().out
    assert 'Usa "recuperar"' in saida and 'a garra tem de estar VAZIA' in saida
    assert 'Estado incerto' in saida                          # c3 recusado enquanto incerto
    # depois de recuperar ('fora': o1 vazio), o robô jogou outra vez, tirando de o2
    assert robo.planos[1][0].origem == 'o2'
    assert final.contar(O) == 1


def test_interativo_recuperar_sem_nada(capsys):
    it = iter(['recuperar', 'sair'])
    play.interativo(Tabuleiro(), play.ExecutorSimulado(), SessionLog(None),
                    entrada=lambda _: next(it), modo=2)
    assert 'Não há nenhuma jogada interrompida' in capsys.readouterr().out
