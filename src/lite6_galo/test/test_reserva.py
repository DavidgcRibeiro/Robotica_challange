"""Reservas (FR-05 a, c), jogada fora de vez, anúncio do fim e tempos (T-06, T-07)."""
import json

import pytest

from lite6_galo import play
from lite6_galo.plan import ExecutorSimulado, Passo, planear, planear_arrumacao
from lite6_galo.reserva import Reserva, ReservaVazia, ler_lugares
from lite6_galo.rules import O, X, Tabuleiro
from lite6_galo.session_log import SessionLog


class Espiao(ExecutorSimulado):
    def __init__(self):
        self.planos = []

    def executar(self, plano):
        self.planos.append(plano)
        return super().executar(plano)


def tab(x=(), o=()):
    return Tabuleiro.de_dict({'X': list(x), 'O': list(o)})


# --------------------------------------------------------------------------- Reserva

def test_reserva_coerente_com_o_tabuleiro():
    r = Reserva.para(tab(x=['a1', 'b2'], o=['c3']))
    assert r.livres(X) == ['x3', 'x4', 'x5'] and r.livres(O) == ['o2', 'o3', 'o4']


def test_lugares_vazios_a_mao_sao_saltados():
    r = Reserva.para(Tabuleiro(), 'x1, x3')
    assert r.proxima(X) == 'x2'
    r.retirar('x2')
    assert r.proxima(X) == 'x4'


def test_reserva_esgotada():
    r = Reserva.para(Tabuleiro(), 'o1,o2,o3,o4')
    with pytest.raises(ReservaVazia, match='reserva vazia: não há mais marcas O'):
        r.proxima(O)


@pytest.mark.parametrize('lugar, marca, motivo', [
    ('x2', X, 'está vazio'),
    ('o1', X, 'reserva de O'),
    ('z9', X, 'não é um lugar'),
])
def test_recusa_pegar(lugar, marca, motivo):
    with pytest.raises(ReservaVazia, match=motivo):
        Reserva.para(Tabuleiro(), 'x2').verificar_pegar(lugar, marca)


def test_nomes_de_lugares_invalidos():
    with pytest.raises(ValueError, match='inexistente: x6'):
        ler_lugares('x1,x6')


def test_plano_usa_o_registo():
    r = Reserva.para(Tabuleiro(), 'x1')
    t = Tabuleiro()
    assert planear(t, t.validar('b2'), r) == [Passo('colocar', X, 'x2', 'b2')]
    assert planear(t, t.validar('b2'), r, origem='x4')[0].origem == 'x4'


def test_arrumar_vai_para_os_lugares_vazios():
    t = tab(x=['a1', 'b2'], o=['c3'])
    r = Reserva.para(t)            # x1, x2, o1 vazios
    r.retirar('x5')                # e x5, tirado à mão
    assert [p.destino for p in planear_arrumacao(t, r)] == ['x1', 'x2', 'o1']


# --------------------------------------------------------------------------- processar_jogada

def test_reserva_vazia_recusada_sem_movimento(tmp_path):
    robo = Espiao()
    r = Reserva.para(Tabuleiro(), 'x1,x2,x3,x4,x5')
    with SessionLog(tmp_path) as log:
        d = play.processar_jogada(Tabuleiro(), 'b2', robo, log, quem='robô', reserva=r)
    assert not d.aceite and 'reserva vazia' in d.motivo and robo.planos == []
    ev = [json.loads(l) for l in log.caminho.read_text(encoding='utf-8').splitlines()
          if '"jogada"' in l][0]
    assert ev['aceite'] is False and ev['movimento'] is False


def test_pegar_num_lugar_vazio_e_recusado():
    robo = Espiao()
    r = Reserva.para(Tabuleiro(), 'x3')
    d = play.processar_jogada(Tabuleiro(), 'b2', robo, SessionLog(None), quem='robô',
                              reserva=r, origem='x3')
    assert not d.aceite and 'x3 da reserva está vazio' in d.motivo and robo.planos == []


def test_jogada_feita_atualiza_a_reserva():
    r = Reserva()
    play.processar_jogada(Tabuleiro(), 'b2', ExecutorSimulado(), SessionLog(None), reserva=r)
    assert r.livres(X) == ['x2', 'x3', 'x4', 'x5']


def test_pessoa_fora_de_vez_e_recusada_e_registada(tmp_path):
    robo = Espiao()
    with SessionLog(tmp_path) as log:
        d = play.processar_jogada(tab(x=['a1']), 'c3', robo, log, quem='pessoa',
                                  manual=True, pessoa=X)
    assert not d.aceite and d.motivo == 'fora de vez: é a vez do robô (O)'
    assert robo.planos == []
    assert 'fora de vez' in log.caminho.read_text(encoding='utf-8')


def test_tempo_de_ciclo_registado():
    d = play.processar_jogada(tab(x=['a1']), 'b2', ExecutorSimulado(), SessionLog(None),
                              quem='robô', t_inicio=play.time.monotonic() - 2.0)
    assert d.tempos['ciclo_s'] >= 2.0 and 'execucao_s' in d.tempos


# --------------------------------------------------------------------------- anúncio

@pytest.mark.parametrize('x, o, pessoa, texto', [
    (['a1', 'b1', 'c1'], ['a2', 'b2'], O, 'O robô ganhou!'),
    (['a1', 'b1', 'c1'], ['a2', 'b2'], X, 'Ganhaste! O robô perdeu.'),
    (['a3', 'c3', 'a2', 'b1', 'c1'], ['b3', 'b2', 'c2', 'a1'], X, 'Empate!'),
    (['a1'], [], X, None),
])
def test_anuncio_do_fim(x, o, pessoa, texto):
    assert play.anuncio_fim(tab(x, o), pessoa) == texto


# --------------------------------------------------------------------------- interativo

def _sessao(comandos, executor, **kw):
    it = iter(comandos)
    kw.setdefault('espera', 0)
    return play.interativo(Tabuleiro(), executor, SessionLog(None),
                           entrada=lambda _: next(it), modo=1, **kw)


def test_interativo_reserva_esgota(capsys):
    robo = Espiao()
    # robô X, com x2..x5 vazios à mão: joga b2 de x1 e depois não tem com que jogar
    final = _sessao(['a1', 'sair'], robo, pessoa=O, reserva=Reserva.para(Tabuleiro(), 'x2,x3,x4,x5'))
    saida = capsys.readouterr().out
    assert len(robo.planos) == 1 and robo.planos[0][0].origem == 'x1'
    assert 'reserva vazia' in saida and 'O robô não conseguiu jogar' in saida
    assert final.casas == {'b2': X, 'a1': O}


def test_interativo_vazio_e_pegar(capsys):
    robo = Espiao()
    # robô O; a pessoa joga a1; o operador declara o1 vazio e pede para pegar lá
    _sessao(['a1', 'vazio o1', 'pegar o1 b2', 'pegar o2 b2', 'sair'], robo, pessoa=X,
            espera=None)
    saida = capsys.readouterr().out
    assert 'o lugar o1 da reserva está vazio' in saida
    assert [p[0].origem for p in robo.planos] == ['o2']


def test_interativo_fora_de_vez(capsys):
    robo = Espiao()
    _sessao(['a1', 'c3', 'sair'], robo, pessoa=X, espera=None)
    saida = capsys.readouterr().out
    assert 'RECUSADA: fora de vez: é a vez do robô (O)' in saida and robo.planos == []


def test_interativo_anuncia_e_mostra_ciclo(capsys):
    _sessao(['a1', 'a2', 'c2', 'sair'], ExecutorSimulado(), pessoa=X)
    saida = capsys.readouterr().out
    assert 'tempo de ciclo:' in saida and 'Fim de jogo: O robô ganhou!' in saida


def test_linha_de_comandos_marca_do_robo_e_vazios(monkeypatch, capsys):
    respostas = iter(['sair'])
    monkeypatch.setattr('builtins.input', lambda _: next(respostas))
    assert play.main(['--modo', '1', '--marca-robo', 'X', '--vazios', 'x1',
                      '--espera', '0', '--sem-registo']) == 0
    assert 'colocar X: pegar de x2' in capsys.readouterr().out


# --------------------------------------------------------------------------- T-07 completo

def test_T07_todas_as_partes(tmp_path, capsys):
    from lite6_galo import run_t07
    assert run_t07.main(['--logs', str(tmp_path)]) == 0
    saida = capsys.readouterr().out
    for linha in ('legais aceites e respondidas pelo robô:   6/6',
                  'ilegais recusadas, com motivo, sem mexer: 4/4',
                  'desfechos anunciados corretamente:       3/3',
                  'vazia reportada: 1/1'):
        assert linha in saida


def test_T07_caso_ilegal_sem_movimento():
    from lite6_galo import run_t07
    ocupada = {'parte': 'a', 'robo': 'X', 'X': ['b2'], 'O': [], 'jogada': 'b2',
               'esperado': 'recusado', 'motivo': 'ocupada'}
    r = run_t07.caso_a(ocupada, ExecutorSimulado(), SessionLog(None))
    assert r['passou'] and r['movimento'] is False
    # o motivo errado faz o caso falhar
    r = run_t07.caso_a({**ocupada, 'motivo': 'fora de vez'}, ExecutorSimulado(), SessionLog(None))
    assert not r['passou']
