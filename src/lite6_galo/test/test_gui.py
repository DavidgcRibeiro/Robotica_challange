"""A janela (gui.py) sem ecrã: carrega nos botões e escreve jogadas como uma pessoa.

Precisa do Qt (python_qt_binding ou PyQt5); sem ele, estes testes são saltados.
Corre sem janela visível (QT_QPA_PLATFORM=offscreen).
"""
import os
import time

import pytest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
gui = pytest.importorskip('lite6_galo.gui', reason='sem Qt (PyQt5 / python_qt_binding)',
                          exc_type=ImportError)

from lite6_galo.plan import ExecutorSimulado, Resultado  # noqa: E402
from lite6_galo.rules import O, X, Tabuleiro  # noqa: E402
from lite6_galo.session_log import SessionLog  # noqa: E402


class Espiao(ExecutorSimulado):
    def __init__(self):
        self.planos = []

    def executar(self, plano):
        self.planos.append(plano)
        return super().executar(plano)


@pytest.fixture(scope='module')
def app():
    return gui.QApplication.instance() or gui.QApplication([])


@pytest.fixture
def janela(app, monkeypatch):
    # as caixas de diálogo respondem sozinhas
    monkeypatch.setattr(gui.QMessageBox, 'information', lambda *a, **k: None)
    monkeypatch.setattr(gui.QMessageBox, 'warning', lambda *a, **k: None)
    monkeypatch.setattr(gui.QMessageBox, 'critical', lambda *a, **k: None)
    monkeypatch.setattr(gui.QMessageBox, 'question', lambda *a, **k: gui.QMessageBox.Yes)
    robo = Espiao()
    j = gui.Janela(robo, SessionLog(None), modo=1, pessoa=X)      # o robô joga com O
    j.robo = robo
    yield j
    esperar(j)
    j.close()


def esperar(j, limite=5.0):
    """Espera que a thread do robô acabe (a janela fica 'ocupado' enquanto ele mexe)."""
    fim = time.monotonic() + limite
    while j.ocupado and time.monotonic() < fim:
        gui.QApplication.processEvents()
        time.sleep(0.005)
    gui.QApplication.processEvents()
    assert not j.ocupado


def escrever(j, texto):
    j.entrada.setText(texto)
    j.btn_enviar.click()
    esperar(j)


def estado(j):
    return j.estado.text()


# --------------------------------------------------------------------------- T-07 (a)

def test_jogada_ilegal_escrita_recusada_sem_mexer(janela):
    escrever(janela, 'd4')
    assert 'Recusada' in estado(janela) and 'não existe' in estado(janela)
    assert janela.robo.planos == [] and janela.tab.casas == {}


def test_clicar_casa_ocupada_e_fora_de_vez(janela):
    janela.botoes['b2'].click()                       # a pessoa (X) joga b2
    assert janela.tab.casas == {'b2': X} and janela.vez_do_robo
    janela.botoes['c3'].click()                       # na vez do robô: fora de vez
    assert 'fora de vez' in estado(janela) and janela.robo.planos == []
    janela.btn_robo.click()                           # o robô (O) joga
    esperar(janela)
    assert len(janela.robo.planos) == 1 and janela.robo.planos[0][0].origem == 'o1'
    janela.botoes['b2'].click()                       # casa ocupada
    assert 'ocupada' in estado(janela) and len(janela.robo.planos) == 1


def test_ciclo_aparece_no_registo(janela):
    janela.botoes['b2'].click()
    janela.btn_robo.click()
    esperar(janela)
    assert 'ciclo' in janela.lista.item(0).text()


# --------------------------------------------------------------------------- T-07 (b)

@pytest.mark.parametrize('x, o, pessoa, jogada, anuncio', [
    (['a1', 'b1', 'c3'], ['a2', 'b2'], X, None, 'O robô ganhou!'),            # robô O joga c2
    (['a1', 'b1'], ['a2', 'b2'], X, 'c1', 'Ganhaste! O robô perdeu.'),
    (['a3', 'c3', 'a2', 'b1'], ['b3', 'b2', 'c2', 'a1'], O, None, 'Empate!'),  # robô X joga c1
])
def test_anuncio_dos_tres_desfechos(janela, x, o, pessoa, jogada, anuncio):
    janela.pessoa = pessoa
    janela.marca.setCurrentIndex(0 if pessoa == X else 1)
    janela.tab = Tabuleiro.de_dict({'X': x, 'O': o})
    janela.reserva = gui.Reserva.para(janela.tab)
    janela._atualizar()
    if jogada:
        escrever(janela, jogada)
    else:
        janela.btn_robo.click()
        esperar(janela)
    assert anuncio in estado(janela)
    janela.botoes['c3'].click()                       # depois do fim
    assert 'já terminou' in estado(janela)


# --------------------------------------------------------------------------- T-07 (c)

def test_lugares_vazios_e_reserva_esgotada(janela):
    for lugar in ('o1', 'o2', 'o3'):                  # deixados vazios à mão: só sobra o4
        janela.btn_lugar[lugar].click()
    assert janela.reserva.livres(O) == ['o4']
    janela.botoes['a1'].click()
    janela.btn_robo.click()
    esperar(janela)
    assert janela.robo.planos[-1][0].origem == 'o4'   # saltou os vazios
    janela.botoes['c3'].click()                       # a pessoa joga; o robô já não tem marcas
    assert janela.vez_do_robo and not janela.btn_robo.isEnabled()
    assert 'Reserva de O vazia' in estado(janela)
    n = len(janela.robo.planos)
    janela._robo_joga()                               # mesmo forçando: recusado, sem mexer
    esperar(janela)
    assert 'reserva vazia' in estado(janela) and len(janela.robo.planos) == n


def test_pegar_num_lugar_vazio(janela, monkeypatch):
    janela.btn_lugar['o2'].click()                    # o2 vazio
    janela.botoes['a1'].click()
    monkeypatch.setattr(gui.QInputDialog, 'getItem', lambda *a, **k: ('o2', True))
    janela.btn_pegar.click()
    esperar(janela)
    assert 'o2 da reserva está vazio' in estado(janela) and janela.robo.planos == []
    monkeypatch.setattr(gui.QInputDialog, 'getItem', lambda *a, **k: ('o3', True))
    janela.btn_pegar.click()
    esperar(janela)
    assert janela.robo.planos[0][0].origem == 'o3'


# --------------------------------------------------------------------------- resto

def test_robo_com_X_comeca(janela):
    janela.marca.setCurrentIndex(1)                   # o robô joga com X
    assert janela.pessoa == O and janela.vez_do_robo and janela.casa_robo == 'b2'


def test_arrumar_e_novo_jogo(janela):
    janela.botoes['a1'].click()
    janela.btn_robo.click()
    esperar(janela)
    janela.btn_arrumar.click()
    esperar(janela)
    assert janela.tab.casas == {} and janela.reserva.livres(X) == ['x1', 'x2', 'x3', 'x4', 'x5']
    assert janela.reserva.livres(O) == ['o1', 'o2', 'o3', 'o4']


def test_modo_2_ilegal_tambem_recusada(janela):
    janela.r2.setChecked(True)
    escrever(janela, 'b2')
    escrever(janela, 'b2')
    assert 'ocupada' in estado(janela) and len(janela.robo.planos) == 1


def test_linha_de_comandos(monkeypatch):
    p = gui.construir_parser()
    a = p.parse_args(['--marca-robo', 'x', '--vazios', 'x2'])
    assert a.marca_robo == 'X' and a.vazios == 'x2' and a.pessoa is None


# --------------------------------------------------------------------------- paragem a meio

class ParaAMeio(Espiao):
    """Primeira jogada do robô interrompida (como PARAR com a marca na garra)."""
    def executar(self, plano):
        self.planos.append(plano)
        if len(self.planos) == 1:
            return Resultado(ok=False, moveu=True, motivo='stopped by the operator', passo=0)
        return super(Espiao, self).executar(plano)


def test_recuperar_depois_de_paragem(app, monkeypatch):
    for nome in ('information', 'warning', 'critical'):
        monkeypatch.setattr(gui.QMessageBox, nome, lambda *a, **k: None)
    robo = ParaAMeio()
    j = gui.Janela(robo, SessionLog(None), modo=1, pessoa=X)
    j.botoes['a1'].click()
    j.btn_robo.click()
    esperar(j)
    assert j.incerto and j.interrompida and 'INCERTO' in estado(j)
    # o operador diz: "estava na garra, tirei-a à mão"
    monkeypatch.setattr(gui.QInputDialog, 'getItem',
                        lambda *a, **k: (gui.RECUPERAR['fora'], True))
    j.btn_corrigir.click()
    assert not j.incerto and j.tab.casas == {'a1': X}
    assert 'o1' not in j.reserva.ocupados                     # o lugar ficou vazio
    j.btn_robo.click()
    esperar(j)
    assert robo.planos[-1][0].origem == 'o2'
    j.close()


def test_corrigir_a_mao_mantem_os_lugares_vazios(janela, monkeypatch):
    janela.btn_lugar['o3'].click()                            # o3 vazio à mão
    respostas = iter([('a1', True), ('b2', True)])
    monkeypatch.setattr(gui.QInputDialog, 'getText', lambda *a, **k: next(respostas))
    janela.btn_corrigir.click()
    assert janela.tab.casas == {'a1': X, 'b2': O}
    assert janela.reserva.livres(O) == ['o2', 'o4']           # o1 em jogo, o3 continua vazio
