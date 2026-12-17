"""Paragem com uma marca na garra (gui.py + o contrato do executor do lite6_challenge):
depois de Reativar a janela oferece devolver a marca ao lugar de onde saiu, ou esvaziar à mão.
Sem isto o próximo plano abria a garra em home e a marca caía lá."""
import os
import time

import pytest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
gui = pytest.importorskip('lite6_galo.gui', reason='sem Qt (PyQt5 / python_qt_binding)',
                          exc_type=ImportError)

from lite6_galo.plan import ExecutorSimulado, Resultado  # noqa: E402
from lite6_galo.rules import X  # noqa: E402
from lite6_galo.session_log import SessionLog  # noqa: E402


class GarraComMarca(ExecutorSimulado):
    """Como o ExecutorRobo: a primeira jogada é parada durante o transporte, com a marca na garra;
    enquanto ela lá estiver, executar recusa sem se mexer; devolver_marca põe-na no lugar."""
    def __init__(self):
        self.planos, self.parado, self.marca_na_garra, self.devolvidas = [], False, None, []

    def executar(self, plano):
        self.planos.append(plano)
        if self.marca_na_garra:
            return Resultado(ok=False, moveu=False, motivo='the gripper still holds the mark')
        if len(self.planos) == 1:
            p = plano[0]
            self.marca_na_garra = {'origem': p.origem, 'destino': p.destino, 'passo': 0, 'marca': p.marca}
            self.parado = True
            return Resultado(ok=False, moveu=True, motivo='stopped by the operator', passo=0)
        return super().executar(plano)

    def parar(self, origem=''):
        self.parado = True

    def reativar(self):
        self.parado = False

    def recuar_para_home(self):
        return True, 1.0, 'at home'

    def devolver_marca(self, lugar=None):
        self.devolvidas.append(self.marca_na_garra['origem'])
        self.marca_na_garra = None
        return Resultado(ok=True, moveu=True)

    def garra_esvaziada(self):
        m, self.marca_na_garra = self.marca_na_garra, None
        return m


def esperar(j, limite=5.0):
    fim = time.monotonic() + limite
    while j.ocupado and time.monotonic() < fim:
        gui.QApplication.processEvents()
        time.sleep(0.005)
    gui.QApplication.processEvents()
    assert not j.ocupado


@pytest.fixture
def janela(monkeypatch):
    app = gui.QApplication.instance() or gui.QApplication([])  # noqa: F841
    for nome in ('information', 'warning', 'critical'):
        monkeypatch.setattr(gui.QMessageBox, nome, lambda *a, **k: None)
    robo = GarraComMarca()
    j = gui.Janela(robo, SessionLog(None), modo=1, pessoa=X)
    j.robo = robo
    j.botoes['a1'].click()
    j.btn_robo.click()                       # parada a meio, com a marca O de o1 na garra
    esperar(j)
    assert j.incerto and robo.marca_na_garra['origem'] == 'o1'
    yield j
    j.close()


def test_reativar_e_devolver_acerta_o_tabuleiro(janela, monkeypatch):
    perguntas = []
    monkeypatch.setattr(janela, '_perguntar_devolver',
                        lambda m, motivo='': perguntas.append(m) or 'devolver')
    janela._reativar()
    esperar(janela)
    esperar(janela)                          # a devolução corre depois da reativação
    assert perguntas and janela.robo.devolvidas == ['o1']
    assert not janela.incerto and janela.tab.casas == {'a1': X}
    assert 'o1' in janela.reserva.livres('O')              # a marca voltou ao lugar
    janela.btn_robo.click()
    esperar(janela)
    assert janela.robo.planos[-1][0].origem == 'o1'        # e é a próxima a ser usada


def test_tirada_a_mao_depois_corrigir(janela, monkeypatch):
    monkeypatch.setattr(janela, '_perguntar_devolver', lambda m, motivo='': 'mao')
    janela._reativar()
    esperar(janela)
    assert janela.robo.marca_na_garra is None and janela.incerto
    monkeypatch.setattr(gui.QInputDialog, 'getItem', lambda *a, **k: (gui.RECUPERAR['fora'], True))
    janela.btn_corrigir.click()
    assert not janela.incerto and 'o1' not in janela.reserva.ocupados


def test_agora_nao_o_robo_nao_joga(janela, monkeypatch):
    monkeypatch.setattr(janela, '_perguntar_devolver', lambda m, motivo='': None)
    janela._reativar()
    esperar(janela)
    assert janela.robo.marca_na_garra and 'garra tem a marca' in janela.estado.text()
