"""Interface gráfica do jogo do galo (Qt), por cima do mesmo núcleo que o ``play``.

Usa as funções de ``play.py`` (processar_jogada, processar_arrumacao, criar_executor),
as regras, a IA e o registo da sessão: só muda a forma de jogar.

    ros2 run lite6_galo gui                                   # sem robô (simulado)
    ros2 run lite6_galo gui --robo --garra sim                # Gazebo (lab sim-lite)
    ros2 run lite6_galo gui --robo --garra real --registo-tabuleiro FICH   # robô real

Na janela:
  * tabuleiro como o robô o vê: fila 1 em baixo (do lado do robô), a à esquerda;
  * modo 1 (robô contra pessoa): pões a tua peça À MÃO e clicas na casa; na vez do
    robô, ele mostra a casa que escolheu e só joga quando carregas no botão verde
    (pausa de segurança: mãos fora do tabuleiro);
  * modo 2: clicas na casa e o robô põe lá a peça de quem tem a vez;
  * placar da sessão, registo das jogadas, Arrumar, Novo jogo e Corrigir estado
    (depois de uma falha a meio, quando o estado real ficou incerto).

O robô corre numa thread à parte para a janela continuar a responder. A janela NÃO
para o braço: para isso está a paragem de emergência.
"""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

try:                                    # o Qt do ROS 2 (rqt/RViz) ou o PyQt5 instalado à parte
    from python_qt_binding.QtCore import Qt, QThread, Signal
    from python_qt_binding.QtGui import QFont
    from python_qt_binding.QtWidgets import (QApplication, QButtonGroup, QComboBox, QFrame,
                                             QGridLayout, QHBoxLayout, QInputDialog, QLabel,
                                             QListWidget, QMainWindow, QMessageBox, QPushButton,
                                             QRadioButton, QVBoxLayout, QWidget)
except ImportError:
    from PyQt5.QtCore import Qt, QThread, pyqtSignal as Signal
    from PyQt5.QtGui import QFont
    from PyQt5.QtWidgets import (QApplication, QButtonGroup, QComboBox, QFrame, QGridLayout,
                                 QHBoxLayout, QInputDialog, QLabel, QListWidget, QMainWindow,
                                 QMessageBox, QPushButton, QRadioButton, QVBoxLayout, QWidget)

from lite6_galo.ia import melhor_jogada
from lite6_galo.play import criar_executor, processar_arrumacao, processar_jogada
from lite6_galo.rules import CASAS, Tabuleiro, outra
from lite6_galo.session_log import SessionLog

COR = {'X': '#c0392b', 'O': '#2563eb'}          # as cores das marcas no Gazebo
FUNDO, LINHA, TEXTO, SUAVE = '#f6f3ec', '#3b3b3b', '#1f2937', '#6b7280'
VERDE, AMARELO, VERMELHO = '#15803d', '#b45309', '#b91c1c'

ESTILO = f"""
QMainWindow, QWidget#raiz {{ background: {FUNDO}; }}
QLabel {{ color: {TEXTO}; }}
QLabel#titulo {{ font-size: 22px; font-weight: 700; }}
QLabel#sub {{ color: {SUAVE}; }}
QLabel#estado {{ font-size: 16px; font-weight: 600; padding: 10px 12px; border-radius: 8px;
                 background: white; border: 1px solid #e5e1d8; }}
QFrame#cartao {{ background: white; border: 1px solid #e5e1d8; border-radius: 10px; }}
QPushButton {{ padding: 8px 14px; border-radius: 8px; border: 1px solid #d6d0c4;
               background: white; color: {TEXTO}; font-weight: 600; }}
QPushButton:hover {{ background: #f1ede4; }}
QPushButton:disabled {{ color: #a8a29e; background: #f3f1ec; }}
QPushButton#robo {{ background: {VERDE}; color: white; border: none; font-size: 15px;
                    padding: 12px 16px; }}
QPushButton#robo:disabled {{ background: #a7c4b1; }}
QPushButton#casa {{ border-radius: 0; border: none; background: {FUNDO}; font-size: 58px;
                    font-weight: 800; }}
QPushButton#casa:hover {{ background: #ebe5d8; }}
QPushButton#casa:disabled {{ background: {FUNDO}; }}
QListWidget {{ background: white; border: 1px solid #e5e1d8; border-radius: 8px; color: {TEXTO}; }}
"""


LINHAS = [('a1', 'b1', 'c1'), ('a2', 'b2', 'c2'), ('a3', 'b3', 'c3'), ('a1', 'a2', 'a3'),
          ('b1', 'b2', 'b3'), ('c1', 'c2', 'c3'), ('a1', 'b2', 'c3'), ('c1', 'b2', 'a3')]


def linha_vencedora(tab) -> set:
    """As casas dos 3 em linha (para as realçar), ou vazio."""
    for linha in LINHAS:
        m = {tab.casas.get(c) for c in linha}
        if len(m) == 1 and None not in m:
            return set(linha)
    return set()


class Trabalho(QThread):
    """Corre uma chamada ao robô fora da thread da janela."""
    feito = Signal(object)

    def __init__(self, funcao):
        super().__init__()
        self.funcao = funcao

    def run(self):
        try:
            self.feito.emit(self.funcao())
        except Exception as e:          # mostrado na janela em vez de a matar
            self.feito.emit(e)


class Janela(QMainWindow):
    def __init__(self, executor, log: SessionLog, modo: int = 1, pessoa: str = 'X'):
        super().__init__()
        self.executor, self.log = executor, log
        self.tab = Tabuleiro()
        self.modo, self.pessoa = modo, pessoa
        self.incerto = self.ocupado = False
        self.placar = {'pessoa': 0, 'robo': 0, 'X': 0, 'O': 0, 'empate': 0}
        self.trabalho = None
        self.setWindowTitle('Jogo do Galo · Lite 6')
        self._construir()
        self._novo_jogo(registar=True)

    # ------------------------------------------------------------------ layout
    def _construir(self):
        raiz = QWidget(objectName='raiz')
        self.setCentralWidget(raiz)
        h = QHBoxLayout(raiz)
        h.setContentsMargins(22, 18, 22, 18)
        h.setSpacing(22)

        # -------- esquerda: tabuleiro
        esq = QVBoxLayout()
        titulo = QLabel('Jogo do Galo', objectName='titulo')
        self.sub = QLabel('', objectName='sub')
        esq.addWidget(titulo)
        esq.addWidget(self.sub)
        esq.addSpacing(6)

        grelha = QFrame()
        grelha.setStyleSheet(f'background: {LINHA};')
        g = QGridLayout(grelha)
        g.setSpacing(4)
        g.setContentsMargins(0, 0, 0, 0)
        self.botoes = {}
        for casa in CASAS:
            col, fila = 'abc'.index(casa[0]), int(casa[1])
            b = QPushButton('', objectName='casa')
            b.setFixedSize(118, 118)
            b.setToolTip(casa)
            b.clicked.connect(lambda _=False, c=casa: self._clicar(c))
            g.addWidget(b, 3 - fila, col)            # fila 3 em cima, fila 1 junto ao robô
            self.botoes[casa] = b
        moldura = QHBoxLayout()
        filas = QVBoxLayout()
        for f in '321':
            lbl = QLabel(f, objectName='sub')
            lbl.setAlignment(Qt.AlignCenter)
            filas.addWidget(lbl)
        moldura.addLayout(filas)
        moldura.addWidget(grelha)
        esq.addLayout(moldura)
        colunas = QHBoxLayout()
        colunas.addSpacing(18)
        for c in 'abc':
            lbl = QLabel(c, objectName='sub')
            lbl.setAlignment(Qt.AlignCenter)
            colunas.addWidget(lbl)
        esq.addLayout(colunas)
        robo = QLabel('▲  ROBÔ  ▲', objectName='sub')
        robo.setAlignment(Qt.AlignCenter)
        esq.addWidget(robo)
        esq.addStretch()
        h.addLayout(esq)

        # -------- direita: estado, ações, placar, registo
        dir_ = QVBoxLayout()
        dir_.setSpacing(12)
        self.estado = QLabel('', objectName='estado')
        self.estado.setWordWrap(True)
        self.estado.setMinimumWidth(340)
        dir_.addWidget(self.estado)

        self.btn_robo = QPushButton('', objectName='robo')
        self.btn_robo.clicked.connect(self._robo_joga)
        dir_.addWidget(self.btn_robo)

        cartao = QFrame(objectName='cartao')
        c = QVBoxLayout(cartao)
        linha_modo = QHBoxLayout()
        self.r1 = QRadioButton('Robô contra pessoa')
        self.r2 = QRadioButton('Robô põe as duas')
        grupo = QButtonGroup(self)
        grupo.addButton(self.r1)
        grupo.addButton(self.r2)
        (self.r1 if self.modo == 1 else self.r2).setChecked(True)
        linha_modo.addWidget(self.r1)
        linha_modo.addWidget(self.r2)
        c.addLayout(linha_modo)
        linha_marca = QHBoxLayout()
        linha_marca.addWidget(QLabel('Eu jogo com'))
        self.marca = QComboBox()
        self.marca.addItems(['X (começo)', 'O'])
        self.marca.setCurrentIndex(0 if self.pessoa == 'X' else 1)
        linha_marca.addWidget(self.marca)
        linha_marca.addStretch()
        c.addLayout(linha_marca)
        # com o tabuleiro vazio, mudar o modo ou a marca vale logo; a meio, só no próximo jogo
        self.r1.toggled.connect(self._opcoes_mudaram)
        self.marca.currentIndexChanged.connect(self._opcoes_mudaram)
        botoes = QHBoxLayout()
        self.btn_novo = QPushButton('Novo jogo')
        self.btn_novo.setToolTip('Começa outro jogo sem mexer o robô: repõe as peças à mão antes')
        self.btn_novo.clicked.connect(self._pedir_novo)
        self.btn_arrumar = QPushButton('Arrumar')
        self.btn_arrumar.setToolTip('O robô devolve todas as peças à reserva e começa outro jogo')
        self.btn_arrumar.clicked.connect(self._arrumar)
        self.btn_corrigir = QPushButton('Corrigir estado…')
        self.btn_corrigir.setToolTip('Diz onde estão as peças depois de uma falha')
        self.btn_corrigir.clicked.connect(self._corrigir)
        for b in (self.btn_novo, self.btn_arrumar, self.btn_corrigir):
            botoes.addWidget(b)
        c.addLayout(botoes)
        dir_.addWidget(cartao)

        self.lbl_placar = QLabel('')
        self.lbl_placar.setTextFormat(Qt.RichText)
        cart2 = QFrame(objectName='cartao')
        QVBoxLayout(cart2).addWidget(self.lbl_placar)
        dir_.addWidget(cart2)

        dir_.addWidget(QLabel('Registo', objectName='sub'))
        self.lista = QListWidget()
        self.lista.setMinimumHeight(170)
        dir_.addWidget(self.lista, 1)
        aviso = QLabel('Para parar o braço: paragem de emergência.', objectName='sub')
        dir_.addWidget(aviso)
        h.addLayout(dir_, 1)

        self.setStyleSheet(ESTILO)

    # ------------------------------------------------------------------ estado do jogo
    @property
    def vez_do_robo(self) -> bool:
        return (self.modo == 1 and not self.tab.terminado() and not self.incerto
                and self.tab.vez != self.pessoa)

    def _texto_estado(self) -> tuple[str, str]:
        if self.ocupado:
            return 'O robô está a mexer-se… mãos fora do tabuleiro.', AMARELO
        if self.incerto:
            return 'Estado INCERTO depois de uma falha: confirma o tabuleiro e usa "Corrigir estado".', VERMELHO
        if self.tab.terminado():
            v = self.tab.vencedor()
            if v and self.modo == 1:
                return ('Ganhaste!' if v == self.pessoa else 'O robô ganhou.') + \
                    '  Arrumar ou Novo jogo.', VERDE if v == self.pessoa else TEXTO
            return f'{self.tab.mensagem_fim()}  Arrumar ou Novo jogo.', TEXTO
        if self.vez_do_robo:
            return f'Vez do robô ({self.tab.vez}): vai jogar em {self.casa_robo}. ' \
                   'Tira as mãos do tabuleiro e carrega no botão verde.', TEXTO
        if self.modo == 1:
            return f'A tua vez ({self.pessoa}): põe a tua peça (a próxima da tua fila) e ' \
                   'clica na casa.', TEXTO
        return f'Vez de {self.tab.vez}: clica numa casa e o robô põe lá a peça.', TEXTO

    def _atualizar(self):
        self.casa_robo = melhor_jogada(self.tab) if self.vez_do_robo else None
        vencedoras = linha_vencedora(self.tab)
        for casa, b in self.botoes.items():
            m = self.tab.casas.get(casa)
            b.setText(m or '')
            fundo, cor = FUNDO, COR.get(m, SUAVE)
            if casa in vencedoras:
                fundo = '#fde68a'
            if casa == self.casa_robo and not self.ocupado:    # a casa que o robô vai jogar
                fundo, cor = '#dcfce7', COR[self.tab.vez]
                b.setText(self.tab.vez)
            b.setStyleSheet(f'QPushButton {{ background: {fundo}; color: {cor}; border: none; '
                            f'border-radius: 0; font-size: 58px; font-weight: 800; }}'
                            f'QPushButton:hover:enabled {{ background: #ebe5d8; }}')
            livre = casa not in self.tab.casas
            b.setEnabled(livre and not self.ocupado and not self.incerto
                         and not self.tab.terminado() and not self.vez_do_robo)
        texto, cor = self._texto_estado()
        self.estado.setText(texto)
        self.estado.setStyleSheet(f'color: {cor};')
        self.btn_robo.setVisible(self.vez_do_robo)
        self.btn_robo.setEnabled(not self.ocupado)
        self.btn_robo.setText(f'▶  Robô joga em {self.casa_robo}  (mãos fora)' if self.casa_robo else '')
        for b in (self.btn_novo, self.btn_arrumar, self.r1, self.r2, self.marca):
            b.setEnabled(not self.ocupado)
        self.btn_arrumar.setEnabled(not self.ocupado and not self.incerto and bool(self.tab.casas))
        self.btn_corrigir.setEnabled(not self.ocupado)
        self.marca.setEnabled(not self.ocupado and self.r1.isChecked())
        nome = getattr(self.executor, 'nome', '?')
        self.sub.setText(f'{"Robô contra pessoa" if self.modo == 1 else "O robô põe as duas marcas"}'
                         f'  ·  executor: {nome}')
        p = self.placar
        if self.modo == 1:
            self.lbl_placar.setText(
                f'<b>Placar da sessão</b><br>'
                f'<span style="font-size:20px">Tu <b>{p["pessoa"]}</b> &nbsp;·&nbsp; '
                f'Robô <b>{p["robo"]}</b> &nbsp;·&nbsp; Empates <b>{p["empate"]}</b></span>')
        else:
            self.lbl_placar.setText(
                f'<b>Placar da sessão</b><br><span style="font-size:20px">'
                f'<span style="color:{COR["X"]}">X <b>{p["X"]}</b></span> &nbsp;·&nbsp; '
                f'<span style="color:{COR["O"]}">O <b>{p["O"]}</b></span> &nbsp;·&nbsp; '
                f'Empates <b>{p["empate"]}</b></span>')

    def _anotar(self, texto: str):
        self.lista.insertItem(0, texto)

    def _contar_fim(self):
        if not self.tab.terminado():
            return
        v = self.tab.vencedor()
        if v is None:
            self.placar['empate'] += 1
        elif self.modo == 1:
            self.placar['pessoa' if v == self.pessoa else 'robo'] += 1
        else:
            self.placar[v] += 1
        self._anotar(f'Fim: {self.tab.mensagem_fim()}')
        self.log.registar('placar', modo=self.modo, pessoa=self.pessoa if self.modo == 1 else None,
                          resultado=self.tab.resultado(), placar=dict(self.placar))

    # ------------------------------------------------------------------ ações
    def _ler_opcoes(self):
        self.modo = 1 if self.r1.isChecked() else 2
        self.pessoa = 'X' if self.marca.currentIndex() == 0 else 'O'

    def _opcoes_mudaram(self, *_):
        if not self.tab.casas and not self.ocupado and not self.incerto:
            self._novo_jogo()
        else:
            self.marca.setEnabled(self.r1.isChecked())

    def _novo_jogo(self, registar=True):
        self._ler_opcoes()
        self.tab, self.incerto = Tabuleiro(), False
        if registar:
            self.log.registar('comando', comando='modo', modo=self.modo,
                              pessoa=self.pessoa if self.modo == 1 else None,
                              robo=outra(self.pessoa) if self.modo == 1 else None)
        self._atualizar()

    def _pedir_novo(self):
        if self.tab.casas and QMessageBox.question(
                self, 'Novo jogo',
                'O robô assume que o tabuleiro está vazio e as peças na reserva por ordem '
                '(x1…x5, o1…o4). Já as repuseste à mão?') != QMessageBox.Yes:
            return
        self.log.registar('estado', origem='novo', estado={})
        self._anotar('Novo jogo')
        self._novo_jogo()

    def _clicar(self, casa: str):
        if self.ocupado or self.incerto or self.vez_do_robo or casa in self.tab.casas:
            return
        if self.modo == 1:              # a pessoa já pôs a peça à mão
            d = processar_jogada(self.tab, casa, self.executor, self.log, quem='pessoa', manual=True)
            self._depois(d, f'Tu ({self.pessoa}) em {casa}')
        else:
            marca = self.tab.vez
            self._no_robo(lambda: processar_jogada(self.tab, casa, self.executor, self.log),
                          f'Robô pôs {marca} em {casa}')

    def _robo_joga(self):
        if self.ocupado or not self.vez_do_robo or not self.casa_robo:
            return
        casa, marca = self.casa_robo, self.tab.vez
        self._no_robo(lambda: processar_jogada(self.tab, casa, self.executor, self.log, quem='robô'),
                      f'Robô ({marca}) em {casa}')

    def _arrumar(self):
        n = len(self.tab.casas)
        self._no_robo(lambda: processar_arrumacao(self.tab, self.executor, self.log),
                      f'Arrumado: {n} peças de volta à reserva', arrumar=True)

    def _no_robo(self, funcao, descricao: str, arrumar: bool = False):
        self.ocupado = True
        self._atualizar()
        self.trabalho = Trabalho(funcao)
        self.trabalho.feito.connect(lambda d: self._fim_robo(d, descricao, arrumar))
        self.trabalho.start()

    def _fim_robo(self, d, descricao: str, arrumar: bool):
        self.ocupado = False
        if isinstance(d, Exception):
            self._anotar(f'ERRO: {d}')
            QMessageBox.critical(self, 'Erro', str(d))
            self._atualizar()
            return
        if arrumar and d.aceite:
            self._anotar(descricao)
            self._novo_jogo()
            return
        self._depois(d, descricao)

    def _depois(self, d, descricao: str):
        if d.aceite:
            self.tab = d.tabuleiro
            self._anotar(descricao)
            self._contar_fim()
        elif d.incerto:
            self.incerto = True
            self._anotar(f'FALHA: {d.motivo}')
            QMessageBox.warning(self, 'Falha durante o movimento',
                                f'{d.motivo}\n\nO estado real do tabuleiro é INCERTO. Confirma onde '
                                'estão as peças e usa "Corrigir estado".')
        else:
            self._anotar(f'Recusada: {d.motivo}')
            if d.plano:                 # recusada pelo planeamento: o robô não se moveu
                QMessageBox.information(self, 'Jogada recusada',
                                        f'{d.motivo}\n\nO robô não se moveu.')
        self._atualizar()

    def _corrigir(self):
        atual = self.tab.para_dict() if not self.incerto else {}
        xs, ok = QInputDialog.getText(self, 'Corrigir estado', 'Casas com X (ex.: a1,b2):',
                                      text=','.join(atual.get('X', [])))
        if not ok:
            return
        os_, ok = QInputDialog.getText(self, 'Corrigir estado', 'Casas com O (ex.: c3):',
                                       text=','.join(atual.get('O', [])))
        if not ok:
            return
        lista = lambda s: [c.strip().lower() for c in s.split(',') if c.strip()]
        try:
            self.tab = Tabuleiro.de_dict({'X': lista(xs), 'O': lista(os_)})
        except ValueError as e:
            QMessageBox.warning(self, 'Estado inválido', str(e))
            return
        self.incerto = False
        self.log.registar('estado', origem='gui', estado=self.tab.para_dict())
        self._anotar(f'Estado corrigido: X {lista(xs)}  O {lista(os_)}')
        self._atualizar()

    def closeEvent(self, ev):
        if self.ocupado:
            QMessageBox.warning(self, 'Robô a mexer-se', 'Espera que o robô acabe o movimento.')
            ev.ignore()
            return
        ev.accept()


def construir_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog='gui', description='Jogo do galo com o Lite 6, em janela.')
    p.add_argument('--modo', type=int, choices=(1, 2), default=1)
    p.add_argument('--pessoa', type=str.upper, choices=('X', 'O'), default='X')
    p.add_argument('--robo', action='store_true', help='executa no robô (Gazebo ou real)')
    p.add_argument('--registo-tabuleiro', default=None, metavar='FICH')
    p.add_argument('--garra', default='sim', choices=('sim', 'real', 'nenhuma'))
    p.add_argument('--logs', default=os.path.expanduser('~/shared/logs'),
                   help='pasta dos registos (por defeito ~/shared/logs, que é robotica/shared/logs)')
    return p


def main(argv=None) -> int:
    args = construir_parser().parse_args(argv)
    app = QApplication(sys.argv[:1])
    app.setFont(QFont('Sans Serif', 11))
    executor = criar_executor(args)          # com --robo liga ao robô antes de abrir a janela
    Path(args.logs).mkdir(parents=True, exist_ok=True)
    with SessionLog(args.logs) as log:
        log.registar('inicio', executor=executor.nome, modo='gui', estado={})
        janela = Janela(executor, log, args.modo, args.pessoa)
        janela.resize(920, 600)
        janela.show()
        return app.exec_() if hasattr(app, 'exec_') else app.exec()


if __name__ == '__main__':
    sys.exit(main())
