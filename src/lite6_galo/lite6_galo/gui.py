"""Interface gráfica do jogo do galo (Qt), por cima do mesmo núcleo que o ``play``.

Usa as funções de ``play.py`` (processar_jogada, processar_arrumacao, criar_executor),
as regras, a IA e o registo da sessão: só muda a forma de jogar.

    ros2 run lite6_galo gui                                   # sem robô (simulado)
    ros2 run lite6_galo gui --robo --garra sim                # Gazebo (lab sim-lite)
    ros2 run lite6_galo gui --robo --garra real --registo-tabuleiro FICH   # robô real

Na janela:
  * tabuleiro como o robô o vê: fila 1 em baixo (do lado do robô), a à esquerda;
  * modo 1 (robô contra pessoa): escolhe-se com que marca joga o robô; pões a tua
    peça À MÃO e clicas na casa (ou escreves a jogada); na vez do robô, ele mostra a
    casa que escolheu e só joga quando carregas no botão verde (pausa de segurança);
  * modo 2: clicas na casa e o robô põe lá a peça de quem tem a vez;
  * caixa "Jogada": escreve-se a jogada (b2, d4, ...). Uma jogada ilegal (casa
    ocupada ou inexistente, fora de vez, depois do fim) é RECUSADA com o motivo e o
    robô não se mexe (FR-06, T-07 a). Clicar numa casa ocupada também é recusado;
  * reservas (FR-05): os lugares x1..x5 e o1..o4 são botões: clicar marca um lugar
    como vazio (deixado vazio à mão) ou de novo ocupado. O robô tira do primeiro
    lugar ocupado; sem marcas, "reserva vazia" sem movimento. "Pegar em…" pede a
    preensão num lugar escolhido (recusada se estiver vazio: T-07 c);
  * anúncio do fim do ponto de vista do robô (vitória, derrota, empate: T-07 b),
    placar, registo, tempo de ciclo de cada jogada do robô (T-06), Arrumar, Novo
    jogo e Corrigir estado (depois de uma falha a meio, quando o estado ficou incerto).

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
    from python_qt_binding.QtGui import QFont, QKeySequence
    from python_qt_binding.QtWidgets import QShortcut
    from python_qt_binding.QtWidgets import (QApplication, QButtonGroup, QComboBox, QFrame,
                                             QGridLayout, QHBoxLayout, QInputDialog, QLabel,
                                             QLineEdit, QListWidget, QMainWindow, QMessageBox,
                                             QPushButton, QRadioButton, QVBoxLayout, QWidget)
except ImportError:
    from PyQt5.QtCore import Qt, QThread, pyqtSignal as Signal
    from PyQt5.QtGui import QFont, QKeySequence
    from PyQt5.QtWidgets import QShortcut
    from PyQt5.QtWidgets import (QApplication, QButtonGroup, QComboBox, QFrame, QGridLayout,
                                 QHBoxLayout, QInputDialog, QLabel, QLineEdit, QListWidget,
                                 QMainWindow, QMessageBox, QPushButton, QRadioButton, QVBoxLayout,
                                 QWidget)

from lite6_galo.ia import melhor_jogada
import time

from lite6_galo.play import (AVISO_GARRA, RECUPERAR, anuncio_fim, criar_executor, pode_recuperar,
                             processar_arrumacao, processar_jogada, recuperar)
from lite6_galo.reserva import Reserva, ler_lugares, lugares
from lite6_galo.rules import CASAS, MARCAS, Tabuleiro, outra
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
QPushButton#parar {{ background: {VERMELHO}; color: white; border: none; font-size: 17px;
                     font-weight: 800; padding: 12px 16px; }}
QPushButton#parar:disabled {{ background: #e7b4b4; }}
QPushButton#casa {{ border-radius: 0; border: none; background: {FUNDO}; font-size: 58px;
                    font-weight: 800; }}
QPushButton#casa:hover {{ background: #ebe5d8; }}
QPushButton#casa:disabled {{ background: {FUNDO}; }}
QPushButton#lugar {{ padding: 4px 0; min-width: 38px; font-weight: 700; }}
QLineEdit {{ padding: 7px 10px; border-radius: 8px; border: 1px solid #d6d0c4; background: white;
             color: {TEXTO}; font-size: 15px; }}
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
        self.reserva = Reserva()
        self.modo, self.pessoa = modo, pessoa
        self.incerto = self.ocupado = False
        self.interrompida = None        # plano da jogada que ficou a meio (paragem ou falha)
        self.aviso = None               # (texto, cor) da última recusa, mostrado até à ação seguinte
        self.t_pessoa = None            # quando entrou a última jogada da pessoa (T-06)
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
        self.btn_robo.clicked.connect(lambda: self._robo_joga())   # clicked traz um bool
        dir_.addWidget(self.btn_robo)

        # FR-08: paragem do operador. Funciona a qualquer momento (o robô corre noutra thread) e o
        # robô fica parado até "Reativar"; atalho: tecla Esc, em qualquer parte da janela.
        linha_paragem = QHBoxLayout()
        self.btn_parar = QPushButton('■  PARAR', objectName='parar')
        self.btn_parar.clicked.connect(self._parar)
        self.btn_reativar = QPushButton('Reativar e voltar a home')
        self.btn_reativar.clicked.connect(self._reativar)
        linha_paragem.addWidget(self.btn_parar, 2)
        linha_paragem.addWidget(self.btn_reativar, 1)
        dir_.addLayout(linha_paragem)
        self.tem_paragem = hasattr(self.executor, 'parar')
        for b in (self.btn_parar, self.btn_reativar):
            b.setVisible(self.tem_paragem)
        if self.tem_paragem:
            self.atalho_parar = QShortcut(QKeySequence(Qt.Key_Escape), self)
            self.atalho_parar.setContext(Qt.ApplicationShortcut)
            self.atalho_parar.activated.connect(self._parar)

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
        linha_marca.addWidget(QLabel('O robô joga com'))
        self.marca = QComboBox()
        self.marca.addItems(['O (a pessoa começa)', 'X (o robô começa)'])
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

        # -------- escrever uma jogada (também as ilegais: T-07 a)
        linha_jogada = QHBoxLayout()
        self.entrada = QLineEdit()
        self.entrada.setPlaceholderText('Jogada (ex.: b2) e Enter')
        self.entrada.returnPressed.connect(self._enviar)
        self.btn_enviar = QPushButton('Enviar')
        self.btn_enviar.clicked.connect(self._enviar)
        linha_jogada.addWidget(self.entrada, 1)
        linha_jogada.addWidget(self.btn_enviar)
        dir_.addLayout(linha_jogada)

        # -------- reservas (FR-05): um botão por lugar; clicar = vazio / ocupado
        cart_res = QFrame(objectName='cartao')
        r = QVBoxLayout(cart_res)
        r.setSpacing(6)
        topo = QHBoxLayout()
        topo.addWidget(QLabel('<b>Reservas</b>  <span style="color:#6b7280">'
                              '(clica num lugar deixado vazio à mão)</span>'))
        topo.addStretch()
        self.btn_pegar = QPushButton('Pegar em…')
        self.btn_pegar.setToolTip('Pedido de preensão num lugar escolhido (recusado se estiver vazio)')
        self.btn_pegar.clicked.connect(self._pegar)
        topo.addWidget(self.btn_pegar)
        r.addLayout(topo)
        self.btn_lugar = {}
        for m in MARCAS:
            fila = QHBoxLayout()
            fila.addWidget(QLabel(f'<b style="color:{COR[m]}">{m}</b>'))
            for lugar in lugares(m):
                b = QPushButton(lugar, objectName='lugar')
                b.clicked.connect(lambda _=False, l=lugar: self._alternar_lugar(l))
                fila.addWidget(b)
                self.btn_lugar[lugar] = b
            fila.addStretch()
            r.addLayout(fila)
        dir_.addWidget(cart_res)

        self.lbl_placar = QLabel('')
        self.lbl_placar.setTextFormat(Qt.RichText)
        cart2 = QFrame(objectName='cartao')
        QVBoxLayout(cart2).addWidget(self.lbl_placar)
        dir_.addWidget(cart2)

        dir_.addWidget(QLabel('Registo', objectName='sub'))
        self.lista = QListWidget()
        self.lista.setMinimumHeight(170)
        dir_.addWidget(self.lista, 1)
        aviso = QLabel('PARAR (ou Esc) corta o movimento; a paragem de emergência fica como último '
                       'recurso.', objectName='sub')
        aviso.setWordWrap(True)
        dir_.addWidget(aviso)
        h.addLayout(dir_, 1)

        self.setStyleSheet(ESTILO)

    # ------------------------------------------------------------------ estado do jogo
    @property
    def vez_do_robo(self) -> bool:
        return (self.modo == 1 and not self.tab.terminado() and not self.incerto
                and self.tab.vez != self.pessoa)

    def _texto_estado(self) -> tuple[str, str]:
        if getattr(self, 'tem_paragem', False) and getattr(self.executor, 'parado', False):
            return ('PARADO pelo operador. O robô não se mexe até carregares em "Reativar e voltar '
                    'a home". Se a garra tiver uma marca, tira-a à mão agora. Depois diz onde ficou '
                    'a marca ("Corrigir estado…").'), VERMELHO
        if self.ocupado:
            return 'O robô está a mexer-se… mãos fora do tabuleiro.', AMARELO
        m = self._marca_na_garra()
        if m:
            return (f'A garra tem a marca {m.get("marca") or ""} tirada de {m["origem"]}: devolve-a '
                    f'("Corrigir estado…" → devolver) ou tira-a à mão. Até lá o robô não joga.'), VERMELHO
        if self.incerto:
            return ('Estado INCERTO: a jogada ficou a meio. Garra vazia? Depois diz onde ficou a '
                    'marca em "Corrigir estado…".'), VERMELHO
        if self.aviso:
            return self.aviso
        if self.tab.terminado():
            v = self.tab.vencedor()
            texto = anuncio_fim(self.tab, self.pessoa if self.modo == 1 else None)
            cor = VERDE if (self.modo == 1 and v == self.pessoa) else TEXTO
            return f'{texto}  Arrumar ou Novo jogo.', cor
        if self.vez_do_robo and not self.reserva.livres(self.tab.vez):
            return (f'Reserva de {self.tab.vez} vazia: o robô não tem com que jogar. '
                    'Repõe marcas (clica nos lugares) ou Arrumar / Novo jogo.', VERMELHO)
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
            # clicáveis mesmo ocupadas, fora de vez ou depois do fim: a jogada é RECUSADA
            # com o motivo (T-07 a); só se bloqueiam com o robô a mexer ou o estado incerto
            b.setEnabled(not self.ocupado and not self.incerto)
        texto, cor = self._texto_estado()
        self.estado.setText(texto)
        self.estado.setStyleSheet(f'color: {cor};')
        self.btn_robo.setVisible(self.vez_do_robo)
        self.btn_robo.setEnabled(not self.ocupado and bool(self.reserva.livres(self.tab.vez)))
        livre = not self.ocupado and not self.incerto
        self.entrada.setEnabled(livre)
        self.btn_enviar.setEnabled(livre)
        self.btn_pegar.setEnabled(livre and not self.tab.terminado()
                                  and (self.vez_do_robo or self.modo == 2))
        for lugar, b in self.btn_lugar.items():
            cheio = lugar in self.reserva.ocupados
            m = lugar[0].upper()
            b.setStyleSheet(f'QPushButton {{ background: {COR[m] if cheio else "white"}; '
                            f'color: {"white" if cheio else "#a8a29e"}; '
                            f'border: 1px solid {COR[m] if cheio else "#d6d0c4"}; }}')
            b.setToolTip(f'{lugar}: {"com marca" if cheio else "vazio"} (clica para mudar)')
            b.setEnabled(livre)
        self.btn_robo.setText(f'▶  Robô joga em {self.casa_robo}  (mãos fora)' if self.casa_robo else '')
        for b in (self.btn_novo, self.btn_arrumar, self.r1, self.r2, self.marca):
            b.setEnabled(not self.ocupado)
        self.btn_arrumar.setEnabled(not self.ocupado and not self.incerto and bool(self.tab.casas))
        self.btn_corrigir.setEnabled(not self.ocupado)
        parado = self.tem_paragem and getattr(self.executor, 'parado', False)
        self.btn_parar.setEnabled(self.tem_paragem and not parado)
        self.btn_reativar.setEnabled(self.tem_paragem and parado and not self.ocupado)
        if parado and not self.ocupado:         # nada se mexe até reativar
            for b in (self.btn_robo, self.btn_arrumar, self.btn_pegar, self.btn_enviar, self.entrada,
                      *self.botoes.values()):
                b.setEnabled(False)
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
        self._anotar(f'Fim: {anuncio_fim(self.tab, self.pessoa if self.modo == 1 else None)}')
        self.log.registar('placar', modo=self.modo, pessoa=self.pessoa if self.modo == 1 else None,
                          resultado=self.tab.resultado(), placar=dict(self.placar))

    # ------------------------------------------------------------------ ações
    def _ler_opcoes(self):
        self.modo = 1 if self.r1.isChecked() else 2
        self.pessoa = 'X' if self.marca.currentIndex() == 0 else 'O'     # a outra é a do robô

    def _opcoes_mudaram(self, *_):
        if not self.tab.casas and not self.ocupado and not self.incerto:
            self._novo_jogo()
        else:
            self.marca.setEnabled(self.r1.isChecked())

    def _novo_jogo(self, registar=True):
        self._ler_opcoes()
        self.tab, self.incerto, self.aviso, self.t_pessoa = Tabuleiro(), False, None, None
        self.interrompida = None
        self.reserva = Reserva()
        if registar:
            self.log.registar('comando', comando='modo', modo=self.modo,
                              pessoa=self.pessoa if self.modo == 1 else None,
                              robo=outra(self.pessoa) if self.modo == 1 else None,
                              reserva=self.reserva.para_dict())
        self._atualizar()

    def _pedir_novo(self):
        if self.tab.casas and QMessageBox.question(
                self, 'Novo jogo',
                'O robô assume que o tabuleiro está vazio e as reservas cheias '
                '(x1…x5, o1…o4). Já repuseste as peças à mão? (Lugares que fiquem vazios '
                'marcam-se depois a clicar neles.)') != QMessageBox.Yes:
            return
        self.log.registar('estado', origem='novo', estado={})
        self._anotar('Novo jogo')
        self._novo_jogo()

    def _clicar(self, casa: str):
        self._jogar(casa)

    def _enviar(self):
        texto = self.entrada.text().strip()
        if texto:
            self.entrada.clear()
            self._jogar(texto)

    def _jogar(self, texto: str):
        """Uma jogada escrita ou clicada. Tudo passa por processar_jogada: as ilegais
        são recusadas com o motivo e o executor nunca é chamado (FR-06)."""
        if self.ocupado or self.incerto:
            return
        self.aviso = None
        if self.modo == 1:              # a pessoa já pôs a peça à mão
            d = processar_jogada(self.tab, texto, self.executor, self.log, quem='pessoa',
                                 manual=True, reserva=self.reserva, pessoa=self.pessoa)
            if d.aceite:
                self.t_pessoa = time.monotonic()
            self._depois(d, f'Tu ({self.pessoa}) em {d.jogada.casa if d.jogada else texto}')
        else:
            marca = self.tab.vez
            self._no_robo(lambda: processar_jogada(self.tab, texto, self.executor, self.log,
                                                   reserva=self.reserva),
                          f'Robô pôs {marca} em {texto}')

    def _robo_joga(self, origem: str | None = None):
        if self.ocupado or not self.vez_do_robo or not self.casa_robo:
            return
        self.aviso = None
        casa, marca, t0 = self.casa_robo, self.tab.vez, self.t_pessoa
        self._no_robo(lambda: processar_jogada(self.tab, casa, self.executor, self.log,
                                               quem='robô', reserva=self.reserva,
                                               origem=origem, t_inicio=t0),
                      f'Robô ({marca}) em {casa}' + (f' (de {origem})' if origem else ''))

    def _pegar(self):
        """Pedido explícito de preensão num lugar (T-07 c): recusado se estiver vazio."""
        if self.ocupado or self.incerto or self.tab.terminado():
            return
        marca = self.tab.vez
        opcoes = lugares(marca)
        lugar, ok = QInputDialog.getItem(self, 'Pegar em…',
                                         f'Lugar da reserva de {marca} de onde o robô pega:',
                                         opcoes, 0, False)
        if not ok:
            return
        if self.modo == 1:
            self._robo_joga(origem=lugar)
        else:
            casa, ok = QInputDialog.getText(self, 'Pegar em…', f'Casa onde pousar o {marca}:')
            if not ok or not casa.strip():
                return
            self.aviso = None
            self._no_robo(lambda: processar_jogada(self.tab, casa.strip(), self.executor, self.log,
                                                   reserva=self.reserva, origem=lugar),
                          f'Robô pôs {marca} em {casa.strip()} (de {lugar})')

    def _alternar_lugar(self, lugar: str):
        """Declara um lugar como vazio (marca tirada à mão) ou de novo com marca."""
        if self.ocupado or self.incerto:
            return
        self.aviso = None
        if lugar in self.reserva.ocupados:
            self.reserva.retirar(lugar)
            acao, texto = 'vazio', f'Reserva: {lugar} vazio'
        else:
            self.reserva.repor(lugar)
            acao, texto = 'repor', f'Reserva: {lugar} com marca'
        self.log.registar('reserva', comando=acao, lugares=[lugar],
                          reserva=self.reserva.para_dict())
        self._anotar(texto)
        self._atualizar()

    def _arrumar(self):
        n = len(self.tab.casas)
        self.aviso = None
        self._no_robo(lambda: processar_arrumacao(self.tab, self.executor, self.log, self.reserva),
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
            reserva = self.reserva           # a arrumação já pôs as marcas nos lugares vazios
            self._novo_jogo()
            self.reserva = reserva
            self._atualizar()
            return
        self._depois(d, descricao)

    def _depois(self, d, descricao: str):
        if d.aceite:
            self.tab = d.tabuleiro
            if d.tempos and 'ciclo_s' in d.tempos:
                descricao += (f'  ·  ciclo {d.tempos["ciclo_s"]:.1f} s '
                              f'(robô {d.tempos["execucao_s"]:.1f} s)')
            self._anotar(descricao)
            self._contar_fim()
        elif d.incerto:
            self.incerto = True
            self.interrompida = d.plano if pode_recuperar(d.plano) else None
            self._anotar(f'FALHA: {d.motivo}')
            if self._marca_na_garra() and not getattr(self.executor, 'parado', False):
                self._atualizar()
                self._oferecer_devolver(d.motivo)       # falha: o robô já recuou para home
                return
            QMessageBox.warning(self, 'Jogada interrompida',
                                f'{d.motivo}\n\nO estado real do tabuleiro é INCERTO.\n\n'
                                f'{AVISO_GARRA}\n\nDepois usa "Corrigir estado…" para dizer onde '
                                'ficou a marca.')
        else:
            self._anotar(f'Recusada: {d.motivo}')
            self.aviso = (f'Recusada: {d.motivo}. O robô não se moveu.', VERMELHO)
            if d.plano:                 # recusada pelo planeamento: o robô não se moveu
                QMessageBox.information(self, 'Jogada recusada',
                                        f'{d.motivo}\n\nO robô não se moveu.')
        self._atualizar()

    def _parar(self):
        """FR-08: corta o movimento em curso (< 1 s) e fica parado até Reativar."""
        self.executor.parar('GUI')
        self._anotar('PARAGEM do operador')
        self._atualizar()

    def _reativar(self):
        def tarefa():
            self.executor.reativar()
            return self.executor.recuar_para_home()
        self.ocupado = True
        self._atualizar()
        self.trabalho = Trabalho(tarefa)
        self.trabalho.feito.connect(self._fim_reativar)
        self.trabalho.start()

    def _fim_reativar(self, r):
        self.ocupado = False
        if isinstance(r, Exception):
            self._anotar(f'ERRO a reativar: {r}')
        else:
            ok, dt, msg = r
            self._anotar(f'Reativado; home: {msg} ({dt:.1f} s)' if ok else f'Reativado; home FALHOU: {msg}')
            if ok and self._marca_na_garra():
                self._atualizar()
                self._oferecer_devolver('Reativado depois de uma paragem.')
                return
        self._atualizar()

    # -- marca que ficou na garra (paragem ou falha a meio do transporte) --------------------
    def _marca_na_garra(self):
        return getattr(self.executor, 'marca_na_garra', None)

    def _oferecer_devolver(self, motivo: str = ''):
        """A garra ainda tem a marca: o robô devolve-a ao lugar de onde a tirou, ou o operador
        tira-a à mão. Sem isto o próximo plano abria a garra em home e a marca caía lá."""
        m = self._marca_na_garra()
        if not m:
            return
        escolha = self._perguntar_devolver(m, motivo)
        if escolha == 'devolver':
            self._devolver()
        elif escolha == 'mao':
            self.executor.garra_esvaziada()
            self.log.registar('comando', comando='garra_esvaziada', marca=m)
            self._anotar(f'Marca de {m["origem"]} tirada da garra à mão: diz onde ficou em "Corrigir estado…"')
            self._atualizar()

    def _perguntar_devolver(self, m, motivo: str = '') -> str | None:
        """'devolver', 'mao' ou None (agora não)."""
        caixa = QMessageBox(self)
        caixa.setIcon(QMessageBox.Warning)
        caixa.setWindowTitle('Marca na garra')
        caixa.setText(f'{motivo}\n\nA garra tem a marca {m.get("marca") or ""} tirada de '
                      f'{m["origem"]}.'.strip())
        b_dev = caixa.addButton(f'Devolver a {m["origem"]}', QMessageBox.AcceptRole)
        b_mao = caixa.addButton('Já a tirei à mão', QMessageBox.DestructiveRole)
        caixa.addButton('Agora não', QMessageBox.RejectRole)
        caixa.exec_() if hasattr(caixa, 'exec_') else caixa.exec()
        return {id(b_dev): 'devolver', id(b_mao): 'mao'}.get(id(caixa.clickedButton()))

    def _devolver(self):
        m = self._marca_na_garra()
        self.ocupado = True
        self._atualizar()
        self.trabalho = Trabalho(self.executor.devolver_marca)
        self.trabalho.feito.connect(lambda r: self._fim_devolver(r, m))
        self.trabalho.start()

    def _fim_devolver(self, r, m):
        self.ocupado = False
        if isinstance(r, Exception):
            self._anotar(f'ERRO a devolver a marca: {r}')
            QMessageBox.critical(self, 'Erro', str(r))
        elif r.ok:
            self.log.registar('devolver', marca=m, resultado={'ok': r.ok, 'motivo': r.motivo},
                              robo=r.robo)
            self._anotar(f'Marca devolvida a {m["origem"]}')
            # jogada interrompida: a marca está outra vez no lugar de onde saiu
            if self.incerto and self.interrompida and self.interrompida[0].origem == m['origem']:
                self.tab = recuperar(self.tab, self.interrompida, self.reserva, 'reserva', self.log)
                self.incerto, self.interrompida, self.aviso = False, None, None
                self._anotar(f'Recuperado: {RECUPERAR["reserva"]}')
            elif self.incerto:
                QMessageBox.information(self, 'Marca devolvida',
                                        f'A marca voltou a {m["origem"]}. Confirma o tabuleiro em '
                                        '"Corrigir estado…".')
        else:
            self._anotar(f'Devolver FALHOU: {r.motivo}')
            QMessageBox.warning(self, 'Devolver a marca', f'{r.motivo}\n\nSe a marca ainda estiver '
                                'na garra, tira-a à mão e escolhe "Já a tirei à mão".')
            if self._marca_na_garra() and not getattr(self.executor, 'parado', False):
                self._atualizar()
                self._oferecer_devolver('Não foi possível devolver a marca.')
                return
        self._atualizar()

    def _corrigir(self):
        if self._marca_na_garra() and not getattr(self.executor, 'parado', False):
            self._oferecer_devolver()
            if self._marca_na_garra() or self.ocupado:     # 'Agora não', ou a devolver
                return
        # jogada interrompida: recuperação guiada (onde ficou a marca?)
        if self.incerto and self.interrompida:
            opcoes = [RECUPERAR[k] for k in RECUPERAR] + ['corrigir o tabuleiro todo à mão']
            passo = self.interrompida[0]
            escolha, ok = QInputDialog.getItem(
                self, 'Jogada interrompida',
                f'{passo}\n\n{AVISO_GARRA}\n\nOnde ficou a marca?', opcoes, 0, False)
            if not ok:
                return
            chaves = list(RECUPERAR)
            if escolha in opcoes[:len(chaves)]:
                k = chaves[opcoes.index(escolha)]
                self.tab = recuperar(self.tab, self.interrompida, self.reserva, k, self.log)
                self.incerto, self.interrompida, self.aviso = False, None, None
                self._anotar(f'Recuperado: {RECUPERAR[k]}')
                self._atualizar()
                return
        antes = self.tab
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
        self.incerto, self.aviso, self.interrompida = False, None, None
        self.reserva.ajustar(antes, self.tab)     # mantém os lugares declarados vazios
        self.log.registar('estado', origem='gui', estado=self.tab.para_dict(),
                          reserva=self.reserva.para_dict())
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
    p.add_argument('--pessoa', type=str.upper, choices=('X', 'O'), default=None,
                   help='modo 1: a marca da pessoa (por defeito X)')
    p.add_argument('--marca-robo', type=str.upper, choices=('X', 'O'), default=None,
                   help='modo 1: com que marca joga o robô (por defeito O)')
    p.add_argument('--vazios', default=None, metavar='LUGARES',
                   help='lugares das reservas deixados vazios à mão, ex.: x2,x4')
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
        pessoa = args.pessoa or (outra(args.marca_robo) if args.marca_robo else 'X')
        janela = Janela(executor, log, args.modo, pessoa)
        for lugar in ler_lugares(args.vazios):
            janela.reserva.retirar(lugar)
        janela._atualizar()
        janela.resize(980, 720)
        janela.show()
        return app.exec_() if hasattr(app, 'exec_') else app.exec()


if __name__ == '__main__':
    sys.exit(main())
