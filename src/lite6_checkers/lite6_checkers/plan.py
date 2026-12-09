"""Tradução de um lance legal no plano físico que o robô executa.

É o CONTRATO entre as regras (Tomás) e o movimento (David):
  * as regras produzem uma lista de ``Passo`` em CASAS (``c3``, ``e5``...),
    nunca em poses nem em metros;
  * quem executa (``Executor``) converte cada casa em poses com o referencial
    do tabuleiro (FR-02) e corre a primitiva correspondente.

Tipos de passo (Desafio §3):
  deslizar  origem -> destino               P1, lance simples (FR-03)
  voar      origem -> destino, sobre=X      P2, um salto de captura (FR-05)
  remover   origem -> 'caixa'               P3, peça capturada para a caixa (FR-06)
  coroar    origem (casa), cor              P3, pedra -> reserva, dama da reserva -> casa (FR-06)

O regresso a home no fim do lance é responsabilidade do executor (FR-01): não
aparece no plano. Numa cadeia, os vários ``voar`` seguem-se sem passar por home.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol

from lite6_checkers.rules import Lance, Tabuleiro

CAIXA = 'caixa'


@dataclass(frozen=True)
class Passo:
    tipo: str                     # 'deslizar' | 'voar' | 'remover' | 'coroar'
    origem: str                   # casa onde a ação começa
    destino: str | None = None    # casa de chegada, ou 'caixa'
    sobre: str | None = None      # casa da peça capturada (só em 'voar')
    cor: str | None = None        # cor da dama a trazer (só em 'coroar')

    def __str__(self) -> str:
        if self.tipo == 'deslizar':
            return f'deslizar {self.origem} -> {self.destino}'
        if self.tipo == 'voar':
            return f'voar {self.origem} -> {self.destino} (por cima de {self.sobre})'
        if self.tipo == 'remover':
            return f'remover {self.origem} -> caixa de capturas'
        return f'coroar {self.origem}: pedra para a reserva, dama {self.cor} da reserva para {self.origem}'

    def para_dict(self) -> dict:
        return {k: v for k, v in self.__dict__.items() if v is not None}


def planear(tabuleiro: Tabuleiro, lance: Lance) -> list[Passo]:
    """Plano físico de um lance JÁ VALIDADO por ``tabuleiro.validar``."""
    plano: list[Passo] = []
    if lance.captura:
        saltos = zip(lance.caminho, lance.caminho[1:], lance.capturadas)
        plano += [Passo('voar', a, b, sobre=c) for a, b, c in saltos]
        # As capturadas só saem depois de a cadeia estar completa (§3.3).
        plano += [Passo('remover', c, CAIXA) for c in lance.capturadas]
    else:
        plano.append(Passo('deslizar', lance.origem, lance.destino))
    if lance.coroa:
        plano.append(Passo('coroar', lance.destino, cor=tabuleiro.pecas[lance.origem].cor))
    return plano


# --------------------------------------------------------------------------- execução

@dataclass
class Resultado:
    """O que o executor devolve.

    ok:      o plano foi todo executado e o braço está em home
    moveu:   o braço chegou a mexer-se. Se ok=False e moveu=False (por exemplo uma
             casa inalcançável, FR-07) o tabuleiro real não mudou; se moveu=True o
             estado real é INCERTO e tem de ser confirmado pelo operador
    motivo:  explicação para o operador quando ok=False
    passo:   índice (0..) do passo onde falhou, ou None
    robo:    dados do robô para o registo (FR-10): configuração de juntas
             escolhida, códigos de retorno do controlador, tempos...
    """
    ok: bool
    moveu: bool = False
    motivo: str = ''
    passo: int | None = None
    robo: dict = field(default_factory=dict)


class Executor(Protocol):
    """O que o código do robô tem de implementar (David)."""

    nome: str

    def executar(self, plano: list[Passo]) -> Resultado: ...


class ExecutorSimulado:
    """Não mexe em nada: aceita qualquer plano. Serve para testar as regras e a
    interface sem robô nem Gazebo."""

    nome = 'simulado'

    def executar(self, plano: list[Passo]) -> Resultado:
        return Resultado(ok=True, moveu=False, robo={'executor': self.nome})
