"""Tradução de uma jogada no plano físico que o robô executa.

É o CONTRATO entre as regras (Tomás) e o movimento (David):
  * o plano é uma lista de ``Passo`` com nomes de casas (``b2``) e de lugares
    da reserva (``x3``, ``o1``), nunca com poses nem metros;
  * quem executa (``Executor``) converte esses nomes em poses e corre o
    movimento de pegar e pousar.

Tipos de passo (os dois são pegar-e-pousar; só muda de onde para onde):
  colocar    pegar a marca no lugar ``origem`` da reserva e pousá-la na casa ``destino``
  recolher   pegar a marca na casa ``origem`` e pousá-la no lugar ``destino`` da reserva
             (arrumar o tabuleiro no fim de um jogo)

O regresso a home no fim da jogada é responsabilidade do executor (FR-01):
não aparece no plano.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol

from lite6_galo.reserva import Reserva, ReservaVazia
from lite6_galo.rules import CASAS, MARCAS, Jogada, Tabuleiro


@dataclass(frozen=True)
class Passo:
    tipo: str        # 'colocar' | 'recolher'
    marca: str       # 'X' ou 'O'
    origem: str      # de onde se pega: lugar da reserva ('x1'..) ou casa ('a1'..)
    destino: str     # onde se pousa:   casa ou lugar da reserva

    def __str__(self) -> str:
        if self.tipo == 'recolher':
            return f'recolher {self.marca}: pegar em {self.origem} -> pousar em {self.destino} (reserva)'
        return f'colocar {self.marca}: pegar de {self.origem} (reserva) -> pousar em {self.destino}'

    def para_dict(self) -> dict:
        return dict(self.__dict__)


def planear(tabuleiro: Tabuleiro, jogada: Jogada, reserva: Reserva | None = None,
            origem: str | None = None) -> list[Passo]:
    """Plano físico de uma jogada JÁ VALIDADA por ``tabuleiro.validar``.

    reserva: registo dos lugares ocupados (FR-05). Sem ele assume-se a reserva
             cheia e usada por ordem (o comportamento antigo).
    origem:  lugar pedido explicitamente (comando ``pegar``); sem ele, o primeiro
             lugar ainda ocupado da cor.
    Levanta ReservaVazia (sem planear movimento) se não houver de onde pegar.
    """
    reserva = reserva or Reserva.para(tabuleiro)
    if origem is None:
        origem = reserva.proxima(jogada.marca)
    else:
        reserva.verificar_pegar(origem, jogada.marca)
    return [Passo('colocar', jogada.marca, origem.lower(), jogada.casa)]


def planear_arrumacao(tabuleiro: Tabuleiro, reserva: Reserva | None = None) -> list[Passo]:
    """Plano para devolver todas as marcas do tabuleiro à reserva.

    As marcas da mesma cor são iguais: cada uma vai para um lugar VAZIO da sua
    cor, por ordem (x1, x2, ...). Recolhe-se casa a casa, de a1 a c3, primeiro
    todos os X (reserva à esquerda do robô), depois todos os O (à direita).
    Levanta ReservaVazia se uma cor tiver mais marcas no tabuleiro do que
    lugares vazios para as receber.
    """
    reserva = reserva or Reserva.para(tabuleiro)
    plano: list[Passo] = []
    for marca in MARCAS:
        casas = [c for c in CASAS if tabuleiro.casas.get(c) == marca]
        vazios = reserva.vazios(marca)
        if len(casas) > len(vazios):
            raise ReservaVazia(f'não há lugares vazios suficientes na reserva de {marca} '
                               f'({len(casas)} marcas, {len(vazios)} lugares vazios)')
        for casa, lugar in zip(casas, vazios):
            plano.append(Passo('recolher', marca, casa, lugar))
    return plano


# --------------------------------------------------------------------------- execução

@dataclass
class Resultado:
    """O que o executor devolve.

    ok:      o plano foi todo executado e o braço está em home
    moveu:   o braço chegou a mexer-se. Com ok=False e moveu=False (por exemplo
             uma casa inalcançável, FR-05 b) nada mudou no tabuleiro real; com
             moveu=True o estado real é INCERTO e o operador tem de o confirmar
    motivo:  explicação para o operador quando ok=False
    passo:   índice (0..) do passo onde falhou, ou None
    robo:    dados do robô para o registo (FR-08): configuração de juntas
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
    """Não mexe em nada: aceita qualquer plano. Para testar sem robô."""

    nome = 'simulado'

    def executar(self, plano: list[Passo]) -> Resultado:
        return Resultado(ok=True, moveu=False, robo={'executor': self.nome})
