"""Registo de sessão (FR-08, T-08 d).

Um ficheiro por sessão, em JSON Lines (uma linha = um evento JSON), em
``<pasta>/sessao_AAAAMMDD_HHMMSS.jsonl``. Cada evento tem:

  t        hora local ISO 8601, com milissegundos
  t_mono   segundos desde o início da sessão (relógio monotónico, para tempos: T-07)
  evento   'inicio' | 'jogada' | 'arrumar' | 'comando' | 'estado' | 'resumo' | 'fim'
  ...      os campos do evento

Um evento 'jogada' tem: texto, vez, estado_antes, aceite, motivo, jogada,
plano, resultado {ok, moveu, motivo, passo, robo}, estado_depois, incerto, fim.
O campo ``resultado.robo`` é preenchido pelo executor do robô com a
configuração de juntas selecionada e os códigos de retorno do controlador.

Ler um registo em Python:
    import json
    eventos = [json.loads(l) for l in open('logs/sessao_....jsonl', encoding='utf-8')]
"""

from __future__ import annotations

import json
import time
from datetime import datetime
from pathlib import Path


class SessionLog:
    def __init__(self, pasta: str | Path | None = 'logs'):
        """``pasta=None`` desliga o registo (útil nos testes)."""
        self._t0 = time.monotonic()
        self.caminho: Path | None = None
        self._f = None
        if pasta is not None:
            pasta = Path(pasta)
            pasta.mkdir(parents=True, exist_ok=True)
            nome = datetime.now().strftime('sessao_%Y%m%d_%H%M%S.jsonl')
            self.caminho = pasta / nome
            self._f = open(self.caminho, 'a', encoding='utf-8')

    def registar(self, evento: str, **campos) -> dict:
        linha = {
            't': datetime.now().isoformat(timespec='milliseconds'),
            't_mono': round(time.monotonic() - self._t0, 3),
            'evento': evento,
            **campos,
        }
        if self._f:
            self._f.write(json.dumps(linha, ensure_ascii=False, default=str) + '\n')
            self._f.flush()                 # cada jogada fica no disco logo a seguir
        return linha

    def fechar(self):
        if self._f:
            self.registar('fim')
            self._f.close()
            self._f = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.fechar()
