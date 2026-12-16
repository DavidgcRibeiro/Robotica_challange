# lite6_galo — regras, interface e registo do jogo do galo

Pacote nosso, separado do `lite6_tictactoe` do professor (esse tem o tabuleiro e as marcas
para o Gazebo e para imprimir), para que as atualizações dele nunca dêem conflitos.
Tudo aqui é Python puro: corre sem ROS, sem Gazebo e sem robô.

| Ficheiro | O que faz |
|---|---|
| `lite6_galo/rules.py` | Regras: vez, casas livres, vitória, empate, validação com motivo |
| `lite6_galo/plan.py` | Jogada → plano físico (`colocar`), arrumação (`recolher`) e o contrato `Executor` para o robô |
| `lite6_galo/play.py` | Interface de linha de comandos (interativa, com os dois modos, e de uma só jogada) |
| `lite6_galo/ia.py` | Modo 1: a jogada do robô (minimax) |
| `lite6_galo/session_log.py` | Registo da sessão em JSON Lines (FR-10) |
| `lite6_galo/run_casos.py` | Corre os casos de `casos/` pela interface |
| `casos/*.json` | 10 casos: 6 jogadas legais, 4 ilegais |

## Os dois modos

Ao arrancar, o `play` pergunta o modo (ou `--modo 1` / `--modo 2`):

| | Modo 1: robô contra pessoa | Modo 2: o robô executa as duas marcas |
|---|---|---|
| Quem escolhe as jogadas | a pessoa as dela; o **robô as dele** (minimax) | o utilizador escreve todas |
| Quem põe as marcas | a pessoa as dela **à mão**; o robô as dele | o robô todas |
| Pergunta no início | "Queres ser X (começas) ou O?" (ou `--pessoa X`) | — |
| Executor chamado | só nas jogadas do robô | em todas as jogadas |

No modo 1 a pessoa põe a marca no tabuleiro e depois escreve a casa; a jogada é validada igual
(uma jogada ilegal é recusada) e fica no registo com `quem: pessoa` e `manual: true`. A seguir o
robô joga sozinho. O minimax nunca perde: ganha se a pessoa errar, senão empata; entre jogadas
igualmente boas prefere o centro, depois os cantos, depois os lados (sempre a mesma escolha).
Se o robô não conseguir jogar, o jogo fica `[PARADO]` até `novo`, `arrumar` ou `carregar`.

**Pausa de segurança (modo 1).** Antes de cada jogada do robô o programa diz que casa vai jogar
e pede para tirar as mãos do tabuleiro e carregar em Enter: o robô só se mexe depois disso.
Se em vez de Enter se escrever um comando (`mostrar`, `arrumar`, `sair`, ...), o robô não joga.
Com `--espera N` faz em vez disso uma contagem de N segundos (Ctrl+C durante a contagem volta a
pedir o Enter); `--espera 0` não espera, só para testes em simulação.
Depois de `novo` ou `arrumar`, o modo 1 pergunta outra vez que marca a pessoa quer.

## O jogo
- X começa; X e O alternam; só em casas vazias.
- 3 em linha (fila, coluna ou diagonal) ganha; 9 casas cheias sem vencedor é empate.
- Depois do fim não se aceitam jogadas.

## Casas e reserva (as do `lite6_tictactoe`)

```
     a   b   c        a..c: da esquerda para a direita do robô
 3   .   .   .        fila 3: a mais longe do robô
 2   .   .   .
 1   .   .   .        fila 1: a mais perto do robô
```

Reserva: `x1`..`x5` à esquerda do robô, `o1`..`o4` à direita. As marcas saem **por ordem**:
com 2 X no tabuleiro, a próxima X sai de `x3`.

## Estado (JSON)

```json
{ "X": ["a1", "b2"], "O": ["c3"] }
```

De quem é a vez deduz-se das contagens (X começa). Estados impossíveis são recusados à entrada
(por exemplo 3 X e 1 O, ou os dois com 3 em linha). Opcional: `"jogada": "a3"` executa só essa
jogada; nos casos de teste, `"esperado"`.

## Utilização

```bash
ros2 run lite6_galo play                          # interativo: pergunta o modo
ros2 run lite6_galo play --modo 1 --pessoa X      # robô contra pessoa, a pessoa é X
ros2 run lite6_galo play --modo 1 --espera 3      # contagem de 3 s em vez do Enter
ros2 run lite6_galo play --modo 2                 # o robô executa as duas marcas
ros2 run lite6_galo play --modo 2 --estado posicao.json   # posição dada
ros2 run lite6_galo play --X a1,b2 --O c3 --jogada a3   # uma só jogada
ros2 run lite6_galo play --X a1,b2 --O c3 --arrumar     # devolve as marcas à reserva
ros2 run lite6_galo run_casos                      # os 10 casos
```

Sem ROS, a partir de `src/lite6_galo`: `python -m lite6_galo.play ...`

Jogada: a casa (`b2`), ou a marca e a casa (`O c3`, tem de ser a marca da vez).
Comandos: `legais`, `mostrar`, `guardar F.json`, `carregar F.json`, `arrumar`, `novo`,
`ajuda`, `sair`.

- `arrumar`: o robô devolve todas as marcas à reserva (X para `x1`, `x2`, ... e O para `o1`, ...,
  por ordem) e começa um jogo novo. Pode ser pedido a qualquer momento. Se falhar a meio, o
  estado fica INCERTO, como numa jogada.
- `novo`: começa um jogo novo sem mexer o robô; as marcas têm de ter sido repostas à mão.
Códigos de saída do modo de uma só jogada: 0 aceite, 1 recusada, 2 entrada inválida,
3 falha durante a execução.

## O que acontece a uma jogada

```
texto → validar (rules) ── ilegal → RECUSADA com motivo; o executor nunca é chamado
          │ legal
          ▼
        planear (plan) → executor.executar(plano)
          │
          ├─ ok                 → tabuleiro atualizado (e "Fim de jogo" se ganhou/empatou)
          ├─ falhou sem mexer   → RECUSADA pelo planeamento (FR-07); tabuleiro igual
          └─ falhou a meio      → estado INCERTO (FR-09); só se continua depois de `carregar`
```

Tudo fica no registo (`logs/sessao_*.jsonl`).

## Contrato com o executor do robô

O plano tem **nomes**, não poses. Há dois tipos de passo, ambos pegar-e-pousar:

- `Passo('colocar', marca='X', origem='x3', destino='b2')`: da reserva para a casa (jogada);
- `Passo('recolher', marca='X', origem='b2', destino='x1')`: da casa para a reserva (arrumar).

O executor:

1. implementa `executar(plano: list[Passo]) -> Resultado` (ver `plan.py`);
2. converte `x3` / `b2` em poses (posições no README do `lite6_tictactoe`: casa (i, j) no centro
   `x = (j − 1)·0.06`, `y = (1 − i)·0.06` no referencial do tabuleiro);
3. pega com a garra vertical, `link_tcp` a 17 mm da mesa, e pousa com a marca assente na mesa;
4. volta a home no fim (FR-01) — home não aparece no plano;
5. devolve `Resultado(ok, moveu, motivo, passo, robo)`, com `robo` a conter a configuração de
   juntas escolhida e os códigos de retorno do controlador (FR-10).

Para o ligar: `criar_executor` em `play.py` e a opção `--robo`.
