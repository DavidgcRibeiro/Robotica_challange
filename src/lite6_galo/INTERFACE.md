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
| `lite6_galo/reserva.py` | Registo dos lugares das reservas: lugares vazios, reserva esgotada (FR-05 a, c) |
| `lite6_galo/run_t07.py` | **T-07** completo: as partes (a), (b) e (c), pela interface |
| `casos_t07/*.json` | Os casos do T-07: 6 legais, 4 ilegais, 3 desfechos, reserva esgotada |
| `lite6_galo/session_log.py` | Registo da sessão em JSON Lines (FR-08) |
| `lite6_galo/run_casos.py` | Casos do modo 2 (`casos/`), do enunciado antigo |
| `casos/*.json` | 10 casos do modo 2 |

## Os dois modos

Ao arrancar, o `play` pergunta o modo (ou `--modo 1` / `--modo 2`):

| | Modo 1: robô contra pessoa | Modo 2: o robô executa as duas marcas |
|---|---|---|
| Quem escolhe as jogadas | a pessoa as dela; o **robô as dele** (minimax) | o utilizador escreve todas |
| Quem põe as marcas | a pessoa as dela **à mão**; o robô as dele | o robô todas |
| Pergunta no início | "Com que marca joga o robô?" (ou `--marca-robo O`) | — |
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
Depois de `novo` ou `arrumar`, o modo 1 pergunta outra vez com que marca joga o robô.

**Jogada fora de vez.** Se a pessoa escrever uma casa na vez do robô, é recusada com
`fora de vez: é a vez do robô (O)`, sem movimento, e fica no registo.

**Anúncio do fim (FR-06).** No modo 1, do ponto de vista do robô: `O robô ganhou!`,
`Ganhaste! O robô perdeu.` ou `Empate!`. No modo 2: `A peça X ganhou!` ou `Empatou!`.

**Tempo de ciclo (T-06, PR-06).** Cada jogada do robô fica no registo com `ciclo_s` (desde que
entrou a jogada da pessoa até o robô chegar a home, incluindo a pausa de segurança) e
`execucao_s` (só o robô). O play mostra os dois depois de cada jogada do robô.

## T-07 — interface, regras e reservas

`ros2 run lite6_galo run_t07` corre os casos de `casos_t07/` pelas mesmas funções da interface e
mostra o resultado no formato do critério de aceitação:

```
(a) legais aceites e respondidas pelo robô:   6/6
(a) ilegais recusadas, com motivo, sem mexer: 4/4
(b) desfechos anunciados corretamente:       3/3
(c) reserva: sem preensão em lugar vazio, pedido recusado, vazia reportada: 1/1
```

"Sem mexer" verifica-se contando as chamadas ao executor. Com `--robo --garra sim --preparar`
corre no Gazebo (ou no robô real), parando antes de cada caso para se preparar a posição.
O registo fica em `logs/` como evidência para o relatório.

A janela gráfica (`ros2 run lite6_galo gui`, do David) faz o mesmo: a caixa **Jogada** aceita
qualquer texto (também `d4`, uma casa ocupada ou uma jogada fora de vez, que são recusadas com o
motivo, em vermelho, sem o robô se mexer), as casas continuam clicáveis para se ver a recusa, os
lugares das **Reservas** são botões (clicar = lugar vazio / com marca), **Pegar em…** pede a
preensão num lugar escolhido, e o fim é anunciado do ponto de vista do robô.

Na sessão (forma reduzida), no `play --modo 1` (ou na janela): duas jogadas legais e duas ilegais escritas pelo
docente; uma posição a uma jogada do fim com `carregar F.json`; e `vazio x2` seguido de
`pegar x2 CASA` para o pedido de preensão num lugar vazio.

## Analisar um registo (T-08 d, T-06)

`ros2 run lite6_galo analisar_registo [FICHEIRO ou PASTA]` lê um `sessao_*.jsonl` (por defeito o
mais recente de `logs/`; a `gui` escreve em `~/shared/logs`) e mostra:

- **a sessão jogada a jogada** (T-08 d): quem jogou, o que escreveu, aceite ou recusada e porquê
  (e se houve movimento), o plano, cada movimento do robô com o código de retorno do controlador e
  as juntas finais (graus), a garra, σmin, paragens e recuos, e o tabuleiro depois de cada jogada;
- **os tempos do T-06**: tempo de ciclo (jogada da pessoa → home; inclui a pausa de segurança),
  tempo de execução do robô, e a dispersão da configuração home entre jogadas (< 0.5° por junta).

`--breve` dá uma linha por jogada; `--csv F` escreve a tabela das jogadas do robô para o relatório.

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

Reserva: `x1`..`x5` à esquerda do robô, `o1`..`o4` à direita.

**Registo das reservas (FR-05 (a) e (c)).** O robô não vê a reserva: o programa guarda que lugares
ainda têm marca (`reserva.py`).

- No início, a fila de cada cor está cheia, menos os lugares de onde saíram as marcas que já estão
  no tabuleiro (por ordem) e os que o operador declarar **vazios à mão**: `--vazios x2,x4` ao
  arrancar, ou o comando `vazio x2,x4` durante o jogo (`repor x2` desfaz).
- O robô tira sempre do **primeiro lugar ainda ocupado** da sua cor e nunca tenta agarrar num
  lugar vazio.
- Quando a sua cor não tem mais marcas: `reserva vazia: não há mais marcas X`, **sem movimento**.
- Pedido explícito de preensão: `pegar x3 b2` (jogada do robô tirando de `x3`). Num lugar vazio é
  recusado com `o lugar x3 da reserva está vazio: não se tenta a preensão`, sem movimento.
- A pessoa tira as dela à mão, pela ordem da sua fila (o registo assume essa ordem).
- `arrumar` devolve cada marca a um lugar **vazio** da sua cor; `novo` e `carregar` assumem a
  reserva cheia (menos as marcas em jogo).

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
ros2 run lite6_galo play --modo 1 --marca-robo O  # robô contra pessoa, o robô joga com O
ros2 run lite6_galo play --modo 1 --marca-robo X --vazios x2,x4   # lugares vazios à mão
ros2 run lite6_galo play --modo 1 --espera 3      # contagem de 3 s em vez do Enter
ros2 run lite6_galo play --modo 2                 # o robô executa as duas marcas
ros2 run lite6_galo play --modo 2 --estado posicao.json   # posição dada
ros2 run lite6_galo play --X a1,b2 --O c3 --jogada a3   # uma só jogada
ros2 run lite6_galo play --X a1,b2 --O c3 --arrumar     # devolve as marcas à reserva
ros2 run lite6_galo run_t07                        # T-07 (a), (b), (c), executor simulado
ros2 run lite6_galo run_t07 --robo --garra sim --preparar   # T-07 no Gazebo, caso a caso
ros2 run lite6_galo play --modo 1 --robo --garra sim        # jogo contra o robô no Gazebo
ros2 run lite6_galo gui --robo --garra sim --marca-robo O   # o mesmo, em janela
```

Sem ROS, a partir de `src/lite6_galo`: `python -m lite6_galo.play ...`

Jogada: a casa (`b2`), ou a marca e a casa (`O c3`, tem de ser a marca da vez).
Comandos: `legais`, `mostrar`, `reserva`, `vazio x2,o1`, `repor x2`, `pegar x3 b2`,
`guardar F.json`, `carregar F.json`, `arrumar`, `novo`, `ajuda`, `sair`.

- `arrumar`: o robô devolve todas as marcas à reserva (cada uma para um lugar vazio da sua cor)
  e começa um jogo novo. Pode ser pedido a qualquer momento. Se falhar a meio, o
  estado fica INCERTO, como numa jogada.
- `novo`: começa um jogo novo sem mexer o robô; as marcas têm de ter sido repostas à mão.
Códigos de saída do modo de uma só jogada: 0 aceite, 1 recusada, 2 entrada inválida,
3 falha durante a execução.

## O que acontece a uma jogada

```
texto → validar (rules) ── ilegal / fora de vez → RECUSADA com motivo; o executor nunca é chamado
          │ legal
          ▼
        planear (plan + reserva) ── reserva vazia / lugar vazio → RECUSADA, sem movimento
          │
          ▼
        executor.executar(plano)
          │
          ├─ ok                 → tabuleiro atualizado (e "Fim de jogo" se ganhou/empatou)
          ├─ falhou sem mexer   → RECUSADA pelo planeamento (FR-05 b); tabuleiro igual
          └─ falhou a meio      → estado INCERTO (FR-07); só se continua depois de `carregar`
```

Tudo fica no registo (`logs/sessao_*.jsonl`).

## Contrato com o executor do robô

O plano tem **nomes**, não poses. Há dois tipos de passo, ambos pegar-e-pousar:

- `Passo('colocar', marca='X', origem='x3', destino='b2')`: da reserva para a casa (jogada);
- `Passo('recolher', marca='X', origem='b2', destino='x1')`: da casa para a reserva (arrumar).

O executor:

1. implementa `executar(plano: list[Passo]) -> Resultado` (ver `plan.py`);
2. converte `x3` / `b2` em poses com o referencial do tabuleiro e os parâmetros de
   `lite6_challenge/config/challenge.yaml` (`board.py` do `lite6_challenge`);
3. pega e pousa segundo a primitiva P1 e a lei de velocidade (§3 do enunciado);
4. volta a home no fim (FR-01) — home não aparece no plano;
5. devolve `Resultado(ok, moveu, motivo, passo, robo)`, com `robo` a conter a configuração de
   juntas escolhida e os códigos de retorno do controlador (FR-08).

Para o ligar: `criar_executor` em `play.py` e a opção `--robo`.
