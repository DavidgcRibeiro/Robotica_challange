# Regras, interface e registo (FR-08, FR-10, T-12)

Tudo isto é Python puro: corre sem ROS, sem Gazebo e sem robô.

| Ficheiro | O que faz |
|---|---|
| `lite6_checkers/rules.py` | Regras do jogo: lances legais, validação com motivo, aplicar um lance |
| `lite6_checkers/plan.py` | Lance → plano físico (`deslizar`, `voar`, `remover`, `coroar`) e o contrato `Executor` |
| `lite6_checkers/play.py` | Interface de linha de comandos (interativa e de um só lance) |
| `lite6_checkers/session_log.py` | Registo da sessão em JSON Lines |
| `lite6_checkers/run_t12.py` | Corre os 10 casos do T-12 pela interface |
| `casos_t12/*.json` | Os 10 casos do T-12 (6 legais, 4 ilegais) |

## Conjunto de regras declarado

Damas clássicas portuguesas (Desafio §1.1) com as adaptações da UC (§1.2):

- só casas escuras; a1 é escura; as brancas começam e sobem;
- a pedra anda uma casa na diagonal para a frente e captura para a frente e para trás;
- **captura obrigatória**; **captura em cadeia** (a mesma peça não é saltada duas vezes;
  as capturadas só saem no fim da cadeia);
- **lei da quantidade** implementada;
- coroação só quando o lance **termina** na última fila; feita por troca com uma dama da reserva;
- **dama voadora** (por defeito). `--dama uma_casa` muda para dama de uma casa sem alterar código.

**Simplificação declarada:** das regras de prioridade da FPD só a lei da quantidade é
aplicada; capturas com o mesmo número de peças são todas legais (o operador escolhe).

## Notação

| Lance | Escreve-se |
|---|---|
| simples | `c3-d4` |
| captura | `c3xe5` |
| cadeia | `c3xe5xg7` (origem e cada casa onde a peça aterra) |

## Estado do tabuleiro (JSON)

```json
{ "vez": "brancas",
  "brancas": ["a1", "c3", "e3"],
  "pretas":  ["d4", "f6"],
  "damas":   ["e3"] }
```

Opcional: `"lance": "c3xe5"` (executa só esse lance) e, nos casos de teste, `"esperado"`.

## Utilização

```bash
ros2 run lite6_checkers play                          # interativo, posição inicial
ros2 run lite6_checkers play --estado posicao.json     # interativo, posição dada
ros2 run lite6_checkers play --estado caso.json --lance c3xe5          # um só lance
ros2 run lite6_checkers play --brancas c3,e3 --pretas d4 --lance c3xe5 # estado na linha
ros2 run lite6_checkers run_t12                        # T-12
```

Sem ROS, a partir de `src/lite6_checkers`: `python -m lite6_checkers.play ...`

Comandos no modo interativo: `legais`, `mostrar`, `guardar F.json`, `carregar F.json`,
`ajuda`, `sair`.

Códigos de saída do modo de um só lance: 0 aceite, 1 recusado, 2 entrada inválida,
3 falha durante a execução.

## O que acontece a um lance

```
texto → validar (rules) ── ilegal → RECUSADO com motivo; o executor nunca é chamado
          │ legal
          ▼
        planear (plan) → executor.executar(plano)
          │
          ├─ ok                 → tabuleiro atualizado, passa a vez
          ├─ falhou sem mexer   → RECUSADO pelo planeamento (FR-07); tabuleiro igual
          └─ falhou a meio      → estado INCERTO (FR-09); só se continua depois de `carregar`
```

Tudo fica no registo (`logs/sessao_*.jsonl`).

## Contrato com o executor do robô

O plano está em **casas**, não em poses. O executor:

1. implementa `executar(plano: list[Passo]) -> Resultado` (ver `plan.py`);
2. converte cada casa em poses com o referencial do tabuleiro (FR-02);
3. volta a home no fim do lance (FR-01) — home não aparece no plano;
4. numa cadeia faz os `voar` seguidos sem passar por home;
5. devolve `Resultado(ok, moveu, motivo, passo, robo)`, com `robo` a conter a
   configuração de juntas escolhida e os códigos de retorno do controlador (FR-10).

Para o ligar: `criar_executor` em `play.py` e a opção `--robo`.
