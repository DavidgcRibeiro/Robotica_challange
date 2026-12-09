"""Plano físico, interface e registo (FR-08, FR-10, T-12) sem robô."""
import json

from lite6_checkers import play, run_t12
from lite6_checkers.plan import ExecutorSimulado, Passo, Resultado, planear
from lite6_checkers.rules import BRANCAS, PRETAS, Tabuleiro
from lite6_checkers.session_log import SessionLog

EXEMPLO = {'vez': 'brancas', 'brancas': ['a1', 'c3', 'e3', 'g3'],
           'pretas': ['b8', 'd4', 'f6', 'h8']}


class ExecutorQueFalha:
    """Simula o robô a falhar: antes de mexer (FR-07) ou a meio (FR-09)."""
    nome = 'falha'

    def __init__(self, moveu):
        self.moveu, self.chamado = moveu, False

    def executar(self, plano):
        self.chamado = True
        return Resultado(ok=False, moveu=self.moveu, motivo='teste', passo=1)


class ExecutorEspiao(ExecutorSimulado):
    def __init__(self):
        self.planos = []

    def executar(self, plano):
        self.planos.append(plano)
        return super().executar(plano)


def ler_registo(log):
    return [json.loads(l) for l in log.caminho.read_text(encoding='utf-8').splitlines()]


# --------------------------------------------------------------------------- plano

def test_plano_do_lance_simples():
    t = Tabuleiro.inicial()
    assert planear(t, t.validar('c3-d4')) == [Passo('deslizar', 'c3', 'd4')]


def test_plano_da_cadeia_remove_no_fim():
    t = Tabuleiro.de_dict(EXEMPLO)
    plano = planear(t, t.validar('c3xe5xg7'))
    assert [str(p) for p in plano] == [
        'voar c3 -> e5 (por cima de d4)',
        'voar e5 -> g7 (por cima de f6)',
        'remover d4 -> caixa de capturas',
        'remover f6 -> caixa de capturas',
    ]


def test_plano_da_coroacao():
    t = Tabuleiro.de_dict({'brancas': ['e7'], 'pretas': ['a5']})
    plano = planear(t, t.validar('e7-d8'))
    assert plano == [Passo('deslizar', 'e7', 'd8'), Passo('coroar', 'd8', cor=BRANCAS)]


# --------------------------------------------------------------------------- processar_lance

def test_lance_ilegal_nao_chega_ao_robo(tmp_path):
    robo = ExecutorEspiao()
    with SessionLog(tmp_path) as log:
        d = play.processar_lance(Tabuleiro.de_dict(EXEMPLO), 'c3-b4', robo, log)
    assert not d.aceite and 'captura obrigatória' in d.motivo
    assert robo.planos == []                                   # FR-08: sem movimento
    lance = [e for e in ler_registo(log) if e['evento'] == 'lance'][0]
    assert lance['aceite'] is False and 'captura obrigatória' in lance['motivo']


def test_lance_legal_atualiza_e_regista(tmp_path):
    with SessionLog(tmp_path) as log:
        d = play.processar_lance(Tabuleiro.de_dict(EXEMPLO), 'c3xe5xg7', ExecutorSimulado(), log)
    assert d.aceite and d.tabuleiro.vez == PRETAS and 'g7' in d.tabuleiro.pecas
    eventos = ler_registo(log)
    lance = [e for e in eventos if e['evento'] == 'lance'][0]
    assert lance['lance'] == 'c3xe5xg7' and len(lance['plano']) == 4
    assert lance['estado_depois']['brancas'] == ['a1', 'e3', 'g3', 'g7']
    assert eventos[-1]['evento'] == 'fim'


def test_recusa_do_planeamento_nao_muda_o_estado():
    t = Tabuleiro.de_dict(EXEMPLO)
    d = play.processar_lance(t, 'c3xe5xg7', ExecutorQueFalha(moveu=False), SessionLog(None))
    assert not d.aceite and not d.incerto and d.tabuleiro is t


def test_falha_a_meio_deixa_o_estado_incerto():
    d = play.processar_lance(Tabuleiro.de_dict(EXEMPLO), 'c3xe5xg7',
                             ExecutorQueFalha(moveu=True), SessionLog(None))
    assert not d.aceite and d.incerto and d.tabuleiro is None


# --------------------------------------------------------------------------- linha de comandos

def test_um_lance_pela_linha_de_comandos(tmp_path, capsys):
    args = ['--vez', 'brancas', '--brancas', 'c3,e3,g3,a1', '--pretas', 'b8,d4,f6,h8',
            '--logs', str(tmp_path)]
    assert play.main(args + ['--lance', 'c3xe5xg7']) == 0
    assert play.main(args + ['--lance', 'e3xc5']) == 1
    saida = capsys.readouterr().out
    assert 'voar c3 -> e5' in saida and 'lei da quantidade' in saida


def test_estado_por_ficheiro_com_lance(tmp_path):
    f = tmp_path / 'caso.json'
    f.write_text(json.dumps({**EXEMPLO, 'lance': 'c3xe5xg7'}), encoding='utf-8')
    assert play.main(['--estado', str(f), '--sem-registo']) == 0


def test_estado_invalido_da_codigo_2(tmp_path):
    assert play.main(['--brancas', 'b1', '--pretas', 'h8', '--sem-registo']) == 2


def test_sessao_interativa(tmp_path, capsys):
    comandos = iter(['legais', 'c3-b4', 'c3xe5xg7', f'guardar {tmp_path / "s.json"}', 'sair'])
    with SessionLog(None) as log:
        final = play.interativo(Tabuleiro.de_dict(EXEMPLO), ExecutorSimulado(), log,
                                entrada=lambda _: next(comandos))
    saida = capsys.readouterr().out
    assert 'c3xe5xg7   (2 peças)' in saida and 'RECUSADO' in saida
    assert final.vez == PRETAS
    assert json.loads((tmp_path / 's.json').read_text(encoding='utf-8'))['vez'] == PRETAS


def test_sessao_bloqueia_depois_de_falha(capsys):
    comandos = iter(['c3xe5xg7', 'c3-b4', 'sair'])
    play.interativo(Tabuleiro.de_dict(EXEMPLO), ExecutorQueFalha(moveu=True), SessionLog(None),
                    entrada=lambda _: next(comandos))
    assert 'Estado incerto' in capsys.readouterr().out


# --------------------------------------------------------------------------- T-12

def test_T12_pela_interface(tmp_path):
    assert run_t12.main(['--logs', str(tmp_path)]) == 0
    linhas = run_t12.correr(run_t12.pasta_dos_casos(), SessionLog(None))
    assert len(linhas) == 10
    assert sum(l['esperado'] == 'aceite' for l in linhas) == 6
    assert all(l['passou'] for l in linhas)
