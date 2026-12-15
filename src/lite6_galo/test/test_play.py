"""Plano físico, interface e registo sem robô."""
import json

from lite6_galo import play, run_casos
from lite6_galo.plan import ExecutorSimulado, Passo, Resultado, planear, planear_arrumacao
from lite6_galo.rules import O, X, Tabuleiro
from lite6_galo.session_log import SessionLog


class ExecutorQueFalha:
    nome = 'falha'

    def __init__(self, moveu):
        self.moveu = moveu

    def executar(self, plano):
        return Resultado(ok=False, moveu=self.moveu, motivo='teste', passo=0)


class ExecutorEspiao(ExecutorSimulado):
    def __init__(self):
        self.planos = []

    def executar(self, plano):
        self.planos.append(plano)
        return super().executar(plano)


def ler_registo(log):
    return [json.loads(l) for l in log.caminho.read_text(encoding='utf-8').splitlines()]


# --------------------------------------------------------------------------- plano

def test_plano_pega_da_reserva_por_ordem():
    t = Tabuleiro.de_dict({'X': ['a1', 'c3'], 'O': ['b2']})
    assert planear(t, t.validar('a3')) == [Passo('colocar', O, 'o2', 'a3')]
    assert str(planear(Tabuleiro(), Tabuleiro().validar('b2'))[0]) == \
        'colocar X: pegar de x1 (reserva) -> pousar em b2'


# --------------------------------------------------------------------------- processar_jogada

def test_jogada_ilegal_nao_chega_ao_robo(tmp_path):
    robo = ExecutorEspiao()
    with SessionLog(tmp_path) as log:
        d = play.processar_jogada(Tabuleiro.de_dict({'X': ['b2']}), 'b2', robo, log)
    assert not d.aceite and 'ocupada' in d.motivo and robo.planos == []
    ev = [e for e in ler_registo(log) if e['evento'] == 'jogada'][0]
    assert ev['aceite'] is False and 'ocupada' in ev['motivo']


def test_jogada_legal_atualiza_e_regista(tmp_path):
    with SessionLog(tmp_path) as log:
        d = play.processar_jogada(Tabuleiro.de_dict({'X': ['a1', 'b1'], 'O': ['a2', 'b2']}),
                                  'c1', ExecutorSimulado(), log)
    assert d.aceite and d.tabuleiro.resultado() == 'ganhou X'
    ev = [e for e in ler_registo(log) if e['evento'] == 'jogada'][0]
    assert ev['jogada'] == 'X em c1' and ev['fim'] == 'ganhou X'
    assert ev['plano'] == [{'tipo': 'colocar', 'marca': 'X', 'origem': 'x3', 'destino': 'c1'}]


def test_recusa_do_planeamento_nao_muda_o_estado():
    t = Tabuleiro()
    d = play.processar_jogada(t, 'b2', ExecutorQueFalha(moveu=False), SessionLog(None))
    assert not d.aceite and not d.incerto and d.tabuleiro is t


def test_falha_a_meio_deixa_estado_incerto():
    d = play.processar_jogada(Tabuleiro(), 'b2', ExecutorQueFalha(moveu=True), SessionLog(None))
    assert not d.aceite and d.incerto and d.tabuleiro is None


# --------------------------------------------------------------------------- linha de comandos

def test_uma_jogada_codigos_de_saida(tmp_path, capsys):
    base = ['--X', 'b2', '--logs', str(tmp_path)]
    assert play.main(base + ['--jogada', 'a1']) == 0
    assert play.main(base + ['--jogada', 'b2']) == 1
    assert play.main(['--X', 'a1,b1,c3', '--sem-registo']) == 2      # estado impossível
    saida = capsys.readouterr().out
    assert 'pegar de o1' in saida and 'ocupada' in saida


def test_estado_por_ficheiro(tmp_path):
    f = tmp_path / 'e.json'
    f.write_text(json.dumps({'X': ['b2'], 'O': [], 'jogada': 'c3'}), encoding='utf-8')
    assert play.main(['--estado', str(f), '--sem-registo']) == 0


def test_partida_interativa_ate_ao_fim(tmp_path, capsys):
    comandos = iter(['b2', 'b2', 'a1', 'a3', 'b1', 'c1', 'legais', 'c3',
                     f'guardar {tmp_path / "s.json"}', 'sair'])
    final = play.interativo(Tabuleiro(), ExecutorSimulado(), SessionLog(None),
                            entrada=lambda _: next(comandos))
    saida = capsys.readouterr().out
    assert 'RECUSADA: b2 está ocupada' in saida
    assert 'Fim de jogo: A peça X ganhou!' in saida           # a3, b2, c1: diagonal
    assert 'já terminou' in saida and '(nenhuma: A peça X ganhou!)' in saida
    assert final.terminado()
    assert json.loads((tmp_path / 's.json').read_text(encoding='utf-8'))['X'] == ['a3', 'b2', 'c1']


def test_depois_de_falha_bloqueia_ate_carregar(tmp_path, capsys):
    f = tmp_path / 'e.json'
    f.write_text(json.dumps({'X': ['b2']}), encoding='utf-8')
    comandos = iter(['b2', 'a1', f'carregar {f}', 'sair'])
    final = play.interativo(Tabuleiro(), ExecutorQueFalha(moveu=True), SessionLog(None),
                            entrada=lambda _: next(comandos))
    assert 'Estado incerto' in capsys.readouterr().out
    assert final.casas == {'b2': X}


# --------------------------------------------------------------------------- casos

def test_casos_pela_interface(tmp_path):
    assert run_casos.main(['--logs', str(tmp_path)]) == 0
    linhas = run_casos.correr(run_casos.pasta_dos_casos(), SessionLog(None))
    assert len(linhas) == 10 and sum(l['esperado'] == 'aceite' for l in linhas) == 6


def test_novo_jogo_depois_do_fim(capsys):
    comandos = iter(['c1', 'a3', 'novo', 'b2', 'sair'])
    with SessionLog(None) as log:
        final = play.interativo(Tabuleiro.de_dict({'X': ['a1', 'b1'], 'O': ['a2', 'b2']}),
                                ExecutorSimulado(), log, entrada=lambda _: next(comandos))
    saida = capsys.readouterr().out
    assert 'A peça X ganhou!' in saida and saida.count('Escreve "arrumar"') == 2
    assert 'retira as marcas' in saida
    assert final.casas == {'b2': X} and final.vez == O       # o jogo novo continuou


# --------------------------------------------------------------------------- arrumar

def test_plano_de_arrumacao_enche_a_reserva_por_ordem():
    t = Tabuleiro.de_dict({'X': ['c3', 'a1', 'b2'], 'O': ['c1', 'a2']})
    assert planear_arrumacao(t) == [
        Passo('recolher', X, 'a1', 'x1'), Passo('recolher', X, 'b2', 'x2'),
        Passo('recolher', X, 'c3', 'x3'), Passo('recolher', O, 'c1', 'o1'),
        Passo('recolher', O, 'a2', 'o2'),
    ]
    assert str(planear_arrumacao(t)[0]) == 'recolher X: pegar em a1 -> pousar em x1 (reserva)'


def test_arrumar_depois_do_fim_comeca_jogo_novo(capsys):
    comandos = iter(['c1', 'arrumar', 'b2', 'sair'])
    robo = ExecutorEspiao()
    final = play.interativo(Tabuleiro.de_dict({'X': ['a1', 'b1'], 'O': ['a2', 'b2']}),
                            robo, SessionLog(None), entrada=lambda _: next(comandos))
    saida = capsys.readouterr().out
    assert 'tabuleiro arrumado (5 marcas)' in saida and 'Jogo novo' in saida
    assert len(robo.planos[1]) == 5                                  # 3 X + 2 O recolhidos
    assert planear(Tabuleiro(), Tabuleiro().validar('b2'))[0].origem == 'x1'
    assert final.casas == {'b2': X}


def test_arrumar_tabuleiro_vazio_nao_mexe(tmp_path):
    robo = ExecutorEspiao()
    with SessionLog(tmp_path) as log:
        d = play.processar_arrumacao(Tabuleiro(), robo, log)
    assert not d.aceite and 'vazio' in d.motivo and robo.planos == []
    assert [e for e in ler_registo(log) if e['evento'] == 'arrumar'][0]['aceite'] is False


def test_arrumar_falha_a_meio_fica_incerto():
    d = play.processar_arrumacao(Tabuleiro.de_dict({'X': ['b2']}), ExecutorQueFalha(moveu=True),
                                 SessionLog(None))
    assert d.incerto and d.tabuleiro is None


def test_arrumar_pela_linha_de_comandos(capsys):
    assert play.main(['--X', 'a1,b2', '--O', 'c3', '--arrumar', '--sem-registo']) == 0
    assert play.main(['--arrumar', '--sem-registo']) == 0                     # vazio: nada a fazer
    saida = capsys.readouterr().out
    assert 'recolher O: pegar em c3 -> pousar em o1' in saida and 'Nada a arrumar' in saida
