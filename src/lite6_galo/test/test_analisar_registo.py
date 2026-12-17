"""analisar_registo: reconstrução da sessão (T-08 d) e tempos / home (T-06)."""
import csv

from lite6_galo import analisar_registo as ar
from lite6_galo import play
from lite6_galo.plan import Resultado
from lite6_galo.rules import Tabuleiro
from lite6_galo.session_log import SessionLog


class RoboFalso:
    """Devolve segmentos como o executor do lite6_challenge."""
    nome = 'robo'

    def __init__(self):
        self.n = 0

    def executar(self, plano):
        self.n += 1
        home = [0.0, 0.17 + 0.001 * self.n, 0.55, 0.0, 0.38, 0.0]
        segs = [{'acao': 'above', 'passo': 0, 'q_fim': [0.4, 0.3, 0.6, 0, 0.3, 0.4], 'codigo': 0,
                 'sigma_min_planeado': 0.11, 'sigma_min_medido': 0.12},
                {'acao': 'close', 'passo': 0, 'garra': 'close', 'ok': True, 'finger_joint1': 0.0025},
                {'acao': 'back to home', 'passo': 0, 'q_fim': home, 'codigo': 0}]
        return Resultado(ok=True, moveu=True, robo={'executor': 'robo', 'segmentos': segs,
                                                    'tempo_s': 7.4})


def sessao(tmp_path):
    it = iter(['a1', 'd4', 'c3', 'sair'])
    with SessionLog(tmp_path) as log:
        log.registar('inicio', executor='robo', modo='interativo', estado={})
        play.interativo(Tabuleiro(), RoboFalso(), log, entrada=lambda _: next(it), modo=1,
                        pessoa='X', espera=0)
    return log.caminho


def test_reconstroi_jogada_a_jogada(tmp_path):
    texto = '\n'.join(ar.reconstruir(ar.ler(sessao(tmp_path))))
    assert 'MODO 1: robô contra pessoa; robô=O, pessoa=X' in texto
    assert '#1  pessoa   escreveu "a1"' in texto and 'ACEITE: X em a1 (posta à mão)' in texto
    assert '#2  robô     escolheu "b2"' in texto and 'plano: colocar O: o1 -> b2' in texto
    assert "RECUSADA: 'd4' não existe" in texto and '[sem movimento]' in texto
    assert 'código    0  q_fim(°)=' in texto and 'garra close  ok' in texto
    assert 'FIM DA SESSÃO' in texto


def test_tempos_e_dispersao_de_home(tmp_path):
    r = ar.tempos_t06(ar.ler(sessao(tmp_path)))
    assert r['jogadas_do_robo'] == 2 and r['ciclo_s']['n'] == 2
    assert r['dispersao_home_graus'][1] == round(0.0573, 3)      # 0.001 rad entre as duas
    linhas = '\n'.join(ar.relatorio_t06(r))
    assert 'cumpre o alvo' in linhas and '< 0.5° em todas: OK' in linhas


def test_csv_e_main(tmp_path, capsys):
    caminho = sessao(tmp_path)
    f = tmp_path / 't.csv'
    assert ar.main([str(tmp_path), '--csv', str(f)]) == 0         # pasta: usa o mais recente
    linhas = list(csv.reader(f.open(encoding='utf-8')))
    assert linhas[0][:3] == ['n', 'hora', 'quem'] and len(linhas) == 3
    assert str(caminho) in capsys.readouterr().out


def test_registo_simulado_sem_juntas(tmp_path):
    it = iter(['a1', 'sair'])
    with SessionLog(tmp_path) as log:
        play.interativo(Tabuleiro(), play.ExecutorSimulado(), log, entrada=lambda _: next(it),
                        modo=1, pessoa='X', espera=0)
    linhas = '\n'.join(ar.relatorio_t06(ar.tempos_t06(ar.ler(log.caminho))))
    assert 'não tem juntas' in linhas


def test_sem_registos(tmp_path):
    assert ar.main([str(tmp_path)]) == 2


def test_usa_o_home_medido_pelo_executor(tmp_path):
    """O executor do lite6_challenge (025e0e2) guarda robo['home'] com as juntas medidas."""
    class ComHome(RoboFalso):
        def executar(self, plano):
            r = super().executar(plano)
            r.robo['home'] = {'q_graus': [0.0, 10.0 + 0.2 * self.n, 31.5, 0.0, 21.8, 0.0],
                              'desvio_graus': [0.0] * 6, 'desvio_max_graus': 0.2 * self.n}
            r.robo['registo_juntas'] = f'~/shared/logs/juntas/plano_{self.n}.json'
            r.robo['amostras_juntas'] = 120
            return r
    it = iter(['a1', 'c3', 'sair'])
    with SessionLog(tmp_path) as log:
        play.interativo(Tabuleiro(), ComHome(), log, entrada=lambda _: next(it), modo=1,
                        pessoa='X', espera=0)
    eventos = ar.ler(log.caminho)
    r = ar.tempos_t06(eventos)
    assert r['dispersao_home_graus'][1] == 0.2                     # 10.2 vs 10.4
    texto = '\n'.join(ar.reconstruir(eventos))
    assert 'home medido (°)' in texto and 'plano_1.json (120 amostras)' in texto
