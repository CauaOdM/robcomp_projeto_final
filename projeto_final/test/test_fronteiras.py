"""Mapas sintéticos: acessibilidade, folga e conversão de referenciais."""

import math

import numpy as np
from nav_msgs.msg import OccupancyGrid

from projeto_final.fronteiras import Fronteiras


def criar_mapa(grade):
    mapa = OccupancyGrid()
    mapa.header.frame_id = 'map'
    mapa.info.resolution = 0.1
    mapa.info.height, mapa.info.width = grade.shape
    mapa.info.origin.orientation.w = 1.0
    mapa.data = grade.ravel().tolist()
    return mapa


def test_origem_rotacionada_e_centro_da_celula():
    mapa = criar_mapa(np.zeros((30, 30), dtype=np.int8))
    mapa.info.origin.position.x = 2.0
    mapa.info.origin.position.y = -1.0
    mapa.info.origin.orientation.z = math.sin(math.pi / 4)
    mapa.info.origin.orientation.w = math.cos(math.pi / 4)
    fronteiras = Fronteiras(mapa)
    x, y = fronteiras.celula_para_mundo(3, 5)
    assert math.isclose(x, 1.65, abs_tol=1e-7)
    assert math.isclose(y, -0.45, abs_tol=1e-7)
    assert fronteiras.mundo_para_celula(x, y) == (3, 5)
    assert fronteiras.mundo_para_celula(2.01, -1.01) == (-1, -1)


def test_fronteira_escolhida_e_livre_e_afastada_do_desconhecido():
    grade = np.full((40, 40), -1, dtype=np.int8)
    grade[5:35, 5:30] = 0
    fronteiras = Fronteiras(criar_mapa(grade))
    destino = fronteiras.escolher((1.5, 1.5, 0.0))
    assert destino is not None
    l, c = fronteiras.mundo_para_celula(*destino[:2])
    assert grade[l, c] == 0
    # O corpo cabe inteiramente na região conhecida, incluindo dois pixels ao redor.
    assert np.all(grade[l - 1:l + 2, c - 1:c + 2] == 0)


def test_parede_impede_escolha_de_fronteira_desconectada():
    grade = np.full((40, 50), 100, dtype=np.int8)
    grade[3:37, 3:22] = 0
    grade[3:37, 27:47] = 0
    grade[3:37, 46:] = -1
    fronteiras = Fronteiras(criar_mapa(grade))
    assert fronteiras.escolher((1.0, 1.0, 0.0)) is None


def test_passagem_menor_que_o_diametro_nao_e_navegavel():
    grade = np.full((40, 60), 100, dtype=np.int8)
    grade[5:35, 5:22] = 0
    grade[19:21, 22:38] = 0  # 20 cm: menor que o diâmetro de 36 cm.
    grade[5:35, 38:55] = 0
    grade[5:35, 54:] = -1
    fronteiras = Fronteiras(criar_mapa(grade))
    assert fronteiras.escolher((1.0, 1.0, 0.0)) is None


def test_barreira_da_entrada_nao_altera_mapa_do_cartographer():
    mapa = criar_mapa(np.zeros((40, 40), dtype=np.int8))
    fronteiras = Fronteiras(mapa)
    fronteiras.fechar_entrada((1.5, 1.5, math.pi / 2), largura=1.0)
    l, c = fronteiras.mundo_para_celula(1.5, 1.1)
    assert fronteiras.grade[l, c] == 100
    assert fronteiras.grade[20, 15] == 0
    assert all(valor == 0 for valor in mapa.data)


def test_mapa_explorado_sem_fronteiras_nao_produz_destino():
    fronteiras = Fronteiras(criar_mapa(np.zeros((30, 30), dtype=np.int8)))
    assert fronteiras.escolher((1.0, 1.0, 0.0)) is None


def test_partida_proxima_do_desconhecido_alcanca_area_livre_a_frente():
    grade = np.full((80, 80), -1, dtype=np.int8)
    grade[5:70, 20:70] = 0
    fronteiras = Fronteiras(criar_mapa(grade))
    pose = (2.05, 3.5, 0.0)
    destino = fronteiras.escolher(pose)
    assert destino is not None
    assert math.hypot(destino[0] - pose[0], destino[1] - pose[1]) >= 0.25


def test_fronteira_com_probabilidade_49_do_cartographer_e_considerada():
    grade = np.full((40, 40), -1, dtype=np.int8)
    grade[5:35, 5:35] = 49
    grade[6:34, 6:34] = 0
    fronteiras = Fronteiras(criar_mapa(grade))
    assert fronteiras.escolher((1.5, 1.5, 0.0)) is not None


def test_ajuste_da_partida_nao_salta_uma_faixa_desconhecida():
    grade = np.full((50, 60), -1, dtype=np.int8)
    grade[20:25, 20:21] = 0
    grade[10:40, 22:50] = 0
    mapa = criar_mapa(grade)
    mapa.info.resolution = 0.05
    fronteiras = Fronteiras(mapa, raio_robo=0.05)
    assert fronteiras.escolher((1.025, 1.125, 0.0)) is None


def test_prefere_avanco_maior_e_chega_olhando_na_direcao_do_deslocamento():
    grade = np.full((60, 60), -1, dtype=np.int8)
    grade[5:55, 5:55] = 0
    fronteiras = Fronteiras(criar_mapa(grade))
    pose = (0.85, 3.0, 0.0)  # Há fronteiras próximas e distantes.
    destino = fronteiras.escolher(pose)
    assert math.dist(destino[:2], pose[:2]) >= 0.6
    assert math.isclose(destino[2], math.atan2(destino[1] - pose[1], destino[0] - pose[0]))


def test_visitados_impedem_repetir_destino_mas_nao_bloqueiam_passagem():
    grade = np.full((40, 60), 100, dtype=np.int8)
    grade[15:25, 5:55] = 0
    grade[15:25, 54:] = -1
    fronteiras = Fronteiras(criar_mapa(grade))
    pose = (1.0, 2.0, 0.0)
    destino = fronteiras.escolher(pose)
    assert destino is not None
    # Um lugar já visitado no meio do único corredor não interrompe a rota.
    outro = fronteiras.escolher(pose, visitados=[(2.5, 2.0)])
    assert outro == destino
    # Evita selecionar novamente o mesmo trecho de fronteira ao chegar nele.
    outro = fronteiras.escolher(pose, visitados=[destino[:2]])
    assert outro is None or math.dist(outro[:2], destino[:2]) > 0.4


def test_fronteira_local_atras_da_entrada_nao_atrai_o_robo_para_fora():
    grade = np.full((60, 60), 100, dtype=np.int8)
    grade[23:37, 25:55] = 0
    grade[23:37, 24] = -1  # Borda desconhecida próxima atrás da entrada.
    grade[23:37, 54:] = -1  # Corredor ainda não explorado à frente.
    fronteiras = Fronteiras(criar_mapa(grade))
    pose = (2.85, 3.0, 0.0)
    fronteiras.fechar_entrada(pose, 1.5)
    destino = fronteiras.escolher(pose)
    assert destino is not None
    assert destino[0] > pose[0] + 0.6


def test_mapa_pequeno_ainda_permite_passo_menor_quando_necessario():
    grade = np.full((30, 30), -1, dtype=np.int8)
    grade[10:20, 10:20] = 0
    fronteiras = Fronteiras(criar_mapa(grade))
    pose = (1.5, 1.5, 0.0)
    destino = fronteiras.escolher(pose)
    assert destino is not None
    assert 0.25 <= math.dist(destino[:2], pose[:2]) < 0.6


def test_partida_dentro_da_margem_da_grade_pode_sair_se_o_corpo_cabe():
    grade = np.full((40, 40), 100, dtype=np.int8)
    grade[5:35, 5:30] = 0
    grade[5:35, 29:] = -1
    mapa = criar_mapa(grade)
    pose = (0.65, 1.5, 0.0)
    assert Fronteiras(mapa, raio_robo=0.14).escolher(pose) is not None
    # Um corpo maior que a folga inicial continua bloqueado.
    assert Fronteiras(mapa, raio_robo=0.25).escolher(pose) is None


def test_laser_permite_sair_da_inflacao_da_grade_sem_atravessar_parede():
    grade = np.full((40, 40), 100, dtype=np.int8)
    grade[5:35, 5:30] = 0
    grade[5:35, 29:] = -1
    fronteiras = Fronteiras(criar_mapa(grade), raio_robo=0.14)
    pose = (0.55, 1.5, 0.0)
    assert fronteiras.escolher(pose) is None
    assert fronteiras.escolher(pose, folga_atual=0.20) is not None
    assert fronteiras.escolher(pose, folga_atual=0.10) is None


def test_barreira_da_saida_fica_depois_da_tag_e_preserva_a_entrada():
    mapa = criar_mapa(np.zeros((60, 60), dtype=np.int8))
    fronteiras = Fronteiras(mapa)
    entrada = (1.5, 1.5, 0.0)
    fronteiras.fechar_entrada(entrada, 1.0)
    fronteiras.fechar_saida((3.0, 3.0, math.pi / 2), 0.5, 1.0)
    l,c = fronteiras.mundo_para_celula(3.0, 3.7)
    assert fronteiras.grade[l,c] == 100
    assert fronteiras.entrada == entrada
    assert all(v == 0 for v in mapa.data)
