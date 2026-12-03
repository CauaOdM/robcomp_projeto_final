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
