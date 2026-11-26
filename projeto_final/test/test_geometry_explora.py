"""Checagens sem robo dos frames e do recuo da fronteira."""

import math

import numpy as np
from nav_msgs.msg import OccupancyGrid

from projeto_final.geometry import compose_planar, normalize_angle
from projeto_final.explora import ExploraLabirinto


def test_compose_planar_rotates_odom_into_map():
    x, y, yaw = compose_planar(2, 3, math.pi / 2, 1, 0, math.pi / 2)
    assert math.isclose(x, 2)
    assert math.isclose(y, 4)
    assert math.isclose(normalize_angle(yaw), math.pi, abs_tol=1e-9)


def planner_stub():
    planner = ExploraLabirinto.__new__(ExploraLabirinto)
    planner.mapa = OccupancyGrid()
    planner.mapa.info.width = 30
    planner.mapa.info.height = 30
    planner.mapa.info.resolution = 0.1
    planner.mapa.info.origin.orientation.w = 1.0
    planner.mapa.data = np.zeros(900, dtype=np.int8).tolist()
    planner.x = planner.x0 = 1.0
    planner.y = planner.y0 = 1.0
    planner.yaw0 = 0.0
    planner.dist_muro = 0.2
    planner.espessura_muro = 0.4
    planner.meia_largura_muro = 1.0
    planner.raio_giro = 0.3
    planner.raio_blacklist = 0.3
    planner.recuo_fronteira = 0.25
    planner.dist_min_alvo = 0.1
    planner.limiar_livre = 50
    planner.limiar_parede = 65
    planner.blacklist = []
    return planner


def test_virtual_wall_and_frontier_standoff():
    planner = planner_stub()
    muro = planner.mascara_muro()
    assert muro[10, 7]  # x=0.75 m, atras da entrada.
    assert not muro[10, 15]
    alvo = planner.escolhe_alvo([[(10, 18)]])
    assert alvo is not None
    fx, fy = planner.celula_para_mundo(10, 18)
    assert math.isclose(math.hypot(alvo[0] - fx, alvo[1] - fy), 0.25, abs_tol=1e-9)
