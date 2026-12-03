"""Testes unitários para Costmap, planejador A* com suavização e Frontier Exploration."""

import numpy as np

from projeto_final.core.costmap import OccupancyCostmap
from projeto_final.core.frontier import find_frontiers, select_best_frontier
from projeto_final.core.planner import astar_plan_world


def _build_synthetic_maze() -> OccupancyCostmap:
    """Cria grade 60x60 (3m x 3m, res=0.05m) com parede interna e área desconhecida."""
    grid = np.zeros((60, 60), dtype=np.int16)
    # Bordas externas ocupadas
    grid[0, :] = 100
    grid[-1, :] = 100
    grid[:, 0] = 100
    grid[:, -1] = 100
    # Parede interna vertical em x=30 com passagem aberta no topo (y=42..58)
    grid[1:42, 30] = 100
    # Região desconhecida no canto inferior direito
    grid[5:25, 42:58] = -1
    return OccupancyCostmap(
        raw_grid=grid,
        resolution=0.05,
        origin_x=0.0,
        origin_y=0.0,
        lethal_radius_m=0.18,
        soft_radius_m=0.26,
    )


def test_costmap_inflation_blocks_near_walls():
    cm = _build_synthetic_maze()
    # Célula adjacente à parede interna (x=29, y=20) deve estar na camada letal
    assert not cm.is_navigable(29, 20)
    # Centro do corredor esquerdo (x=15, y=20) deve ser livre e sem custo alto
    assert cm.is_navigable(15, 20)
    assert cm.cell_traversal_cost(15, 20) == 0.0
    # Área desconhecida não navegável quando allow_unknown=False
    assert not cm.is_navigable(50, 15, allow_unknown=False)
    assert cm.is_navigable(50, 15, allow_unknown=True)


def test_astar_navigates_around_wall_and_avoids_unknown():
    cm = _build_synthetic_maze()
    start_xy = cm.grid_to_world(12, 12)
    goal_xy = cm.grid_to_world(45, 48)

    path = astar_plan_world(cm, start_xy, goal_xy, allow_unknown=False, smooth=True)
    assert path is not None
    assert len(path) >= 2
    # Todos os waypoints do caminho devem ser navegáveis e não entrar em desconhecido
    for wx, wy in path:
        gx, gy = cm.world_to_grid(wx, wy)
        assert cm.is_navigable(gx, gy, allow_unknown=False)
    # Deve terminar próximo ao destino
    assert np.hypot(path[-1][0] - goal_xy[0], path[-1][1] - goal_xy[1]) <= 0.12


def test_frontier_detection_and_blacklist():
    cm = _build_synthetic_maze()
    frontiers = find_frontiers(cm, min_cluster_cells=5)
    assert len(frontiers) >= 1

    robot_xy = cm.grid_to_world(12, 12)
    best, path = select_best_frontier(cm, robot_xy, min_cluster_cells=5)
    assert best is not None
    assert path is not None and len(path) >= 1

    # Colocar a fronteira escolhida na blacklist com raio grande deve filtrá-la
    best_after, _ = select_best_frontier(
        cm,
        robot_xy,
        blacklist=[best.target_xy],
        blacklist_radius_m=2.0,
        min_cluster_cells=5,
    )
    assert best_after is None
