"""Planejador de trajetórias A* (8-conectado) com suavização por linha de visão."""

from __future__ import annotations

import heapq
import math
from typing import Dict, List, Optional, Tuple

from projeto_final.core.costmap import OccupancyCostmap


_NEIGHBORS_8 = (
    (1, 0, 1.0),
    (-1, 0, 1.0),
    (0, 1, 1.0),
    (0, -1, 1.0),
    (1, 1, math.sqrt(2.0)),
    (-1, 1, math.sqrt(2.0)),
    (1, -1, math.sqrt(2.0)),
    (-1, -1, math.sqrt(2.0)),
)


def bresenham_cells(
    start: Tuple[int, int],
    end: Tuple[int, int],
) -> List[Tuple[int, int]]:
    """Retorna todas as células inteiras ao longo do segmento entre start e end."""
    x0, y0 = start
    x1, y1 = end
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy

    cells: List[Tuple[int, int]] = []
    while True:
        cells.append((x0, y0))
        if x0 == x1 and y0 == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x0 += sx
        if e2 < dx:
            err += dx
            y0 += sy
    return cells


def has_line_of_sight(
    costmap: OccupancyCostmap,
    a: Tuple[int, int],
    b: Tuple[int, int],
    allow_unknown: bool = False,
    max_soft_cost: float = 2.5,
) -> bool:
    """Verifica se o segmento reto entre `a` e `b` é livre e não raspa em paredes."""
    for gx, gy in bresenham_cells(a, b):
        if not costmap.is_navigable(gx, gy, allow_unknown=allow_unknown):
            return False
        if (gx, gy) != a and (gx, gy) != b and costmap.cell_traversal_cost(gx, gy) > max_soft_cost:
            return False
    return True


def smooth_grid_path(
    costmap: OccupancyCostmap,
    grid_path: List[Tuple[int, int]],
    allow_unknown: bool = False,
) -> List[Tuple[int, int]]:
    """Remove waypoints redundantes mantendo visada livre entre pontos consecutivos."""
    if len(grid_path) <= 2:
        return list(grid_path)

    smoothed = [grid_path[0]]
    idx = 0
    n = len(grid_path)
    while idx < n - 1:
        next_idx = n - 1
        while next_idx > idx + 1:
            if has_line_of_sight(costmap, grid_path[idx], grid_path[next_idx], allow_unknown):
                break
            next_idx -= 1
        smoothed.append(grid_path[next_idx])
        idx = next_idx
    return smoothed


def astar_plan_grid(
    costmap: OccupancyCostmap,
    start_cell: Tuple[int, int],
    goal_cell: Tuple[int, int],
    allow_unknown: bool = False,
    max_expansions: int = 80000,
) -> Optional[List[Tuple[int, int]]]:
    """Planeja caminho em células da grade usando A* com prevenção de corte de quina."""
    start = costmap.nearest_navigable_cell(
        start_cell[0], start_cell[1], max_radius_cells=12, allow_unknown=allow_unknown
    )
    goal = costmap.nearest_navigable_cell(
        goal_cell[0], goal_cell[1], max_radius_cells=12, allow_unknown=allow_unknown
    )
    if start is None or goal is None:
        return None
    if start == goal:
        return [start]

    open_heap: List[Tuple[float, int, Tuple[int, int]]] = []
    counter = 0
    heapq.heappush(open_heap, (0.0, counter, start))

    came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
    g_score: Dict[Tuple[int, int], float] = {start: 0.0}
    closed = set()
    expansions = 0

    gx_goal, gy_goal = goal

    while open_heap and expansions < max_expansions:
        _, _, current = heapq.heappop(open_heap)
        if current in closed:
            continue
        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            path.reverse()
            return path

        closed.add(current)
        expansions += 1
        cx, cy = current
        cur_g = g_score[current]

        for dx, dy, step_cost in _NEIGHBORS_8:
            nx, ny = cx + dx, cy + dy
            nxt = (nx, ny)
            if nxt in closed or not costmap.is_navigable(nx, ny, allow_unknown=allow_unknown):
                continue

            # Impede corte de quina em diagonais
            if dx != 0 and dy != 0:
                if not (
                    costmap.is_navigable(cx + dx, cy, allow_unknown=allow_unknown)
                    and costmap.is_navigable(cx, cy + dy, allow_unknown=allow_unknown)
                ):
                    continue

            tentative_g = cur_g + step_cost + costmap.cell_traversal_cost(nx, ny)
            if tentative_g < g_score.get(nxt, float('inf')):
                came_from[nxt] = current
                g_score[nxt] = tentative_g
                h = math.hypot(gx_goal - nx, gy_goal - ny)
                counter += 1
                heapq.heappush(open_heap, (tentative_g + h, counter, nxt))

    return None


def astar_plan_world(
    costmap: OccupancyCostmap,
    start_xy: Tuple[float, float],
    goal_xy: Tuple[float, float],
    allow_unknown: bool = False,
    smooth: bool = True,
) -> Optional[List[Tuple[float, float]]]:
    """Planeja trajetória em coordenadas de mundo (metros) no frame 'map'."""
    start_cell = costmap.world_to_grid(start_xy[0], start_xy[1])
    goal_cell = costmap.world_to_grid(goal_xy[0], goal_xy[1])
    grid_path = astar_plan_grid(
        costmap, start_cell, goal_cell, allow_unknown=allow_unknown
    )
    if not grid_path:
        return None
    if smooth:
        grid_path = smooth_grid_path(costmap, grid_path, allow_unknown=allow_unknown)
    world_path = [costmap.grid_to_world(gx, gy) for gx, gy in grid_path]
    # Remove ponto inicial se praticamente coincidente com o robô
    if len(world_path) > 1 and math.hypot(
        world_path[0][0] - start_xy[0], world_path[0][1] - start_xy[1]
    ) < costmap.resolution * 1.5:
        world_path = world_path[1:]
    return world_path
