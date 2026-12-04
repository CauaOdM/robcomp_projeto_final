"""Exploração autônoma por fronteiras (Frontier Exploration) para labirinto desconhecido."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Callable, List, Optional, Sequence, Tuple
import numpy as np

from projeto_final.core.costmap import OccupancyCostmap
from projeto_final.core.geometry import distance_2d, normalize_angle
from projeto_final.core.planner import astar_plan_world


@dataclass(frozen=True)
class FrontierCluster:
    target_xy: Tuple[float, float]
    centroid_xy: Tuple[float, float]
    size: int


def find_frontiers(
    costmap: OccupancyCostmap,
    min_cluster_cells: int = 6,
) -> List[FrontierCluster]:
    """Identifica fronteiras (células navegáveis adjacentes a desconhecidas) e agrupa via BFS."""
    nav = costmap.navigable_mask
    unk = costmap.unknown_mask
    h, w = nav.shape
    if h < 3 or w < 3:
        return []

    adj_unknown = np.zeros((h, w), dtype=bool)
    adj_unknown[1:, :] |= unk[:-1, :]
    adj_unknown[:-1, :] |= unk[1:, :]
    adj_unknown[:, 1:] |= unk[:, :-1]
    adj_unknown[:, :-1] |= unk[:, 1:]

    frontier_mask = nav & adj_unknown
    ys, xs = np.nonzero(frontier_mask)
    if ys.size == 0:
        return []

    visited = np.zeros((h, w), dtype=bool)
    clusters: List[FrontierCluster] = []

    for start_y, start_x in zip(ys.tolist(), xs.tolist()):
        if visited[start_y, start_x]:
            continue
        queue = deque([(start_x, start_y)])
        visited[start_y, start_x] = True
        cells: List[Tuple[int, int]] = []

        while queue:
            cx, cy = queue.popleft()
            cells.append((cx, cy))
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    nx, ny = cx + dx, cy + dy
                    if 0 <= nx < w and 0 <= ny < h and not visited[ny, nx] and frontier_mask[ny, nx]:
                        visited[ny, nx] = True
                        queue.append((nx, ny))

        if len(cells) < min_cluster_cells:
            continue

        mean_gx = sum(c[0] for c in cells) / len(cells)
        mean_gy = sum(c[1] for c in cells) / len(cells)
        centroid_xy = costmap.grid_to_world(int(round(mean_gx)), int(round(mean_gy)))

        # Escolhe a célula navegável do próprio cluster mais próxima do centróide
        best_cell = min(
            cells,
            key=lambda c: (c[0] - mean_gx) ** 2 + (c[1] - mean_gy) ** 2,
        )
        safe_cell = costmap.nearest_navigable_cell(best_cell[0], best_cell[1], max_radius_cells=4)
        if safe_cell is None:
            continue
        target_xy = costmap.grid_to_world(safe_cell[0], safe_cell[1])
        clusters.append(
            FrontierCluster(
                target_xy=target_xy,
                centroid_xy=centroid_xy,
                size=len(cells),
            )
        )

    return clusters


def _reachable_navigable_mask(
    costmap: OccupancyCostmap,
    robot_xy: Tuple[float, float],
) -> Optional[np.ndarray]:
    """Calcula a máscara de células navegáveis conectadas à posição atual do robô (BFS 8-conectado)."""
    start_gx, start_gy = costmap.world_to_grid(robot_xy[0], robot_xy[1])
    start = costmap.nearest_navigable_cell(start_gx, start_gy, max_radius_cells=12, allow_unknown=False)
    if start is None:
        return None

    h, w = costmap.navigable_mask.shape
    nav = costmap.navigable_mask
    reachable = np.zeros((h, w), dtype=bool)
    sx, sy = start
    reachable[sy, sx] = True
    queue = deque([(sx, sy)])

    while queue:
        cx, cy = queue.popleft()
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1), (1, -1), (-1, -1)):
            nx, ny = cx + dx, cy + dy
            if 0 <= nx < w and 0 <= ny < h and not reachable[ny, nx] and nav[ny, nx]:
                if dx != 0 and dy != 0 and not (nav[cy, nx] and nav[ny, cx]):
                    continue
                reachable[ny, nx] = True
                queue.append((nx, ny))

    return reachable


def select_best_frontier(
    costmap: OccupancyCostmap,
    robot_xy: Tuple[float, float],
    blacklist: Sequence[Tuple[float, float]] = (),
    blacklist_radius_m: float = 0.25,
    min_cluster_cells: int = 6,
    min_robot_dist_m: float = 0.20,
    robot_yaw: Optional[float] = None,
    current_target_xy: Optional[Tuple[float, float]] = None,
    is_forbidden_xy: Optional[Callable[[Tuple[float, float]], bool]] = None,
) -> Tuple[Optional[FrontierCluster], Optional[List[Tuple[float, float]]]]:
    """Seleciona a melhor fronteira alcançável equilibrando ganho de informação, distância e sentido à frente.

    Retorna (melhor_fronteira, caminho_world_A_estrela) ou (None, None) se não houver.
    """
    clusters = find_frontiers(costmap, min_cluster_cells=min_cluster_cells)
    if not clusters:
        return (None, None)

    reachable = _reachable_navigable_mask(costmap, robot_xy)
    if reachable is None:
        return (None, None)

    candidates: List[Tuple[float, FrontierCluster]] = []
    for cluster in clusters:
        if is_forbidden_xy is not None and is_forbidden_xy(cluster.target_xy):
            continue
        gx, gy = costmap.world_to_grid(cluster.target_xy[0], cluster.target_xy[1])
        if not costmap.in_bounds(gx, gy) or not reachable[gy, gx]:
            continue
        if any(distance_2d(cluster.target_xy, b) <= blacklist_radius_m for b in blacklist):
            continue
        dist = distance_2d(robot_xy, cluster.target_xy)
        if dist < min_robot_dist_m:
            continue
        # Score maior é melhor: favorece fronteiras próximas, penaliza dar meia-volta e evita oscilar
        score = math.log1p(cluster.size) / (dist + 0.35)
        if robot_yaw is not None:
            bearing = math.atan2(
                cluster.target_xy[1] - robot_xy[1],
                cluster.target_xy[0] - robot_xy[0],
            )
            angle_diff = abs(normalize_angle(bearing - robot_yaw))
            forward_factor = 0.22 + 0.78 * (0.5 * (1.0 + math.cos(angle_diff))) ** 1.5
            score *= forward_factor
        if current_target_xy is not None and distance_2d(cluster.target_xy, current_target_xy) <= 0.45:
            score *= 1.35
        candidates.append((score, cluster))

    candidates.sort(key=lambda item: item[0], reverse=True)

    # Planeja com A* somente entre fronteiras comprovadamente conectadas ao robô
    for _, cluster in candidates:
        path = astar_plan_world(costmap, robot_xy, cluster.target_xy, allow_unknown=False)
        if path:
            return (cluster, path)

    return (None, None)


def select_unvisited_goal(
    costmap: OccupancyCostmap,
    robot_xy: Tuple[float, float],
    visited_xy: Sequence[Tuple[float, float]],
    blacklist: Sequence[Tuple[float, float]] = (),
    blacklist_radius_m: float = 0.25,
    min_unvisited_dist_m: float = 0.50,
    min_robot_dist_m: float = 0.35,
    robot_yaw: Optional[float] = None,
    is_forbidden_xy: Optional[Callable[[Tuple[float, float]], bool]] = None,
    stride: int = 3,
) -> Tuple[Optional[Tuple[float, float]], Optional[List[Tuple[float, float]]]]:
    """Seleciona uma área livre já mapeada pelo LiDAR mas ainda não visitada pela câmera."""
    reachable = _reachable_navigable_mask(costmap, robot_xy)
    if reachable is None:
        return (None, None)

    ys, xs = np.nonzero(reachable)
    if ys.size == 0:
        return (None, None)

    # Subamostragem regular para manter planejamento em poucos milissegundos
    step = max(1, int(stride))
    mask_sub = ((ys % step) == 0) & ((xs % step) == 0)
    ys = ys[mask_sub]
    xs = xs[mask_sub]
    if ys.size == 0:
        return (None, None)

    wx = costmap.origin_x + (xs.astype(np.float64) + 0.5) * costmap.resolution
    wy = costmap.origin_y + (ys.astype(np.float64) + 0.5) * costmap.resolution
    dist_robot = np.hypot(wx - robot_xy[0], wy - robot_xy[1])

    if visited_xy:
        vis = np.asarray(visited_xy, dtype=np.float64)
        dx = wx[:, None] - vis[None, :, 0]
        dy = wy[:, None] - vis[None, :, 1]
        min_vis_dist = np.min(np.hypot(dx, dy), axis=1)
    else:
        min_vis_dist = dist_robot.copy()

    candidates: List[Tuple[float, Tuple[float, float]]] = []
    for i in range(wx.size):
        if dist_robot[i] < min_robot_dist_m:
            continue
        if min_vis_dist[i] < min_unvisited_dist_m:
            continue
        pt = (float(wx[i]), float(wy[i]))
        if is_forbidden_xy is not None and is_forbidden_xy(pt):
            continue
        if any(distance_2d(pt, b) <= blacklist_radius_m for b in blacklist):
            continue
        soft = float(costmap.soft_cost[ys[i], xs[i]])
        score = float(min_vis_dist[i]) / ((0.65 + 0.35 * float(dist_robot[i])) * (1.0 + 0.4 * soft))
        if robot_yaw is not None:
            bearing = math.atan2(pt[1] - robot_xy[1], pt[0] - robot_xy[0])
            angle_diff = abs(normalize_angle(bearing - robot_yaw))
            score *= 0.55 + 0.45 * (0.5 * (1.0 + math.cos(angle_diff)))
        candidates.append((score, pt))

    if not candidates:
        return (None, None)

    candidates.sort(key=lambda item: item[0], reverse=True)
    for _, pt in candidates[:16]:
        path = astar_plan_world(costmap, robot_xy, pt, allow_unknown=False)
        if path:
            return (pt, path)

    return (None, None)
