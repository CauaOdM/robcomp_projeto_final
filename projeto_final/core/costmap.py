"""Costmap 2D a partir de OccupancyGrid com inflação de obstáculos e custo suave."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Optional, Tuple
import numpy as np


@dataclass
class OccupancyCostmap:
    """Representação matricial do mapa /map (row=gy, col=gx) com camadas de segurança."""

    raw_grid: np.ndarray  # int8/int16: -1 desconhecido, 0..100 ocupação
    resolution: float
    origin_x: float
    origin_y: float
    occupied_threshold: int = 50
    lethal_radius_m: float = 0.21
    soft_radius_m: float = 0.28
    soft_cost_weight: float = 4.0

    def __post_init__(self) -> None:
        self.raw_grid = np.asarray(self.raw_grid, dtype=np.int16)
        if self.raw_grid.ndim != 2:
            raise ValueError('raw_grid deve ser uma matriz 2D (altura x largura).')
        self.height, self.width = self.raw_grid.shape

        self.unknown_mask = self.raw_grid < 0
        self.obstacle_mask = self.raw_grid >= self.occupied_threshold
        self.raw_free_mask = (~self.unknown_mask) & (~self.obstacle_mask)

        self.dist_to_obstacle_cells = self._compute_clipped_euclidean_distance(
            self.obstacle_mask,
            max_radius_cells=max(1, int(math.ceil(self.soft_radius_m / self.resolution))),
        )
        lethal_cells = self.lethal_radius_m / self.resolution
        soft_cells = max(lethal_cells + 1e-6, self.soft_radius_m / self.resolution)

        self.lethal_mask = self.obstacle_mask | (self.dist_to_obstacle_cells <= lethal_cells)
        self.navigable_mask = self.raw_free_mask & (~self.lethal_mask)

        # Custo suave decrescente da borda letal até soft_radius para centralizar em corredores
        self.soft_cost = np.zeros((self.height, self.width), dtype=np.float32)
        in_soft = (~self.lethal_mask) & (self.dist_to_obstacle_cells < soft_cells)
        if np.any(in_soft):
            ratio = (soft_cells - self.dist_to_obstacle_cells[in_soft]) / max(
                soft_cells - lethal_cells, 1e-6
            )
            self.soft_cost[in_soft] = (self.soft_cost_weight * np.clip(ratio, 0.0, 1.0)).astype(
                np.float32
            )

    @staticmethod
    def _compute_clipped_euclidean_distance(
        obstacle_mask: np.ndarray,
        max_radius_cells: int,
    ) -> np.ndarray:
        """Distância euclidiana exata (limitada a max_radius_cells) em NumPy puro."""
        h, w = obstacle_mask.shape
        inf_val = float(max_radius_cells + 2)
        dist_sq = np.full((h, w), inf_val * inf_val, dtype=np.float32)
        if not np.any(obstacle_mask):
            return np.full((h, w), inf_val, dtype=np.float32)

        dist_sq[obstacle_mask] = 0.0
        r = max_radius_cells
        r_sq = r * r

        # Deslocamentos dentro do disco de raio r
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                d2 = dx * dx + dy * dy
                if d2 == 0 or d2 > r_sq:
                    continue
                src_y0 = max(0, -dy)
                src_y1 = min(h, h - dy)
                src_x0 = max(0, -dx)
                src_x1 = min(w, w - dx)

                dst_y0 = max(0, dy)
                dst_y1 = min(h, h + dy)
                dst_x0 = max(0, dx)
                dst_x1 = min(w, w + dx)

                obs_slice = obstacle_mask[src_y0:src_y1, src_x0:src_x1]
                if np.any(obs_slice):
                    target = dist_sq[dst_y0:dst_y1, dst_x0:dst_x1]
                    np.minimum(target, np.where(obs_slice, float(d2), target), out=target)

        return np.sqrt(dist_sq)

    def in_bounds(self, gx: int, gy: int) -> bool:
        return 0 <= gx < self.width and 0 <= gy < self.height

    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        gx = int(math.floor((x - self.origin_x) / self.resolution))
        gy = int(math.floor((y - self.origin_y) / self.resolution))
        return (gx, gy)

    def grid_to_world(self, gx: int, gy: int) -> Tuple[float, float]:
        x = self.origin_x + (gx + 0.5) * self.resolution
        y = self.origin_y + (gy + 0.5) * self.resolution
        return (x, y)

    def is_navigable(self, gx: int, gy: int, allow_unknown: bool = False) -> bool:
        if not self.in_bounds(gx, gy):
            return False
        if self.lethal_mask[gy, gx]:
            return False
        if not allow_unknown and self.unknown_mask[gy, gx]:
            return False
        return True

    def is_raw_free(self, gx: int, gy: int) -> bool:
        if not self.in_bounds(gx, gy):
            return False
        return bool(self.raw_free_mask[gy, gx])

    def cell_traversal_cost(self, gx: int, gy: int) -> float:
        return float(self.soft_cost[gy, gx])

    def nearest_navigable_cell(
        self,
        gx: int,
        gy: int,
        max_radius_cells: int = 8,
        allow_unknown: bool = False,
    ) -> Optional[Tuple[int, int]]:
        """Encontra a célula navegável mais próxima via BFS limitado."""
        gx = max(0, min(self.width - 1, gx))
        gy = max(0, min(self.height - 1, gy))
        if self.is_navigable(gx, gy, allow_unknown=allow_unknown):
            return (gx, gy)

        visited = {(gx, gy)}
        queue = deque([(gx, gy, 0)])
        while queue:
            cx, cy, dist = queue.popleft()
            if dist >= max_radius_cells:
                continue
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1), (1, -1), (-1, -1)):
                nx, ny = cx + dx, cy + dy
                if (nx, ny) in visited or not self.in_bounds(nx, ny):
                    continue
                if self.is_navigable(nx, ny, allow_unknown=allow_unknown):
                    return (nx, ny)
                visited.add((nx, ny))
                queue.append((nx, ny, dist + 1))
        return None

    def with_virtual_wall(
        self,
        p1_xy: Tuple[float, float],
        p2_xy: Tuple[float, float],
        thickness_cells: int = 1,
    ) -> 'OccupancyCostmap':
        """Retorna novo OccupancyCostmap com um muro virtual ocupado entre p1_xy e p2_xy."""
        grid = self.raw_grid.copy()
        x0, y0 = self.world_to_grid(p1_xy[0], p1_xy[1])
        x1, y1 = self.world_to_grid(p2_xy[0], p2_xy[1])

        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        cx, cy = x0, y0

        while True:
            for oy in range(-thickness_cells, thickness_cells + 1):
                for ox in range(-thickness_cells, thickness_cells + 1):
                    gx, gy = cx + ox, cy + oy
                    if self.in_bounds(gx, gy):
                        grid[gy, gx] = 100
            if cx == x1 and cy == y1:
                break
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                cx += sx
            if e2 < dx:
                err += dx
                cy += sy

        return OccupancyCostmap(
            raw_grid=grid,
            resolution=self.resolution,
            origin_x=self.origin_x,
            origin_y=self.origin_y,
            occupied_threshold=self.occupied_threshold,
            lethal_radius_m=self.lethal_radius_m,
            soft_radius_m=self.soft_radius_m,
            soft_cost_weight=self.soft_cost_weight,
        )
