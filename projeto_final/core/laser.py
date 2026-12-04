"""Processamento de LaserScan e camada reativa de segurança anticolisão."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence, Tuple
import numpy as np

from projeto_final.core.geometry import normalize_angle


@dataclass(frozen=True)
class LaserSectors:
    front: float
    front_left: float
    front_right: float
    left: float
    right: float
    rear: float


def extract_laser_sectors(
    ranges: Sequence[float],
    angle_min: float = 0.0,
    angle_increment: float = math.radians(1.0),
    front_half_angle_deg: float = 18.0,
    side_half_angle_deg: float = 20.0,
    max_range_fallback_m: float = 10.0,
    min_valid_range_m: float = 0.05,
) -> LaserSectors:
    """Extrai distâncias mínimas por setor a partir dos ângulos reais do LaserScan.

    Compatível com LiDAR simulado (360 pontos) e LiDARs físicos com diferentes
    quantidades de amostras por volta.
    """
    arr = np.asarray(ranges, dtype=float)
    if arr.size == 0:
        return LaserSectors(
            front=max_range_fallback_m,
            front_left=max_range_fallback_m,
            front_right=max_range_fallback_m,
            left=max_range_fallback_m,
            right=max_range_fallback_m,
            rear=max_range_fallback_m,
        )

    invalid = ~np.isfinite(arr) | (arr <= min_valid_range_m)
    clean = np.where(invalid, max_range_fallback_m, arr)

    indices = np.arange(clean.size, dtype=float)
    angles_deg = np.degrees(
        np.vectorize(normalize_angle)(angle_min + indices * angle_increment)
    )

    def sector_min(mask: np.ndarray) -> float:
        vals = clean[mask]
        if vals.size == 0:
            return max_range_fallback_m
        # Usa 5º percentil (ou mínimo se poucos pontos) para rejeitar 1 único raio ruidoso
        if vals.size >= 5:
            return float(np.percentile(vals, 5))
        return float(np.min(vals))

    front_mask = np.abs(angles_deg) <= front_half_angle_deg
    front_left_mask = (angles_deg > front_half_angle_deg) & (angles_deg <= 60.0)
    front_right_mask = (angles_deg < -front_half_angle_deg) & (angles_deg >= -60.0)
    left_mask = np.abs(angles_deg - 90.0) <= side_half_angle_deg
    right_mask = np.abs(angles_deg + 90.0) <= side_half_angle_deg
    rear_mask = np.abs(angles_deg) >= (180.0 - front_half_angle_deg)

    return LaserSectors(
        front=sector_min(front_mask),
        front_left=sector_min(front_left_mask),
        front_right=sector_min(front_right_mask),
        left=sector_min(left_mask),
        right=sector_min(right_mask),
        rear=sector_min(rear_mask),
    )


def apply_laser_safety(
    linear_x: float,
    angular_z: float,
    sectors: LaserSectors | None,
    stop_dist_m: float = 0.20,
    slow_dist_m: float = 0.38,
    avoid_angular_vel: float = 0.35,
) -> Tuple[float, float, bool]:
    """Modula (linear_x, angular_z) para evitar colisões frontais ou traseiras.

    Retorna: (linear_x_seguro, angular_z_seguro, bloqueado_por_obstaculo)
    """
    if sectors is None:
        return (linear_x, angular_z, False)

    # Movimento de ré: só verifica traseira
    if linear_x < 0.0:
        if sectors.rear <= stop_dist_m:
            return (0.0, angular_z, True)
        return (linear_x, angular_z, False)

    # Giro no próprio eixo: permitido sem bloqueio linear
    if linear_x == 0.0:
        return (0.0, angular_z, False)

    front_eff = min(sectors.front, sectors.front_left + 0.07, sectors.front_right + 0.07)

    if front_eff <= stop_dist_m:
        # Escolhe girar para o lado mais aberto
        left_space = min(sectors.front_left, sectors.left)
        right_space = min(sectors.front_right, sectors.right)
        turn_dir = 1.0 if left_space >= right_space else -1.0
        return (0.0, turn_dir * avoid_angular_vel, True)

    if front_eff < slow_dist_m:
        scale = (front_eff - stop_dist_m) / max(slow_dist_m - stop_dist_m, 1e-6)
        safe_linear = linear_x * max(0.25, min(1.0, scale))
        # Adiciona pequeno repulsivo lateral se um lado frontal estiver apertado
        repulsion = 0.0
        if sectors.front_left < slow_dist_m and sectors.front_left < sectors.front_right:
            repulsion = -0.35 * avoid_angular_vel
        elif sectors.front_right < slow_dist_m and sectors.front_right < sectors.front_left:
            repulsion = 0.35 * avoid_angular_vel
        return (safe_linear, angular_z + repulsion, False)

    return (linear_x, angular_z, False)
