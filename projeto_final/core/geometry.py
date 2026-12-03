"""Funções geométricas, transformações planares e estimador de pose de AprilTag no mapa."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Tuple
import numpy as np


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float = 0.0


def normalize_angle(angle_rad: float) -> float:
    """Normaliza ângulo para o intervalo [-pi, pi]."""
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Extrai o ângulo yaw (em radianos) de um quaternion planar."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def distance_2d(p1: Tuple[float, float], p2: Tuple[float, float]) -> float:
    """Distância euclidiana 2D entre dois pontos."""
    return math.hypot(p2[0] - p1[0], p2[1] - p1[1])


def bearing_to_target(pose: Pose2D, target: Tuple[float, float]) -> float:
    """Erro angular normalizado [-pi, pi] entre a orientação do robô e o alvo."""
    desired_yaw = math.atan2(target[1] - pose.y, target[0] - pose.x)
    return normalize_angle(desired_yaw - pose.yaw)


def compose_planar_tf(map_to_odom: Pose2D, odom_pose: Pose2D) -> Pose2D:
    """Compõe transformação planar map -> odom com pose do robô em odom."""
    c = math.cos(map_to_odom.yaw)
    s = math.sin(map_to_odom.yaw)
    x_map = map_to_odom.x + c * odom_pose.x - s * odom_pose.y
    y_map = map_to_odom.y + s * odom_pose.x + c * odom_pose.y
    yaw_map = normalize_angle(map_to_odom.yaw + odom_pose.yaw)
    return Pose2D(x=x_map, y=y_map, yaw=yaw_map)


def project_tag_to_map(
    robot_pose: Pose2D,
    tag_distance_m: float,
    tag_cx_px: float,
    image_width_px: int,
    hfov_deg: float = 62.2,
    camera_offset_x_m: float = 0.06,
) -> Tuple[float, float]:
    """Projeta a posição estimada de um AprilTag no frame 'map'.

    Usa o modelo pinhole horizontal:
        fx = (W / 2) / tan(HFOV / 2)
        alpha = atan2((W / 2) - cx, fx)
    onde cx à esquerda do centro gera alpha > 0 (rotação anti-horária em ROS).
    """
    if image_width_px <= 0:
        alpha = 0.0
    else:
        half_w = image_width_px / 2.0
        half_fov_rad = math.radians(hfov_deg) / 2.0
        fx = half_w / max(math.tan(half_fov_rad), 1e-6)
        alpha = math.atan2(half_w - tag_cx_px, fx)

    cam_x = robot_pose.x + camera_offset_x_m * math.cos(robot_pose.yaw)
    cam_y = robot_pose.y + camera_offset_x_m * math.sin(robot_pose.yaw)

    global_angle = normalize_angle(robot_pose.yaw + alpha)
    tag_x = cam_x + tag_distance_m * math.cos(global_angle)
    tag_y = cam_y + tag_distance_m * math.sin(global_angle)
    return (tag_x, tag_y)


@dataclass
class TagEstimate:
    tag_id: int
    x: float
    y: float
    observations: int
    min_distance_m: float


@dataclass
class TagPositionEstimator:
    """Acumula observações de AprilTags no frame 'map' e estima posição via mediana."""

    max_samples_per_tag: int = 25
    _samples: Dict[int, List[Tuple[float, float, float]]] = field(default_factory=dict)

    def add_observation(
        self,
        tag_id: int,
        x_map: float,
        y_map: float,
        distance_m: float,
    ) -> TagEstimate:
        samples = self._samples.setdefault(tag_id, [])
        samples.append((float(x_map), float(y_map), float(distance_m)))
        if len(samples) > self.max_samples_per_tag:
            # Mantém as observações mais próximas (menor erro angular/solvePnP)
            samples.sort(key=lambda item: item[2])
            del samples[self.max_samples_per_tag:]
        return self.get_estimate(tag_id)

    def get_estimate(self, tag_id: int) -> Optional[TagEstimate]:
        samples = self._samples.get(tag_id)
        if not samples:
            return None
        xs = np.array([s[0] for s in samples], dtype=float)
        ys = np.array([s[1] for s in samples], dtype=float)
        ds = np.array([s[2] for s in samples], dtype=float)
        return TagEstimate(
            tag_id=tag_id,
            x=float(np.median(xs)),
            y=float(np.median(ys)),
            observations=len(samples),
            min_distance_m=float(np.min(ds)),
        )

    def all_estimates(self) -> Dict[int, TagEstimate]:
        return {
            tag_id: self.get_estimate(tag_id)
            for tag_id in sorted(self._samples.keys())
            if self._samples[tag_id]
        }

    def clear(self) -> None:
        self._samples.clear()
