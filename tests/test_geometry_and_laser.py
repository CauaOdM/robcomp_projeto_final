"""Testes unitários para geometria, projeção de AprilTag no mapa e segurança por LiDAR."""

import math
import numpy as np

from projeto_final.core.geometry import (
    Pose2D,
    TagPositionEstimator,
    compose_planar_tf,
    normalize_angle,
    project_tag_to_map,
    quaternion_to_yaw,
)
from projeto_final.core.laser import apply_laser_safety, extract_laser_sectors


def test_normalize_angle_and_quaternion_yaw():
    assert math.isclose(normalize_angle(3.0 * math.pi), math.pi, abs_tol=1e-6) or math.isclose(
        normalize_angle(3.0 * math.pi), -math.pi, abs_tol=1e-6
    )
    assert math.isclose(normalize_angle(-math.pi / 2), -math.pi / 2, abs_tol=1e-6)

    # Rotação de +90 graus em torno de Z
    yaw = quaternion_to_yaw(0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    assert math.isclose(yaw, math.pi / 2, abs_tol=1e-6)


def test_compose_planar_tf():
    map_to_odom = Pose2D(x=1.0, y=2.0, yaw=math.pi / 2)
    odom_pose = Pose2D(x=1.0, y=0.0, yaw=0.0)
    res = compose_planar_tf(map_to_odom, odom_pose)
    assert math.isclose(res.x, 1.0, abs_tol=1e-6)
    assert math.isclose(res.y, 3.0, abs_tol=1e-6)
    assert math.isclose(res.yaw, math.pi / 2, abs_tol=1e-6)


def test_project_tag_to_map_centered_and_offcenter():
    pose = Pose2D(x=1.0, y=0.5, yaw=0.0)
    # Tag exatamente centralizada a 1.0 m com camera_offset_x=0.06
    tx, ty = project_tag_to_map(pose, tag_distance_m=1.0, tag_cx_px=320.0, image_width_px=640)
    assert math.isclose(tx, 2.06, abs_tol=1e-4)
    assert math.isclose(ty, 0.5, abs_tol=1e-4)

    # Tag à esquerda da imagem (cx < 320) -> y_tag deve ser maior que y_robo (alpha > 0)
    tx_l, ty_l = project_tag_to_map(pose, tag_distance_m=1.0, tag_cx_px=160.0, image_width_px=640)
    assert ty_l > pose.y
    assert tx_l > pose.x


def test_tag_position_estimator_rejects_outlier_via_median():
    est = TagPositionEstimator()
    est.add_observation(42, 2.00, 1.00, 0.8)
    est.add_observation(42, 2.02, 0.99, 0.7)
    est.add_observation(42, 9.99, -5.0, 2.1)  # outlier
    result = est.get_estimate(42)
    assert result is not None
    assert result.tag_id == 42
    assert result.observations == 3
    assert math.isclose(result.x, 2.02, abs_tol=1e-3)
    assert math.isclose(result.y, 0.99, abs_tol=1e-3)


def test_laser_sectors_and_safety_modulation():
    # Simula LiDAR de 360 pontos com parede frontal a 0.15 m e espaço livre à esquerda
    ranges = np.full(360, 2.5, dtype=float)
    ranges[0:10] = 0.15
    ranges[350:360] = 0.15
    ranges[260:280] = 0.30  # direita mais fechada que esquerda (2.5 m)
    ranges[5] = float('inf')  # deve ser ignorado
    ranges[6] = 0.0  # deve ser ignorado

    sectors = extract_laser_sectors(ranges, angle_min=0.0, angle_increment=math.radians(1.0))
    assert sectors.front < 0.20
    assert sectors.left > 2.0
    assert sectors.right < 0.40

    # Com obstáculo frontal <= 0.20 m, zera linear e gira para a esquerda (+angular)
    vx, wz, blocked = apply_laser_safety(0.10, 0.0, sectors, stop_dist_m=0.20, slow_dist_m=0.38)
    assert blocked is True
    assert vx == 0.0
    assert wz > 0.0

    # Ré com traseira livre deve ser permitida
    vx_rev, _, blocked_rev = apply_laser_safety(-0.05, 0.0, sectors, stop_dist_m=0.20)
    assert blocked_rev is False
    assert math.isclose(vx_rev, -0.05)
