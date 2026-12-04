"""Testes para perfis APS (sim/real), associação Tag-Creeper e controladores."""

import math

from projeto_final.core.config import load_project_config
from projeto_final.core.controllers import (
    CreeperCollectController,
    GoToController,
    LineFollowerController,
)
from projeto_final.core.geometry import Pose2D
from projeto_final.core.vision import (
    CreeperBlob,
    LineDetection,
    TagObservation,
    associate_tags_and_creepers,
    extract_hidden_tags,
)


def test_sim_and_real_profiles_preserve_aps_parameters():
    real_cfg = load_project_config('real')
    sim_cfg = load_project_config('sim')

    assert real_cfg.use_sim_time is False
    assert real_cfg.topics.camera_compressed == '/camera/image_raw/compressed'
    assert sim_cfg.use_sim_time is True
    assert sim_cfg.topics.camera_compressed == '/camera/image_raw/compressed'

    # Tags de infraestrutura especificadas pelo usuário
    assert real_cfg.tags.entry_tag_id == 200
    assert real_cfg.tags.exit_tag_id == 100
    assert sim_cfg.tags.entry_tag_id == 200
    assert sim_cfg.tags.exit_tag_id == 100

    # Parâmetros validados das APS 6, 7 e 8
    assert real_cfg.vision.yellow_low == (23, 29, 48)
    assert real_cfg.vision.yellow_high == (36, 255, 255)
    assert math.isclose(real_cfg.vision.creeper_min_area_rel, 0.015)
    assert real_cfg.vision.creeper_kernel == 9
    assert math.isclose(real_cfg.line_follower.kp_angular, 0.9)
    assert math.isclose(real_cfg.line_follower.linear_vel, 0.12)
    assert math.isclose(real_cfg.creeper_collect.final_trigger_dist_m, 0.40)
    assert math.isclose(real_cfg.creeper_collect.final_advance_m, 0.35)
    assert math.isclose(real_cfg.creeper_collect.final_advance_vel, 0.05)
    assert math.isclose(real_cfg.goto.kp_linear, 0.5)
    assert math.isclose(real_cfg.goto.kp_angular, 1.5)
    assert math.isclose(real_cfg.goto.vel_max, 0.16)
    assert math.isclose(real_cfg.goto.angular_max, 0.75)


def test_tag_creeper_association_and_hidden_tag_filtering():
    tags = [
        TagObservation(tag_id=200, cx=100, cy=100, distance=0.8),  # Entrada
        TagObservation(tag_id=100, cx=500, cy=100, distance=1.2),  # Saída
        TagObservation(tag_id=12, cx=320, cy=150, distance=0.6),   # Creeper verde
        TagObservation(tag_id=55, cx=420, cy=180, distance=1.1),   # AprilTag escondido
    ]
    creepers = [
        CreeperBlob(color='green', cx=325, cy=280, area=5000.0),
        CreeperBlob(color='red', cx=102, cy=250, area=5000.0),  # Sob tag 200 -> ignorado
    ]

    matches = associate_tags_and_creepers(tags, creepers, image_width=640, max_dx_rel=0.30)
    assert len(matches) == 1
    assert matches[0].tag_id == 12
    assert matches[0].color == 'green'

    hidden = extract_hidden_tags(tags, matches, entry_tag_id=200, exit_tag_id=100)
    assert [t.tag_id for t in hidden] == [55]


def test_line_follower_proportional_and_recovery():
    cfg = load_project_config('real').line_follower
    ctrl = LineFollowerController(cfg)

    cmd = ctrl.step(LineDetection(found=True, error=0.5), now_s=1.0)
    assert math.isclose(cmd.linear_x, cfg.linear_vel)
    assert math.isclose(cmd.angular_z, 0.45, abs_tol=1e-6)

    # Perda temporária mantém giro na última direção (+1)
    rec = ctrl.step(LineDetection(found=False), now_s=2.0)
    assert rec.linear_x == 0.0
    assert rec.angular_z > 0.0

    # Após loss_timeout_s para completamente
    stop = ctrl.step(LineDetection(found=False), now_s=25.0)
    assert ctrl.timed_out is True
    assert stop.linear_x == 0.0 and stop.angular_z == 0.0


def test_goto_controller_reaches_target():
    cfg = load_project_config('real').goto
    ctrl = GoToController(cfg)
    ctrl.set_target((1.0, 0.0))

    pose = Pose2D(x=0.0, y=0.0, yaw=math.radians(40))
    dt = 0.05
    for _ in range(400):
        cmd = ctrl.step(pose)
        pose = Pose2D(
            x=pose.x + cmd.linear_x * math.cos(pose.yaw) * dt,
            y=pose.y + cmd.linear_x * math.sin(pose.yaw) * dt,
            yaw=pose.yaw + cmd.angular_z * dt,
        )
        if ctrl.is_done:
            break

    assert ctrl.is_done is True
    assert math.hypot(pose.x - 1.0, pose.y) <= cfg.dist_tolerance_m + 0.01


def test_creeper_collect_sequence_matches_aps7():
    cfg = load_project_config('real').creeper_collect
    ctrl = CreeperCollectController(cfg)
    pose = Pose2D(0.0, 0.0, 0.0)
    actions_log = []

    # 1. Centralizado -> transita para preparar
    match = associate_tags_and_creepers(
        [TagObservation(12, 320, 150, 0.50)],
        [CreeperBlob('blue', 320, 260, 5000)],
        640,
    )[0]
    r1 = ctrl.step(match, 640, pose, None, 0.0)
    assert r1.state == 'preparar'

    # 2. Preparar -> emite ['baixo', 'abrir']
    r2 = ctrl.step(match, 640, pose, None, 0.1)
    actions_log.extend(r2.gripper_actions)
    assert r2.gripper_actions == ['baixo', 'abrir']

    # 3. Aproximar com distância <= 0.40 m -> entra em aproximacao_final
    near_match = associate_tags_and_creepers(
        [TagObservation(12, 320, 150, 0.38)],
        [CreeperBlob('blue', 320, 260, 5000)],
        640,
    )[0]
    r3 = ctrl.step(near_match, 640, pose, None, 0.2)
    assert r3.state == 'aproximacao_final'

    # 4. Avança 0.28 m pela odometria
    t = 0.3
    for _ in range(200):
        res = ctrl.step(None, 640, pose, None, t)
        actions_log.extend(res.gripper_actions)
        pose = Pose2D(pose.x + res.cmd.linear_x * 0.1, pose.y, pose.yaw)
        t += 0.1
        if res.done:
            break

    assert res.done is True
    assert actions_log == ['baixo', 'abrir', 'fechar', 'cima']
    assert pose.x >= cfg.final_advance_m - 1e-3
