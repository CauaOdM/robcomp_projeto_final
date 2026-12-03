"""Testes ponta a ponta (simulação determinística) das Missões 1, 3, 4, 7, 8 e 9."""

import math
import numpy as np

from projeto_final.core.config import KnownMazeConfig, load_project_config
from projeto_final.core.costmap import OccupancyCostmap
from projeto_final.core.geometry import Pose2D, distance_2d
from projeto_final.core.laser import LaserSectors
from projeto_final.core.mission_sm import MissionStateMachine, SensorSnapshot
from projeto_final.core.vision import CreeperBlob, LineDetection, TagObservation


FREE_LASER = LaserSectors(front=3.0, front_left=3.0, front_right=3.0, left=3.0, right=3.0, rear=3.0)


def _advance_pose(pose: Pose2D, vx: float, wz: float, dt: float) -> Pose2D:
    return Pose2D(
        x=pose.x + vx * math.cos(pose.yaw) * dt,
        y=pose.y + vx * math.sin(pose.yaw) * dt,
        yaw=math.atan2(math.sin(pose.yaw + wz * dt), math.cos(pose.yaw + wz * dt)),
    )


def _make_open_unknown_costmap() -> OccupancyCostmap:
    """Mapa parcialmente conhecido com fronteira clara à direita."""
    grid = np.zeros((40, 60), dtype=np.int16)
    grid[0, :] = 100
    grid[-1, :] = 100
    grid[:, 0] = 100
    grid[:, -1] = 100
    grid[5:35, 38:58] = -1  # Área desconhecida à direita (x ~ 1.9..2.9 m)
    return OccupancyCostmap(
        raw_grid=grid,
        resolution=0.05,
        origin_x=0.0,
        origin_y=0.0,
        lethal_radius_m=0.18,
        soft_radius_m=0.25,
    )


def test_mission_3_ida_detects_tag_200_and_enters():
    cfg = load_project_config('sim')
    sm = MissionStateMachine('m3_ida', cfg)
    pose = Pose2D(0.0, 0.0, 0.0)
    t = 0.0
    dt = 0.1

    for _ in range(300):
        dist_to_entry = max(0.1, 1.0 - pose.x)
        tags = (
            [TagObservation(200, 320, 200, dist_to_entry)] if pose.x >= 0.4 else []
        )
        cmd = sm.step(
            SensorSnapshot(
                now_s=t,
                pose_odom=pose,
                line=LineDetection(found=True, error=0.0),
                tags=tags,
                laser=FREE_LASER,
            )
        )
        pose = _advance_pose(pose, cmd.linear_x, cmd.angular_z, dt)
        t += dt
        if cmd.finished:
            break

    assert sm.finished is True
    assert sm.success is True
    assert sm.entry_seen is True


def test_mission_4_full_integrated_expedition():
    cfg = load_project_config('sim')
    cfg.known_maze = KnownMazeConfig(
        initial_region_center=(0.0, 0.0),
        initial_region_radius_m=0.35,
        maze_entry_pose=(1.0, 0.0),
        waypoints_entry_to_creeper=[(1.6, 0.0)],
        creeper_approach_pose=(1.6, 0.0),
        waypoints_creeper_to_exit=[(2.4, 0.0)],
        maze_exit_pose=(2.4, 0.0),
    )
    sm = MissionStateMachine('m4', cfg)
    pose = Pose2D(0.0, 0.0, 0.0)
    gripper_history = []
    t = 0.0
    dt = 0.1
    creeper_pos = (2.1, 0.0)

    for _ in range(2000):
        tags = []
        creepers = []
        line = LineDetection(found=False)

        if sm.state == 'FOLLOW_OUTBOUND_LINE':
            line = LineDetection(found=True, error=0.0)
            if pose.x >= 0.5:
                tags.append(TagObservation(200, 320, 200, max(0.2, 1.0 - pose.x)))
        elif sm.state in ('NAV_KNOWN_TO_CREEPER', 'COLLECT_CREEPER'):
            d = distance_2d((pose.x, pose.y), creeper_pos)
            tags.append(TagObservation(17, 320, 150, max(0.25, d)))
            creepers.append(CreeperBlob('red', 320, 260, 5000))
        elif sm.state == 'ACQUIRE_RETURN_LINE':
            # Simula robô alinhado na linha de volta apontando para (0, 0)
            pose = Pose2D(pose.x, pose.y, math.pi)
            line = LineDetection(found=True, error=0.0)
        elif sm.state == 'FOLLOW_RETURN_LINE':
            line = LineDetection(found=True, error=0.0)

        cmd = sm.step(
            SensorSnapshot(
                now_s=t,
                pose_map=pose,
                pose_odom=pose,
                line=line,
                tags=tags,
                creepers=creepers,
                laser=FREE_LASER,
            )
        )
        gripper_history.extend(cmd.gripper_actions)
        pose = _advance_pose(pose, cmd.linear_x, cmd.angular_z, dt)
        t += dt
        if cmd.finished:
            break

    assert sm.finished is True
    assert sm.success is True
    assert sm.creeper_collected is True
    # Coleta ['baixo', 'abrir', 'fechar', 'cima'] + Entrega ['baixo', 'abrir', 'fechar']
    assert gripper_history == ['baixo', 'abrir', 'fechar', 'cima', 'baixo', 'abrir', 'fechar']


def test_mission_7_finds_hidden_apriltag_and_ignores_infra_tags():
    cfg = load_project_config('sim')
    sm = MissionStateMachine('m7', cfg)
    cm = _make_open_unknown_costmap()
    pose = Pose2D(0.6, 1.0, 0.0)
    t = 0.0
    dt = 0.1

    for i in range(400):
        # Mostra tags 200, 100 e creeper 11 antes; só mostra tag escondida 77 após x > 0.7 ou tick 15
        tags = [
            TagObservation(200, 300, 200, 1.0),
            TagObservation(100, 350, 200, 1.5),
            TagObservation(11, 320, 150, 0.9),
        ]
        creepers = [CreeperBlob('green', 320, 260, 4000)]
        if i >= 15:
            tags.append(TagObservation(77, 500, 200, 0.8))

        cmd = sm.step(
            SensorSnapshot(
                now_s=t,
                pose_map=pose,
                pose_odom=pose,
                tags=tags,
                creepers=creepers,
                costmap=cm,
                laser=FREE_LASER,
            )
        )
        pose = _advance_pose(pose, cmd.linear_x, cmd.angular_z, dt)
        t += dt
        if cmd.finished:
            break

    assert sm.finished is True
    assert sm.success is True
    assert sm.hidden_tag_confirmed is not None
    assert sm.hidden_tag_confirmed.tag_id == 77
    report = sm.build_report()
    assert report['hidden_apriltag']['id'] == 77


def test_mission_8_unknown_maze_starts_with_creeper_and_delivers():
    cfg = load_project_config('sim')
    sm = MissionStateMachine('m8', cfg)
    assert sm.creeper_collected is True

    cm = _make_open_unknown_costmap()
    pose = Pose2D(0.8, 1.0, 0.0)
    exit_pos = (1.6, 1.0)
    gripper_history = []
    t = 0.0
    dt = 0.1

    for i in range(1500):
        tags = []
        line = LineDetection(found=False)

        if sm.state in ('INITIAL_SCAN', 'EXPLORE_UNKNOWN', 'NAV_TO_EXIT_TAG'):
            d_exit = distance_2d((pose.x, pose.y), exit_pos)
            if i >= 10:
                tags.append(TagObservation(100, 320, 200, max(0.2, d_exit)))
        elif sm.state == 'ACQUIRE_RETURN_LINE':
            line = LineDetection(found=True, error=0.0)
        elif sm.state == 'FOLLOW_RETURN_LINE':
            # Linha dura 1.1 m e depois acaba dentro da região inicial
            line = LineDetection(found=(sm._return_traveled_m < 1.1), error=0.0)

        cmd = sm.step(
            SensorSnapshot(
                now_s=t,
                pose_map=pose,
                pose_odom=pose,
                line=line,
                tags=tags,
                costmap=cm,
                laser=FREE_LASER,
            )
        )
        gripper_history.extend(cmd.gripper_actions)
        pose = _advance_pose(pose, cmd.linear_x, cmd.angular_z, dt)
        t += dt
        if cmd.finished:
            break

    assert sm.finished is True
    assert sm.success is True
    # Na missão 8 já começa com o creeper -> apenas entrega ['baixo', 'abrir', 'fechar']
    assert gripper_history == ['baixo', 'abrir', 'fechar']


def test_mission_9_full_expedition_remembers_early_exit_tag_100():
    """Valida Missão 9 completa quando a Tag 100 é vista ANTES do creeper e do AprilTag."""
    cfg = load_project_config('sim')
    sm = MissionStateMachine('m9', cfg)
    cm = _make_open_unknown_costmap()
    pose = Pose2D(0.2, 1.0, 0.0)
    gripper_history = []
    t = 0.0
    dt = 0.1

    creeper_pos = (1.8, 1.0)
    seen_exit_early = False

    for i in range(2500):
        tags = []
        creepers = []
        line = LineDetection(found=False)

        if sm.state == 'FOLLOW_OUTBOUND_LINE':
            line = LineDetection(found=True, error=0.0)
            if pose.x >= 0.45:
                tags.append(TagObservation(200, 320, 200, 0.50))
        elif sm.state == 'INITIAL_SCAN':
            # Avista Tag 100 logo no giro inicial -> deve SALVAR, mas NÃO sair ainda!
            if not seen_exit_early:
                tags.append(TagObservation(100, 320, 200, 1.0))
                seen_exit_early = True
        elif sm.state == 'EXPLORE_UNKNOWN':
            # Primeiro encontra AprilTag escondido ID 88, depois creeper azul ID 23
            if sm.hidden_tag_confirmed is None:
                tags.append(TagObservation(88, 320, 200, 0.9))
            elif not sm.creeper_collected:
                d = distance_2d((pose.x, pose.y), creeper_pos)
                tags.append(TagObservation(23, 320, 150, max(0.3, d)))
                creepers.append(CreeperBlob('blue', 320, 260, 5000))
        elif sm.state == 'COLLECT_CREEPER':
            d = distance_2d((pose.x, pose.y), creeper_pos)
            tags.append(TagObservation(23, 320, 150, max(0.25, d)))
            creepers.append(CreeperBlob('blue', 320, 260, 5000))
        elif sm.state == 'NAV_TO_EXIT_TAG':
            if sm.exit_pose_estimate is not None:
                d_ex = distance_2d((pose.x, pose.y), sm.exit_pose_estimate)
                tags.append(TagObservation(100, 320, 200, max(0.2, d_ex)))
        elif sm.state == 'ACQUIRE_RETURN_LINE':
            # Alinha de volta para a região inicial (0.2, 1.0)
            ang = math.atan2(1.0 - pose.y, 0.2 - pose.x)
            pose = Pose2D(pose.x, pose.y, ang)
            line = LineDetection(found=True, error=0.0)
        elif sm.state == 'FOLLOW_RETURN_LINE':
            ang = math.atan2(1.0 - pose.y, 0.2 - pose.x)
            pose = Pose2D(pose.x, pose.y, ang)
            line = LineDetection(found=True, error=0.0)

        cmd = sm.step(
            SensorSnapshot(
                now_s=t,
                pose_map=pose,
                pose_odom=pose,
                line=line,
                tags=tags,
                creepers=creepers,
                costmap=cm,
                laser=FREE_LASER,
            )
        )
        gripper_history.extend(cmd.gripper_actions)
        pose = _advance_pose(pose, cmd.linear_x, cmd.angular_z, dt)
        t += dt
        if cmd.finished:
            break

    assert sm.finished is True
    assert sm.success is True
    assert sm.creeper_collected is True
    assert sm.hidden_tag_confirmed is not None and sm.hidden_tag_confirmed.tag_id == 88
    assert sm.exit_pose_estimate is not None
    assert gripper_history == ['baixo', 'abrir', 'fechar', 'cima', 'baixo', 'abrir', 'fechar']


def test_mission_1_known_maze_traversal():
    cfg = load_project_config('sim')
    cfg.known_maze = KnownMazeConfig(
        waypoints_entry_to_exit=[(1.0, 0.0), (1.0, 0.8), (1.8, 0.8)],
    )
    sm = MissionStateMachine('m1', cfg)
    pose = Pose2D(0.2, 0.0, 0.0)
    t = 0.0
    for _ in range(800):
        cmd = sm.step(SensorSnapshot(now_s=t, pose_map=pose, pose_odom=pose, laser=FREE_LASER))
        pose = _advance_pose(pose, cmd.linear_x, cmd.angular_z, 0.1)
        t += 0.1
        if cmd.finished:
            break
    assert sm.finished is True and sm.success is True
    assert distance_2d((pose.x, pose.y), (1.8, 0.8)) <= 0.15


def test_mission_2_known_creeper_to_exit():
    cfg = load_project_config('sim')
    cfg.known_maze = KnownMazeConfig(
        waypoints_entry_to_creeper=[(1.0, 0.0)],
        waypoints_creeper_to_exit=[(2.0, 0.0)],
    )
    sm = MissionStateMachine('m2', cfg)
    pose = Pose2D(0.2, 0.0, 0.0)
    creeper_pos = (1.5, 0.0)
    gripper_history = []
    t = 0.0
    for _ in range(1200):
        tags = []
        creepers = []
        if sm.state in ('NAV_KNOWN_TO_CREEPER', 'COLLECT_CREEPER'):
            d = distance_2d((pose.x, pose.y), creeper_pos)
            tags.append(TagObservation(15, 320, 150, max(0.25, d)))
            creepers.append(CreeperBlob('red', 320, 260, 5000))
        cmd = sm.step(
            SensorSnapshot(
                now_s=t,
                pose_map=pose,
                pose_odom=pose,
                tags=tags,
                creepers=creepers,
                laser=FREE_LASER,
            )
        )
        gripper_history.extend(cmd.gripper_actions)
        pose = _advance_pose(pose, cmd.linear_x, cmd.angular_z, 0.1)
        t += 0.1
        if cmd.finished:
            break
    assert sm.finished is True and sm.success is True
    assert sm.creeper_collected is True
    assert gripper_history == ['baixo', 'abrir', 'fechar', 'cima']


def test_mission_3_volta_stops_in_initial_region():
    cfg = load_project_config('sim')
    sm = MissionStateMachine('m3_volta', cfg)
    pose = Pose2D(1.5, 0.0, math.pi)
    t = 0.0
    for _ in range(600):
        line = LineDetection(found=(sm._return_traveled_m < 1.2), error=0.0)
        cmd = sm.step(
            SensorSnapshot(now_s=t, pose_odom=pose, line=line, laser=FREE_LASER)
        )
        pose = _advance_pose(pose, cmd.linear_x, cmd.angular_z, 0.1)
        t += 0.1
        if cmd.finished:
            break
    assert sm.finished is True and sm.success is True


def test_mission_5_explores_and_reaches_exit_tag_100():
    cfg = load_project_config('sim')
    sm = MissionStateMachine('m5', cfg)
    cm = _make_open_unknown_costmap()
    pose = Pose2D(0.6, 1.0, 0.0)
    exit_pos = (1.6, 1.0)
    t = 0.0
    for i in range(1000):
        tags = []
        if i >= 20:
            tags.append(TagObservation(100, 320, 200, max(0.2, distance_2d((pose.x, pose.y), exit_pos))))
        cmd = sm.step(
            SensorSnapshot(
                now_s=t, pose_map=pose, pose_odom=pose, tags=tags, costmap=cm, laser=FREE_LASER
            )
        )
        pose = _advance_pose(pose, cmd.linear_x, cmd.angular_z, 0.1)
        t += 0.1
        if cmd.finished:
            break
    assert sm.finished is True and sm.success is True


def test_mission_6_explores_and_collects_unknown_creeper():
    cfg = load_project_config('sim')
    sm = MissionStateMachine('m6', cfg)
    cm = _make_open_unknown_costmap()
    pose = Pose2D(0.6, 1.0, 0.0)
    creeper_pos = (1.5, 1.0)
    gripper_history = []
    t = 0.0
    for i in range(1000):
        tags = []
        creepers = []
        if i >= 15:
            d = distance_2d((pose.x, pose.y), creeper_pos)
            tags.append(TagObservation(31, 320, 150, max(0.25, d)))
            creepers.append(CreeperBlob('green', 320, 260, 5000))
        cmd = sm.step(
            SensorSnapshot(
                now_s=t,
                pose_map=pose,
                pose_odom=pose,
                tags=tags,
                creepers=creepers,
                costmap=cm,
                laser=FREE_LASER,
            )
        )
        gripper_history.extend(cmd.gripper_actions)
        pose = _advance_pose(pose, cmd.linear_x, cmd.angular_z, 0.1)
        t += 0.1
        if cmd.finished:
            break
    assert sm.finished is True and sm.success is True
    assert sm.creeper_collected is True
    assert gripper_history == ['baixo', 'abrir', 'fechar', 'cima']
