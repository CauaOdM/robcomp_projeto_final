"""Carregamento e validação de configurações do projeto_final (perfis sim e real)."""

from __future__ import annotations

from dataclasses import dataclass, field
import json
from pathlib import Path
from typing import Dict, List, Optional, Tuple


@dataclass
class TopicsConfig:
    camera_compressed: str = '/image_raw/compressed'
    cmd_vel: str = '/cmd_vel'
    scan: str = '/scan'
    odom: str = '/odom'
    tag_list: str = '/tag_list'
    map: str = '/map'
    amcl_pose: str = '/amcl_pose'
    map_pose: str = '/map_pose'
    ombro_cmd: str = '/joint1_position_controller/command'
    garra_cmd: str = '/joint2_position_controller/command'


@dataclass
class FramesConfig:
    map_frame: str = 'map'
    odom_frame: str = 'odom'
    base_frame: str = 'base_link'


@dataclass
class TagsConfig:
    entry_tag_id: int = 200
    exit_tag_id: int = 100
    home_tag_id: int = 250
    target_tag_id: Optional[int] = None
    target_creeper_id: Optional[int] = None
    target_creeper_color: Optional[str] = None
    timeout_s: float = 1.0
    entry_trigger_dist_m: float = 0.65
    exit_reach_dist_m: float = 0.45
    home_trigger_dist_m: float = 0.85
    camera_hfov_deg: float = 62.2
    camera_offset_x_m: float = 0.06
    max_projection_dist_m: float = 2.5
    min_observations_confirm: int = 2


@dataclass
class VisionConfig:
    yellow_low: Tuple[int, int, int] = (18, 80, 60)
    yellow_high: Tuple[int, int, int] = (38, 255, 255)
    line_roi_y_start: float = 0.60
    line_min_area_px: float = 100.0
    line_kernel: int = 5
    creeper_hsv: Dict[str, List[Tuple[Tuple[int, int, int], Tuple[int, int, int]]]] = field(
        default_factory=lambda: {
            'red': [
                ((0, 165, 120), (3, 255, 255)),
                ((162, 130, 100), (179, 255, 255)),
            ],
            'green': [((45, 45, 40), (92, 255, 255))],
            'blue': [((98, 60, 40), (122, 255, 255))],
        }
    )
    creeper_min_area_rel: float = 0.015
    creeper_kernel: int = 9
    creeper_tag_max_dx_rel: float = 0.30
    image_timeout_s: float = 1.0


@dataclass
class LineFollowerConfig:
    kp_angular: float = 0.7
    linear_vel: float = 0.05
    angular_max: float = 0.5
    recovery_angular_vel: float = 0.25
    recovery_linear_vel: float = 0.0
    loss_timeout_s: float = 20.0
    entry_advance_m: float = 0.45
    entry_advance_vel: float = 0.08
    return_min_travel_m: float = 0.80
    initial_region_radius_m: float = 0.35
    return_line_lost_stop_s: float = 1.8


@dataclass
class GoToConfig:
    kp_linear: float = 0.5
    kp_angular: float = 1.5
    vel_max: float = 0.10
    vel_min: float = 0.03
    angular_max: float = 0.40
    dist_tolerance_m: float = 0.06
    waypoint_tolerance_m: float = 0.10
    angular_tolerance_deg: float = 5.0
    realign_angle_deg: float = 20.0


@dataclass
class CreeperCollectConfig:
    kp_angular: float = 0.4
    angular_max: float = 0.5
    center_error_tol: float = 0.05
    approach_vel: float = 0.04
    final_trigger_dist_m: float = 0.40
    final_advance_m: float = 0.28
    final_advance_vel: float = 0.03
    search_angular_vel: float = 0.15
    lost_target_timeout_s: float = 4.0
    laser_min_front_m: float = 0.14


@dataclass
class GripperConfig:
    delay_s: float = 2.0
    ombro_cima: float = 1.5
    ombro_baixo: float = -1.0
    ombro_frente: float = 0.0
    garra_abrir: float = -1.0
    garra_fechar: float = 0.0
    delivery_backup_m: float = 0.22
    delivery_backup_vel: float = 0.05


@dataclass
class LaserConfig:
    front_half_angle_deg: float = 18.0
    side_half_angle_deg: float = 20.0
    stop_dist_m: float = 0.20
    slow_dist_m: float = 0.38
    avoid_angular_vel: float = 0.35
    max_range_fallback_m: float = 10.0


@dataclass
class ExplorationConfig:
    robot_radius_m: float = 0.12
    safety_margin_m: float = 0.09
    soft_inflation_m: float = 0.28
    occupied_threshold: int = 50
    min_frontier_cells: int = 6
    frontier_blacklist_radius_m: float = 0.25
    replan_period_s: float = 1.5
    stuck_window_s: float = 6.0
    stuck_min_progress_m: float = 0.08
    recovery_backup_s: float = 1.0
    recovery_turn_s: float = 1.5
    initial_spin_deg: float = 360.0
    initial_spin_vel: float = 0.30
    exit_line_confirm_frames: int = 4
    exit_advance_m: float = 0.45


@dataclass
class KnownMazeConfig:
    initial_region_center: Tuple[float, float] = (0.0, 0.0)
    initial_region_radius_m: float = 0.35
    maze_entry_pose: Tuple[float, float] = (1.0, 0.0)
    maze_exit_pose: Tuple[float, float] = (3.0, 2.0)
    waypoints_entry_to_exit: List[Tuple[float, float]] = field(default_factory=list)
    waypoints_entry_to_creeper: List[Tuple[float, float]] = field(default_factory=list)
    creeper_approach_pose: Tuple[float, float] = (2.2, 0.8)
    waypoints_creeper_to_exit: List[Tuple[float, float]] = field(default_factory=list)
    exit_heading_deg: float = 0.0


@dataclass
class ProjectConfig:
    profile_name: str = 'real'
    use_sim_time: bool = False
    topics: TopicsConfig = field(default_factory=TopicsConfig)
    frames: FramesConfig = field(default_factory=FramesConfig)
    tags: TagsConfig = field(default_factory=TagsConfig)
    vision: VisionConfig = field(default_factory=VisionConfig)
    line_follower: LineFollowerConfig = field(default_factory=LineFollowerConfig)
    goto: GoToConfig = field(default_factory=GoToConfig)
    creeper_collect: CreeperCollectConfig = field(default_factory=CreeperCollectConfig)
    gripper: GripperConfig = field(default_factory=GripperConfig)
    laser: LaserConfig = field(default_factory=LaserConfig)
    exploration: ExplorationConfig = field(default_factory=ExplorationConfig)
    known_maze: KnownMazeConfig = field(default_factory=KnownMazeConfig)
    control_dt_s: float = 0.10
    odom_timeout_s: float = 1.0
    report_output_path: str = 'apriltag_report.json'


def default_config_dir() -> Path:
    """Resolve o diretório config/ tanto em desenvolvimento quanto instalado via colcon."""
    try:
        from ament_index_python.packages import get_package_share_directory
        share_dir = Path(get_package_share_directory('projeto_final')) / 'config'
        if share_dir.exists():
            return share_dir
    except Exception:
        pass
    return Path(__file__).resolve().parents[2] / 'config'


def _parse_creeper_hsv(raw: dict) -> Dict[str, List[Tuple[Tuple[int, int, int], Tuple[int, int, int]]]]:
    parsed = {}
    for color, ranges in raw.items():
        parsed[color] = [
            (tuple(int(v) for v in low), tuple(int(v) for v in high))
            for low, high in ranges
        ]
    return parsed


def load_known_maze_config(path: Optional[Path] = None) -> KnownMazeConfig:
    """Carrega coordenadas do labirinto conhecido a partir de known_maze.json."""
    cfg_path = Path(path) if path is not None else default_config_dir() / 'known_maze.json'
    if not cfg_path.exists():
        return KnownMazeConfig()
    data = json.loads(cfg_path.read_text(encoding='utf-8'))
    return KnownMazeConfig(
        initial_region_center=tuple(float(v) for v in data.get('initial_region_center', [0.0, 0.0])),
        initial_region_radius_m=float(data.get('initial_region_radius_m', 0.35)),
        maze_entry_pose=tuple(float(v) for v in data.get('maze_entry_pose', [1.0, 0.0])),
        maze_exit_pose=tuple(float(v) for v in data.get('maze_exit_pose', [3.0, 2.0])),
        waypoints_entry_to_exit=[
            (float(p[0]), float(p[1])) for p in data.get('waypoints_entry_to_exit', [])
        ],
        waypoints_entry_to_creeper=[
            (float(p[0]), float(p[1])) for p in data.get('waypoints_entry_to_creeper', [])
        ],
        creeper_approach_pose=tuple(float(v) for v in data.get('creeper_approach_pose', [2.2, 0.8])),
        waypoints_creeper_to_exit=[
            (float(p[0]), float(p[1])) for p in data.get('waypoints_creeper_to_exit', [])
        ],
        exit_heading_deg=float(data.get('exit_heading_deg', 0.0)),
    )


def load_project_config(
    robot_mode: str = 'sim',
    config_dir: Optional[Path] = None,
    known_maze_path: Optional[Path] = None,
) -> ProjectConfig:
    """Carrega ProjectConfig completo para robot_mode ('sim' ou 'real')."""
    base_dir = Path(config_dir) if config_dir is not None else default_config_dir()
    profile_file = base_dir / f'{robot_mode}.json'
    if not profile_file.exists():
        raise FileNotFoundError(f'Arquivo de configuração não encontrado: {profile_file}')

    raw = json.loads(profile_file.read_text(encoding='utf-8'))

    vision_raw = dict(raw.get('vision', {}))
    if 'yellow_low' in vision_raw:
        vision_raw['yellow_low'] = tuple(int(v) for v in vision_raw['yellow_low'])
    if 'yellow_high' in vision_raw:
        vision_raw['yellow_high'] = tuple(int(v) for v in vision_raw['yellow_high'])
    if 'creeper_hsv' in vision_raw:
        vision_raw['creeper_hsv'] = _parse_creeper_hsv(vision_raw['creeper_hsv'])

    maze_cfg = load_known_maze_config(
        known_maze_path if known_maze_path is not None else base_dir / 'known_maze.json'
    )

    return ProjectConfig(
        profile_name=raw.get('profile_name', robot_mode),
        use_sim_time=bool(raw.get('use_sim_time', robot_mode == 'sim')),
        topics=TopicsConfig(**raw.get('topics', {})),
        frames=FramesConfig(**raw.get('frames', {})),
        tags=TagsConfig(**raw.get('tags', {})),
        vision=VisionConfig(**vision_raw),
        line_follower=LineFollowerConfig(**raw.get('line_follower', {})),
        goto=GoToConfig(**raw.get('goto', {})),
        creeper_collect=CreeperCollectConfig(**raw.get('creeper_collect', {})),
        gripper=GripperConfig(**raw.get('gripper', {})),
        laser=LaserConfig(**raw.get('laser', {})),
        exploration=ExplorationConfig(**raw.get('exploration', {})),
        known_maze=maze_cfg,
        control_dt_s=float(raw.get('control_dt_s', 0.10)),
        odom_timeout_s=float(raw.get('odom_timeout_s', 1.0)),
        report_output_path=str(raw.get('report_output_path', 'apriltag_report.json')),
    )
