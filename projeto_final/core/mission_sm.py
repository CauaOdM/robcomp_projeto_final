"""Máquina de estados determinística para as Missões 1 a 9 (desacoplada de ROS 2)."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

from projeto_final.core.config import ProjectConfig
from projeto_final.core.controllers import (
    CreeperCollectController,
    GoToController,
    LineFollowerController,
    PathFollowerController,
    VelocityCommand,
)
from projeto_final.core.costmap import OccupancyCostmap
from projeto_final.core.frontier import (
    FrontierCluster,
    select_best_frontier,
    select_unvisited_goal,
)
from projeto_final.core.geometry import (
    Pose2D,
    TagEstimate,
    TagPositionEstimator,
    distance_2d,
    normalize_angle,
    project_tag_to_map,
)
from projeto_final.core.laser import LaserSectors, apply_laser_safety
from projeto_final.core.planner import astar_plan_world
from projeto_final.core.vision import (
    CreeperBlob,
    CreeperMatch,
    LineDetection,
    TagObservation,
    associate_tags_and_creepers,
    extract_hidden_tags,
    select_target_creeper,
)


VALID_MISSIONS = (
    'm1',
    'm2',
    'm3_ida',
    'm3_volta',
    'm4',
    'm5',
    'm6',
    'm7',
    'm8',
    'm9',
)


@dataclass
class SensorSnapshot:
    now_s: float
    pose_map: Optional[Pose2D] = None
    pose_odom: Optional[Pose2D] = None
    line: LineDetection = field(default_factory=lambda: LineDetection(found=False))
    tags: Sequence[TagObservation] = field(default_factory=tuple)
    creepers: Sequence[CreeperBlob] = field(default_factory=tuple)
    laser: Optional[LaserSectors] = None
    costmap: Optional[OccupancyCostmap] = None
    image_width: int = 640
    image_fresh: bool = True
    odom_fresh: bool = True


@dataclass
class MissionCommand:
    linear_x: float = 0.0
    angular_z: float = 0.0
    gripper_actions: List[str] = field(default_factory=list)
    state_name: str = 'IDLE'
    finished: bool = False
    success: bool = False
    status_message: str = ''
    apriltag_report: Optional[Dict[str, Any]] = None


class MissionStateMachine:
    """Orquestrador unificado das 9 missões com único fluxo de saída de velocidade."""

    def __init__(self, mission: str, cfg: ProjectConfig) -> None:
        if mission not in VALID_MISSIONS:
            raise ValueError(f'Missão inválida "{mission}". Opções: {VALID_MISSIONS}')

        self.mission = mission
        self.cfg = cfg

        self.line_ctrl = LineFollowerController(cfg.line_follower)
        self.goto_ctrl = GoToController(cfg.goto)
        self.path_ctrl = PathFollowerController(
            cfg.goto,
            stuck_window_s=cfg.exploration.stuck_window_s,
            stuck_min_progress_m=cfg.exploration.stuck_min_progress_m,
        )
        self.collect_ctrl = CreeperCollectController(cfg.creeper_collect)

        self.hidden_tag_estimator = TagPositionEstimator()
        self.exit_tag_estimator = TagPositionEstimator()

        self.state: str = self._initial_state_for(mission)
        self.finished: bool = False
        self.success: bool = False
        self.status_message: str = f'Iniciando missão {mission}'

        # Memória de missão
        self.initial_region_pose: Optional[Pose2D] = None
        self.entry_seen: bool = False
        self._entry_tag_seen_dist: Optional[float] = None
        self._home_tag_seen_dist: Optional[float] = None
        self.creeper_collected: bool = mission == 'm8'
        self.creeper_target_info: Optional[Dict[str, Any]] = None
        self.hidden_tag_confirmed: Optional[TagEstimate] = None
        self.exit_pose_estimate: Optional[Tuple[float, float]] = None

        # Variáveis auxiliares de estado
        self._segment_start_odom: Optional[Tuple[float, float]] = None
        self._return_start_odom: Optional[Tuple[float, float]] = None
        self._return_traveled_m: float = 0.0
        self._return_prev_odom: Optional[Tuple[float, float]] = None
        self._known_path_initialized: bool = False
        self._known_phase: str = 'entry_to_exit'
        self._return_to_state_after_collect: str = 'DONE'

        # Estado de exploração desconhecida
        self._entrance_pose: Optional[Pose2D] = None
        self._exit_block_pose: Optional[Pose2D] = None
        self._exit_spin_last_s: float = -1e9
        self._explore_traveled_m: float = 0.0
        self._explore_prev_odom: Optional[Tuple[float, float]] = None
        self._spin_accum_rad: float = 0.0
        self._spin_prev_yaw: Optional[float] = None
        self._current_frontier: Optional[FrontierCluster] = None
        self._current_target_xy: Optional[Tuple[float, float]] = None
        self._patrol_mode: bool = False
        self._visited_points: List[Tuple[float, float]] = []
        self._frontier_blacklist: List[Tuple[float, float]] = []
        self._last_plan_s: float = -1e9
        self._recovery_phase: str = 'backup'
        self._recovery_phase_start_s: float = 0.0
        self._recovery_turn_sign: float = 1.0
        self._exit_line_frames: int = 0
        self._blacklist_resets: int = 0
        self._acquire_line_start_s: Optional[float] = None
        self._acquire_line_frames: int = 0

        # Estado de entrega da garra
        self._delivery_step: str = 'release'
        self._delivery_backup_start: Optional[Tuple[float, float]] = None

    @staticmethod
    def _initial_state_for(mission: str) -> str:
        mapping = {
            'm1': 'NAV_KNOWN_TO_EXIT',
            'm2': 'NAV_KNOWN_TO_CREEPER',
            'm3_ida': 'FOLLOW_OUTBOUND_LINE',
            'm3_volta': 'FOLLOW_RETURN_LINE',
            'm4': 'RECORD_START',
            'm5': 'INITIAL_SCAN',
            'm6': 'INITIAL_SCAN',
            'm7': 'INITIAL_SCAN',
            'm8': 'INITIAL_SCAN',
            'm9': 'RECORD_START',
        }
        return mapping[mission]

    def _active_pose(self, snap: SensorSnapshot) -> Optional[Pose2D]:
        return snap.pose_map if snap.pose_map is not None else snap.pose_odom

    def _finish(self, success: bool, message: str) -> MissionCommand:
        self.state = 'DONE'
        self.finished = True
        self.success = success
        self.status_message = message
        return MissionCommand(
            linear_x=0.0,
            angular_z=0.0,
            state_name='DONE',
            finished=True,
            success=success,
            status_message=message,
            apriltag_report=self.build_report(),
        )

    def build_report(self) -> Dict[str, Any]:
        """Monta dicionário padronizado com resultados (AprilTag, creeper e saída)."""
        hidden_info = None
        if self.hidden_tag_confirmed is not None:
            hidden_info = {
                'id': self.hidden_tag_confirmed.tag_id,
                'x_map': round(self.hidden_tag_confirmed.x, 4),
                'y_map': round(self.hidden_tag_confirmed.y, 4),
                'observations': self.hidden_tag_confirmed.observations,
                'min_distance_m': round(self.hidden_tag_confirmed.min_distance_m, 4),
            }
        all_hidden = {
            str(tid): {
                'id': est.tag_id,
                'x_map': round(est.x, 4),
                'y_map': round(est.y, 4),
                'observations': est.observations,
                'min_distance_m': round(est.min_distance_m, 4),
            }
            for tid, est in self.hidden_tag_estimator.all_estimates().items()
        }
        exit_info = None
        if self.exit_pose_estimate is not None:
            exit_info = {
                'tag_id': self.cfg.tags.exit_tag_id,
                'x_map': round(self.exit_pose_estimate[0], 4),
                'y_map': round(self.exit_pose_estimate[1], 4),
            }
        return {
            'mission': self.mission,
            'success': self.success,
            'state': self.state,
            'creeper_collected': self.creeper_collected,
            'creeper_info': self.creeper_target_info,
            'hidden_apriltag': hidden_info,
            'all_hidden_apriltags': all_hidden,
            'exit_estimate': exit_info,
        }

    def _update_global_perception(
        self,
        snap: SensorSnapshot,
    ) -> Tuple[List[CreeperMatch], Optional[TagObservation], Optional[TagObservation]]:
        """Atualiza continuamente observações de Tag 200, Tag 100, creepers e Tag escondido."""
        tcfg = self.cfg.tags
        vcfg = self.cfg.vision

        creeper_matches = associate_tags_and_creepers(
            tags=snap.tags,
            creepers=snap.creepers,
            image_width=snap.image_width,
            max_dx_rel=vcfg.creeper_tag_max_dx_rel,
            excluded_tag_ids=(tcfg.entry_tag_id, tcfg.exit_tag_id, tcfg.home_tag_id),
        )

        entry_tag = next((t for t in snap.tags if t.tag_id == tcfg.entry_tag_id), None)
        exit_tag = next((t for t in snap.tags if t.tag_id == tcfg.exit_tag_id), None)

        pose = self._active_pose(snap)
        if pose is not None:
            # Projeta Tag de saída (100) no frame map sempre que avistada dentro do alcance confiável
            if exit_tag is not None and 0.05 < exit_tag.distance <= tcfg.max_projection_dist_m:
                ex, ey = project_tag_to_map(
                    robot_pose=pose,
                    tag_distance_m=exit_tag.distance,
                    tag_cx_px=exit_tag.cx,
                    image_width_px=snap.image_width,
                    hfov_deg=tcfg.camera_hfov_deg,
                    camera_offset_x_m=tcfg.camera_offset_x_m,
                )
                est_exit = self.exit_tag_estimator.add_observation(
                    exit_tag.tag_id, ex, ey, exit_tag.distance
                )
                self.exit_pose_estimate = (est_exit.x, est_exit.y)

            # Projeta AprilTag escondido (Missões 7 e 9)
            if self.mission in ('m7', 'm9'):
                hidden_tags = extract_hidden_tags(
                    tags=snap.tags,
                    creeper_matches=creeper_matches,
                    entry_tag_id=tcfg.entry_tag_id,
                    exit_tag_id=tcfg.exit_tag_id,
                    target_tag_id=tcfg.target_tag_id,
                    home_tag_id=tcfg.home_tag_id,
                )
                for htag in hidden_tags:
                    if 0.05 < htag.distance <= tcfg.max_projection_dist_m:
                        hx, hy = project_tag_to_map(
                            robot_pose=pose,
                            tag_distance_m=htag.distance,
                            tag_cx_px=htag.cx,
                            image_width_px=snap.image_width,
                            hfov_deg=tcfg.camera_hfov_deg,
                            camera_offset_x_m=tcfg.camera_offset_x_m,
                        )
                        est = self.hidden_tag_estimator.add_observation(
                            htag.tag_id, hx, hy, htag.distance
                        )
                        if (
                            est.observations >= tcfg.min_observations_confirm
                            and self.hidden_tag_confirmed is None
                        ):
                            self.hidden_tag_confirmed = est
                        elif (
                            self.hidden_tag_confirmed is not None
                            and self.hidden_tag_confirmed.tag_id == est.tag_id
                        ):
                            # Continua refinando a mediana com mais amostras
                            self.hidden_tag_confirmed = est

        return (creeper_matches, entry_tag, exit_tag)

    def _safe_cmd(
        self,
        cmd: VelocityCommand,
        laser: Optional[LaserSectors],
        enable_laser: bool = True,
    ) -> Tuple[float, float, bool]:
        if not enable_laser:
            return (cmd.linear_x, cmd.angular_z, False)
        lcfg = self.cfg.laser
        return apply_laser_safety(
            linear_x=cmd.linear_x,
            angular_z=cmd.angular_z,
            sectors=laser,
            stop_dist_m=lcfg.stop_dist_m,
            slow_dist_m=lcfg.slow_dist_m,
            avoid_angular_vel=lcfg.avoid_angular_vel,
        )

    def step(self, snap: SensorSnapshot) -> MissionCommand:
        if self.finished:
            return MissionCommand(
                state_name='DONE',
                finished=True,
                success=self.success,
                status_message=self.status_message,
                apriltag_report=self.build_report(),
            )

        if not snap.odom_fresh and self.state not in ('RECORD_START', 'DONE'):
            return MissionCommand(
                linear_x=0.0,
                angular_z=0.0,
                state_name=self.state,
                status_message='Aguardando odometria atualizada...',
            )

        creeper_matches, entry_tag, exit_tag = self._update_global_perception(snap)

        # ---- 1. RECORD_START (Missões 4 e 9) ----
        if self.state == 'RECORD_START':
            pose = snap.pose_map
            if pose is None:
                return MissionCommand(
                    state_name=self.state,
                    status_message='Aguardando pose no frame map (AMCL/Cartographer) para registrar região inicial...',
                )
            self.initial_region_pose = pose
            self.line_ctrl.reset(default_turn_sign=-1.0)
            self.state = 'FOLLOW_OUTBOUND_LINE'
            return MissionCommand(
                state_name=self.state,
                status_message=(
                    f'Região inicial registrada em ({pose.x:.2f}, {pose.y:.2f}). '
                    'Iniciando linha de ida.'
                ),
            )

        # ---- 2. FOLLOW_OUTBOUND_LINE (Missões 3_ida, 4 e 9) ----
        if self.state == 'FOLLOW_OUTBOUND_LINE':
            if entry_tag is not None:
                if (
                    self._entry_tag_seen_dist is None
                    or entry_tag.distance < self._entry_tag_seen_dist
                ):
                    self._entry_tag_seen_dist = entry_tag.distance

            if entry_tag is not None and entry_tag.distance <= self.cfg.tags.entry_trigger_dist_m:
                self.entry_seen = True
                self._segment_start_odom = (
                    (snap.pose_odom.x, snap.pose_odom.y) if snap.pose_odom else None
                )
                self.state = 'ENTER_MAZE_ADVANCE'
                return MissionCommand(
                    linear_x=0.0,
                    angular_z=0.0,
                    state_name=self.state,
                    status_message=(
                        f'Tag de entrada {entry_tag.tag_id} detectada a {entry_tag.distance:.2f} m. '
                        'Parando segue-linha e entrando no labirinto.'
                    ),
                )

            cmd = self.line_ctrl.step(snap.line, snap.now_s, image_fresh=snap.image_fresh)
            if self.line_ctrl.timed_out:
                return self._finish(False, 'Linha de ida perdida além do timeout.')
            vx, wz, blocked = self._safe_cmd(cmd, snap.laser, enable_laser=True)

            # Fallback: já chegou perto da Tag 200 e a linha amarela acabou ou chegou na porta
            fallback_dist = self.cfg.tags.entry_trigger_dist_m + 0.25
            if (
                self._entry_tag_seen_dist is not None
                and self._entry_tag_seen_dist <= fallback_dist
                and (
                    (not snap.line.found and self.line_ctrl.lost_duration(snap.now_s) >= 0.8)
                    or blocked
                )
            ):
                self.entry_seen = True
                self._segment_start_odom = (
                    (snap.pose_odom.x, snap.pose_odom.y) if snap.pose_odom else None
                )
                self.state = 'ENTER_MAZE_ADVANCE'
                return MissionCommand(
                    linear_x=0.0,
                    angular_z=0.0,
                    state_name=self.state,
                    status_message=(
                        f'Tag de entrada {self.cfg.tags.entry_tag_id} já vista '
                        f'(min={self._entry_tag_seen_dist:.2f} m) e fim da linha/porta atingido. '
                        'Entrando no labirinto sem depender da linha amarela.'
                    ),
                )

            if not snap.image_fresh:
                msg = 'Aguardando frames da câmera (/camera/image_raw/compressed)...'
            elif blocked:
                msg = 'Obstáculo no LiDAR durante linha de ida.'
            elif not snap.line.found:
                msg = 'Linha de ida perdida (recuperando).'
            elif entry_tag is not None:
                msg = (
                    f'Tag de entrada {entry_tag.tag_id} avistada '
                    f'(dist={entry_tag.distance:.2f} m, gatilho={self.cfg.tags.entry_trigger_dist_m:.2f} m).'
                )
            else:
                msg = 'Seguindo linha de ida em busca da Tag 200.'
            return MissionCommand(
                linear_x=vx,
                angular_z=wz,
                state_name=self.state,
                status_message=msg,
            )

        # ---- 3. ENTER_MAZE_ADVANCE (cruza a linha de entrada após Tag 200) ----
        if self.state == 'ENTER_MAZE_ADVANCE':
            if snap.pose_odom is None:
                return MissionCommand(state_name=self.state, status_message='Aguardando odom...')
            if self._segment_start_odom is None:
                self._segment_start_odom = (snap.pose_odom.x, snap.pose_odom.y)

            traveled = distance_2d((snap.pose_odom.x, snap.pose_odom.y), self._segment_start_odom)
            if traveled >= self.cfg.line_follower.entry_advance_m:
                if self.mission == 'm3_ida':
                    return self._finish(True, 'Missão 3 (ida) concluída na entrada do labirinto.')
                if self.mission == 'm4':
                    self._known_path_initialized = False
                    self.state = 'NAV_KNOWN_TO_CREEPER'
                    return MissionCommand(
                        state_name=self.state,
                        status_message='Entrada concluída. Navegando no labirinto conhecido até o creeper.',
                    )
                if self.mission == 'm9':
                    self._spin_accum_rad = 0.0
                    self._spin_prev_yaw = None
                    self.state = 'INITIAL_SCAN'
                    return MissionCommand(
                        state_name=self.state,
                        status_message='Entrada concluída. Iniciando varredura SLAM no labirinto desconhecido.',
                    )

            cmd = VelocityCommand(linear_x=self.cfg.line_follower.entry_advance_vel, angular_z=0.0)
            vx, wz, blocked = self._safe_cmd(cmd, snap.laser, enable_laser=True)
            if blocked:
                # Se já avançou boa parte e há parede à frente, entra logo na próxima fase
                self._segment_start_odom = (-999.0, -999.0)
            return MissionCommand(
                linear_x=vx,
                angular_z=wz,
                state_name=self.state,
                status_message=f'Entrando no labirinto ({traveled:.2f}/{self.cfg.line_follower.entry_advance_m:.2f} m).',
            )

        # ---- 4. NAVEGAÇÃO NO LABIRINTO CONHECIDO (Missões 1, 2 e 4) ----
        if self.state in ('NAV_KNOWN_TO_EXIT', 'NAV_KNOWN_TO_CREEPER'):
            pose = self._active_pose(snap)
            if pose is None:
                return MissionCommand(
                    state_name=self.state,
                    status_message='Aguardando localização (map/amcl/odom)...',
                )

            if not self._known_path_initialized:
                km = self.cfg.known_maze
                if self.state == 'NAV_KNOWN_TO_EXIT':
                    if self.mission in ('m2', 'm4') and km.waypoints_creeper_to_exit:
                        pts = list(km.waypoints_creeper_to_exit)
                    else:
                        pts = list(km.waypoints_entry_to_exit) or [km.maze_exit_pose]
                else:
                    pts = list(km.waypoints_entry_to_creeper) or [km.creeper_approach_pose]
                self.path_ctrl.set_path(pts, snap.now_s)
                self._known_path_initialized = True

            # Na aproximação do creeper, se já avistou o creeper perto o suficiente, inicia coleta
            if self.state == 'NAV_KNOWN_TO_CREEPER' and self.path_ctrl.index >= max(
                0, len(self.path_ctrl.waypoints) - 1
            ):
                candidate = select_target_creeper(
                    creeper_matches,
                    filter_id=self.cfg.tags.target_creeper_id,
                    filter_color=self.cfg.tags.target_creeper_color,
                )
                if candidate is not None and candidate.distance <= 1.2:
                    self._start_collect(return_state='NAV_KNOWN_TO_EXIT')
                    return MissionCommand(
                        state_name=self.state,
                        status_message=f'Creeper ID {candidate.tag_id} ({candidate.color}) avistado. Iniciando coleta.',
                    )

            cmd = self.path_ctrl.step(pose, snap.now_s)
            if self.path_ctrl.is_done:
                self._known_path_initialized = False
                if self.state == 'NAV_KNOWN_TO_CREEPER':
                    self._start_collect(return_state='NAV_KNOWN_TO_EXIT')
                    return MissionCommand(
                        state_name=self.state,
                        status_message='Chegou ao ponto do creeper. Iniciando captura.',
                    )
                # Chegou à saída no labirinto conhecido
                if self.mission in ('m1', 'm2'):
                    return self._finish(True, f'Missão {self.mission} concluída na saída do labirinto!')
                # Missão 4: engata na linha de volta
                self._acquire_line_start_s = snap.now_s
                self.line_ctrl.reset(default_turn_sign=1.0)
                self.state = 'ACQUIRE_RETURN_LINE'
                return MissionCommand(
                    state_name=self.state,
                    status_message='Saída alcançada na Missão 4. Buscando linha de volta.',
                )

            vx, wz, _ = self._safe_cmd(cmd, snap.laser, enable_laser=True)
            return MissionCommand(
                linear_x=vx,
                angular_z=wz,
                state_name=self.state,
                status_message=(
                    f'Navegando rota conhecida ({self.path_ctrl.index + 1}/'
                    f'{max(1, len(self.path_ctrl.waypoints))}).'
                ),
            )

        # ---- 5. COLETA DE CREEPER (Missões 2, 4, 6 e 9) ----
        if self.state == 'COLLECT_CREEPER':
            target = select_target_creeper(
                creeper_matches,
                locked_id=self.collect_ctrl.locked_id,
                locked_color=self.collect_ctrl.locked_color,
                filter_id=self.cfg.tags.target_creeper_id,
                filter_color=self.cfg.tags.target_creeper_color,
            )
            res = self.collect_ctrl.step(
                target=target,
                image_width=snap.image_width,
                pose_odom=snap.pose_odom,
                laser=snap.laser,
                now_s=snap.now_s,
            )

            if res.lost_permanently:
                if self.mission in ('m6', 'm9'):
                    self.collect_ctrl.reset()
                    self.state = 'EXPLORE_UNKNOWN'
                    return MissionCommand(
                        state_name=self.state,
                        status_message='Creeper perdido temporariamente; retomando exploração.',
                    )
                # Em labirinto conhecido, continua girando devagar para reencontrar
                self.collect_ctrl.last_seen_s = snap.now_s

            if res.done:
                self.creeper_collected = True
                self.creeper_target_info = {
                    'id': self.collect_ctrl.locked_id,
                    'color': self.collect_ctrl.locked_color,
                }
                if self.mission == 'm6':
                    self.state = 'DONE'
                    self.finished = True
                    self.success = True
                    self.status_message = 'Missão 6 concluída: creeper coletado!'
                    return MissionCommand(
                        linear_x=0.0,
                        angular_z=0.0,
                        gripper_actions=res.gripper_actions,
                        state_name='DONE',
                        finished=True,
                        success=True,
                        status_message=self.status_message,
                        apriltag_report=self.build_report(),
                    )
                if self._return_to_state_after_collect == 'NAV_KNOWN_TO_EXIT':
                    self._known_path_initialized = False
                    self.state = 'NAV_KNOWN_TO_EXIT'
                else:
                    self.state = self._return_to_state_after_collect
                return MissionCommand(
                    linear_x=0.0,
                    angular_z=0.0,
                    gripper_actions=res.gripper_actions,
                    state_name=self.state,
                    status_message='Creeper capturado e erguido! Retomando próxima etapa.',
                )

            return MissionCommand(
                linear_x=res.cmd.linear_x,
                angular_z=res.cmd.angular_z,
                gripper_actions=res.gripper_actions,
                state_name=f'COLLECT_CREEPER:{res.state}',
                status_message=f'Coletando creeper (subestado: {res.state}).',
            )

        # ---- 6. VARREDURA INICIAL 360° NO LABIRINTO DESCONHECIDO (Missões 5..9) ----
        if self.state == 'INITIAL_SCAN':
            # Verifica se algum alvo já foi encontrado durante o giro!
            early = self._check_unknown_maze_triggers(snap, creeper_matches, exit_tag)
            if early is not None:
                return early

            pose = snap.pose_map
            if pose is None:
                return MissionCommand(
                    state_name=self.state,
                    status_message='Aguardando pose no frame map (Cartographer) para varredura inicial...',
                )

            if self._entrance_pose is None and self.mission in ('m5', 'm6', 'm7', 'm9'):
                self._entrance_pose = pose

            # Registra pontos fisicamente visitados para patrulhar salas quando o LiDAR já mapeou tudo
            if (
                not self._visited_points
                or distance_2d((pose.x, pose.y), self._visited_points[-1]) >= 0.25
            ):
                self._visited_points.append((pose.x, pose.y))

            if self._spin_prev_yaw is None:
                self._spin_prev_yaw = pose.yaw
            else:
                delta = normalize_angle(pose.yaw - self._spin_prev_yaw)
                self._spin_accum_rad += abs(delta)
                self._spin_prev_yaw = pose.yaw

            # Na M9 o Cartographer já está mapeando desde a linha amarela: giro rápido (45°) basta
            spin_deg = 45.0 if self.mission == 'm9' else self.cfg.exploration.initial_spin_deg
            target_spin = math.radians(spin_deg)
            if self._spin_accum_rad >= target_spin:
                self.state = 'EXPLORE_UNKNOWN'
                self._last_plan_s = -1e9
                return MissionCommand(
                    linear_x=0.0,
                    angular_z=0.0,
                    state_name=self.state,
                    status_message='Varredura inicial concluída. Iniciando exploração por fronteiras.',
                )

            return MissionCommand(
                linear_x=0.0,
                angular_z=self.cfg.exploration.initial_spin_vel,
                state_name=self.state,
                status_message=(
                    f'Varredura inicial SLAM ({math.degrees(self._spin_accum_rad):.0f}/'
                    f'{spin_deg:.0f} graus).'
                ),
            )

        # ---- 6B. GIRO 360° NA TAG 100 SE AINDA NÃO ENCONTROU CREEPER E APRILTAG ----
        if self.state == 'EXIT_SCAN_360':
            # Durante o giro de 360°, se avistar o creeper ou concluir AprilTag + creeper, age na hora!
            early = self._check_unknown_maze_triggers(snap, creeper_matches, exit_tag)
            if early is not None:
                return early

            pose = self._active_pose(snap)
            if pose is None:
                return MissionCommand(
                    state_name=self.state,
                    status_message='Aguardando pose para giro 360° na Tag 100...',
                )

            if self._spin_prev_yaw is None:
                self._spin_prev_yaw = pose.yaw
            else:
                delta = normalize_angle(pose.yaw - self._spin_prev_yaw)
                self._spin_accum_rad += abs(delta)
                self._spin_prev_yaw = pose.yaw

            if self._spin_accum_rad >= 2.0 * math.pi:
                self._exit_spin_last_s = snap.now_s
                self.state = 'EXPLORE_UNKNOWN'
                self._last_plan_s = -1e9
                return MissionCommand(
                    linear_x=0.0,
                    angular_z=0.0,
                    state_name=self.state,
                    status_message='Giro 360° na Tag 100 concluído. Retornando à exploração interna.',
                )

            return MissionCommand(
                linear_x=0.0,
                angular_z=self.cfg.exploration.initial_spin_vel,
                state_name=self.state,
                status_message=(
                    f'Tag 100 vista sem concluir objetivos — giro 360° '
                    f'({math.degrees(self._spin_accum_rad):.0f}/360 graus).'
                ),
            )

        # ---- 7. EXPLORAÇÃO AUTÔNOMA POR FRONTEIRAS (Missões 5..9) ----
        if self.state == 'EXPLORE_UNKNOWN':
            if snap.pose_odom is not None:
                cur_odom = (snap.pose_odom.x, snap.pose_odom.y)
                if self._explore_prev_odom is not None:
                    self._explore_traveled_m += distance_2d(cur_odom, self._explore_prev_odom)
                self._explore_prev_odom = cur_odom

            trigger = self._check_unknown_maze_triggers(snap, creeper_matches, exit_tag)
            if trigger is not None:
                return trigger

            pose = snap.pose_map
            if pose is None or snap.costmap is None:
                return MissionCommand(
                    state_name=self.state,
                    status_message='Aguardando pose map e /map do Cartographer...',
                )
            if self._entrance_pose is None and self.mission in ('m5', 'm6', 'm7', 'm9'):
                self._entrance_pose = pose

            # Registra pontos fisicamente visitados para patrulhar salas quando o LiDAR já mapeou tudo
            if (
                not self._visited_points
                or distance_2d((pose.x, pose.y), self._visited_points[-1]) >= 0.25
            ):
                self._visited_points.append((pose.x, pose.y))

            # Proteção ativa: impede o robô de voltar pela entrada (Tag 200) para fora do labirinto
            if (
                self._entrance_pose is not None
                and self.mission in ('m5', 'm6', 'm7', 'm9')
                and (
                    self._is_behind_entrance((pose.x, pose.y), margin_m=-0.12)
                    or (
                        entry_tag is not None
                        and entry_tag.distance <= 1.2
                        and distance_2d((pose.x, pose.y), (self._entrance_pose.x, self._entrance_pose.y)) <= 1.2
                    )
                )
            ):
                if self._current_frontier is not None:
                    self._frontier_blacklist.append(self._current_frontier.target_xy)
                self.path_ctrl.set_path([], snap.now_s)
                self._last_plan_s = -1e9
                err_in = normalize_angle(self._entrance_pose.yaw - pose.yaw)
                if abs(err_in) > math.radians(25.0):
                    wz = max(
                        -self.cfg.goto.angular_max,
                        min(self.cfg.goto.angular_max, self.cfg.goto.kp_angular * err_in),
                    )
                    return MissionCommand(
                        linear_x=0.0,
                        angular_z=wz,
                        state_name=self.state,
                        status_message='Bloqueando retorno pela entrada; realinhando para dentro do labirinto.',
                    )
                vx, wz, _ = self._safe_cmd(
                    VelocityCommand(linear_x=0.12, angular_z=0.0),
                    snap.laser,
                    enable_laser=True,
                )
                return MissionCommand(
                    linear_x=vx,
                    angular_z=wz,
                    state_name=self.state,
                    status_message='Avançando de volta para dentro do labirinto (bloqueio de entrada).',
                )

            # Proteção ativa na saída (Tag 100): nunca avança além dela sem cumprir AprilTag + creeper
            exit_guard_dist = max(self.cfg.tags.exit_reach_dist_m + 0.55, 1.10)
            if (
                self.mission in ('m6', 'm7', 'm9')
                and not self._ready_to_exit()
                and (
                    (exit_tag is not None and exit_tag.distance <= exit_guard_dist)
                    or self._is_beyond_exit((pose.x, pose.y), margin_m=-0.05)
                )
            ):
                if self._exit_block_pose is None:
                    if self.exit_pose_estimate is not None:
                        exit_yaw = math.atan2(
                            self.exit_pose_estimate[1] - pose.y,
                            self.exit_pose_estimate[0] - pose.x,
                        )
                    else:
                        exit_yaw = pose.yaw
                    anchor_x = pose.x + 0.25 * math.cos(exit_yaw)
                    anchor_y = pose.y + 0.25 * math.sin(exit_yaw)
                    self._exit_block_pose = Pose2D(x=anchor_x, y=anchor_y, yaw=exit_yaw)
                if self._current_frontier is not None:
                    self._frontier_blacklist.append(self._current_frontier.target_xy)
                self.path_ctrl.set_path([], snap.now_s)
                self._last_plan_s = -1e9

                # Faz um giro completo de 360° na Tag 100 (com cooldown de 15s) para procurar creeper/AprilTag
                if (
                    exit_tag is not None
                    and exit_tag.distance <= exit_guard_dist
                    and (snap.now_s - self._exit_spin_last_s) >= 15.0
                ):
                    self._spin_accum_rad = 0.0
                    self._spin_prev_yaw = pose.yaw
                    self.state = 'EXIT_SCAN_360'
                    return MissionCommand(
                        linear_x=0.0,
                        angular_z=self.cfg.exploration.initial_spin_vel,
                        state_name=self.state,
                        status_message=(
                            f'Tag de saída {exit_tag.tag_id} vista a {exit_tag.distance:.2f} m '
                            'sem completar AprilTag + creeper! Iniciando giro 360° de busca.'
                        ),
                    )

                inward_yaw = normalize_angle(self._exit_block_pose.yaw + math.pi)
                err_in = normalize_angle(inward_yaw - pose.yaw)
                if abs(err_in) > math.radians(25.0):
                    wz = max(
                        -self.cfg.goto.angular_max,
                        min(self.cfg.goto.angular_max, self.cfg.goto.kp_angular * err_in),
                    )
                    return MissionCommand(
                        linear_x=0.0,
                        angular_z=wz,
                        state_name=self.state,
                        status_message=(
                            f'Saída (Tag {self.cfg.tags.exit_tag_id}) bloqueada até cumprir '
                            'AprilTag + creeper; virando de volta para o labirinto.'
                        ),
                    )
                vx, wz, _ = self._safe_cmd(
                    VelocityCommand(linear_x=0.12, angular_z=0.0),
                    snap.laser,
                    enable_laser=True,
                )
                return MissionCommand(
                    linear_x=vx,
                    angular_z=wz,
                    state_name=self.state,
                    status_message='Retornando para dentro do labirinto (bloqueio da Tag de saída 100).',
                )

            replan_interval = 10.0 if self._patrol_mode else self.cfg.exploration.replan_period_s
            need_plan = (
                self.path_ctrl.is_done
                or (snap.now_s - self._last_plan_s) >= replan_interval
            )
            if need_plan:
                ecfg = self.cfg.exploration
                explore_costmap = self._costmap_with_entrance_wall(snap.costmap)
                cur_target = self._current_target_xy
                cluster, path = select_best_frontier(
                    costmap=explore_costmap,
                    robot_xy=(pose.x, pose.y),
                    blacklist=self._frontier_blacklist,
                    blacklist_radius_m=ecfg.frontier_blacklist_radius_m,
                    min_cluster_cells=ecfg.min_frontier_cells,
                    robot_yaw=pose.yaw,
                    current_target_xy=cur_target,
                    is_forbidden_xy=self._is_forbidden_explore_xy,
                )
                # Fallback 1: relaxa tamanho mínimo de fronteira MAS mantém muro da entrada e da saída!
                if cluster is None or not path:
                    cluster, path = select_best_frontier(
                        costmap=explore_costmap,
                        robot_xy=(pose.x, pose.y),
                        blacklist=self._frontier_blacklist,
                        blacklist_radius_m=ecfg.frontier_blacklist_radius_m,
                        min_cluster_cells=max(2, ecfg.min_frontier_cells - 1),
                        robot_yaw=pose.yaw,
                        current_target_xy=cur_target,
                        is_forbidden_xy=self._is_forbidden_explore_xy,
                    )
                self._last_plan_s = snap.now_s
                if cluster is not None and path:
                    self._current_frontier = cluster
                    self._current_target_xy = cluster.target_xy
                    self._patrol_mode = False
                    self.path_ctrl.set_path(path, snap.now_s)
                else:
                    # Fallback 1B (patrulha de cobertura): LiDAR já mapeou tudo, mas a câmera ainda
                    # precisa visitar salas/cantos internos não percorridos!
                    patrol_xy, patrol_path = select_unvisited_goal(
                        costmap=explore_costmap,
                        robot_xy=(pose.x, pose.y),
                        visited_xy=self._visited_points,
                        blacklist=self._frontier_blacklist,
                        blacklist_radius_m=ecfg.frontier_blacklist_radius_m,
                        robot_yaw=pose.yaw,
                        is_forbidden_xy=self._is_forbidden_explore_xy,
                    )
                    if patrol_xy is None and len(self._visited_points) > 4:
                        # Já percorreu todas as salas: reinicia o histórico para nova varredura limpa
                        self._visited_points = [(pose.x, pose.y)]
                        patrol_xy, patrol_path = select_unvisited_goal(
                            costmap=explore_costmap,
                            robot_xy=(pose.x, pose.y),
                            visited_xy=self._visited_points,
                            blacklist=self._frontier_blacklist,
                            blacklist_radius_m=ecfg.frontier_blacklist_radius_m,
                            robot_yaw=pose.yaw,
                            is_forbidden_xy=self._is_forbidden_explore_xy,
                        )
                    if patrol_xy is not None and patrol_path:
                        self._current_frontier = None
                        self._current_target_xy = patrol_xy
                        self._patrol_mode = True
                        self.path_ctrl.set_path(patrol_path, snap.now_s)
                    else:
                        self._patrol_mode = False
                        # Sem fronteiras nem áreas não visitadas: tenta limpar blacklist uma vez
                        if self._frontier_blacklist and self._blacklist_resets < 2:
                            self._frontier_blacklist.clear()
                            self._blacklist_resets += 1
                            self._last_plan_s = -1e9
                            return MissionCommand(
                                linear_x=0.0,
                                angular_z=0.0,
                                state_name=self.state,
                                status_message='Fronteiras esgotadas; limpando blacklist e replanejando.',
                            )
                        # Se saída já foi estimada e estamos esperando saída, vai para ela
                        if self.exit_pose_estimate is not None and self._ready_to_exit():
                            self._enter_nav_to_exit(snap)
                            return MissionCommand(
                                state_name=self.state,
                                status_message='Mapa explorado. Indo para a saída registrada (Tag 100).',
                            )
                        # Fallback 2 (anti-giro infinito): avança pela abertura livre do LiDAR
                        # (nunca saindo pela entrada nem pela saída antes de cumprir objetivos)
                        facing_entrance_out = (
                            self._entrance_pose is not None
                            and distance_2d((pose.x, pose.y), (self._entrance_pose.x, self._entrance_pose.y)) <= 1.2
                            and abs(normalize_angle(pose.yaw - self._entrance_pose.yaw)) > math.radians(110.0)
                        )
                        facing_exit_out = (
                            self._exit_block_pose is not None
                            and not self._ready_to_exit()
                            and distance_2d((pose.x, pose.y), (self._exit_block_pose.x, self._exit_block_pose.y)) <= 1.2
                            and abs(normalize_angle(pose.yaw - self._exit_block_pose.yaw)) < math.radians(70.0)
                        )
                        if not facing_entrance_out and not facing_exit_out and snap.laser is not None and snap.laser.front >= 0.32:
                            steer = 0.0
                            if snap.laser.front_left < 0.35 or snap.laser.front_right < 0.35:
                                steer = (
                                    0.35 if snap.laser.front_left >= snap.laser.front_right else -0.35
                                ) * self.cfg.laser.avoid_angular_vel
                            vx, wz, _ = self._safe_cmd(
                                VelocityCommand(linear_x=0.10, angular_z=steer),
                                snap.laser,
                                enable_laser=True,
                            )
                            return MissionCommand(
                                linear_x=vx,
                                angular_z=wz,
                                state_name=self.state,
                                status_message=(
                                    'Sem fronteiras no costmap; avançando pela abertura do LiDAR '
                                    f'(front={snap.laser.front:.2f} m).'
                                ),
                            )
                        turn_dir = 1.0
                        if snap.laser is not None and snap.laser.right > snap.laser.left:
                            turn_dir = -1.0
                        return MissionCommand(
                            linear_x=0.0,
                            angular_z=turn_dir * self.cfg.exploration.initial_spin_vel,
                            state_name=self.state,
                            status_message=(
                                'Sem fronteiras navegáveis e parede à frente; girando para abertura '
                                f'(pose=({pose.x:.2f},{pose.y:.2f}), nav={int(explore_costmap.navigable_mask.sum())}).'
                            ),
                        )

            cmd = self.path_ctrl.step(pose, snap.now_s)
            vx, wz, blocked = self._safe_cmd(cmd, snap.laser, enable_laser=True)

            if self.path_ctrl.stuck:
                if self._current_target_xy is not None:
                    self._frontier_blacklist.append(self._current_target_xy)
                self._patrol_mode = False
                self._start_recovery(snap)
                return MissionCommand(
                    linear_x=0.0,
                    angular_z=0.0,
                    state_name=self.state,
                    status_message='Travamento detectado; iniciando manobra de recuperação.',
                )

            mode_label = 'Patrulhando área não visitada' if self._patrol_mode else 'Explorando fronteira'
            return MissionCommand(
                linear_x=vx,
                angular_z=wz,
                state_name=self.state,
                status_message=(
                    f'{mode_label} ({self.path_ctrl.index + 1}/'
                    f'{max(1, len(self.path_ctrl.waypoints))})'
                    + (' [desvio laser]' if blocked else '')
                ),
            )

        # ---- 8. EXPLORE_RECOVERY (recua + gira para o lado livre) ----
        if self.state == 'EXPLORE_RECOVERY':
            ecfg = self.cfg.exploration
            elapsed = snap.now_s - self._recovery_phase_start_s
            if self._recovery_phase == 'backup':
                if elapsed >= ecfg.recovery_backup_s:
                    self._recovery_phase = 'turn'
                    self._recovery_phase_start_s = snap.now_s
                    return MissionCommand(
                        state_name=self.state,
                        status_message='Recuperação: girando para lado livre.',
                    )
                vx, wz, _ = self._safe_cmd(VelocityCommand(-0.06, 0.0), snap.laser, enable_laser=True)
                return MissionCommand(
                    linear_x=vx,
                    angular_z=wz,
                    state_name=self.state,
                    status_message='Recuperação: recuando lentamente.',
                )
            else:
                if elapsed >= ecfg.recovery_turn_s:
                    self.state = 'EXPLORE_UNKNOWN'
                    self._last_plan_s = -1e9
                    self.path_ctrl.set_path([], snap.now_s)
                    return MissionCommand(
                        state_name=self.state,
                        status_message='Recuperação concluída. Retomando exploração.',
                    )
                return MissionCommand(
                    linear_x=0.0,
                    angular_z=self._recovery_turn_sign * self.cfg.laser.avoid_angular_vel,
                    state_name=self.state,
                    status_message='Recuperação: girando para desobstruir.',
                )

        # ---- 9. NAV_TO_EXIT_TAG (navega até a Tag 100 no labirinto desconhecido) ----
        if self.state == 'NAV_TO_EXIT_TAG':
            pose = self._active_pose(snap)
            if pose is None:
                return MissionCommand(state_name=self.state, status_message='Aguardando pose...')

            # Critério de chegada visual direta pela Tag 100
            if exit_tag is not None and exit_tag.distance <= self.cfg.tags.exit_reach_dist_m:
                self._segment_start_odom = (
                    (snap.pose_odom.x, snap.pose_odom.y) if snap.pose_odom else None
                )
                self.state = 'EXIT_MAZE_ADVANCE'
                return MissionCommand(
                    state_name=self.state,
                    status_message=f'Tag de saída 100 alcançada ({exit_tag.distance:.2f} m)! Atravessando saída.',
                )

            exit_goal = self.exit_pose_estimate
            if exit_goal is None and self._exit_block_pose is not None:
                exit_goal = (self._exit_block_pose.x, self._exit_block_pose.y)
            if exit_goal is None:
                self.state = 'EXPLORE_UNKNOWN'
                return MissionCommand(
                    state_name=self.state,
                    status_message='Sem estimativa da saída; retornando à exploração.',
                )

            # Replaneja com A* até a saída (célula navegável em frente à Tag 100) se necessário
            if self.path_ctrl.is_done or (snap.now_s - self._last_plan_s) >= self.cfg.exploration.replan_period_s:
                path = None
                if snap.costmap is not None:
                    path = astar_plan_world(
                        snap.costmap,
                        (pose.x, pose.y),
                        exit_goal,
                        allow_unknown=True,
                    )
                if not path:
                    path = [exit_goal]
                self.path_ctrl.set_path(path, snap.now_s)
                self._last_plan_s = snap.now_s

            cmd = self.path_ctrl.step(pose, snap.now_s)
            dist_to_exit = distance_2d((pose.x, pose.y), exit_goal)
            map_reach_tol = min(self.cfg.tags.exit_reach_dist_m, 0.55)
            if dist_to_exit <= map_reach_tol or (self.path_ctrl.is_done and dist_to_exit <= 0.70):
                self._segment_start_odom = (
                    (snap.pose_odom.x, snap.pose_odom.y) if snap.pose_odom else None
                )
                self.state = 'EXIT_MAZE_ADVANCE'
                return MissionCommand(
                    state_name=self.state,
                    status_message=(
                        f'Chegou à saída estimada (dist={dist_to_exit:.2f} m). '
                        'Atravessando para fora do labirinto.'
                    ),
                )

            vx, wz, _ = self._safe_cmd(cmd, snap.laser, enable_laser=True)
            return MissionCommand(
                linear_x=vx,
                angular_z=wz,
                state_name=self.state,
                status_message=f'Navegando via A* até a Tag de saída 100 (dist={dist_to_exit:.2f} m).',
            )

        # ---- 10. EXIT_MAZE_ADVANCE (cruza a saída do labirinto desconhecido) ----
        if self.state == 'EXIT_MAZE_ADVANCE':
            if snap.pose_odom is None:
                return MissionCommand(state_name=self.state, status_message='Aguardando odom...')
            if self._segment_start_odom is None:
                self._segment_start_odom = (snap.pose_odom.x, snap.pose_odom.y)

            traveled = distance_2d((snap.pose_odom.x, snap.pose_odom.y), self._segment_start_odom)
            if traveled >= self.cfg.exploration.exit_advance_m:
                if self.mission == 'm5':
                    return self._finish(True, 'Missão 5 concluída: saída do labirinto alcançada!')
                self._acquire_line_start_s = snap.now_s
                self._acquire_line_frames = 0
                self.line_ctrl.reset(default_turn_sign=1.0)
                self.state = 'ACQUIRE_RETURN_LINE'
                return MissionCommand(
                    state_name=self.state,
                    status_message='Saída atravessada! Engatando na linha amarela de volta.',
                )

            # Tag 100 fica próxima à parede de saída: se houver parede à frente, desvia para a abertura livre
            steer = 0.0
            if snap.laser is not None and snap.laser.front < 0.45:
                left_open = min(snap.laser.front_left, snap.laser.left)
                right_open = min(snap.laser.front_right, snap.laser.right)
                steer = (0.45 if left_open >= right_open else -0.45) * self.cfg.laser.avoid_angular_vel

            cmd = VelocityCommand(linear_x=self.cfg.line_follower.entry_advance_vel, angular_z=steer)
            vx, wz, _ = self._safe_cmd(cmd, snap.laser, enable_laser=True)
            return MissionCommand(
                linear_x=vx,
                angular_z=wz,
                state_name=self.state,
                status_message=f'Atravessando saída ({traveled:.2f}/{self.cfg.exploration.exit_advance_m:.2f} m).',
            )

        # ---- 11. ACQUIRE_RETURN_LINE (busca a linha amarela após sair do labirinto) ----
        if self.state == 'ACQUIRE_RETURN_LINE':
            if snap.line.found:
                self._acquire_line_frames += 1
                if self._acquire_line_frames >= 3:
                    self._return_traveled_m = 0.0
                    self._return_prev_odom = (
                        (snap.pose_odom.x, snap.pose_odom.y) if snap.pose_odom else None
                    )
                    self.line_ctrl.reset(default_turn_sign=1.0)
                    self.state = 'FOLLOW_RETURN_LINE'
                    return MissionCommand(
                        state_name=self.state,
                        status_message='Linha amarela de volta encontrada! Seguindo até região inicial.',
                    )
                return MissionCommand(
                    linear_x=0.0,
                    angular_z=0.0,
                    state_name=self.state,
                    status_message='Confirmando linha amarela de volta...',
                )
            self._acquire_line_frames = 0
            if self._acquire_line_start_s is None:
                self._acquire_line_start_s = snap.now_s
            elapsed_acq = snap.now_s - self._acquire_line_start_s
            if elapsed_acq > self.cfg.line_follower.loss_timeout_s:
                return self._finish(False, 'Não encontrou a linha amarela de volta após a saída.')
            # Se já girou mais de 8s sem ver a faixa, avança devagar pela abertura livre para alcançá-la
            lin = 0.0
            if elapsed_acq >= 8.0 and snap.laser is not None and snap.laser.front >= 0.35:
                lin = 0.08
            vx, wz, _ = self._safe_cmd(
                VelocityCommand(linear_x=lin, angular_z=self.cfg.line_follower.recovery_angular_vel),
                snap.laser,
                enable_laser=True,
            )
            return MissionCommand(
                linear_x=vx,
                angular_z=wz,
                state_name=self.state,
                status_message='Buscando a linha amarela de volta após a saída.',
            )

        # ---- 12. FOLLOW_RETURN_LINE (Missões 3_volta, 4, 8 e 9) ----
        if self.state == 'FOLLOW_RETURN_LINE':
            if snap.pose_odom is not None:
                cur_xy = (snap.pose_odom.x, snap.pose_odom.y)
                if self._return_prev_odom is not None:
                    self._return_traveled_m += distance_2d(cur_xy, self._return_prev_odom)
                self._return_prev_odom = cur_xy

            # Verifica chegada à região inicial por distância (Missões 4, 9 e 3_volta com mapa)
            pose = self._active_pose(snap)
            target_init: Optional[Tuple[float, float]] = None
            if self.initial_region_pose is not None:
                target_init = (self.initial_region_pose.x, self.initial_region_pose.y)
            elif self.mission == 'm3_volta' and snap.pose_map is not None:
                target_init = self.cfg.known_maze.initial_region_center

            reached_initial = False
            home_tag = next(
                (t for t in snap.tags if t.tag_id == self.cfg.tags.home_tag_id),
                None,
            )
            if home_tag is not None:
                if (
                    self._home_tag_seen_dist is None
                    or home_tag.distance < self._home_tag_seen_dist
                ):
                    self._home_tag_seen_dist = home_tag.distance
                if home_tag.distance <= self.cfg.tags.home_trigger_dist_m:
                    reached_initial = True

            if (
                not reached_initial
                and self._home_tag_seen_dist is not None
                and self._home_tag_seen_dist <= 2.2
                and not snap.line.found
                and self.line_ctrl.lost_duration(snap.now_s) >= 0.4
            ):
                reached_initial = True

            if (
                not reached_initial
                and target_init is not None
                and pose is not None
                and self._return_traveled_m >= self.cfg.line_follower.return_min_travel_m
                and distance_2d((pose.x, pose.y), target_init)
                <= self.cfg.line_follower.initial_region_radius_m
            ):
                reached_initial = True

            # Critério complementar (essencial na Missão 8 e m3_volta sem mapa): fim da linha após percurso
            # Quando target_init é conhecido (Missões 4 e 9), só aceita fim de linha próximo à região inicial
            near_init_or_unknown = (
                target_init is None
                or pose is None
                or distance_2d((pose.x, pose.y), target_init)
                <= 2.0 * self.cfg.line_follower.initial_region_radius_m
            )
            if (
                not reached_initial
                and not snap.line.found
                and near_init_or_unknown
                and self._return_traveled_m >= self.cfg.line_follower.return_min_travel_m
                and self.line_ctrl.lost_duration(snap.now_s)
                >= self.cfg.line_follower.return_line_lost_stop_s
            ):
                reached_initial = True

            if reached_initial:
                if self.mission == 'm3_volta':
                    return self._finish(True, 'Missão 3 (volta) concluída na região inicial!')
                self._delivery_step = 'release'
                self._delivery_backup_start = None
                self.state = 'DELIVER_CREEPER'
                if home_tag is not None and home_tag.distance <= self.cfg.tags.home_trigger_dist_m:
                    arrive_msg = (
                        f'Tag de entrega {home_tag.tag_id} detectada a {home_tag.distance:.2f} m! '
                        'Iniciando entrega do creeper.'
                    )
                else:
                    arrive_msg = 'Região inicial alcançada! Iniciando entrega do creeper.'
                return MissionCommand(
                    linear_x=0.0,
                    angular_z=0.0,
                    state_name=self.state,
                    status_message=arrive_msg,
                )

            cmd = self.line_ctrl.step(snap.line, snap.now_s, image_fresh=snap.image_fresh)
            if self.line_ctrl.timed_out:
                return self._finish(False, 'Linha de volta perdida antes da região inicial.')
            vx, wz, _ = self._safe_cmd(cmd, snap.laser, enable_laser=True)
            return MissionCommand(
                linear_x=vx,
                angular_z=wz,
                state_name=self.state,
                status_message=f'Seguindo linha de volta ({self._return_traveled_m:.2f} m percorridos).',
            )

        # ---- 13. DELIVER_CREEPER (solta na região inicial e fecha garra abaixada) ----
        if self.state == 'DELIVER_CREEPER':
            if self._delivery_step == 'release':
                self._delivery_step = 'backup'
                self._delivery_backup_start = (
                    (snap.pose_odom.x, snap.pose_odom.y) if snap.pose_odom else None
                )
                return MissionCommand(
                    linear_x=0.0,
                    angular_z=0.0,
                    gripper_actions=['baixo', 'abrir'],
                    state_name='DELIVER_CREEPER:release',
                    status_message='Abaixando e abrindo a garra para soltar o creeper.',
                )

            if self._delivery_step == 'backup':
                if snap.pose_odom is None:
                    return MissionCommand(
                        state_name='DELIVER_CREEPER:backup',
                        status_message='Aguardando odom para recuo...',
                    )
                if self._delivery_backup_start is None:
                    self._delivery_backup_start = (snap.pose_odom.x, snap.pose_odom.y)
                backed = distance_2d(
                    (snap.pose_odom.x, snap.pose_odom.y), self._delivery_backup_start
                )
                if backed >= self.cfg.gripper.delivery_backup_m:
                    self._delivery_step = 'close_low'
                    return MissionCommand(
                        linear_x=0.0,
                        angular_z=0.0,
                        state_name='DELIVER_CREEPER:close_low',
                        status_message='Recuo concluído. Fechando garra abaixada.',
                    )
                vx, wz, blocked = self._safe_cmd(
                    VelocityCommand(-self.cfg.gripper.delivery_backup_vel, 0.0),
                    snap.laser,
                    enable_laser=True,
                )
                if blocked:
                    self._delivery_step = 'close_low'
                return MissionCommand(
                    linear_x=vx,
                    angular_z=wz,
                    state_name='DELIVER_CREEPER:backup',
                    status_message=f'Recuando após soltar creeper ({backed:.2f} m).',
                )

            # close_low -> garra permanece abaixada e fechada (exigência do enunciado)
            self.state = 'DONE'
            self.finished = True
            self.success = True
            self.status_message = (
                f'Missão {self.mission} concluída! Creeper entregue na região inicial '
                'com garra abaixada e fechada.'
            )
            return MissionCommand(
                linear_x=0.0,
                angular_z=0.0,
                gripper_actions=['fechar'],
                state_name='DONE',
                finished=True,
                success=True,
                status_message=self.status_message,
                apriltag_report=self.build_report(),
            )

        return self._finish(False, f'Estado desconhecido: {self.state}')

    def _start_collect(self, return_state: str) -> None:
        self.collect_ctrl.reset()
        self._return_to_state_after_collect = return_state
        self.state = 'COLLECT_CREEPER'

    def _start_recovery(self, snap: SensorSnapshot) -> None:
        self.state = 'EXPLORE_RECOVERY'
        self._recovery_phase = 'backup'
        self._recovery_phase_start_s = snap.now_s
        if snap.laser is not None:
            self._recovery_turn_sign = 1.0 if snap.laser.left >= snap.laser.right else -1.0
        else:
            self._recovery_turn_sign = 1.0

    def _ready_to_exit(self) -> bool:
        if self.mission in ('m5', 'm8'):
            return True
        if self.mission == 'm9':
            return self.creeper_collected and (self.hidden_tag_confirmed is not None)
        return False

    def _enter_nav_to_exit(self, snap: SensorSnapshot) -> None:
        self.state = 'NAV_TO_EXIT_TAG'
        self._last_plan_s = -1e9
        self.path_ctrl.set_path([], snap.now_s)

    def _is_behind_entrance(
        self,
        xy: Tuple[float, float],
        margin_m: float = -0.05,
    ) -> bool:
        """Retorna True se o ponto estiver atrás da entrada (fora do labirinto)."""
        if self._entrance_pose is None or self.mission not in ('m5', 'm6', 'm7', 'm9'):
            return False
        ep = self._entrance_pose
        dx = xy[0] - ep.x
        dy = xy[1] - ep.y
        proj = dx * math.cos(ep.yaw) + dy * math.sin(ep.yaw)
        perp = abs(-dx * math.sin(ep.yaw) + dy * math.cos(ep.yaw))
        return proj < margin_m and perp <= 1.6

    def _is_beyond_exit(
        self,
        xy: Tuple[float, float],
        margin_m: float = 0.05,
    ) -> bool:
        """Retorna True se o ponto estiver além da Tag 100 enquanto objetivos não foram concluídos."""
        if self._exit_block_pose is None or self._ready_to_exit():
            return False
        xp = self._exit_block_pose
        dx = xy[0] - xp.x
        dy = xy[1] - xp.y
        proj = dx * math.cos(xp.yaw) + dy * math.sin(xp.yaw)
        perp = abs(-dx * math.sin(xp.yaw) + dy * math.cos(xp.yaw))
        return proj > margin_m and perp <= 1.6

    def _is_forbidden_explore_xy(self, xy: Tuple[float, float]) -> bool:
        return self._is_behind_entrance(xy) or self._is_beyond_exit(xy)

    def _costmap_with_entrance_wall(
        self,
        costmap: OccupancyCostmap,
        include_entrance: bool = True,
    ) -> OccupancyCostmap:
        """Fecha a entrada (e temporariamente a saída enquanto objetivos não foram concluídos)."""
        out = costmap
        if include_entrance and self._entrance_pose is not None and self.mission in ('m5', 'm6', 'm7', 'm9'):
            ep = self._entrance_pose
            back_dist = 0.28
            half_width = 1.15
            cx = ep.x - back_dist * math.cos(ep.yaw)
            cy = ep.y - back_dist * math.sin(ep.yaw)
            nx = -math.sin(ep.yaw)
            ny = math.cos(ep.yaw)
            p1 = (cx - half_width * nx, cy - half_width * ny)
            p2 = (cx + half_width * nx, cy + half_width * ny)
            out = out.with_virtual_wall(p1, p2, thickness_cells=2)

        # Muro virtual temporário largo (2,30 m) na saída (Tag 100) enquanto objetivos não concluídos
        if self._exit_block_pose is not None and not self._ready_to_exit():
            xp = self._exit_block_pose
            fwd_dist = 0.15
            half_width = 1.15
            cx = xp.x + fwd_dist * math.cos(xp.yaw)
            cy = xp.y + fwd_dist * math.sin(xp.yaw)
            nx = -math.sin(xp.yaw)
            ny = math.cos(xp.yaw)
            p1 = (cx - half_width * nx, cy - half_width * ny)
            p2 = (cx + half_width * nx, cy + half_width * ny)
            out = out.with_virtual_wall(p1, p2, thickness_cells=2)

        return out

    def _check_unknown_maze_triggers(
        self,
        snap: SensorSnapshot,
        creeper_matches: Sequence[CreeperMatch],
        exit_tag: Optional[TagObservation],
    ) -> Optional[MissionCommand]:
        """Verifica se alvos das Missões 5, 6, 7, 8 ou 9 foram alcançados durante exploração."""
        # Missão 7: encontrou e confirmou o AprilTag escondido -> conclui!
        if self.mission == 'm7' and self.hidden_tag_confirmed is not None:
            est = self.hidden_tag_confirmed
            return self._finish(
                True,
                f'Missão 7 concluída: AprilTag ID {est.tag_id} localizado em '
                f'({est.x:.2f}, {est.y:.2f}) com {est.observations} observações.',
            )

        # Missões 6 e 9: avistou creeper válido e ainda não coletou -> entra em coleta imediatamente
        if self.mission in ('m6', 'm9') and not self.creeper_collected:
            candidate = select_target_creeper(
                creeper_matches,
                filter_id=self.cfg.tags.target_creeper_id,
                filter_color=self.cfg.tags.target_creeper_color,
            )
            if candidate is not None:
                self._start_collect(return_state='EXPLORE_UNKNOWN')
                return MissionCommand(
                    linear_x=0.0,
                    angular_z=0.0,
                    state_name=self.state,
                    status_message=(
                        f'Creeper ID {candidate.tag_id} ({candidate.color}) detectado a '
                        f'{candidate.distance:.2f} m! Iniciando coleta.'
                    ),
                )

        # Missões 5, 8 e 9 (quando ambos os alvos já foram concluídos): saída detectada!
        if self._ready_to_exit():
            # Detecção primária: Tag de saída 100 já estimada no mapa
            if self.exit_pose_estimate is not None:
                self._enter_nav_to_exit(snap)
                return MissionCommand(
                    linear_x=0.0,
                    angular_z=0.0,
                    state_name=self.state,
                    status_message=(
                        f'Saída (Tag {self.cfg.tags.exit_tag_id}) localizada em '
                        f'({self.exit_pose_estimate[0]:.2f}, {self.exit_pose_estimate[1]:.2f}). '
                        'Navegando para sair do labirinto.'
                    ),
                )

            # Detecção secundária (só ativa se exit_tag_id < 0, ou seja, sem tag de saída configurada)
            if self.cfg.tags.exit_tag_id < 0:
                pose = snap.pose_map
                entry_tag_visible = any(t.tag_id == self.cfg.tags.entry_tag_id for t in snap.tags)
                far_from_entrance = (
                    self._entrance_pose is None
                    or (
                        pose is not None
                        and distance_2d((pose.x, pose.y), (self._entrance_pose.x, self._entrance_pose.y)) >= 1.5
                    )
                )
                explored_enough = self._explore_traveled_m >= 1.5
                if (
                    snap.line.found
                    and self.state != 'INITIAL_SCAN'
                    and not entry_tag_visible
                    and far_from_entrance
                    and explored_enough
                ):
                    self._exit_line_frames += 1
                    if self._exit_line_frames >= self.cfg.exploration.exit_line_confirm_frames:
                        if self.mission == 'm5':
                            return self._finish(
                                True,
                                'Missão 5 concluída: linha amarela de saída alcançada!',
                            )
                        self._return_traveled_m = 0.0
                        self._return_prev_odom = (
                            (snap.pose_odom.x, snap.pose_odom.y) if snap.pose_odom else None
                        )
                        self.line_ctrl.reset(default_turn_sign=1.0)
                        self.state = 'FOLLOW_RETURN_LINE'
                        return MissionCommand(
                            linear_x=0.0,
                            angular_z=0.0,
                            state_name=self.state,
                            status_message='Linha amarela de saída confirmada! Seguindo linha de volta.',
                        )
                else:
                    self._exit_line_frames = 0

        return None
