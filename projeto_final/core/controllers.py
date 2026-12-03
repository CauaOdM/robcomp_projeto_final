"""Controladores proporcionais e máquinas de estado de comportamento (APS 7 e APS 8)."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import List, Optional, Tuple

from projeto_final.core.config import (
    CreeperCollectConfig,
    GoToConfig,
    LineFollowerConfig,
)
from projeto_final.core.geometry import Pose2D, bearing_to_target, distance_2d
from projeto_final.core.laser import LaserSectors
from projeto_final.core.vision import CreeperMatch, LineDetection


@dataclass(frozen=True)
class VelocityCommand:
    linear_x: float = 0.0
    angular_z: float = 0.0


class LineFollowerController:
    """Controle proporcional segue-linha baseado na APS 7 com recuperação de perda."""

    def __init__(self, cfg: LineFollowerConfig) -> None:
        self.cfg = cfg
        self.last_error_sign: float = 1.0
        self.lost_since_s: Optional[float] = None
        self.timed_out: bool = False

    def reset(self, default_turn_sign: float = 1.0) -> None:
        self.last_error_sign = 1.0 if default_turn_sign >= 0 else -1.0
        self.lost_since_s = None
        self.timed_out = False

    def step(
        self,
        line: LineDetection,
        now_s: float,
        image_fresh: bool = True,
        allow_recovery: bool = True,
    ) -> VelocityCommand:
        if not image_fresh:
            return VelocityCommand(0.0, 0.0)

        if line.found and line.error is not None:
            self.lost_since_s = None
            self.timed_out = False
            if abs(line.error) > 0.02:
                self.last_error_sign = 1.0 if line.error >= 0.0 else -1.0
            ang = max(
                -self.cfg.angular_max,
                min(self.cfg.angular_max, self.cfg.kp_angular * line.error),
            )
            return VelocityCommand(linear_x=self.cfg.linear_vel, angular_z=ang)

        if not allow_recovery:
            return VelocityCommand(0.0, 0.0)

        if self.lost_since_s is None:
            self.lost_since_s = now_s

        if (now_s - self.lost_since_s) >= self.cfg.loss_timeout_s:
            self.timed_out = True
            return VelocityCommand(0.0, 0.0)

        return VelocityCommand(
            linear_x=self.cfg.recovery_linear_vel,
            angular_z=self.last_error_sign * self.cfg.recovery_angular_vel,
        )

    def lost_duration(self, now_s: float) -> float:
        if self.lost_since_s is None:
            return 0.0
        return max(0.0, now_s - self.lost_since_s)


class GoToController:
    """Controlador GoTo baseado na APS 8 (center -> goto -> done)."""

    def __init__(self, cfg: GoToConfig) -> None:
        self.cfg = cfg
        self.target: Optional[Tuple[float, float]] = None
        self.state: str = 'done'
        self.dist_tolerance_m: float = cfg.dist_tolerance_m

    def set_target(
        self,
        target: Tuple[float, float],
        dist_tolerance_m: Optional[float] = None,
    ) -> None:
        self.target = (float(target[0]), float(target[1]))
        self.dist_tolerance_m = (
            float(dist_tolerance_m) if dist_tolerance_m is not None else self.cfg.dist_tolerance_m
        )
        self.state = 'center'

    @property
    def is_done(self) -> bool:
        return self.state == 'done'

    def _compute_angular(self, err_rad: float) -> float:
        vel = self.cfg.kp_angular * err_rad
        return max(-self.cfg.angular_max, min(self.cfg.angular_max, vel))

    def step(self, pose: Pose2D) -> VelocityCommand:
        if self.target is None or self.state == 'done':
            return VelocityCommand(0.0, 0.0)

        dist = distance_2d((pose.x, pose.y), self.target)
        if dist <= self.dist_tolerance_m:
            self.state = 'done'
            return VelocityCommand(0.0, 0.0)

        err = bearing_to_target(pose, self.target)
        tol_ang = math.radians(self.cfg.angular_tolerance_deg)
        realign_ang = math.radians(self.cfg.realign_angle_deg)

        if self.state == 'center':
            if abs(err) <= tol_ang:
                self.state = 'goto'
            else:
                return VelocityCommand(linear_x=0.0, angular_z=self._compute_angular(err))

        if self.state == 'goto':
            if abs(err) > realign_ang:
                self.state = 'center'
                return VelocityCommand(linear_x=0.0, angular_z=self._compute_angular(err))
            raw_lin = self.cfg.kp_linear * dist
            lin = max(self.cfg.vel_min, min(self.cfg.vel_max, raw_lin))
            return VelocityCommand(linear_x=lin, angular_z=self._compute_angular(err))

        return VelocityCommand(0.0, 0.0)


@dataclass
class PathFollowerController:
    """Executa uma sequência de waypoints usando GoToController com detecção de travamento."""

    cfg: GoToConfig
    stuck_window_s: float = 6.0
    stuck_min_progress_m: float = 0.08
    waypoints: List[Tuple[float, float]] = field(default_factory=list)
    index: int = 0
    _goto: GoToController = field(init=False)
    _progress_ref_xy: Optional[Tuple[float, float]] = None
    _progress_ref_t: Optional[float] = None
    stuck: bool = False

    def __post_init__(self) -> None:
        self._goto = GoToController(self.cfg)

    def set_path(self, waypoints: List[Tuple[float, float]], now_s: float) -> None:
        self.waypoints = list(waypoints)
        self.index = 0
        self.stuck = False
        self._progress_ref_xy = None
        self._progress_ref_t = now_s
        if self.waypoints:
            self._activate_current_waypoint()
        else:
            self._goto.state = 'done'

    def _activate_current_waypoint(self) -> None:
        is_last = self.index == len(self.waypoints) - 1
        tol = self.cfg.dist_tolerance_m if is_last else self.cfg.waypoint_tolerance_m
        self._goto.set_target(self.waypoints[self.index], dist_tolerance_m=tol)

    @property
    def is_done(self) -> bool:
        return not self.waypoints or self.index >= len(self.waypoints)

    def step(self, pose: Pose2D, now_s: float) -> VelocityCommand:
        if self.is_done:
            return VelocityCommand(0.0, 0.0)

        # Monitor de progresso para detectar travamento contra quina/parede
        if self._progress_ref_xy is None or self._progress_ref_t is None:
            self._progress_ref_xy = (pose.x, pose.y)
            self._progress_ref_t = now_s
        elif distance_2d((pose.x, pose.y), self._progress_ref_xy) >= self.stuck_min_progress_m:
            self._progress_ref_xy = (pose.x, pose.y)
            self._progress_ref_t = now_s
        elif (now_s - self._progress_ref_t) >= self.stuck_window_s:
            self.stuck = True
            return VelocityCommand(0.0, 0.0)

        cmd = self._goto.step(pose)
        if self._goto.is_done:
            self.index += 1
            if self.index < len(self.waypoints):
                self._activate_current_waypoint()
                cmd = self._goto.step(pose)
            else:
                cmd = VelocityCommand(0.0, 0.0)
        return cmd


@dataclass
class CollectStepResult:
    cmd: VelocityCommand
    gripper_actions: List[str]
    state: str
    done: bool
    lost_permanently: bool = False


class CreeperCollectController:
    """Coleta de creeper respeitando exatamente a sequência e parâmetros da APS 7."""

    def __init__(self, cfg: CreeperCollectConfig) -> None:
        self.cfg = cfg
        self.reset()

    def reset(self) -> None:
        self.state = 'centralizar'
        self.locked_id: Optional[int] = None
        self.locked_color: Optional[str] = None
        self.final_start_odom: Optional[Tuple[float, float]] = None
        self.last_seen_s: Optional[float] = None
        self.last_err_sign: float = 1.0

    def step(
        self,
        target: Optional[CreeperMatch],
        image_width: int,
        pose_odom: Optional[Pose2D],
        laser: Optional[LaserSectors],
        now_s: float,
    ) -> CollectStepResult:
        if self.state == 'done':
            return CollectStepResult(VelocityCommand(0.0, 0.0), [], self.state, done=True)

        if self.state == 'preparar':
            # Sequência APS 7: para, abaixa e abre a garra antes da aproximação
            self.state = 'aproximar'
            self.last_seen_s = now_s
            return CollectStepResult(
                VelocityCommand(0.0, 0.0),
                ['baixo', 'abrir'],
                'preparar',
                done=False,
            )

        if self.state == 'aproximacao_final':
            if pose_odom is None or self.final_start_odom is None:
                return CollectStepResult(VelocityCommand(0.0, 0.0), [], self.state, done=False)
            traveled = distance_2d((pose_odom.x, pose_odom.y), self.final_start_odom)
            if traveled >= self.cfg.final_advance_m:
                self.state = 'capturar'
                return CollectStepResult(VelocityCommand(0.0, 0.0), [], self.state, done=False)
            if laser is not None and laser.front <= self.cfg.laser_min_front_m and traveled >= 0.16:
                # Encostou/chegou muito perto com segurança
                self.state = 'capturar'
                return CollectStepResult(VelocityCommand(0.0, 0.0), [], self.state, done=False)
            return CollectStepResult(
                VelocityCommand(linear_x=self.cfg.final_advance_vel, angular_z=0.0),
                [],
                self.state,
                done=False,
            )

        if self.state == 'capturar':
            self.state = 'levantar'
            return CollectStepResult(
                VelocityCommand(0.0, 0.0),
                ['fechar'],
                'capturar',
                done=False,
            )

        if self.state == 'levantar':
            self.state = 'done'
            return CollectStepResult(
                VelocityCommand(0.0, 0.0),
                ['cima'],
                'levantar',
                done=True,
            )

        # Estados visuais: centralizar e aproximar
        if target is None or image_width <= 0:
            if self.last_seen_s is None:
                self.last_seen_s = now_s
            if (now_s - self.last_seen_s) >= self.cfg.lost_target_timeout_s:
                return CollectStepResult(
                    VelocityCommand(0.0, 0.0), [], self.state, done=False, lost_permanently=True
                )
            # Pequeno giro suave na direção onde o creeper foi visto por último
            return CollectStepResult(
                VelocityCommand(0.0, self.last_err_sign * self.cfg.search_angular_vel),
                [],
                self.state,
                done=False,
            )

        self.last_seen_s = now_s
        if self.locked_id is None:
            self.locked_id = target.tag_id
            self.locked_color = target.color

        half_w = image_width / 2.0
        err = (half_w - target.cx) / half_w
        if abs(err) > 0.01:
            self.last_err_sign = 1.0 if err >= 0.0 else -1.0

        ang = max(
            -self.cfg.angular_max,
            min(self.cfg.angular_max, self.cfg.kp_angular * err),
        )

        if abs(err) <= self.cfg.center_error_tol:
            if self.state == 'centralizar':
                self.state = 'preparar'
                return CollectStepResult(VelocityCommand(0.0, 0.0), [], self.state, done=False)

            if target.distance <= self.cfg.final_trigger_dist_m:
                if pose_odom is None:
                    return CollectStepResult(VelocityCommand(0.0, 0.0), [], self.state, done=False)
                self.final_start_odom = (pose_odom.x, pose_odom.y)
                self.state = 'aproximacao_final'
                return CollectStepResult(VelocityCommand(0.0, 0.0), [], self.state, done=False)

            return CollectStepResult(
                VelocityCommand(linear_x=self.cfg.approach_vel, angular_z=ang),
                [],
                self.state,
                done=False,
            )

        return CollectStepResult(
            VelocityCommand(linear_x=0.0, angular_z=ang),
            [],
            self.state,
            done=False,
        )
