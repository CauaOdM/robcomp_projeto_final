"""Nó ROS 2 principal que executa qualquer uma das 9 missões (simulado ou real)."""

from __future__ import annotations

import json
from pathlib import Path
import time
from typing import List, Optional

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CompressedImage, LaserScan

from robcomp_interfaces.msg import TaginfoArray

from projeto_final.core.config import ProjectConfig, load_project_config
from projeto_final.core.costmap import OccupancyCostmap
from projeto_final.core.laser import LaserSectors, extract_laser_sectors
from projeto_final.core.mission_sm import MissionStateMachine, SensorSnapshot, VALID_MISSIONS
from projeto_final.core.vision import (
    CreeperBlob,
    LineDetection,
    TagObservation,
    associate_tags_and_creepers,
    detect_yellow_line_bgr,
    segment_creepers_bgr,
)
from projeto_final.ros.gripper import SafeGripper
from projeto_final.ros.pose_provider import PoseProvider


class MissionNode(Node):
    """Nó coordenador único com publisher exclusivo de /cmd_vel."""

    def __init__(self, default_mission: str = 'm1') -> None:
        super().__init__('projeto_final_mission_node')

        self.declare_parameter('mission', default_mission)
        self.declare_parameter('robot_mode', 'sim')
        self.declare_parameter('config_dir', '')
        self.declare_parameter('known_maze_path', '')
        self.declare_parameter('camera_topic', '')
        self.declare_parameter('entry_tag_id', -1)
        self.declare_parameter('exit_tag_id', -1)
        self.declare_parameter('home_tag_id', -1)
        self.declare_parameter('entry_trigger_dist_m', -1.0)
        self.declare_parameter('target_tag_id', -1)
        self.declare_parameter('target_creeper_id', -1)
        self.declare_parameter('target_creeper_color', '')
        self.declare_parameter('debug_view', True)
        self.declare_parameter('report_path', '')

        mission = str(self.get_parameter('mission').value)
        robot_mode = str(self.get_parameter('robot_mode').value)
        config_dir_str = str(self.get_parameter('config_dir').value)
        known_maze_str = str(self.get_parameter('known_maze_path').value)

        self.cfg: ProjectConfig = load_project_config(
            robot_mode=robot_mode,
            config_dir=Path(config_dir_str) if config_dir_str else None,
            known_maze_path=Path(known_maze_str) if known_maze_str else None,
        )

        # Overrides opcionais via parâmetros ROS 2
        camera_override = str(self.get_parameter('camera_topic').value)
        if camera_override:
            self.cfg.topics.camera_compressed = camera_override

        entry_override = int(self.get_parameter('entry_tag_id').value)
        if entry_override >= 0:
            self.cfg.tags.entry_tag_id = entry_override

        exit_override = int(self.get_parameter('exit_tag_id').value)
        if exit_override >= 0:
            self.cfg.tags.exit_tag_id = exit_override

        home_override = int(self.get_parameter('home_tag_id').value)
        if home_override >= 0:
            self.cfg.tags.home_tag_id = home_override

        entry_dist_override = float(self.get_parameter('entry_trigger_dist_m').value)
        if entry_dist_override > 0.0:
            self.cfg.tags.entry_trigger_dist_m = entry_dist_override

        target_tag_override = int(self.get_parameter('target_tag_id').value)
        if target_tag_override >= 0:
            self.cfg.tags.target_tag_id = target_tag_override

        target_creeper_id_override = int(self.get_parameter('target_creeper_id').value)
        if target_creeper_id_override >= 0:
            self.cfg.tags.target_creeper_id = target_creeper_id_override

        target_creeper_color_override = str(self.get_parameter('target_creeper_color').value)
        if target_creeper_color_override:
            self.cfg.tags.target_creeper_color = target_creeper_color_override

        report_override = str(self.get_parameter('report_path').value)
        if report_override:
            self.cfg.report_output_path = report_override

        self.debug_view = bool(self.get_parameter('debug_view').value)
        self.sm = MissionStateMachine(mission=mission, cfg=self.cfg)
        self.bridge = CvBridge()

        # Estado mais recente dos sensores
        self._line = LineDetection(found=False)
        self._creepers: List[CreeperBlob] = []
        self._tags: List[TagObservation] = []
        self._tags_time_s: Optional[float] = None
        self._image_time_s: Optional[float] = None
        self._image_width: int = 640
        self._laser: Optional[LaserSectors] = None
        self._costmap: Optional[OccupancyCostmap] = None
        self._last_logged_state: Optional[str] = None
        self._report_saved: bool = False

        # Publisher único de velocidade e garra segura
        self.cmd_vel_pub = self.create_publisher(Twist, self.cfg.topics.cmd_vel, 10)
        self.gripper = SafeGripper(
            node=self,
            topics=self.cfg.topics,
            cfg=self.cfg.gripper,
            stop_robot_cb=self.stop_robot,
        )
        self.pose_provider = PoseProvider(self, self.cfg)

        # Subscribers com QoS validado nas APS
        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        scan_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.image_sub = self.create_subscription(
            CompressedImage,
            self.cfg.topics.camera_compressed,
            self._image_callback,
            sensor_qos,
        )
        self.tag_sub = self.create_subscription(
            TaginfoArray,
            self.cfg.topics.tag_list,
            self._tag_callback,
            sensor_qos,
        )
        self.scan_sub = self.create_subscription(
            LaserScan,
            self.cfg.topics.scan,
            self._scan_callback,
            scan_qos,
        )
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            self.cfg.topics.map,
            self._map_callback,
            map_qos,
        )

        self.control_timer = self.create_timer(self.cfg.control_dt_s, self._control_loop)

        self.get_logger().info(
            f'MissionNode iniciado | missão={mission} | perfil={robot_mode} | '
            f'câmera={self.cfg.topics.camera_compressed} | '
            f'tag_entrada={self.cfg.tags.entry_tag_id} | tag_saida={self.cfg.tags.exit_tag_id} | '
            f'tag_entrega={self.cfg.tags.home_tag_id}'
        )

    def stop_robot(self) -> None:
        self.cmd_vel_pub.publish(Twist())

    def _current_tags(self) -> List[TagObservation]:
        if self._tags_time_s is None:
            return []
        if (time.monotonic() - self._tags_time_s) > self.cfg.tags.timeout_s:
            return []
        return list(self._tags)

    def _tag_callback(self, msg: TaginfoArray) -> None:
        self._tags = [
            TagObservation(
                tag_id=int(t.id),
                cx=float(t.center.x),
                cy=float(t.center.y),
                distance=float(t.distance),
            )
            for t in msg.tags
        ]
        self._tags_time_s = time.monotonic()

    def _scan_callback(self, msg: LaserScan) -> None:
        lcfg = self.cfg.laser
        self._laser = extract_laser_sectors(
            ranges=msg.ranges,
            angle_min=float(msg.angle_min),
            angle_increment=float(msg.angle_increment),
            front_half_angle_deg=lcfg.front_half_angle_deg,
            side_half_angle_deg=lcfg.side_half_angle_deg,
            max_range_fallback_m=lcfg.max_range_fallback_m,
        )

    def _map_callback(self, msg: OccupancyGrid) -> None:
        w = int(msg.info.width)
        h = int(msg.info.height)
        if w <= 0 or h <= 0:
            return
        grid = np.asarray(msg.data, dtype=np.int16).reshape((h, w))
        ecfg = self.cfg.exploration
        self._costmap = OccupancyCostmap(
            raw_grid=grid,
            resolution=float(msg.info.resolution),
            origin_x=float(msg.info.origin.position.x),
            origin_y=float(msg.info.origin.position.y),
            occupied_threshold=ecfg.occupied_threshold,
            lethal_radius_m=ecfg.robot_radius_m + ecfg.safety_margin_m,
            soft_radius_m=ecfg.soft_inflation_m,
        )

    def _image_callback(self, msg: CompressedImage) -> None:
        bgr = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')
        if bgr is None or bgr.size == 0:
            return
        self._image_time_s = time.monotonic()
        self._image_width = int(bgr.shape[1])

        line_det, _, _ = detect_yellow_line_bgr(bgr, self.cfg.vision)
        self._line = line_det
        self._creepers = segment_creepers_bgr(bgr, self.cfg.vision)

        if self.debug_view:
            self._render_debug(bgr, line_det)

    def _render_debug(self, bgr: np.ndarray, line_det: LineDetection) -> None:
        vis = bgr.copy()
        h, w = vis.shape[:2]
        y_roi = int(h * self.cfg.vision.line_roi_y_start)
        cv2.line(vis, (0, y_roi), (w, y_roi), (255, 255, 0), 1)
        cv2.line(vis, (w // 2, y_roi), (w // 2, h), (255, 0, 0), 1)

        if line_det.found and line_det.cx is not None and line_det.cy is not None:
            cv2.circle(vis, (int(line_det.cx), int(y_roi + line_det.cy)), 6, (0, 255, 255), -1)

        tags = self._current_tags()
        for t in tags:
            color = (255, 0, 255)
            label = f'Tag {t.tag_id} ({t.distance:.2f}m)'
            if t.tag_id == self.cfg.tags.entry_tag_id:
                color = (0, 255, 0)
                label = f'ENTRADA {t.tag_id} ({t.distance:.2f}m)'
            elif t.tag_id == self.cfg.tags.exit_tag_id:
                color = (0, 165, 255)
                label = f'SAIDA {t.tag_id} ({t.distance:.2f}m)'
            elif t.tag_id == self.cfg.tags.home_tag_id:
                color = (255, 255, 0)
                label = f'ENTREGA {t.tag_id} ({t.distance:.2f}m)'
            cv2.circle(vis, (int(t.cx), int(t.cy)), 7, color, -1)
            cv2.putText(
                vis, label, (int(t.cx) + 8, int(t.cy)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2, cv2.LINE_AA,
            )

        matches = associate_tags_and_creepers(
            tags, self._creepers, self._image_width,
            self.cfg.vision.creeper_tag_max_dx_rel,
            (self.cfg.tags.entry_tag_id, self.cfg.tags.exit_tag_id, self.cfg.tags.home_tag_id),
        )
        for m in matches:
            cv2.line(
                vis, (int(m.tag_cx), int(m.tag_cy)), (int(m.cx), int(m.cy)), (0, 255, 255), 2
            )
            cv2.putText(
                vis, f'CREEPER {m.tag_id} ({m.color})', (int(m.cx), int(m.cy) - 8),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2, cv2.LINE_AA,
            )

        cv2.putText(
            vis,
            f'Missao: {self.sm.mission} | Estado: {self.sm.state}',
            (10, 26),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )
        cv2.imshow('projeto_final - Debug', vis)
        cv2.waitKey(1)

    def _save_report(self, report: dict) -> None:
        if self._report_saved:
            return
        try:
            out_path = Path(self.cfg.report_output_path)
            out_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding='utf-8')
            self.get_logger().info(f'Relatório salvo em: {out_path.resolve()}')
            self._report_saved = True
        except Exception as exc:
            self.get_logger().error(f'Falha ao salvar relatório: {exc}')

    def _control_loop(self) -> None:
        now_s = time.monotonic()
        image_fresh = (
            self._image_time_s is not None
            and (now_s - self._image_time_s) <= self.cfg.vision.image_timeout_s
        )
        odom_fresh = self.pose_provider.is_odom_fresh(self.cfg.odom_timeout_s)

        snap = SensorSnapshot(
            now_s=now_s,
            pose_map=self.pose_provider.get_map_pose(),
            pose_odom=self.pose_provider.get_odom_pose(),
            line=self._line,
            tags=self._current_tags(),
            creepers=list(self._creepers),
            laser=self._laser,
            costmap=self._costmap,
            image_width=self._image_width,
            image_fresh=image_fresh,
            odom_fresh=odom_fresh,
        )

        cmd = self.sm.step(snap)

        log_key = f'{cmd.state_name}|{cmd.status_message.split("(")[0].strip()}'
        if log_key != self._last_logged_state:
            self.get_logger().info(f'[{cmd.state_name}] {cmd.status_message}')
            self._last_logged_state = log_key

        if cmd.gripper_actions:
            self.stop_robot()
            self.gripper.execute_sequence(cmd.gripper_actions)

        twist = Twist()
        twist.linear.x = float(cmd.linear_x)
        twist.angular.z = float(cmd.angular_z)
        self.cmd_vel_pub.publish(twist)

        if cmd.finished:
            self.stop_robot()
            if cmd.apriltag_report is not None:
                self._save_report(cmd.apriltag_report)
                self.get_logger().info(
                    'Resumo final:\n' + json.dumps(cmd.apriltag_report, indent=2, ensure_ascii=False)
                )


def _run_mission(default_mission: str, args=None) -> None:
    if default_mission not in VALID_MISSIONS:
        raise ValueError(f'Missão desconhecida: {default_mission}')
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = MissionNode(default_mission=default_mission)
    try:
        while rclpy.ok() and not node.sm.finished:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        node.get_logger().info('Interrompido pelo usuário (Ctrl+C). Parando robô...')
    finally:
        node.stop_robot()
        if not node._report_saved:
            node._save_report(node.sm.build_report())
        node.destroy_node()
        if node.debug_view:
            cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None) -> None:
    _run_mission('m1', args=args)


def main_m1(args=None) -> None:
    _run_mission('m1', args=args)


def main_m2(args=None) -> None:
    _run_mission('m2', args=args)


def main_m3_ida(args=None) -> None:
    _run_mission('m3_ida', args=args)


def main_m3_volta(args=None) -> None:
    _run_mission('m3_volta', args=args)


def main_m4(args=None) -> None:
    _run_mission('m4', args=args)


def main_m5(args=None) -> None:
    _run_mission('m5', args=args)


def main_m6(args=None) -> None:
    _run_mission('m6', args=args)


def main_m7(args=None) -> None:
    _run_mission('m7', args=args)


def main_m8(args=None) -> None:
    _run_mission('m8', args=args)


def main_m9(args=None) -> None:
    _run_mission('m9', args=args)


if __name__ == '__main__':
    main()
