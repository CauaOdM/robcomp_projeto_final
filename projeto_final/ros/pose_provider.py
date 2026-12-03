"""Provedor unificado de pose no frame 'map' (TF / AMCL / map_pose) e 'odom'."""

from __future__ import annotations

import time
from typing import Optional

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
import tf2_ros

from projeto_final.core.config import ProjectConfig
from projeto_final.core.geometry import Pose2D, compose_planar_tf, quaternion_to_yaw


class PoseProvider:
    """Fornece pose em `odom` e em `map` compatível com Nav2 AMCL e Cartographer SLAM."""

    def __init__(self, node: Node, cfg: ProjectConfig) -> None:
        self._node = node
        self._cfg = cfg

        self._odom_pose: Optional[Pose2D] = None
        self._odom_time_s: Optional[float] = None

        self._amcl_pose: Optional[Pose2D] = None
        self._amcl_time_s: Optional[float] = None

        self._map_pose_topic: Optional[Pose2D] = None
        self._map_pose_time_s: Optional[float] = None
        self._last_tf_warn_s: float = 0.0

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, node)

        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._odom_sub = node.create_subscription(
            Odometry,
            cfg.topics.odom,
            self._odom_callback,
            best_effort,
        )

        amcl_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._amcl_sub = node.create_subscription(
            PoseWithCovarianceStamped,
            cfg.topics.amcl_pose,
            self._amcl_callback,
            amcl_qos,
        )

        map_pose_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._map_pose_sub = node.create_subscription(
            PoseWithCovarianceStamped,
            cfg.topics.map_pose,
            self._map_pose_callback,
            map_pose_qos,
        )

    def _odom_callback(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._odom_pose = Pose2D(
            x=float(p.x),
            y=float(p.y),
            yaw=quaternion_to_yaw(q.x, q.y, q.z, q.w),
        )
        self._odom_time_s = time.monotonic()

    def _amcl_callback(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._amcl_pose = Pose2D(
            x=float(p.x),
            y=float(p.y),
            yaw=quaternion_to_yaw(q.x, q.y, q.z, q.w),
        )
        self._amcl_time_s = time.monotonic()

    def _map_pose_callback(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._map_pose_topic = Pose2D(
            x=float(p.x),
            y=float(p.y),
            yaw=quaternion_to_yaw(q.x, q.y, q.z, q.w),
        )
        self._map_pose_time_s = time.monotonic()

    def get_odom_pose(self) -> Optional[Pose2D]:
        return self._odom_pose

    def is_odom_fresh(self, timeout_s: float) -> bool:
        if self._odom_time_s is None:
            return False
        return (time.monotonic() - self._odom_time_s) <= timeout_s

    def get_map_pose(self) -> Optional[Pose2D]:
        """Prioriza TF (map -> base_link), fallback map->odom + /odom, /amcl_pose e /map_pose."""
        map_frame = self._cfg.frames.map_frame
        odom_frame = self._cfg.frames.odom_frame
        base_frame = self._cfg.frames.base_frame
        last_err: Optional[Exception] = None

        for candidate_base in (base_frame, 'base_footprint'):
            try:
                tf_msg = self._tf_buffer.lookup_transform(
                    map_frame,
                    candidate_base,
                    Time(),
                    timeout=Duration(seconds=0.02),
                )
                t = tf_msg.transform.translation
                q = tf_msg.transform.rotation
                return Pose2D(
                    x=float(t.x),
                    y=float(t.y),
                    yaw=quaternion_to_yaw(q.x, q.y, q.z, q.w),
                )
            except Exception as exc:
                last_err = exc
                continue

        # Fallback: compõe TF map -> odom com /odom (resolve dessincronia de relógio Pi <-> PC)
        if self._odom_pose is not None:
            try:
                tf_msg = self._tf_buffer.lookup_transform(
                    map_frame,
                    odom_frame,
                    Time(),
                    timeout=Duration(seconds=0.02),
                )
                t = tf_msg.transform.translation
                q = tf_msg.transform.rotation
                map_to_odom = Pose2D(
                    x=float(t.x),
                    y=float(t.y),
                    yaw=quaternion_to_yaw(q.x, q.y, q.z, q.w),
                )
                return compose_planar_tf(map_to_odom, self._odom_pose)
            except Exception as exc:
                last_err = exc

        if self._amcl_pose is not None:
            return self._amcl_pose
        if self._map_pose_topic is not None:
            return self._map_pose_topic

        now = time.monotonic()
        if last_err is not None and (now - self._last_tf_warn_s) >= 3.0:
            self._last_tf_warn_s = now
            self._node.get_logger().warning(f'[PoseProvider] Falha ao obter TF map: {last_err}')
        return None
