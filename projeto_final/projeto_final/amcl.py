"""Ponte de pose map -> odom + odometria para controladores locais.

O nome do modulo preserva o comando antigo. Este no nao implementa AMCL:
no mapa conhecido, AMCL/Nav2 fornece map -> odom; no desconhecido, SLAM.
Publique apenas em /map_pose, nunca em /amcl_pose do Nav2.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import PoseWithCovarianceStamped

from projeto_final.geometry import compose_planar, yaw_from_quaternion


class AMCL(Node):
    def __init__(self):
        super().__init__('map_pose_bridge')
        self.declare_parameter('topico_saida', '/map_pose')
        self.declare_parameter('idade_max_tf_s', 2.0)
        self.transform = None
        self.transform_recebido_ns = None
        self.x = self.y = self.yaw = None
        self.pose_ready = False
        self.odom_subscription = self.create_subscription(
            Odometry, '/odom', self.odom_callback,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.tf_subscription = self.create_subscription(
            TFMessage, '/tf', self.tf_callback,
            QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT,
                       durability=DurabilityPolicy.VOLATILE))
        self.pose_publisher = self.create_publisher(
            PoseWithCovarianceStamped, self.get_parameter('topico_saida').value, 10)

    def tf_callback(self, msg):
        for transform in msg.transforms:
            if (transform.header.frame_id.lstrip('/') == 'map'
                    and transform.child_frame_id.lstrip('/') == 'odom'):
                t = transform.transform
                self.transform = (t.translation.x, t.translation.y,
                                  yaw_from_quaternion(t.rotation))
                self.transform_recebido_ns = self.get_clock().now().nanoseconds

    def odom_callback(self, msg):
        if self.transform is None:
            return
        age = (self.get_clock().now().nanoseconds - self.transform_recebido_ns) / 1e9
        if age > self.get_parameter('idade_max_tf_s').value:
            self.pose_ready = False
            return
        pose = msg.pose.pose
        self.x, self.y, self.yaw = compose_planar(
            *self.transform, pose.position.x, pose.position.y,
            yaw_from_quaternion(pose.orientation))
        result = PoseWithCovarianceStamped()
        result.header.stamp = msg.header.stamp
        result.header.frame_id = 'map'
        result.pose.pose.position.x = self.x
        result.pose.pose.position.y = self.y
        result.pose.pose.orientation.z = math.sin(self.yaw / 2)
        result.pose.pose.orientation.w = math.cos(self.yaw / 2)
        # A covariancia de odom nao inclui a incerteza de map -> odom.
        # Este topico serve ao controle local; nao deve ser usado como medida de AMCL.
        result.pose.covariance = list(msg.pose.covariance)
        self.pose_publisher.publish(result)
        self.pose_ready = True


def main(args=None):
    rclpy.init(args=args)
    node = AMCL()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
