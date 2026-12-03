"""Ponte leve que publica o timestamp de /odom em /clock para sincronizar SLAM/Nav2 com robô real."""

from __future__ import annotations

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock


class RobotClockBridge(Node):
    """Espelha header.stamp de /odom em /clock quando o relógio do robô difere do PC."""

    def __init__(self) -> None:
        super().__init__('robot_clock_bridge')
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        odom_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self._odom_cb, odom_qos)
        self._logged = False

    def _odom_cb(self, msg: Odometry) -> None:
        clk = Clock()
        clk.clock = msg.header.stamp
        self.clock_pub.publish(clk)
        if not self._logged:
            self._logged = True
            self.get_logger().info(
                f'Publicando /clock a partir de /odom (sec={msg.header.stamp.sec}). '
                'Use use_sim_time:=true no Cartographer/Nav2 e na missão.'
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotClockBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
