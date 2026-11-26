"""Controle proporcional ate um ponto no frame map; nao planeja em torno de paredes."""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Point, PoseWithCovarianceStamped

from projeto_final.geometry import normalize_angle, yaw_from_quaternion


class GoTo(Node):
    def __init__(self, topico_pose='/map_pose'):
        super().__init__('goto_node')
        self.declare_parameter('idade_max_pose_s', 1.0)
        self.declare_parameter('tempo_limite_goal_s', 120.0)
        self.timer = None
        self.twist = Twist()
        self.x = self.y = self.yaw = None
        self.pose_recebida_ns = None
        self.robot_state = 'done'
        self.succeeded = False
        self.inicio_ns = None
        self.state_machine = {
            'center': self.center, 'goto': self.goto,
            'stop': self.stop, 'done': self.done,
        }
        self.destino = None
        self.erro = self.distancia = None
        self.kp_angular = 0.4
        self.kp_linear = 1.0
        self.max_linear = 0.2
        self.max_angular = 0.5
        self.tol_dist = 0.08
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped, topico_pose, self.amcl_callback, 10)

    def amcl_callback(self, msg):
        if msg.header.frame_id.lstrip('/') != 'map':
            return
        self.x, self.y = msg.pose.pose.position.x, msg.pose.pose.position.y
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.pose_recebida_ns = self.get_clock().now().nanoseconds

    def pose_atual(self):
        return (self.pose_recebida_ns is not None and
                (self.get_clock().now().nanoseconds - self.pose_recebida_ns) / 1e9
                <= self.get_parameter('idade_max_pose_s').value)

    def reset(self, point: Point):
        self.destino = (point.x, point.y)
        self.twist = Twist()
        self.robot_state = 'center'
        self.succeeded = False
        self.inicio_ns = self.get_clock().now().nanoseconds
        if self.timer is None:
            self.timer = self.create_timer(0.25, self.control)

    def center(self):
        if not self.pose_atual():
            self.twist = Twist()
            return
        x, y = self.destino
        self.erro = self.get_angular_error(x, y)
        self.distancia = self.calcula_distancia(x, y)
        if self.distancia <= self.tol_dist:
            self.succeeded = True
            self.robot_state = 'stop'
            self.twist = Twist()
            return
        self.twist = Twist()
        self.twist.angular.z = max(-self.max_angular,
                                   min(self.kp_angular * self.erro, self.max_angular))
        if abs(self.erro) < 0.1:
            self.robot_state = 'goto'

    def goto(self):
        if not self.pose_atual():
            self.twist = Twist()
            return
        x, y = self.destino
        self.erro = self.get_angular_error(x, y)
        self.distancia = self.calcula_distancia(x, y)
        if self.distancia <= self.tol_dist:
            self.succeeded = True
            self.robot_state = 'stop'
            self.twist = Twist()
            return
        if abs(self.erro) > math.pi / 2:
            self.robot_state = 'center'
            self.twist = Twist()
            return
        self.twist.linear.x = min(self.kp_linear * self.distancia, self.max_linear)
        self.twist.angular.z = max(-self.max_angular,
                                   min(self.kp_angular * self.erro, self.max_angular))

    def get_angular_error(self, x_destino, y_destino):
        return normalize_angle(math.atan2(y_destino - self.y,
                                          x_destino - self.x) - self.yaw)

    def ajuste_angulo(self, angulo):
        return normalize_angle(angulo)

    def calcula_distancia(self, x_destino, y_destino):
        return math.hypot(self.x - x_destino, self.y - y_destino)

    def stop(self):
        self.twist = Twist()
        self.cmd_vel_pub.publish(self.twist)
        if self.timer is not None:
            self.timer.cancel()
            self.timer = None
        self.robot_state = 'done'

    def done(self):
        self.twist = Twist()

    def control(self):
        if (self.inicio_ns is not None and
                (self.get_clock().now().nanoseconds - self.inicio_ns) / 1e9 >
                self.get_parameter('tempo_limite_goal_s').value):
            self.get_logger().error('Tempo limite do GoTo excedido')
            self.stop()
            return
        self.state_machine[self.robot_state]()
        self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    rclpy.init(args=args)
    node = GoTo()
    try:
        point = Point(x=1.0, y=1.0)
        node.reset(point)
        while rclpy.ok() and node.robot_state != 'done':
            rclpy.spin_once(node)
    except KeyboardInterrupt:
        node.stop()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
