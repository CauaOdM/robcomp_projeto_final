import math

from geometry_msgs.msg import Point, PoseWithCovarianceStamped, Twist
import numpy as np
import rclpy
from rclpy.node import Node
from robcomp_util.odom import euler_from_quaternion


class AcaoGoTo(Node):
    def __init__(self, topico_pose='/map_pose'):
        super().__init__('acao_goto_node')
        self.timer = None
        self.twist = Twist()

        self.x = None
        self.y = None
        self.yaw = None

        self.destino = None
        self.erro = None
        self.distancia = None
        self.kp_angular = 0.4
        self.kp_linear = 1.0
        self.max_linear = 0.2
        self.max_angular = 0.5
        self.tol_dist = 0.08

        self.robot_state = 'done'
        self.state_machine = {
            'center': self.center,
            'goto': self.goto,
            'stop': self.stop,
            'done': self.done,
        }

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, topico_pose, self.pose_callback, 10
        )

    def pose_callback(self, msg: PoseWithCovarianceStamped):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        _, _, self.yaw = euler_from_quaternion(msg.pose.pose.orientation)

    def reset(self, point: Point):
        self.twist = Twist()
        self.destino = (point.x, point.y)
        self.robot_state = 'center'
        if self.timer is None:
            self.timer = self.create_timer(0.1, self.control)

    def get_angular_error(self, x_destino, y_destino):
        angulo = math.atan2(y_destino - self.y, x_destino - self.x)
        diff = angulo - self.yaw
        return float(np.arctan2(np.sin(diff), np.cos(diff)))

    def center(self):
        if self.x is None or self.yaw is None:
            self.twist = Twist()
            return

        x_destino, y_destino = self.destino
        self.erro = self.get_angular_error(x_destino, y_destino)
        self.distancia = math.hypot(self.x - x_destino, self.y - y_destino)
        self.twist = Twist()
        self.twist.angular.z = float(
            np.clip(self.kp_angular * self.erro, -self.max_angular, self.max_angular)
        )

        if abs(self.erro) < 0.1:
            self.robot_state = 'goto'

    def goto(self):
        if self.x is None or self.yaw is None:
            self.twist = Twist()
            return

        x_destino, y_destino = self.destino
        self.erro = self.get_angular_error(x_destino, y_destino)
        self.distancia = math.hypot(self.x - x_destino, self.y - y_destino)

        if self.distancia <= self.tol_dist:
            self.twist = Twist()
            self.robot_state = 'stop'
            return

        if abs(self.erro) > math.pi / 2:
            self.twist = Twist()
            self.robot_state = 'center'
            return

        self.twist.linear.x = min(self.kp_linear * self.distancia, self.max_linear)
        self.twist.angular.z = float(
            np.clip(self.kp_angular * self.erro, -self.max_angular, self.max_angular)
        )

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
        self.state_machine[self.robot_state]()
        self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    rclpy.init(args=args)
    node = AcaoGoTo()
    rclpy.spin_once(node)
    node.reset(Point(x=1.0, y=0.0))

    while node.robot_state != 'done':
        rclpy.spin_once(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
