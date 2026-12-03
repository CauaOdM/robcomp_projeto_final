import math

import rclpy
from geometry_msgs.msg import Point, Twist
from rclpy.node import Node

from robcomp_util.odom import Odom


class GoTo(Node, Odom):
    def __init__(self):
        Node.__init__(self, 'goto_node')

        self.odom_recebida = False
        Odom.__init__(self)

        self.destino = Point()
        self.twist = Twist()

        self.kp_linear = 0.5
        self.kp_angular = 1.5

        self.vel_max = 0.10
        self.angular_max = 0.40

        self.tolerancia_distancia = 0.05
        self.tolerancia_angular = math.radians(5)
        self.limite_realinhamento = math.radians(20)

        self.robot_state = 'done'

        self.state_machine = {
            'center': self.center,
            'goto': self.goto,
            'stop': self.stop,
            'done': self.done,
        }

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self.timer = self.create_timer(0.05, self.control)
        self.timer.cancel()

    def odom_callback(self, msg):
        Odom.odom_callback(self, msg)
        self.odom_recebida = True

    def reset(self, point):
        self.destino = point
        self.twist = Twist()
        self.cmd_vel_pub.publish(self.twist)
        self.robot_state = 'center'
        self.timer.reset()

    def get_distance(self):
        dx = self.destino.x - self.x
        dy = self.destino.y - self.y

        return math.hypot(dx, dy)

    def get_angular_error(self):
        dx = self.destino.x - self.x
        dy = self.destino.y - self.y

        angulo_destino = math.atan2(dy, dx)
        erro = angulo_destino - self.yaw

        return math.atan2(math.sin(erro), math.cos(erro))

    def calcular_angular(self, erro):
        velocidade = self.kp_angular * erro

        return max(
            -self.angular_max,
            min(self.angular_max, velocidade)
        )

    def center(self):
        self.twist.linear.x = 0.0

        if self.get_distance() <= self.tolerancia_distancia:
            self.robot_state = 'stop'
            return

        erro = self.get_angular_error()

        if abs(erro) <= self.tolerancia_angular:
            self.robot_state = 'goto'
        else:
            self.twist.angular.z = self.calcular_angular(erro)

    def goto(self):
        distancia = self.get_distance()
        erro = self.get_angular_error()

        if distancia <= self.tolerancia_distancia:
            self.robot_state = 'stop'
            return

        if abs(erro) > self.limite_realinhamento:
            self.robot_state = 'center'
            return

        self.twist.linear.x = min(
            self.kp_linear * distancia,
            self.vel_max
        )

        self.twist.angular.z = self.calcular_angular(erro)

    def stop(self):
        self.twist = Twist()
        self.cmd_vel_pub.publish(self.twist)
        self.timer.cancel()
        self.robot_state = 'done'

    def done(self):
        self.twist = Twist()

    def control(self):
        self.twist = Twist()

        if self.odom_recebida:
            self.state_machine[self.robot_state]()

        self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    rclpy.init(args=args)
    node = GoTo()

    rclpy.spin_once(node)

    destino = Point(x=1.0, y=0.0)
    node.reset(destino)

    while node.robot_state != 'done':
        rclpy.spin_once(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()