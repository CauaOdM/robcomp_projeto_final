"""Aproximacao visual e coleta do creeper, com um unico dono de cmd_vel por vez."""

import math
import os

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from robcomp_interfaces.msg import TaginfoArray
from robcomp_util.garra import Garra
from robcomp_util.odom import Odom
from sensor_msgs.msg import CompressedImage, LaserScan

from projeto_final.geometry import normalize_angle


class PegaCreeper(Node, Garra, Odom):
    def __init__(self):
        Node.__init__(self, 'pega_creeper_node')
        Garra.__init__(self)
        Odom.__init__(self)
        self.declare_parameter('id_tag', -1)
        self.declare_parameter('mostrar_imagem', False)
        self.declare_parameter('idade_max_sensor_s', 1.0)
        self.declare_parameter('tempo_limite_coleta_s', 90.0)
        self.declare_parameter('tempo_aproximacao_final_s', 0.5)
        self.declare_parameter('distancia_captura_cm', 27.0)
        self.declare_parameter('tempo_limite_garra_s', 10.0)
        self.declare_parameter('distancia_minima_laser_cm', 12.0)
        self.bridge = CvBridge()
        self.timer = None
        self.twist = Twist()
        self.robot_state = 'done'
        self.succeeded = False
        self.state_machine = {
            'centralizar': self.centralizar, 'aproximar': self.aproximar,
            'pegar': self.pegar, 'devolver': self.devolver,
            'voltar': self.voltar, 'stop': self.stop, 'done': self.done,
        }
        # Valores da calibracao original: H em cm e f em pixels.
        self.H = 9.5
        self.f = 1412.3364253698408
        self.kp = -0.2
        self.goal_yaw = math.pi
        self.tags = []
        self.selected_id = None
        self.cX = self.w = self.erro = self.D = None
        self.front_cm = None
        self.ultima_tag_ns = self.ultima_imagem_ns = self.ultimo_laser_ns = None
        self.ultima_deteccao_perto_ns = None
        self.inicio_ns = self.inicio_final_ns = None
        self.ultima_aprox = False
        self.baixo = self.abrir = self.fechou = self.cima = False
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.image_sub = self.create_subscription(
            CompressedImage, '/camera/image_raw/compressed', self.image_callback, sensor_qos)
        self.tag_sub = self.create_subscription(
            TaginfoArray, '/tag_list', self.tag_callback, sensor_qos)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, sensor_qos)

    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def recente(self, stamp_ns, max_s=None):
        if stamp_ns is None:
            return False
        if max_s is None:
            max_s = self.get_parameter('idade_max_sensor_s').value
        return (self.now_ns() - stamp_ns) / 1e9 <= max_s

    def tag_callback(self, msg):
        self.tags = list(msg.tags)
        self.ultima_tag_ns = self.now_ns()

    def scan_callback(self, msg):
        # O Laser original usa os cinco raios de cada lado da frente.
        ranges = list(msg.ranges)
        front = ranges[-5:] + ranges[:5]
        valid = [r for r in front if math.isfinite(r) and r > 0]
        self.front_cm = 100 * min(valid) if valid else None
        self.ultimo_laser_ns = self.now_ns()

    def reset(self):
        self.twist = Twist()
        self.cmd_vel_pub.publish(self.twist)
        self.robot_state = 'centralizar'
        self.succeeded = False
        self.baixo = self.abrir = self.fechou = self.cima = False
        self.ultima_aprox = False
        self.selected_id = None
        self.cX = self.w = self.erro = self.D = None
        self.ultima_deteccao_perto_ns = None
        self.inicio_ns = self.now_ns()
        self.inicio_final_ns = None
        if self.timer is None:
            self.timer = self.create_timer(0.25, self.control)

    def encontra_segmento_vermelho(self, img, center):
        """Mantem a calibracao visual original; retorna None se nao houver corpo."""
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (161, 120, 120), (180, 255, 255))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contornos, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_NONE)
        if not contornos:
            return None
        m = cv2.moments(max(contornos, key=cv2.contourArea))
        if m['m00'] == 0:
            return None
        return math.hypot(center[0] - m['m10'] / m['m00'],
                          center[1] - m['m01'] / m['m00'])

    def calcula_h(self, img, center):
        return self.encontra_segmento_vermelho(img, center)

    def calcula_D(self, h):
        return self.f * self.H / h if h and h > 0 else None

    def encontra_foco(self, img, H, D, center):
        h = self.calcula_h(img, center)
        return D * h / H if h is not None and H else None

    def tag_alvo(self):
        if not self.recente(self.ultima_tag_ns):
            return None
        configured = self.get_parameter('id_tag').value
        if self.selected_id is None and configured >= 0:
            self.selected_id = configured
        if self.selected_id is None:
            candidates = [tag for tag in self.tags if 0 <= tag.id < 100]
            if candidates:
                center = self.w if self.w is not None else 0
                self.selected_id = min(candidates,
                                       key=lambda tag: abs(tag.center.x - center)).id
        return next((tag for tag in self.tags if tag.id == self.selected_id), None)

    def image_callback(self, msg):
        img = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')
        self.ultima_imagem_ns = self.now_ns()
        self.w = img.shape[1] // 2
        tag = self.tag_alvo()
        self.erro = None
        self.D = None
        if tag is not None and self.w:
            self.cX = tag.center.x
            self.erro = (self.cX - self.w) / self.w
            h = self.calcula_h(img, (tag.center.x, tag.center.y))
            self.D = self.calcula_D(h)
            if self.D is None and math.isfinite(tag.distance) and tag.distance > 0:
                self.D = 100 * tag.distance
            if self.D is not None and self.D < 60:
                self.ultima_deteccao_perto_ns = self.now_ns()
        # Perto do objeto a tag pode sair da imagem: laser fresco permite terminar.
        perto = self.recente(self.ultima_deteccao_perto_ns, 3.0)
        if perto and self.recente(self.ultimo_laser_ns) and self.front_cm is not None:
            self.D = self.front_cm if self.D is None else min(self.D, self.front_cm)
        if self.get_parameter('mostrar_imagem').value and (os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY')):
            cv2.imshow('PegaCreeper', img)
            cv2.waitKey(1)

    def centralizar(self):
        self.twist = Twist()
        if self.erro is None:
            return
        self.twist.angular.z = max(-0.5, min(self.kp * self.erro, 0.5))
        if abs(self.erro) < 0.05:
            self.robot_state = 'aproximar'

    def aproximar(self):
        self.twist = Twist()
        if self.ultima_aprox:
            if (self.now_ns() - self.inicio_final_ns) / 1e9 >= self.get_parameter('tempo_aproximacao_final_s').value:
                self.robot_state = 'pegar'
            else:
                self.twist.linear.x = 0.1
            return
        if self.D is not None and self.D <= self.get_parameter('distancia_captura_cm').value:
            self.robot_state = 'pegar'
        elif self.erro is None or abs(self.erro) > 0.05:
            self.robot_state = 'centralizar'
        else:
            self.twist.linear.x = 0.1

    def pegar(self):
        self.twist = Twist()
        self.cmd_vel_pub.publish(self.twist)  # Garra bloqueia 2 s; base deve estar parada.
        if not self.baixo:
            self.controla_garra('baixo')
            self.baixo = True
        elif not self.abrir:
            self.controla_garra('abrir')
            self.abrir = True
            self.ultima_aprox = True
            self.inicio_final_ns = self.now_ns()
            self.robot_state = 'aproximar'
        elif not self.fechou:
            self.controla_garra('fechar')
            self.fechou = True
        elif not self.cima:
            self.controla_garra('cima')
            self.cima = True
            self.succeeded = True
            self.robot_state = 'stop'

    def devolver(self):
        self.twist = Twist()
        self.cmd_vel_pub.publish(self.twist)
        if not self.baixo:
            self.controla_garra('baixo')
            self.baixo = True
        elif not self.abrir:
            self.controla_garra('abrir')
            self.abrir = True
            self.inicio_final_ns = self.now_ns()
            self.robot_state = 'voltar'

    def voltar(self):
        self.twist = Twist()
        if not hasattr(self, 'yaw'):
            return
        erro = normalize_angle(self.goal_yaw - self.yaw)
        if abs(erro) >= math.radians(2):
            self.twist.angular.z = 0.5 if erro > 0 else -0.5
        elif (self.now_ns() - self.inicio_final_ns) / 1e9 < 3:
            self.twist.linear.x = 0.1
        else:
            self.robot_state = 'stop'

    def ajuste_angulo(self, angulo):
        return normalize_angle(angulo)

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
        if self.inicio_ns is not None and (self.now_ns() - self.inicio_ns) / 1e9 > self.get_parameter('tempo_limite_coleta_s').value:
            self.get_logger().error('Tempo limite da coleta excedido')
            self.stop()
            return
        if self.robot_state in ('centralizar', 'aproximar'):
            if (self.ombro_pub.get_subscription_count() == 0 or
                    self.garra_pub.get_subscription_count() == 0):
                self.cmd_vel_pub.publish(Twist())
                if (self.now_ns() - self.inicio_ns) / 1e9 > self.get_parameter('tempo_limite_garra_s').value:
                    self.get_logger().error('Controladores da garra nao encontrados')
                    self.stop()
                return
            if not self.recente(self.ultima_imagem_ns) or not self.recente(self.ultimo_laser_ns):
                self.cmd_vel_pub.publish(Twist())
                return
            if (self.front_cm is not None and
                    self.front_cm < self.get_parameter('distancia_minima_laser_cm').value):
                self.cmd_vel_pub.publish(Twist())
                return
        self.state_machine[self.robot_state]()
        self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    rclpy.init(args=args)
    node = PegaCreeper()
    try:
        node.reset()
        while rclpy.ok() and node.robot_state != 'done':
            rclpy.spin_once(node)
    except KeyboardInterrupt:
        node.stop()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
