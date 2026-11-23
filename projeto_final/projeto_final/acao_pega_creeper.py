import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from robcomp_util.garra import Garra
from robcomp_util.laser import Laser
from robcomp_util.odom import Odom
from sensor_msgs.msg import CompressedImage


class AcaoPegaCreeper(Node, Garra, Laser, Odom):
    def __init__(self):
        Node.__init__(self, 'acao_pega_creeper_node')
        self.x = None
        self.y = None
        self.yaw = None
        self.front = []
        Garra.__init__(self)
        Laser.__init__(self)
        Odom.__init__(self)

        self.timer = None
        self.twist = Twist()
        self.bridge = CvBridge()
        self.kernel = np.ones((9, 9), np.uint8)

        self.alvo = None
        self.largura = 0
        self.x_ref = None
        self.y_ref = None

        self.robot_state = 'done'
        self.state_machine = {
            'centralizar': self.centralizar,
            'preparar': self.preparar,
            'aproximar': self.aproximar,
            'aproximacao_final': self.aproximacao_final,
            'capturar': self.capturar,
            'recuar': self.recuar,
            'stop': self.stop,
            'done': self.done,
        }

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.image_sub = self.create_subscription(
            CompressedImage,
            '/camera/image_raw/compressed',
            self.image_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

    def reset(self):
        self.twist = Twist()
        self.alvo = None
        self.x_ref = None
        self.y_ref = None
        self.robot_state = 'centralizar'
        if self.timer is None:
            self.timer = self.create_timer(0.1, self.control)

    def segmenta_creepers(self, imagem):
        hsv = cv2.cvtColor(imagem, cv2.COLOR_BGR2HSV)
        area_minima = 0.01 * imagem.shape[0] * imagem.shape[1]
        creepers = []

        faixas_cores = {
            'red': [
                ((0, 165, 120), (3, 255, 255)),
                ((162, 130, 100), (179, 255, 255)),
            ],
            'green': [((45, 45, 40), (92, 255, 255))],
            'blue': [((98, 60, 40), (122, 255, 255))],
        }

        for cor, faixas in faixas_cores.items():
            mascara = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for baixo, alto in faixas:
                mascara |= cv2.inRange(
                    hsv,
                    np.array(baixo, dtype=np.uint8),
                    np.array(alto, dtype=np.uint8),
                )

            mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, self.kernel)
            mascara = cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, self.kernel)
            contornos, _ = cv2.findContours(
                mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )

            for contorno in contornos:
                area = cv2.contourArea(contorno)
                if area < area_minima:
                    continue

                m = cv2.moments(contorno)
                if m['m00'] == 0:
                    continue
                centro = (int(m['m10'] / m['m00']), int(m['m01'] / m['m00']))
                creepers.append({'color': cor, 'center': centro, 'area': area})

        return creepers

    def image_callback(self, msg: CompressedImage):
        imagem = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')
        self.largura = imagem.shape[1]

        creepers = self.segmenta_creepers(imagem)
        self.alvo = max(creepers, key=lambda c: c['area']) if creepers else None

        if self.alvo is not None:
            cv2.circle(imagem, self.alvo['center'], 8, (0, 255, 255), -1)

        cv2.putText(
            imagem,
            f'Estado: {self.robot_state}',
            (10, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 255),
            2,
        )
        cv2.imshow('Pega Creeper', imagem)
        cv2.waitKey(1)

    def deslocar(self, distancia, velocidade, proximo_estado):
        if self.x is None or self.x_ref is None:
            self.twist = Twist()
            return

        percorrido = np.hypot(self.x - self.x_ref, self.y - self.y_ref)
        if percorrido >= distancia:
            self.twist = Twist()
            self.robot_state = proximo_estado
        else:
            self.twist = Twist()
            self.twist.linear.x = velocidade

    def centralizar(self):
        if self.alvo is None or self.largura == 0:
            self.twist = Twist()
            return

        centro = self.largura / 2
        erro = (centro - self.alvo['center'][0]) / centro
        self.twist = Twist()
        self.twist.angular.z = float(np.clip(0.4 * erro, -0.5, 0.5))

        if abs(erro) <= 0.05:
            self.twist = Twist()
            self.robot_state = 'preparar'

    def preparar(self):
        self.twist = Twist()
        self.cmd_vel_pub.publish(self.twist)
        self.controla_garra('baixo')
        self.controla_garra('abrir')
        self.robot_state = 'aproximar'

    def aproximar(self):
        if self.alvo is None or self.largura == 0:
            self.twist = Twist()
            return

        centro = self.largura / 2
        erro = (centro - self.alvo['center'][0]) / centro
        self.twist = Twist()
        self.twist.angular.z = float(np.clip(0.4 * erro, -0.5, 0.5))

        if abs(erro) <= 0.05:
            if self.front and min(self.front) <= 0.40:
                self.twist = Twist()
                self.x_ref = self.x
                self.y_ref = self.y
                self.robot_state = 'aproximacao_final'
                return
            self.twist.linear.x = 0.04

    def aproximacao_final(self):
        self.deslocar(0.28, 0.03, 'capturar')

    def capturar(self):
        self.twist = Twist()
        self.cmd_vel_pub.publish(self.twist)
        self.controla_garra('fechar')
        self.controla_garra('cima')
        self.x_ref = self.x
        self.y_ref = self.y
        self.robot_state = 'recuar'

    def recuar(self):
        self.deslocar(0.15, -0.04, 'stop')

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
    node = AcaoPegaCreeper()
    rclpy.spin_once(node)
    node.reset()

    while node.robot_state != 'done':
        rclpy.spin_once(node)

    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
