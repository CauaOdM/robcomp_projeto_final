import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage


class AcaoSegueLinha(Node):
    def __init__(self):
        super().__init__('acao_segue_linha_node')
        self.timer = None
        self.twist = Twist()
        self.bridge = CvBridge()
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

        self.cx_linha = None
        self.erro = None
        self.w = None
        self.kp = -0.15
        self.vel_linear = 0.22
        self.w_busca = -0.4
        self.girar_sem_linha = False

        self.robot_state = 'done'
        self.state_machine = {
            'seguir': self.seguir,
            'girar': self.girar,
            'stop': self.stop,
            'done': self.done,
        }

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.image_sub = self.create_subscription(
            CompressedImage,
            '/camera/image_raw/compressed',
            self.image_callback,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

    def reset(self):
        self.twist = Twist()
        self.robot_state = 'seguir'
        if self.timer is None:
            self.timer = self.create_timer(0.1, self.control)

    def encontra_segmento(self, img):
        img_hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(img_hsv, (16, 50, 50), (33, 255, 255))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)

        contornos, _ = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
        if not contornos:
            return None

        maior = max(contornos, key=cv2.contourArea)
        if cv2.contourArea(maior) < 800:
            return None

        m = cv2.moments(maior)
        if m['m00'] == 0:
            return None
        return int(m['m10'] / m['m00'])

    def image_callback(self, msg: CompressedImage):
        img = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')
        h = img.shape[0] // 2
        self.w = img.shape[1] // 2
        recorte = img[h:]

        self.cx_linha = self.encontra_segmento(recorte)
        if self.cx_linha is None:
            if self.girar_sem_linha:
                self.erro = None
            else:
                self.cx_linha = 1.5 * self.w
                self.erro = (self.cx_linha - self.w) / self.w
        else:
            self.erro = (self.cx_linha - self.w) / self.w

        cv2.imshow('Segue Linha', recorte)
        cv2.waitKey(1)

    def seguir(self):
        if self.cx_linha is None or self.erro is None:
            self.robot_state = 'girar'
            self.girar()
            return

        self.twist = Twist()
        self.twist.linear.x = self.vel_linear
        self.twist.angular.z = float(np.clip(self.kp * self.erro, -0.5, 0.5))

    def girar(self):
        if self.cx_linha is not None and self.erro is not None:
            self.robot_state = 'seguir'
            self.seguir()
            return

        self.twist = Twist()
        self.twist.angular.z = self.w_busca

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
    node = AcaoSegueLinha()
    rclpy.spin_once(node)
    node.reset()

    while node.robot_state != 'done':
        rclpy.spin_once(node)

    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
