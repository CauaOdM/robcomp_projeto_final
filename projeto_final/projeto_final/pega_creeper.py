import math

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from robcomp_interfaces.msg import TaginfoArray
from robcomp_util.garra import Garra
from robcomp_util.laser import Laser
from sensor_msgs.msg import CompressedImage
import rclpy


class PegaCreeper(Node, Garra, Laser):
    def __init__(self):
        Node.__init__(self, 'pega_creeper_node')
        Garra.__init__(self)
        Laser.__init__(self)

        self.robot_state = 'done'
        self.state_machine = {
            'alinhar': self.alinhar_com_creeper,
            'aproximar': self.aproximar_do_creeper,
            'pegar': self.fechar_garra_no_creeper,
            'stop': self.parar,
            'done': self.finalizado,
        }

        self.leitor_imagem = CvBridge()
        self.tags_visiveis = []
        self.twist = Twist()
        self.centro_imagem = None
        self.erro_horizontal = None
        self.distancia_creeper_cm = None
        self.tag_confirmada = False

        self.ganho_giro = -0.2
        self.velocidade_frente = 0.08
        self.limite_angular = 0.5
        self.tolerancia_centro = 0.05
        self.distancia_captura_cm = 27.0

        self.altura_referencia_cm = 9.5
        self.foco_calibrado = 1412.3364253698408
        self.tempos_apos_abrir = 0.5
        self.inicio_aproximacao_final = None

        self.garra_abaixada = False
        self.garra_aberta = False
        self.garra_fechada = False
        self.garra_levantada = False

        self.imagem_recebida = False
        self.avisou_sem_camera = False
        self.avisou_sem_tag = False
        self.nome_janela = 'PegaCreeper'
        self.janela_aberta = False
        self.timer = None

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        camera_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.create_subscription(
            CompressedImage,
            '/camera/image_raw/compressed',
            self.receber_imagem,
            camera_qos,
        )
        self.create_subscription(
            TaginfoArray,
            '/tag_list',
            self.receber_tags,
            camera_qos,
        )

    def reset(self):
        self.twist = Twist()
        self.robot_state = 'alinhar'
        self.tags_visiveis = []
        self.erro_horizontal = None
        self.distancia_creeper_cm = None
        self.tag_confirmada = False
        self.inicio_aproximacao_final = None
        self.garra_abaixada = False
        self.garra_aberta = False
        self.garra_fechada = False
        self.garra_levantada = False
        self.avisou_sem_camera = False
        self.avisou_sem_tag = False
        self.imagem_recebida = False

        cv2.namedWindow(self.nome_janela, cv2.WINDOW_NORMAL)
        cv2.waitKey(1)
        self.janela_aberta = True

        if self.timer is None:
            self.timer = self.create_timer(0.25, self.control)

        self.get_logger().info(
            'PegaCreeper iniciado. A janela esta aberta; aguardando imagem e tag.'
        )

    def receber_tags(self, msg: TaginfoArray):
        self.tags_visiveis = msg.tags

    def centro_objeto_vermelho(self, imagem):
        hsv = cv2.cvtColor(imagem, cv2.COLOR_BGR2HSV)
        mascara = cv2.inRange(hsv, (161, 120, 120), (180, 255, 255))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, kernel)
        mascara = cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, kernel)

        contornos, _ = cv2.findContours(
            mascara,
            cv2.RETR_TREE,
            cv2.CHAIN_APPROX_NONE,
        )
        if not contornos:
            return None

        maior_objeto = max(contornos, key=cv2.contourArea)
        momentos = cv2.moments(maior_objeto)
        if momentos['m00'] == 0:
            return None

        x = int(momentos['m10'] / momentos['m00'])
        y = int(momentos['m01'] / momentos['m00'])
        return x, y

    def estimar_distancia(self, imagem, centro_tag):
        centro_vermelho = self.centro_objeto_vermelho(imagem)
        if centro_vermelho is None:
            return None

        separacao_pixels = math.hypot(
            centro_tag[0] - centro_vermelho[0],
            centro_tag[1] - centro_vermelho[1],
        )
        if separacao_pixels == 0:
            return None

        return (
            self.foco_calibrado
            * self.altura_referencia_cm
            / separacao_pixels
        )

    def distancia_pelo_laser(self):
        leituras = getattr(self, 'front', None)
        if leituras is None or len(leituras) == 0:
            return None

        validas = [valor for valor in leituras if math.isfinite(valor) and valor > 0]
        if not validas:
            return None

        return min(validas) * 100.0

    def receber_imagem(self, msg: CompressedImage):
        imagem = self.leitor_imagem.compressed_imgmsg_to_cv2(msg, 'bgr8')
        if not self.imagem_recebida:
            self.get_logger().info('Imagem recebida em /camera/image_raw/compressed.')
            self.imagem_recebida = True
        self.avisou_sem_camera = False

        largura = imagem.shape[1]
        self.centro_imagem = largura // 2
        self.erro_horizontal = None

        if self.tags_visiveis:
            self.tag_confirmada = True
            tag = self.tags_visiveis[0]
            coluna_tag = int(tag.center.x)
            linha_tag = int(tag.center.y)
            self.erro_horizontal = (
                coluna_tag - self.centro_imagem
            ) / self.centro_imagem

            distancia_visual = self.estimar_distancia(
                imagem,
                (coluna_tag, linha_tag),
            )
            if distancia_visual is not None:
                self.distancia_creeper_cm = distancia_visual

            cv2.circle(imagem, (coluna_tag, linha_tag), 7, (0, 255, 0), 2)
            texto = f'Distancia: {self.distancia_creeper_cm}'
            cv2.putText(
                imagem,
                texto,
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0),
                2,
            )
            self.avisou_sem_tag = False
        elif not self.avisou_sem_tag:
            self.get_logger().warning(
                'Camera funcionando, mas nao ha tags em /tag_list.'
            )
            self.avisou_sem_tag = True

        if self.tag_confirmada and (
            self.distancia_creeper_cm is None
            or self.distancia_creeper_cm < 60.0
        ):
            distancia_laser = self.distancia_pelo_laser()
            if distancia_laser is not None:
                self.distancia_creeper_cm = distancia_laser

        cv2.imshow(self.nome_janela, imagem)
        cv2.waitKey(1)

    def alinhar_com_creeper(self):
        if self.erro_horizontal is None:
            self.twist = Twist()
            if not self.imagem_recebida and not self.avisou_sem_camera:
                self.get_logger().warning(
                    'Aguardando imagem; confira o topico da camera e se o node esta ativo.'
                )
                self.avisou_sem_camera = True
            return

        self.twist = Twist()
        giro = self.ganho_giro * self.erro_horizontal
        self.twist.angular.z = max(-self.limite_angular, min(self.limite_angular, giro))

        if abs(self.erro_horizontal) < self.tolerancia_centro:
            self.robot_state = 'aproximar'

    def aproximar_do_creeper(self):
        if (
            self.inicio_aproximacao_final is None
            and self.distancia_creeper_cm is not None
        ):
            if self.distancia_creeper_cm <= self.distancia_captura_cm:
                self.twist = Twist()
                self.robot_state = 'pegar'
                return

        if self.erro_horizontal is None:
            self.twist = Twist()
            self.robot_state = 'alinhar'
            return

        if abs(self.erro_horizontal) >= self.tolerancia_centro:
            self.twist = Twist()
            self.robot_state = 'alinhar'
            return

        if self.inicio_aproximacao_final is not None:
            agora = self.get_clock().now().nanoseconds / 1_000_000_000
            decorrido = agora - self.inicio_aproximacao_final
            if decorrido >= self.tempos_apos_abrir:
                self.twist = Twist()
                self.robot_state = 'pegar'
                return

        self.twist = Twist()
        self.twist.linear.x = self.velocidade_frente

    def fechar_garra_no_creeper(self):
        self.twist = Twist()

        if not self.garra_abaixada:
            self.get_logger().info('Abaixando a garra.')
            self.controla_garra('baixo')
            self.garra_abaixada = True
        elif not self.garra_aberta:
            self.get_logger().info('Abrindo a garra.')
            self.controla_garra('abrir')
            self.garra_aberta = True
            self.inicio_aproximacao_final = (
                self.get_clock().now().nanoseconds / 1_000_000_000
            )
            self.robot_state = 'aproximar'
        elif not self.garra_fechada:
            self.get_logger().info('Fechando a garra no creeper.')
            self.controla_garra('fechar')
            self.garra_fechada = True
        elif not self.garra_levantada:
            self.get_logger().info('Erguendo o creeper.')
            self.controla_garra('cima')
            self.garra_levantada = True

        if self.garra_fechada and self.garra_levantada:
            self.robot_state = 'stop'

    def parar(self):
        self.twist = Twist()
        self.cmd_vel_pub.publish(self.twist)
        if self.timer is not None:
            self.timer.cancel()
            self.timer = None
        if self.janela_aberta:
            cv2.destroyWindow(self.nome_janela)
            self.janela_aberta = False
        self.robot_state = 'done'
        self.get_logger().info('PegaCreeper concluido.')

    def finalizado(self):
        self.twist = Twist()

    def control(self):
        self.state_machine[self.robot_state]()
        self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    rclpy.init(args=args)
    no_pega = PegaCreeper()
    no_pega.reset()

    while rclpy.ok() and no_pega.robot_state != 'done':
        rclpy.spin_once(no_pega, timeout_sec=0.1)

    no_pega.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == '__main__':
    main()