"""Controle da faixa amarela, reutilizavel pelas missoes do projeto."""

import math
import os

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image


class SegueLinha(Node):
    def __init__(self, controle_externo=False):
        super().__init__('segue_linha_node')
        self.declare_parameter('velocidade_linha', 0.18)
        self.declare_parameter('ganho_linha', -0.8)
        self.declare_parameter('tempo_limite_sem_linha_s', 20.0)
        self.declare_parameter('mostrar_imagem', False)
        self.declare_parameter('imagem_comprimida', True)
        self.declare_parameter('topico_camera', '')
        self.velocidade = self.get_parameter('velocidade_linha').value
        self.kp = self.get_parameter('ganho_linha').value
        self.tempo_limite = self.get_parameter('tempo_limite_sem_linha_s').value
        self.mostrar_imagem = self.get_parameter('mostrar_imagem').value
        self.imagem_comprimida = self.get_parameter('imagem_comprimida').value
        self.topico_camera = self.get_parameter('topico_camera').value or (
            '/camera/image_raw/compressed' if self.imagem_comprimida
            else '/camera/image_raw'
        )
        if self.mostrar_imagem and not (
            os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')
        ):
            self.get_logger().warning('Sem interface grafica: janela do segue-linha desativada.')
            self.mostrar_imagem = False
        if (
            not math.isfinite(self.velocidade) or self.velocidade <= 0.0
            or not math.isfinite(self.kp) or self.kp >= 0.0
            or not math.isfinite(self.tempo_limite) or self.tempo_limite <= 0.0
        ):
            raise ValueError('Parametros do segue-linha invalidos.')

        self.controle_externo = controle_externo
        self.robot_state = 'done'
        self.motivo_falha = None
        self.state_machine = {
            'seguir': self.seguir,
            'procurar': self.procurar,
        }
        self.bridge = CvBridge()
        self.twist = Twist()
        self.centro_faixa = None
        self.erro_lateral = None
        self.ultimo_erro = None
        self.instante_imagem = None
        self.inicio_sem_linha = None
        self.limite_angular = 0.5
        self.velocidade_busca = 0.4
        self.nome_janela = 'SegueLinha'
        self.janela_aberta = False

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(
            CompressedImage if self.imagem_comprimida else Image, self.topico_camera,
            self.receber_imagem,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.timer = self.create_timer(0.1, self.control)
        self.timer.cancel()

    def agora(self):
        return self.get_clock().now().nanoseconds / 1_000_000_000

    def reset(self, kp=None):
        if kp is not None:
            if not math.isfinite(kp) or kp >= 0.0:
                raise ValueError('O ganho deve ser finito e negativo.')
            self.kp = kp
        self.robot_state = 'seguir'
        self.motivo_falha = None
        self.twist = Twist()
        self.cmd_vel_pub.publish(self.twist)
        self.centro_faixa = None
        self.erro_lateral = None
        self.ultimo_erro = None
        self.instante_imagem = None
        self.inicio_sem_linha = self.agora()
        if not self.controle_externo:
            self.timer.reset()
        self.get_logger().info('SegueLinha iniciado; aguardando uma imagem atual.')

    def encontrar_faixa(self, imagem):
        hsv = cv2.cvtColor(imagem, cv2.COLOR_BGR2HSV)
        mascara = cv2.inRange(hsv, (16, 50, 50), (33, 255, 255))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, kernel)
        mascara = cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, kernel)
        contornos, _ = cv2.findContours(
            mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE,
        )
        if not contornos:
            return None
        maior = max(contornos, key=cv2.contourArea)
        # A area minima acompanha a resolucao da camera.
        if cv2.contourArea(maior) < max(40.0, 0.0013 * mascara.size):
            return None
        momentos = cv2.moments(maior)
        if momentos['m00'] == 0.0:
            return None
        return momentos['m10'] / momentos['m00']

    def receber_imagem(self, msg):
        if self.robot_state in ('done', 'erro') or not msg.data:
            return
        imagem = (
            self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')
            if self.imagem_comprimida else self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        )
        base = imagem[imagem.shape[0] // 2:]
        meia_largura = base.shape[1] / 2.0
        self.instante_imagem = self.agora()
        self.centro_faixa = self.encontrar_faixa(base)
        self.erro_lateral = None
        if self.centro_faixa is not None and meia_largura > 0.0:
            self.erro_lateral = (self.centro_faixa - meia_largura) / meia_largura
            self.ultimo_erro = self.erro_lateral
        if self.mostrar_imagem:
            cv2.imshow(self.nome_janela, base)
            cv2.waitKey(1)
            self.janela_aberta = True

    def seguir(self):
        giro = self.kp * self.erro_lateral
        self.twist.angular.z = max(-self.limite_angular, min(self.limite_angular, giro))
        # Reduz o avanco nas curvas mais acentuadas.
        self.twist.linear.x = self.velocidade * (1.0 - 0.5 * abs(self.erro_lateral))

    def procurar(self):
        # Sem faixa, procura no lugar, para o lado da ultima deteccao.
        sentido = 1.0 if self.ultimo_erro is not None and self.ultimo_erro < 0.0 else -1.0
        self.twist.angular.z = sentido * self.velocidade_busca

    def stop(self):
        if self.robot_state not in ('done', 'erro'):
            self.twist = Twist()
            self.cmd_vel_pub.publish(self.twist)
        self.timer.cancel()
        if self.janela_aberta:
            cv2.destroyWindow(self.nome_janela)
            self.janela_aberta = False
        if self.robot_state != 'erro':
            self.robot_state = 'done'

    def falhar(self, motivo):
        self.stop()
        self.motivo_falha = motivo
        self.robot_state = 'erro'
        self.get_logger().error(motivo)

    def control(self):
        if self.robot_state in ('done', 'erro'):
            return
        self.twist = Twist()
        camera_atual = (
            self.instante_imagem is not None
            and 0.0 <= self.agora() - self.instante_imagem <= 1.0
        )
        if not camera_atual or self.erro_lateral is None:
            if self.inicio_sem_linha is None:
                self.inicio_sem_linha = self.agora()
            if self.agora() - self.inicio_sem_linha >= self.tempo_limite:
                motivo = (
                    'Linha amarela nao encontrada.' if camera_atual
                    else 'Camera sem imagens atuais.'
                )
                self.falhar(motivo)
                return
            if camera_atual:
                self.robot_state = 'procurar'
                self.state_machine[self.robot_state]()
        else:
            self.inicio_sem_linha = None
            self.robot_state = 'seguir'
            self.state_machine[self.robot_state]()
        self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    rclpy.init(args=args)
    node = SegueLinha()
    node.reset()
    while rclpy.ok() and node.robot_state not in ('done', 'erro'):
        rclpy.spin_once(node, timeout_sec=0.1)
    node.stop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
