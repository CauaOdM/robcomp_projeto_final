#!/usr/bin/env python3
"""APS: seguir a linha externa e encerrar ao cruzar novamente a partida.

Comece alinhado com a linha externa, preferencialmente em um trecho reto.
A chegada usa uma linha virtual perpendicular à orientação inicial, além
da proximidade, do sentido de movimento e do giro líquido acumulado.
Os limites de chegada dependem da precisão da odometria do robô real.
"""

import math
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

from robcomp_util.odom import Odom


class SegueLinha(Node):
    def __init__(self):
        super().__init__('seguelinha_node')

        self.bridge = CvBridge()
        self.twist = Twist()
        self.erro = None
        self.w = None
        self.ultima_imagem = None

        # Mesmos valores de controle e visão do código de referência enviado.
        self.kp = 0.4
        self.vel = 0.15
        self.limite_angular = 0.5
        self.timeout_imagem = 1.0
        self.yellow_low = np.array([20, 100, 100], dtype=np.uint8)
        self.yellow_high = np.array([35, 255, 255], dtype=np.uint8)
        self.area_minima = 100.0
        self.mostrar_imagens = True
        self.aviso_visao = None

        self.robot_state = 'done'
        self.state_machine = {
            'seguir': self.seguir,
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
        self.timer = None

    def image_callback(self, msg):
        # Um frame inválido ou sem linha não pode reutilizar o erro anterior.
        self.erro = None
        try:
            cv_image = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')
        except (CvBridgeError, cv2.error) as erro:
            self.get_logger().warning(f'Falha ao converter imagem: {erro}')
            return

        if cv_image is None or cv_image.size == 0:
            return

        self.ultima_imagem = time.monotonic()
        h, w = cv_image.shape[:2]
        self.w = w / 2.0

        # Analisa os 40% inferiores, como no código do seu amigo.
        corte = cv_image[int(h * 0.6):, :]
        hsv = cv2.cvtColor(corte, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.yellow_low, self.yellow_high)
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        if contours:
            maior_contorno = max(contours, key=cv2.contourArea)
            if cv2.contourArea(maior_contorno) >= self.area_minima:
                momentos = cv2.moments(maior_contorno)
                if momentos['m00'] > 0:
                    cx = momentos['m10'] / momentos['m00']
                    cy = momentos['m01'] / momentos['m00']
                    # Linha à esquerda -> erro positivo -> giro à esquerda.
                    self.erro = (self.w - cx) / self.w
                    cv2.circle(corte, (int(cx), int(cy)), 5, (0, 0, 255), -1)

        if self.mostrar_imagens:
            cv2.line(
                corte, (w // 2, 0), (w // 2, corte.shape[0] - 1),
                (255, 0, 0), 2,
            )
            cv2.imshow('Linha', corte)
            cv2.imshow('Mascara', mask)
            cv2.waitKey(1)

    def reset(self):
        self.twist = Twist()
        self.erro = None
        self.ultima_imagem = None
        self.aviso_visao = None
        self.robot_state = 'seguir'
        if self.timer is None:
            self.timer = self.create_timer(0.1, self.control)

    def seguir(self):
        # control() publica este Twist zerado se não houver visão válida.
        self.twist = Twist()
        if self.ultima_imagem is None:
            motivo = 'Aguardando imagem válida. Robô parado.'
        elif time.monotonic() - self.ultima_imagem > self.timeout_imagem:
            motivo = 'Imagem desatualizada. Robô parado.'
        elif self.erro is None:
            motivo = 'Linha não detectada. Robô parado.'
        else:
            motivo = None

        if motivo is not None:
            if motivo != self.aviso_visao:
                self.get_logger().warning(motivo)
            self.aviso_visao = motivo
            return

        self.aviso_visao = None
        self.twist.angular.z = float(np.clip(
            self.kp * self.erro,
            -self.limite_angular,
            self.limite_angular,
        ))
        self.twist.linear.x = self.vel

    def stop(self):
        self.robot_state = 'done'
        self.twist = Twist()
        # Publica antes de destruir o timer: não depende de um próximo ciclo.
        self.cmd_vel_pub.publish(self.twist)
        if self.timer is not None:
            self.timer.cancel()
            self.destroy_timer(self.timer)
            self.timer = None

    def done(self):
        self.twist = Twist()

    def control(self):
        self.state_machine[self.robot_state]()
        self.cmd_vel_pub.publish(self.twist)


class SeguidorDeLinhaNode(Node, Odom):
    def __init__(self, segue_linha_node):
        Node.__init__(self, 'seguidor_de_linha_node')
        self.segue_linha_node = segue_linha_node

        self.robot_state = 'segue_linha'
        self.state_machine = {
            'segue_linha': self.estado_segue_linha,
            'done': self.estado_done,
        }
        self.acao_iniciada = False
        self.iniciando = True

        self.x = None
        self.y = None
        self.yaw = None
        self.x0 = None
        self.y0 = None
        self.yaw0 = None
        self.ultimo_odom = None
        self.yaw_anterior = None
        self.giro_acumulado = 0.0
        self.longitudinal_anterior = None

        self.timeout_odom = 1.0
        self.limite_partida = 0.8       # metros: sair da região inicial
        self.limite_chegada = 0.3       # metros: tolerância perto da partida
        self.giro_minimo = math.radians(300)
        self.tolerancia_direcao = math.radians(45)

        # Inicialize os atributos acima antes: Odom pode processar um callback
        # dentro do próprio __init__, conforme a implementação da disciplina.
        Odom.__init__(self)
        self.timer = self.create_timer(0.1, self.control)

    def odom_callback(self, msg):
        Odom.odom_callback(self, msg)
        self.ultimo_odom = time.monotonic()

        if self.acao_iniciada:
            # Corrige a passagem de +pi para -pi, e vice-versa.
            delta = self.yaw - self.yaw_anterior
            delta = math.atan2(math.sin(delta), math.cos(delta))
            # Soma COM sinal: oscilações esquerda/direita se compensam.
            self.giro_acumulado += delta
            self.yaw_anterior = self.yaw

    def estado_segue_linha(self):
        if self.ultimo_odom is None:
            return

        if time.monotonic() - self.ultimo_odom > self.timeout_odom:
            self.get_logger().warning(
                'Odometria desatualizada. Encerrando sem confirmar a volta.'
            )
            self.segue_linha_node.stop()
            self.robot_state = 'done'
            return

        if not self.acao_iniciada:
            self.x0 = self.x
            self.y0 = self.y
            self.yaw0 = self.yaw
            self.yaw_anterior = self.yaw
            self.giro_acumulado = 0.0
            self.longitudinal_anterior = 0.0
            self.iniciando = True
            self.segue_linha_node.reset()
            self.acao_iniciada = True
            self.get_logger().info(
                f'Partida: x={self.x0:.2f}, y={self.y0:.2f}, '
                f'yaw={math.degrees(self.yaw0):.1f} graus.'
            )

        dx = self.x - self.x0
        dy = self.y - self.y0
        dist = math.hypot(dx, dy)

        # Projeta a posição na direção em que o robô começou a andar.
        # longitudinal == 0 é a linha virtual de partida.
        # Ao voltar pelo mesmo sentido: negativo -> zero/positivo.
        longitudinal = dx * math.cos(self.yaw0) + dy * math.sin(self.yaw0)
        cruzou_partida = (
            self.longitudinal_anterior < 0.0 <= longitudinal
        )
        self.longitudinal_anterior = longitudinal

        if self.iniciando:
            if dist > self.limite_partida:
                self.iniciando = False
                self.get_logger().info(
                    'Saiu da região inicial. Aguardando a volta completa.'
                )
            return

        diferenca_yaw = self.yaw - self.yaw0
        erro_direcao = abs(math.atan2(
            math.sin(diferenca_yaw), math.cos(diferenca_yaw)
        ))

        # Chegar perto NÃO basta. Exige também cruzar a partida no sentido
        # inicial e ter acumulado giro compatível com uma volta externa.
        # 300 graus apenas habilitam a verificação; não provocam a parada.
        if (
            dist < self.limite_chegada
            and cruzou_partida
            and abs(self.giro_acumulado) >= self.giro_minimo
            and erro_direcao <= self.tolerancia_direcao
        ):
            self.segue_linha_node.stop()
            self.robot_state = 'done'
            self.get_logger().info(
                f'Volta concluída pela odometria. Robô parado. '
                f'Distância à partida: {dist:.2f} m; '
                f'giro líquido: {math.degrees(self.giro_acumulado):.1f} graus.'
            )

    def estado_done(self):
        # A ação já publicou Twist zerado ao executar stop().
        pass

    def control(self):
        self.state_machine[self.robot_state]()


def main(args=None):
    rclpy.init(args=args)
    segue_linha_node = None
    node = None
    executor = SingleThreadedExecutor()

    try:
        segue_linha_node = SegueLinha()
        node = SeguidorDeLinhaNode(segue_linha_node)
        # Um executor atende os dois nós, sem spin_once dentro dos estados.
        executor.add_node(segue_linha_node)
        executor.add_node(node)

        while rclpy.ok() and node.robot_state != 'done':
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if segue_linha_node is not None and rclpy.ok():
            segue_linha_node.stop()
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        if segue_linha_node is not None:
            segue_linha_node.destroy_node()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()