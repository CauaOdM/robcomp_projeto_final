"""Orquestracao das missoes no mapa conhecido.

Cada acao possui seu proprio no, mas apenas a acao ativa tem timer de movimento.
O executor processa todos os nos; nenhuma transicao faz spin aninhado.
"""

import math

import rclpy
from geometry_msgs.msg import Point, PoseWithCovarianceStamped, Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from projeto_final.geometry import yaw_from_quaternion
from projeto_final.goto import GoTo
from projeto_final.pega_creeper import PegaCreeper
from projeto_final.segue_linha_action import SegueLinha


PONTOS_LABIRINTO = (
    (0.8, 0.0), (0.8, 0.6), (1.9, 0.6), (1.9, 0.0),
    (1.7, 0.0), (1.9, 0.0), (1.9, 0.5), (3.0, 0.5), (3.0, 0.0),
)
PONTOS_LABIRINTO_ANTIGO = (
    (0.8, 0.0), (0.8, 0.6), (1.9, 0.5), (1.9, 0.0),
    (1.7, 0.0), (1.9, 0.0), (2.0, 0.5), (3.0, 0.5), (3.0, -0.5),
)


class MissaoConhecida(Node):
    def __init__(self, modo='completa', sentido_linha='ida'):
        super().__init__(f'missao_{modo}_node')
        self.modo = modo
        self.sentido_linha = sentido_linha
        self.declare_parameter('topico_pose', '/map_pose')
        self.declare_parameter('raio_inicio_m', 0.35)
        self.declare_parameter('tempo_recuo_s', 1.5)
        self.declare_parameter('tempo_limite_linha_s', 180.0)
        topico_pose = self.get_parameter('topico_pose').value
        self.goto_node = GoTo(topico_pose=topico_pose) if modo != 'linha' else None
        self.seguelinha_node = SegueLinha() if modo in ('linha', 'completa') else None
        self.pegacreeper_node = PegaCreeper() if modo in ('coleta', 'completa') else None
        self.pontos = (PONTOS_LABIRINTO_ANTIGO if modo in ('navegacao', 'coleta')
                       else PONTOS_LABIRINTO)
        self.ponto = 0
        self.pegou = False
        self.inicio = None
        self.x = self.y = self.yaw = None
        self.pose_recebida_ns = None
        self.robot_state = 'espera_pose'
        self.estado_inicio_ns = None
        self.fase_entrega = 0
        self.inicio_recuo_ns = None
        self.tags_no_mapa = {}  # ID -> (x, y); preenchido pelo futuro detector/TF.
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, topico_pose, self.pose_callback, 10)
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.control)

    def pose_callback(self, msg):
        if msg.header.frame_id.lstrip('/') != 'map':
            return
        self.x, self.y = msg.pose.pose.position.x, msg.pose.pose.position.y
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.pose_recebida_ns = self.get_clock().now().nanoseconds
        if self.inicio is None:
            self.inicio = (self.x, self.y)

    def pose_atual(self):
        return (self.pose_recebida_ns is not None and
                (self.get_clock().now().nanoseconds - self.pose_recebida_ns) / 1e9 < 2.0)

    def registrar_tag_no_mapa(self, tag_id, x, y):
        """Gancho para o detector: chamar somente apos transformar camera -> map."""
        self.tags_no_mapa[int(tag_id)] = (float(x), float(y))

    def parar(self):
        self.cmd_vel_pub.publish(Twist())

    def transicao(self, estado):
        if self.robot_state == 'segue' and self.seguelinha_node is not None:
            self.seguelinha_node.stop()
        if self.robot_state == 'goto' and self.goto_node is not None:
            self.goto_node.stop()
        if self.robot_state == 'pega' and self.pegacreeper_node is not None:
            self.pegacreeper_node.stop()
        self.parar()
        self.robot_state = estado
        self.estado_inicio_ns = self.get_clock().now().nanoseconds
        if estado == 'segue':
            self.seguelinha_node.reset()
        elif estado == 'goto':
            # O proximo alvo sera ativado no ciclo de controle seguinte.
            pass
        elif estado == 'pega':
            self.pegacreeper_node.reset()

    def control(self):
        state = self.robot_state
        if state in ('done', 'erro'):
            self.parar()
            return
        if state in ('espera_pose', 'segue', 'goto') and not self.pose_atual():
            if state == 'segue':
                self.seguelinha_node.stop()
            elif state == 'goto':
                self.goto_node.stop()
            elif state == 'pega':
                self.pegacreeper_node.stop()
            self.parar()
            if state != 'espera_pose':
                self.get_logger().error('Pose no mapa desatualizada')
                self.robot_state = 'erro'
            return
        if state == 'espera_pose':
            if self.modo in ('linha', 'completa'):
                self.transicao('segue')
            else:
                self.transicao('goto')
        elif state == 'segue':
            if (self.get_clock().now().nanoseconds - self.estado_inicio_ns) / 1e9 > self.get_parameter('tempo_limite_linha_s').value:
                self.get_logger().error('Tempo limite do trajeto de linha excedido')
                self.transicao('erro')
                return
            self.segue()
        elif state == 'goto':
            self.goto()
        elif state == 'pega':
            self.pega()
        elif state == 'entregar':
            self.entregar()

    def segue(self):
        if self.seguelinha_node.failed:
            self.get_logger().error('Linha nao encontrada dentro do tempo limite')
            self.transicao('erro')
            return
        if self.modo == 'linha':
            chegou = (self.x < 0 if self.sentido_linha == 'volta'
                       else -0.2 <= self.y <= 0.2)
            if chegou:
                self.transicao('done')
            return
        if not self.pegou:
            # Mantem o limite que funcionou na linha de ida do cenario original.
            if -0.2 <= self.y <= 0.2:
                self.transicao('goto')
        elif math.hypot(self.x - self.inicio[0], self.y - self.inicio[1]) < self.get_parameter('raio_inicio_m').value:
            self.transicao('entregar')

    def goto(self):
        if self.goto_node.robot_state != 'done':
            return
        if self.ponto > 0 and not self.goto_node.succeeded:
            self.get_logger().error(f'GoTo falhou no ponto {self.ponto}')
            self.transicao('erro')
            return
        if self.modo in ('coleta', 'completa') and self.ponto == 5 and not self.pegou:
            self.transicao('pega')
            return
        if self.ponto >= len(self.pontos):
            if self.modo == 'completa':
                self.seguelinha_node.girar_sem_linha = True
                self.seguelinha_node.kp = -0.3
                self.transicao('segue')
            else:
                self.transicao('done')
            return
        x, y = self.pontos[self.ponto]
        self.ponto += 1
        self.get_logger().info(f'GoTo {self.ponto}/{len(self.pontos)}: ({x:.2f}, {y:.2f})')
        self.goto_node.reset(Point(x=x, y=y))

    def pega(self):
        if self.pegacreeper_node.robot_state != 'done':
            return
        if not self.pegacreeper_node.succeeded:
            self.get_logger().error('Coleta nao concluida')
            self.transicao('erro')
            return
        self.pegou = True
        self.transicao('goto')

    def entregar(self):
        # Garra publica com espera bloqueante. A base recebe zero ANTES de cada comando.
        garra = self.pegacreeper_node
        if self.fase_entrega == 0:
            self.parar()
            garra.controla_garra('baixo')
            self.fase_entrega = 1
        elif self.fase_entrega == 1:
            self.parar()
            garra.controla_garra('abrir')
            self.inicio_recuo_ns = self.get_clock().now().nanoseconds
            self.fase_entrega = 2
        elif self.fase_entrega == 2:
            if (self.get_clock().now().nanoseconds - self.inicio_recuo_ns) / 1e9 < self.get_parameter('tempo_recuo_s').value:
                twist = Twist()
                twist.linear.x = -0.1
                self.cmd_vel_pub.publish(twist)
            else:
                self.parar()
                self.fase_entrega = 3
        else:
            self.parar()
            garra.controla_garra('fechar')
            self.transicao('done')  # ombro permanece baixo.


def executar_missao(modo, sentido_linha='ida', args=None):
    rclpy.init(args=args)
    node = MissaoConhecida(modo, sentido_linha)
    executor = SingleThreadedExecutor()
    nodes = [node, node.goto_node, node.seguelinha_node, node.pegacreeper_node]
    for item in nodes:
        if item is not None:
            executor.add_node(item)
    try:
        while rclpy.ok() and node.robot_state not in ('done', 'erro'):
            executor.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        node.parar()
    finally:
        node.parar()
        for item in nodes:
            if item is not None:
                executor.remove_node(item)
                item.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
