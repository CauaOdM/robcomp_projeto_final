"""Missão 5: explorar com SLAM e alcançar o portal identificado pela tag 100."""

import math
import time

import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from projeto_final.fronteiras import Fronteiras, yaw_quaternion


class Explorador(Node):
    def __init__(self, navegacao, portais):
        Node.__init__(self, 'explorador_node')
        self.navegacao = navegacao
        self.portais = portais
        parametros = {
            'raio_robo': 0.18,
            'largura_entrada': 1.5,
            'distancia_saida': 0.45,
            'tolerancia_saida': 0.05,
            'vel_linear': 0.06,
            'vel_angular': 0.35,
            'timeout_destino': 90.0,
        }
        for nome, valor in parametros.items():
            self.declare_parameter(nome, valor)
            setattr(self, nome, self.get_parameter(nome).value)

        self.pose = None
        self.entrada = None
        self.pose_saida = None
        self.mapa_original = None
        self.planejador = None
        self.ultimo_mapa = self.ultima_pose = self.ultimo_scan = self.ultimo_odom = None
        self.frente = self.menor_distancia = 0.0
        self.yaw_anterior = None
        self.giro = 0.0
        self.destino = None
        self.ignorados = []
        self.sem_fronteiras = 0
        self.mapa_verificado = None
        self.perdeu_saida = None
        self.robot_state = 'done'
        self.resultado = None
        self.sucesso = False
        self.ultimo_status = None
        self.ultimo_aviso = 0.0
        self.state_machine = {
            'aguardar': self.aguardar,
            'observar': self.observar,
            'escolher': self.escolher,
            'navegar': self.navegar,
            'cancelar': self.cancelar,
            'aproximar': self.aproximar,
            'stop': self.stop,
            'done': self.done,
        }

        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, qos_profile_sensor_data
        )
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, 1
        )
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/map_pose', self.pose_callback, 10
        )
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )
        qos_mapa = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map_exploracao', qos_mapa)
        # Os comandos locais passam pelo velocity_smoother do Nav2.
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.timer = self.create_timer(0.1, self.control)

    def agora(self):
        return self.get_clock().now().nanoseconds / 1e9

    def odom_callback(self, msg):
        pose = msg.pose.pose
        self.x, self.y = pose.position.x, pose.position.y
        self.yaw = yaw_quaternion(pose.orientation)
        self.ultimo_odom = self.agora()
        if self.yaw_anterior is not None and self.robot_state == 'observar':
            delta = self.yaw - self.yaw_anterior
            self.giro += math.atan2(math.sin(delta), math.cos(delta))
        self.yaw_anterior = self.yaw

    def pose_callback(self, msg):
        if msg.header.frame_id.lstrip('/') != 'map':
            return
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_quaternion(p.orientation))
        self.ultima_pose = self.agora()

    def map_callback(self, msg):
        if msg.header.frame_id.lstrip('/') != 'map' or not msg.data:
            return
        self.mapa_original = msg
        self.ultimo_mapa = self.agora()
        self.atualizar_mapa()

    def atualizar_mapa(self):
        self.planejador = Fronteiras(self.mapa_original, self.raio_robo)
        if self.entrada is not None:
            self.planejador.fechar_entrada(self.entrada, self.largura_entrada)
        self.map_pub.publish(self.planejador.mapa)

    def scan_callback(self, msg):
        distancias = np.array(msg.ranges)
        angulos = msg.angle_min + np.arange(len(distancias)) * msg.angle_increment
        angulos = np.arctan2(np.sin(angulos), np.cos(angulos))
        # +inf é uma leitura sem obstáculo; NaN, zero e retornos inválidos não são.
        validos = (distancias >= msg.range_min) & ~np.isnan(distancias)
        distancias = np.minimum(distancias, msg.range_max)
        frente = validos & (np.abs(angulos) <= math.radians(25))
        self.frente = float(np.min(distancias[frente])) if np.any(frente) else 0.0
        self.menor_distancia = float(np.min(distancias[validos])) if np.any(validos) else 0.0
        self.ultimo_scan = self.agora()

    def pendencias_dados(self):
        agora = self.agora()
        leituras = (
            ('/map', self.ultimo_mapa, 5.0),
            ('/map_pose (TF map -> odom)', self.ultima_pose, 1.0),
            ('/odom', self.ultimo_odom, 1.0),
            ('/scan', self.ultimo_scan, 1.0),
            (self.portais.topico_imagem, self.portais.ultima_imagem, 1.0),
        )
        return [nome for nome, tempo, limite in leituras
                if tempo is None or agora - tempo > limite]

    def informar_status(self, mensagem):
        self.portais.estado = self.robot_state
        self.portais.status = mensagem
        agora = time.monotonic()
        if mensagem != self.ultimo_status or agora - self.ultimo_aviso >= 5.0:
            self.get_logger().info(mensagem)
            self.ultimo_status = mensagem
            self.ultimo_aviso = agora

    def reset(self):
        self.entrada = self.pose_saida = None
        self.ignorados.clear()
        self.sem_fronteiras = 0
        self.mapa_verificado = None
        self.resultado = None
        self.sucesso = False
        self.robot_state = 'aguardar'

    def aguardar(self):
        if self.entrada is None:
            self.entrada = self.pose
            self.atualizar_mapa()
            entrada_visivel = self.portais.obter(self.portais.id_entrada) is not None
            self.get_logger().info(
                f'Exploração iniciada. Tag {self.portais.id_entrada} '
                f'{"visível" if entrada_visivel else "fora da câmera"}; '
                f'procurando tag {self.portais.id_saida}.'
            )
        self.iniciar_observacao()

    def iniciar_observacao(self):
        self.giro = 0.0
        self.robot_state = 'observar'

    def observar(self):
        if self.giro >= 2.0 * math.pi:
            self.robot_state = 'escolher'
        elif self.menor_distancia > self.raio_robo:
            self.twist.angular.z = self.vel_angular
        else:
            self.finalizar('espaco_insuficiente_para_girar')

    def escolher(self):
        if self.mapa_verificado == self.ultimo_mapa:
            return
        self.mapa_verificado = self.ultimo_mapa
        agora = self.agora()
        self.ignorados = [p for p in self.ignorados if p[2] > agora]
        self.destino = self.planejador.escolher(self.pose, [p[:2] for p in self.ignorados])
        if self.destino is None:
            # Uma fronteira temporariamente ignorada pode voltar a ser candidata.
            if not self.ignorados:
                self.sem_fronteiras += 1
            if self.sem_fronteiras >= 5:
                self.finalizar('sem_fronteiras_acessiveis')
            return
        self.sem_fronteiras = 0
        self.navegacao.reset(self.destino)
        self.inicio_destino = agora
        self.robot_state = 'navegar'
        self.get_logger().info(
            f'Nova fronteira: x={self.destino[0]:.2f}, y={self.destino[1]:.2f} m.'
        )

    def navegar(self):
        if self.navegacao.robot_state == 'done':
            self.ignorados.append((*self.destino[:2], self.agora() + 60.0))
            if self.navegacao.sucesso:
                self.iniciar_observacao()
            else:
                self.get_logger().info('Destino indisponível. Escolhendo outra fronteira.')
                self.mapa_verificado = None
                self.robot_state = 'escolher'
        elif self.agora() - self.inicio_destino > self.timeout_destino:
            self.ignorados.append((*self.destino[:2], self.agora() + 60.0))
            self.iniciar_cancelamento('escolher')

    def iniciar_cancelamento(self, proximo_estado):
        self.proximo_estado = proximo_estado
        self.navegacao.stop()
        self.robot_state = 'cancelar'

    def cancelar(self):
        if self.navegacao.robot_state == 'done':
            self.robot_state = self.proximo_estado

    def aproximar(self):
        tag = self.portais.obter(self.portais.id_saida)
        if tag is None:
            if self.perdeu_saida is None:
                self.perdeu_saida = self.agora()
            elif self.agora() - self.perdeu_saida > 3.0:
                self.iniciar_observacao()
            return
        self.perdeu_saida = None
        erro = self.portais.erro_horizontal(tag)
        if erro is None:
            return
        if tag.distance <= self.distancia_saida + self.tolerancia_saida and abs(erro) <= 0.08:
            self.pose_saida = self.pose
            self.finalizar('saida_alcancada')
            return
        if self.menor_distancia <= self.raio_robo or self.frente <= self.raio_robo + 0.10:
            self.finalizar('saida_bloqueada')
            return
        self.twist.angular.z = float(np.clip(0.7 * erro, -self.vel_angular, self.vel_angular))
        if abs(erro) < 0.15:
            self.twist.linear.x = min(self.vel_linear, 0.3 * max(0.0, tag.distance - self.distancia_saida))

    def finalizar(self, resultado):
        self.resultado = resultado
        self.sucesso = resultado == 'saida_alcancada'
        self.robot_state = 'stop'

    def stop(self):
        self.cmd_pub.publish(Twist())
        self.robot_state = 'done'
        self.get_logger().info(f'Missão 5 encerrada: {self.resultado}.')

    def done(self):
        pass

    def control(self):
        if self.robot_state == 'done':
            return
        self.twist = Twist()
        pendencias = self.pendencias_dados() + self.navegacao.pendencias()
        if self.robot_state not in ('cancelar', 'stop') and pendencias:
            self.informar_status('Aguardando: ' + '; '.join(pendencias))
            if self.navegacao.robot_state != 'done':
                self.iniciar_cancelamento('aguardar')
            else:
                self.cmd_pub.publish(self.twist)
            return

        if (self.entrada is not None
                and self.robot_state in ('observar', 'escolher', 'navegar')
                and self.portais.obter(self.portais.id_saida) is not None):
            self.iniciar_cancelamento('aproximar')

        self.state_machine[self.robot_state]()
        self.informar_status(f'Estado: {self.robot_state}')
        # Aguarda o fim do Nav2 antes de assumir o controle da aproximação.
        if self.navegacao.robot_state == 'done':
            self.cmd_pub.publish(self.twist)
