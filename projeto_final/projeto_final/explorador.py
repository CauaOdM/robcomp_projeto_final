"""Missão 5: explorar com SLAM e alcançar o portal identificado pela tag de saída."""

import math
import time

import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformException

from projeto_final.fronteiras import Fronteiras, yaw_quaternion


class Explorador(Node):
    def __init__(self, navegacao, portais, localizacao=None):
        Node.__init__(self, 'explorador_node')
        self.navegacao = navegacao
        self.portais = portais
        self.localizacao = localizacao
        parametros = {
            'raio_robo': 0.18,
            'largura_entrada': 1.5,
            'bloquear_entrada': True,
            'mapear_tudo': False,
            'distancia_saida': 0.45,
            'tolerancia_saida': 0.05,
            'vel_linear': 0.06,
            'vel_angular': 0.35,
            'timeout_destino': 90.0,
            'passo_exploracao': 0.6,
            'distancia_observacao': 1.0,
        }
        for nome, valor in parametros.items():
            self.declare_parameter(nome, valor)
            setattr(self, nome, self.get_parameter(nome).value)

        self.pose = None
        self.entrada = None
        self.pose_saida = None
        self.pose_observacao_saida = None
        self.distancia_observacao_saida = math.inf
        self.mapeamento_concluido = False
        self.mapas_sem_fronteiras = 0
        self.mapa_original = None
        self.planejador = None
        self.ultimo_mapa = self.ultima_pose = self.ultimo_scan = self.ultimo_odom = None
        self.frente = self.menor_distancia = 0.0
        self.yaw_anterior = None
        self.transformacao_laser = None
        self.giro = 0.0
        self.destino = None
        self.ignorados = []
        self.visitados = []
        self.ultima_observacao = None
        self.ultima_tentativa_observacao = None
        self.retomar_destino = False
        self.estado_retomada = 'navegar'
        self.mapa_verificado = None
        self.perdeu_saida = None
        self.ultimo_erro_saida = 0.0
        self.motivo_busca = None
        self.robot_state = 'done'
        self.resultado = None
        self.sucesso = False
        self.ultimo_estado_log = None
        self.ultimo_status_log = None
        self.ultimo_aviso = 0.0
        self.state_machine = {
            'aguardar': self.aguardar,
            'observar': self.observar,
            'escolher': self.escolher,
            'aguardar_fronteira': self.aguardar_fronteira,
            'navegar': self.navegar,
            'voltar_saida': self.voltar_saida,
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
        self.planejador = Fronteiras(self.mapa_original, self.raio_robo, self.passo_exploracao)
        if self.entrada is not None and self.bloquear_entrada:
            self.planejador.fechar_entrada(self.entrada, self.largura_entrada)
        if self.mapear_tudo and self.pose_observacao_saida is not None:
            self.planejador.fechar_saida(
                self.pose_observacao_saida, self.distancia_observacao_saida, self.largura_entrada
            )
        self.map_pub.publish(self.planejador.mapa)

    def scan_callback(self, msg):
        if self.transformacao_laser is None:
            if self.localizacao is None:
                self.transformacao_laser = (0.0, 0.0, 0.0)
            else:
                try:
                    tf = self.localizacao.tf_buffer.lookup_transform('base_link', msg.header.frame_id, Time())
                except TransformException:
                    return
                p = tf.transform.translation
                self.transformacao_laser = (p.x, p.y, yaw_quaternion(tf.transform.rotation))
        distancias = np.array(msg.ranges)
        angulos = msg.angle_min + np.arange(len(distancias)) * msg.angle_increment
        # +inf é uma leitura sem obstáculo; NaN, zero e retornos inválidos não são.
        validos = (distancias >= msg.range_min) & ~np.isnan(distancias)
        distancias = np.minimum(distancias, msg.range_max)
        # A folga é medida a partir do corpo, e não da origem deslocada do laser.
        x_laser, y_laser, yaw_laser = self.transformacao_laser
        x = x_laser + distancias * np.cos(angulos + yaw_laser)
        y = y_laser + distancias * np.sin(angulos + yaw_laser)
        distancias = np.hypot(x, y)
        angulos = np.arctan2(y, x)
        frente = validos & (np.abs(angulos) <= math.radians(25))
        self.frente = float(np.min(distancias[frente])) if np.any(frente) else 0.0
        self.menor_distancia = float(np.min(distancias[validos])) if np.any(validos) else 0.0
        self.ultimo_scan = self.agora()

    def pendencias_dados(self):
        agora = self.agora()
        leituras = (
            ('/map', self.ultimo_mapa, 5.0),
            ('/map_pose (TF map -> base_link)', self.ultima_pose, 1.0),
            ('/odom', self.ultimo_odom, 1.0),
            ('/scan', self.ultimo_scan, 1.0),
        )
        pendencias = [nome for nome, tempo, limite in leituras
                      if tempo is None or agora - tempo > limite]
        # O Nav2 usa laser e TF. Uma câmera atrasada não cancela a navegação.
        if self.robot_state in ('aguardar', 'observar', 'aproximar'):
            imagem = self.portais.ultima_imagem
            if imagem is None or agora - imagem > 1.0:
                pendencias.append(self.portais.topico_imagem)
        if self.localizacao is not None and self.localizacao.motivo_espera:
            pendencias.insert(0, self.localizacao.motivo_espera)
        return pendencias

    def informar_status(self, mensagem):
        self.portais.estado = self.robot_state
        self.portais.status = mensagem
        agora = time.monotonic()
        mudou = mensagem != self.ultimo_status_log
        if (self.robot_state != self.ultimo_estado_log
                or (mudou and agora - self.ultimo_aviso >= 1.0)
                or agora - self.ultimo_aviso >= 5.0):
            self.get_logger().info(mensagem)
            self.ultimo_estado_log = self.robot_state
            self.ultimo_status_log = mensagem
            self.ultimo_aviso = agora

    def reset(self):
        self.entrada = self.pose_saida = None
        self.pose_observacao_saida = None
        self.distancia_observacao_saida = math.inf
        self.mapeamento_concluido = False
        self.mapas_sem_fronteiras = 0
        self.ignorados.clear()
        self.visitados.clear()
        self.ultima_observacao = None
        self.ultima_tentativa_observacao = None
        self.retomar_destino = False
        self.mapa_verificado = None
        self.resultado = None
        self.sucesso = False
        self.perdeu_saida = None
        self.ultimo_erro_saida = 0.0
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
        if self.retomar_destino:
            self.retomar_destino = False
            self.navegacao.reset(self.destino)
            self.robot_state = self.estado_retomada
            self.get_logger().info('Dados recebidos. Retomando o destino interrompido.')
        else:
            # O laser já observa 360 graus; começa avançando pelo espaço mapeado.
            self.mapa_verificado = None
            self.robot_state = 'escolher'

    def iniciar_observacao(self, forcar=False):
        referencia = self.ultima_observacao or self.entrada
        distancia = math.hypot(self.pose[0] - referencia[0], self.pose[1] - referencia[1])
        self.mapa_verificado = None
        if not forcar and distancia < self.distancia_observacao:
            self.robot_state = 'escolher'
            return
        self.giro = 0.0
        self.ultima_tentativa_observacao = self.pose[:2]
        self.robot_state = 'observar'

    def observar(self):
        if self.menor_distancia <= self.raio_robo:
            self.ultima_tentativa_observacao = self.pose[:2]
            self.mapa_verificado = None
            self.robot_state = 'escolher'
            self.get_logger().info('Varredura interrompida por obstáculo próximo. Buscando outro destino seguro.')
            return
        # Uma primeira leitura da saída já pausa o giro para confirmar a tag.
        if self.portais.tags_atuais().get(self.portais.id_saida) is not None:
            if not self.mapear_tudo or self.mapeamento_concluido:
                return
            if self.pose_observacao_saida is None:
                tag = self.portais.obter(self.portais.id_saida)
                if tag is not None:
                    erro = self.portais.erro_horizontal(tag)
                    if erro is not None and self.menor_distancia > self.raio_robo:
                        self.twist.angular.z = float(np.clip(0.7 * erro, -self.vel_angular, self.vel_angular))
                return
        if self.giro >= 2.0 * math.pi:
            self.ultima_observacao = self.pose[:2]
            self.mapa_verificado = None
            self.robot_state = 'escolher'
        else:
            self.twist.angular.z = self.vel_angular

    def escolher(self):
        if self.mapa_verificado == self.ultimo_mapa:
            return
        self.mapa_verificado = self.ultimo_mapa
        agora = self.agora()
        self.ignorados = [p for p in self.ignorados if p[2] > agora]
        self.destino = self.planejador.escolher(
            self.pose, [p[:2] for p in self.ignorados], self.visitados,
            folga_atual=self.menor_distancia,
        )
        if self.destino is None:
            self.motivo_busca = self.planejador.motivo_sem_alvo
            if (self.ultima_tentativa_observacao is None
                    or math.dist(self.pose[:2], self.ultima_tentativa_observacao) >= 0.4):
                # Uma varredura neste lugar; esperar outro mapa não reinicia o giro.
                self.mapas_sem_fronteiras = 0
                self.iniciar_observacao(forcar=True)
            else:
                self.robot_state = 'aguardar_fronteira'
                if (self.mapear_tudo and self.pose_observacao_saida is not None
                        and self.planejador.inicio_acessivel and not self.ignorados):
                    self.mapas_sem_fronteiras += 1
                    if self.mapas_sem_fronteiras >= 3:
                        self.mapeamento_concluido = True
                        self.destino = self.pose_observacao_saida
                        self.navegacao.reset(self.destino)
                        self.inicio_destino = agora
                        self.robot_state = 'voltar_saida'
                        self.get_logger().info('Fronteiras acessíveis esgotadas. Retornando à saída observada.')
                else:
                    self.mapas_sem_fronteiras = 0
            return
        self.mapas_sem_fronteiras = 0
        self.navegacao.reset(self.destino)
        self.inicio_destino = agora
        self.pose_inicio_destino = self.pose[:2]
        self.robot_state = 'navegar'
        distancia = math.dist(self.pose[:2], self.destino[:2])
        self.get_logger().info(
            f'Nova fronteira: x={self.destino[0]:.2f}, y={self.destino[1]:.2f} m; '
            f'deslocamento previsto: {distancia:.2f} m.'
        )

    def aguardar_fronteira(self):
        if self.ultimo_mapa != self.mapa_verificado:
            self.escolher()

    def navegar(self):
        if self.navegacao.robot_state == 'done':
            avancou = math.dist(self.pose[:2], self.pose_inicio_destino)
            if self.navegacao.sucesso and avancou >= 0.10:
                self.visitados.append(self.destino[:2])
                self.get_logger().info(
                    f'Fronteira alcançada. Avanço: {avancou:.2f} m; '
                    f'distância da entrada: {math.dist(self.pose[:2], self.entrada[:2]):.2f} m.'
                )
                self.iniciar_observacao()
            else:
                self.ignorados.append((*self.destino[:2], self.agora() + 60.0))
                self.get_logger().info('Destino sem avanço ou indisponível. Escolhendo outra fronteira.')
                self.mapa_verificado = None
                self.robot_state = 'escolher'
        elif self.agora() - self.inicio_destino > self.timeout_destino:
            self.ignorados.append((*self.destino[:2], self.agora() + 60.0))
            self.iniciar_cancelamento('escolher')

    def iniciar_cancelamento(self, proximo_estado):
        self.proximo_estado = proximo_estado
        self.navegacao.stop()
        self.robot_state = 'cancelar'

    def voltar_saida(self):
        if self.navegacao.robot_state == 'done':
            self.perdeu_saida = None
            self.robot_state = 'aproximar'
        elif self.agora() - self.inicio_destino > self.timeout_destino:
            self.iniciar_cancelamento('aproximar')

    def registrar_saida(self):
        tag = self.portais.obter(self.portais.id_saida)
        if tag is None:
            return
        erro = self.portais.erro_horizontal(tag)
        if (erro is not None and abs(erro) < 0.1
                and self.portais.idade_tag(self.portais.id_saida) <= 0.35
                and tag.distance < self.distancia_observacao_saida - 0.05):
            primeira = self.pose_observacao_saida is None
            self.pose_observacao_saida = self.pose
            self.distancia_observacao_saida = float(tag.distance)
            self.atualizar_mapa()
            if primeira:
                self.get_logger().info(
                    f'Tag de saída {self.portais.id_saida} registrada a {tag.distance:.2f} m. '
                    + ('Continuando o mapeamento das fronteiras restantes.' if self.mapear_tudo
                       else 'Interrompendo a exploração para alcançar a saída.')
                )

    def cancelar(self):
        if self.navegacao.robot_state == 'done':
            self.robot_state = self.proximo_estado

    def aproximar(self):
        tag = self.portais.obter(self.portais.id_saida)
        if tag is None:
            if self.perdeu_saida is None:
                self.perdeu_saida = self.agora()
            tempo = self.agora() - self.perdeu_saida
            if tempo > 4.0:
                self.iniciar_observacao(forcar=True)
            elif self.menor_distancia > self.raio_robo:
                sentido = 1.0 if self.ultimo_erro_saida >= 0.0 else -1.0
                self.twist.angular.z = 0.15 * sentido * (1.0 if tempo < 2.0 else -1.0)
            return
        self.perdeu_saida = None
        # A memória estabiliza o alvo; avançar exige uma medição recente.
        if self.portais.idade_tag(self.portais.id_saida) > 0.35:
            return
        erro = self.portais.erro_horizontal(tag)
        if erro is None:
            return
        self.ultimo_erro_saida = erro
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
                self.retomar_destino = self.robot_state in ('navegar', 'voltar_saida')
                self.estado_retomada = self.robot_state
                self.iniciar_cancelamento('aguardar')
            else:
                self.cmd_pub.publish(self.twist)
            return

        if self.entrada is not None:
            self.registrar_saida()
        if (self.entrada is not None and (not self.mapear_tudo or self.mapeamento_concluido)
                and self.robot_state in ('observar', 'escolher', 'navegar', 'aguardar_fronteira', 'voltar_saida')
                and self.portais.obter(self.portais.id_saida) is not None):
            self.iniciar_cancelamento('aproximar')

        self.state_machine[self.robot_state]()
        mensagem = self.motivo_busca if self.robot_state == 'aguardar_fronteira' else f'Estado: {self.robot_state}'
        self.informar_status(mensagem)
        # Aguarda o fim do Nav2 antes de assumir o controle da aproximação.
        if self.navegacao.robot_state == 'done':
            self.cmd_pub.publish(self.twist)
