"""Coleta de um creeper identificado por AprilTag, usando camera e laser."""

import math
import os

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from robcomp_interfaces.msg import TaginfoArray
from robcomp_util.garra import Garra
from sensor_msgs.msg import CompressedImage, Image, LaserScan


class PegaCreeper(Node, Garra):
    def __init__(self, teste_garra=False):
        Node.__init__(self, 'pega_creeper_node')
        Garra.__init__(self)

        self.declare_parameter('id_tag', -1)
        self.declare_parameter('mostrar_imagem', True)
        self.declare_parameter('imagem_comprimida', True)
        self.declare_parameter('topico_camera', '')
        self.declare_parameter('distancia_captura_m', 0.27)
        self.declare_parameter('distancia_minima_laser_m', 0.12)
        self.declare_parameter('tempo_aproximacao_final_s', 0.5)
        self.declare_parameter('tempo_limite_coleta_s', 90.0)
        self.declare_parameter('tempo_limite_garra_s', 10.0)
        self.id_configurado = self.get_parameter('id_tag').value
        self.mostrar_imagem = self.get_parameter('mostrar_imagem').value
        self.imagem_comprimida = self.get_parameter('imagem_comprimida').value
        self.topico_camera = self.get_parameter('topico_camera').value or (
            '/camera/image_raw/compressed' if self.imagem_comprimida
            else '/camera/image_raw'
        )
        self.distancia_captura_m = self.get_parameter('distancia_captura_m').value
        self.distancia_minima_laser = self.get_parameter('distancia_minima_laser_m').value
        self.tempo_final = self.get_parameter('tempo_aproximacao_final_s').value
        self.tempo_limite = self.get_parameter('tempo_limite_coleta_s').value
        self.tempo_limite_garra = self.get_parameter('tempo_limite_garra_s').value
        self.teste_garra = teste_garra
        if (
            self.id_configurado < -1
            or not math.isfinite(self.distancia_captura_m)
            or self.distancia_captura_m <= 0.0
            or not math.isfinite(self.distancia_minima_laser)
            or self.distancia_minima_laser <= 0.0
            or not math.isfinite(self.tempo_final)
            or self.tempo_final < 0.0
            or not math.isfinite(self.tempo_limite)
            or self.tempo_limite <= 0.0
            or not math.isfinite(self.tempo_limite_garra)
            or self.tempo_limite_garra <= 0.0
        ):
            raise ValueError('Parametros de coleta invalidos.')

        if self.mostrar_imagem and not (
            os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')
        ):
            self.get_logger().warning(
                'Sem DISPLAY/WAYLAND_DISPLAY: janela da camera desativada. '
                'Execute em um terminal do computador com interface grafica.'
            )
            self.mostrar_imagem = False

        self.robot_state = 'done'
        self.sucesso = False
        self.motivo_falha = None
        self.state_machine = {
            'alinhar': self.alinhar_com_creeper,
            'aproximar': self.aproximar_do_creeper,
            'preparar_garra': self.preparar_garra,
            'aproximar_final': self.aproximar_final,
            'pegar': self.fechar_garra_no_creeper,
            'stop': self.parar,
        }
        self.leitor_imagem = CvBridge()
        self.twist = Twist()
        self.tags_visiveis = []
        self.centro_imagem = None
        self.altura_imagem = None
        self.instante_imagem = None
        self.instante_tags = None
        self.instante_laser = None
        self.distancia_frontal_m = None
        self.id_alvo = None
        self.erro_horizontal = None
        self.distancia_creeper_m = None
        self.ultimo_alvo = None
        self.ultimo_erro = None
        self.ultima_distancia = None
        self.inicio_coleta = None
        self.inicio_aproximacao_final = None
        self.garra_abaixada = False
        self.garra_aberta = False
        self.garra_fechada = False
        self.garra_levantada = False
        self.aviso_sensores = False
        self.inicio_espera_garra = None
        self.ultimo_diagnostico = None
        self.ganho_giro = -0.8
        self.velocidade_frente = 0.08
        self.limite_angular = 0.5
        self.tolerancia_centro = 0.05
        self.validade_sensores = 1.0
        self.nome_janela = 'PegaCreeper'
        self.janela_aberta = False

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        sensor_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.create_subscription(
            CompressedImage if self.imagem_comprimida else Image, self.topico_camera,
            self.receber_imagem, sensor_qos,
        )
        self.create_subscription(
            TaginfoArray, '/tag_list', self.receber_tags, sensor_qos,
        )
        # A assinatura direta evita o spin_once bloqueante do mixin Laser local
        # e permite conferir a idade e os angulos de cada leitura.
        self.create_subscription(
            LaserScan, '/scan', self.receber_laser, sensor_qos,
        )
        self.timer = self.create_timer(0.1, self.control)
        self.timer.cancel()
        self.timer_diagnostico = self.create_timer(2.0, self.diagnosticar)
        self.get_logger().info(
            f'Camera: {self.topico_camera}; janela '
            f'{"ligada" if self.mostrar_imagem else "desligada"}. '
            'A visualizacao funciona tambem enquanto aguarda os destinos.'
        )

    def agora(self):
        return self.get_clock().now().nanoseconds / 1_000_000_000

    def recente(self, instante, limite=None):
        if limite is None:
            limite = self.validade_sensores
        return (
            instante is not None
            and 0.0 <= self.agora() - instante <= limite
        )

    def reset(self):
        self.parar_robo()
        self.robot_state = 'preparar_garra' if self.teste_garra else 'alinhar'
        self.sucesso = False
        self.motivo_falha = None
        self.id_alvo = None if self.id_configurado == -1 else self.id_configurado
        self.tags_visiveis = []
        self.centro_imagem = None
        self.altura_imagem = None
        self.instante_imagem = None
        self.instante_tags = None
        self.instante_laser = None
        self.distancia_frontal_m = None
        self.erro_horizontal = None
        self.distancia_creeper_m = None
        self.ultimo_alvo = None
        self.ultimo_erro = None
        self.ultima_distancia = None
        self.inicio_coleta = self.agora()
        self.inicio_aproximacao_final = None
        self.garra_abaixada = False
        self.garra_aberta = False
        self.garra_fechada = False
        self.garra_levantada = False
        self.aviso_sensores = False
        self.inicio_espera_garra = None
        self.timer.reset()
        self.get_logger().info(
            'Teste da garra: baixar, abrir, fechar e levantar, sem deslocar a base.'
            if self.teste_garra else
            'PegaCreeper iniciado; aguardando camera, tags, laser e controladores da garra.'
        )

    def receber_tags(self, msg: TaginfoArray):
        self.tags_visiveis = msg.tags
        self.instante_tags = self.agora()

    def receber_laser(self, msg: LaserScan):
        frontais = []
        for indice, distancia in enumerate(msg.ranges):
            angulo = msg.angle_min + indice * msg.angle_increment
            angulo = math.atan2(math.sin(angulo), math.cos(angulo))
            if abs(angulo) <= math.radians(5):
                if math.isfinite(distancia) and (
                    distancia > 0.0
                    and msg.range_min <= distancia <= msg.range_max
                ):
                    frontais.append(distancia)
                elif distancia == math.inf:
                    frontais.append(distancia)
        self.distancia_frontal_m = min(frontais) if frontais else None
        self.instante_laser = self.agora()

    def receber_imagem(self, msg):
        if not msg.data:
            return
        imagem = (
            self.leitor_imagem.compressed_imgmsg_to_cv2(msg, 'bgr8')
            if self.imagem_comprimida
            else self.leitor_imagem.imgmsg_to_cv2(msg, 'bgr8')
        )
        self.centro_imagem = imagem.shape[1] / 2.0
        self.altura_imagem = imagem.shape[0]
        self.instante_imagem = self.agora()

        if self.mostrar_imagem:
            altura, largura = imagem.shape[:2]
            centro_x = int(self.centro_imagem)
            cv2.line(imagem, (centro_x, 0), (centro_x, altura - 1), (0, 255, 255), 1)
            cv2.putText(
                imagem, f'Coleta: {self.robot_state}', (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2,
            )
            if self.recente(self.instante_tags):
                for tag in self.tags_visiveis:
                    if 0 <= tag.center.x < largura and 0 <= tag.center.y < altura:
                        centro = (int(tag.center.x), int(tag.center.y))
                        cor = (0, 255, 0) if tag.id == self.id_alvo else (255, 200, 0)
                        cv2.circle(imagem, centro, 7, cor, 2)
                        cv2.putText(
                            imagem, f'ID {tag.id}: {tag.distance:.2f} m',
                            (max(0, centro[0] - 50), max(45, centro[1] - 12)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, cor, 2,
                        )
            cv2.imshow(self.nome_janela, imagem)
            cv2.waitKey(1)
            self.janela_aberta = True

    def topicos_garra_ausentes(self):
        return [
            pub.topic_name for pub in (self.ombro_pub, self.garra_pub)
            if pub.get_subscription_count() == 0
        ]

    def diagnosticar(self):
        faltas = []
        if not self.teste_garra:
            for nome, instante in (
                (self.topico_camera, self.instante_imagem),
                ('/tag_list', self.instante_tags),
                ('/scan', self.instante_laser),
            ):
                if not self.recente(instante):
                    faltas.append(f'{nome} sem dados atuais')
            if self.recente(self.instante_laser) and self.distancia_frontal_m is None:
                faltas.append('/scan sem medida frontal valida')
        for topico in self.topicos_garra_ausentes():
            faltas.append(f'{topico} sem controlador assinante')
        diagnostico = '; '.join(faltas)
        if diagnostico != self.ultimo_diagnostico:
            if diagnostico:
                self.get_logger().warning(f'Verifique a infraestrutura do robo: {diagnostico}.')
            else:
                self.get_logger().info('Sensores e assinantes dos comandos da garra presentes.')
            self.ultimo_diagnostico = diagnostico

    def aguardar_garra(self):
        ausentes = self.topicos_garra_ausentes()
        if not ausentes:
            self.inicio_espera_garra = None
            return False
        self.parar_robo()
        if self.inicio_espera_garra is None:
            self.inicio_espera_garra = self.agora()
            self.get_logger().warning(
                f'Aguardando controladores da garra: {", ".join(ausentes)}. '
                'Confira os drivers do robo e os remapeamentos dos topicos.'
            )
        if self.agora() - self.inicio_espera_garra >= self.tempo_limite_garra:
            self.falhar(f'Garra sem controlador assinante: {", ".join(ausentes)}.')
        return True

    def comandar_garra(self, comando):
        self.parar_robo()
        self.get_logger().info(f'Garra: {comando}.')
        self.controla_garra(comando)

    def atualizar_alvo(self):
        self.erro_horizontal = None
        self.distancia_creeper_m = None
        candidatas = [
            tag for tag in self.tags_visiveis
            if 0.0 <= tag.center.x < 2.0 * self.centro_imagem
            and 0.0 <= tag.center.y < self.altura_imagem
            and (
                tag.id == self.id_alvo if self.id_alvo is not None
                else 0 <= tag.id < 100
            )
        ]
        if candidatas:
            tag = min(candidatas, key=lambda tag: abs(tag.center.x - self.centro_imagem))
            if self.id_alvo is None:
                self.id_alvo = tag.id
                self.get_logger().info(f'Creeper selecionado: tag {self.id_alvo}.')
            self.erro_horizontal = (tag.center.x - self.centro_imagem) / self.centro_imagem
            if math.isfinite(tag.distance) and tag.distance > 0.0:
                # Taginfo.distance ja vem em metros; nao depende da cor do corpo.
                self.distancia_creeper_m = tag.distance
            self.ultimo_alvo = self.instante_tags
            self.ultimo_erro = self.erro_horizontal
            self.ultima_distancia = self.distancia_creeper_m
        elif (
            self.robot_state == 'aproximar'
            and self.recente(self.ultimo_alvo, limite=3.0)
            and self.ultima_distancia is not None
            and self.ultima_distancia <= self.distancia_captura_m + 0.15
            and abs(self.ultimo_erro) < self.tolerancia_centro
            and math.isfinite(self.distancia_frontal_m)
            and self.distancia_frontal_m <= self.ultima_distancia + 0.1
        ):
            # A tag pode sair por cima da imagem perto da garra. O laser so
            # assume por ate 3 s, apos uma deteccao proxima e alinhada do alvo.
            # A 0,08 m/s, isso permite percorrer os 15 cm restantes ate a garra.
            self.erro_horizontal = self.ultimo_erro
            self.distancia_creeper_m = self.distancia_frontal_m

    def alinhar_com_creeper(self):
        if self.erro_horizontal is None:
            self.twist.angular.z = 0.2
            return
        if abs(self.erro_horizontal) < self.tolerancia_centro:
            self.robot_state = 'aproximar'
            return
        giro = self.ganho_giro * self.erro_horizontal
        self.twist.angular.z = max(-self.limite_angular, min(self.limite_angular, giro))

    def aproximar_do_creeper(self):
        if (
            self.erro_horizontal is None
            or abs(self.erro_horizontal) >= self.tolerancia_centro
        ):
            self.robot_state = 'alinhar'
            return
        if self.distancia_creeper_m is None:
            return
        if self.distancia_frontal_m <= self.distancia_minima_laser:
            self.falhar('Obstaculo muito proximo durante a aproximacao.')
            return
        if self.distancia_creeper_m <= self.distancia_captura_m:
            self.robot_state = 'preparar_garra'
            return
        self.twist.linear.x = self.velocidade_frente
        self.twist.angular.z = self.ganho_giro * self.erro_horizontal

    def preparar_garra(self):
        # Garra.controla_garra usa sleep: envie a parada ANTES de chama-la.
        self.parar_robo()
        if not self.garra_abaixada:
            self.comandar_garra('baixo')
            self.garra_abaixada = True
        elif not self.garra_aberta:
            self.comandar_garra('abrir')
            self.garra_aberta = True
            self.robot_state = 'pegar' if self.teste_garra else 'aproximar_final'

    def aproximar_final(self):
        if self.inicio_aproximacao_final is None:
            self.inicio_aproximacao_final = self.agora()
        if self.agora() - self.inicio_aproximacao_final >= self.tempo_final:
            self.robot_state = 'pegar'
            return
        if self.distancia_frontal_m <= self.distancia_minima_laser:
            self.falhar('Obstaculo muito proximo no avanco final.')
            return
        # Avanco curto e limitado, mesmo se a tag sair do campo da camera.
        self.twist.linear.x = self.velocidade_frente

    def fechar_garra_no_creeper(self):
        self.parar_robo()
        if not self.garra_fechada:
            self.comandar_garra('fechar')
            self.garra_fechada = True
        elif not self.garra_levantada:
            self.comandar_garra('cima')
            self.garra_levantada = True
        if self.garra_fechada and self.garra_levantada:
            self.robot_state = 'stop'

    def parar_robo(self):
        self.twist = Twist()
        self.cmd_vel_pub.publish(self.twist)

    def encerrar(self):
        self.parar_robo()
        self.timer.cancel()
        if self.janela_aberta:
            cv2.destroyWindow(self.nome_janela)
            self.janela_aberta = False

    def falhar(self, motivo):
        self.sucesso = False
        self.motivo_falha = motivo
        self.robot_state = 'erro'
        self.encerrar()
        self.get_logger().error(motivo)

    def parar(self):
        self.encerrar()
        self.sucesso = True
        self.robot_state = 'done'
        self.get_logger().info('Sequencia de coleta concluida; creeper erguido.')

    def control(self):
        # Inativa durante a navegacao: nao disputa cmd_vel com o Nav2.
        if self.robot_state in ('done', 'erro'):
            return
        self.twist = Twist()
        if self.agora() - self.inicio_coleta >= self.tempo_limite:
            self.falhar('Tempo limite da coleta excedido.')
            return

        if self.aguardar_garra():
            return

        if self.robot_state in ('alinhar', 'aproximar', 'aproximar_final'):
            sensores_prontos = (
                self.recente(self.instante_imagem)
                and self.recente(self.instante_laser)
                and self.distancia_frontal_m is not None
                and self.centro_imagem is not None
                and self.centro_imagem > 0.0
                and (
                    self.robot_state == 'aproximar_final'
                    or self.recente(self.instante_tags)
                )
            )
            if not sensores_prontos:
                if self.inicio_aproximacao_final is not None:
                    self.falhar('Camera ou laser sem dados atuais no avanco final.')
                    return
                if not self.aviso_sensores:
                    self.diagnosticar()
                    self.aviso_sensores = True
                self.parar_robo()
                return
            self.aviso_sensores = False
            if self.robot_state != 'aproximar_final':
                self.atualizar_alvo()

        estado_anterior = self.robot_state
        self.state_machine[self.robot_state]()
        if self.robot_state != estado_anterior:
            self.get_logger().info(f'Coleta: {estado_anterior} -> {self.robot_state}.')
        self.cmd_vel_pub.publish(self.twist)


def executar(args=None, teste_garra=False):
    rclpy.init(args=args)
    no_pega = PegaCreeper(teste_garra=teste_garra)
    no_pega.reset()
    while rclpy.ok() and no_pega.robot_state not in ('done', 'erro'):
        rclpy.spin_once(no_pega, timeout_sec=0.1)
    no_pega.encerrar()
    no_pega.destroy_node()
    rclpy.shutdown()


def main(args=None):
    executar(args=args)


def main_teste_garra(args=None):
    executar(args=args, teste_garra=True)


if __name__ == '__main__':
    main()
