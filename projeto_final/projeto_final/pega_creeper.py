"""Coleta de um creeper identificado por AprilTag, usando camera e laser."""

import math

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from robcomp_interfaces.msg import TaginfoArray
from robcomp_util.garra import Garra
from sensor_msgs.msg import CompressedImage, LaserScan


class PegaCreeper(Node, Garra):
    def __init__(self):
        Node.__init__(self, 'pega_creeper_node')
        Garra.__init__(self)

        self.declare_parameter('id_tag', -1)
        self.declare_parameter('mostrar_imagem', False)
        self.declare_parameter('distancia_captura_m', 0.27)
        self.declare_parameter('tempo_aproximacao_final_s', 0.5)
        self.declare_parameter('tempo_limite_coleta_s', 90.0)
        self.id_configurado = self.get_parameter('id_tag').value
        self.mostrar_imagem = self.get_parameter('mostrar_imagem').value
        self.distancia_captura_m = self.get_parameter('distancia_captura_m').value
        self.tempo_final = self.get_parameter('tempo_aproximacao_final_s').value
        self.tempo_limite = self.get_parameter('tempo_limite_coleta_s').value
        if (
            self.id_configurado < -1
            or not math.isfinite(self.distancia_captura_m)
            or self.distancia_captura_m <= 0.12
            or not math.isfinite(self.tempo_final)
            or self.tempo_final < 0.0
            or not math.isfinite(self.tempo_limite)
            or self.tempo_limite <= 0.0
        ):
            raise ValueError('Parametros de coleta invalidos.')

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
            CompressedImage, '/camera/image_raw/compressed',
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
        self.robot_state = 'alinhar'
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
        self.timer.reset()
        self.get_logger().info('PegaCreeper iniciado; aguardando camera, tags e laser.')

    def receber_tags(self, msg: TaginfoArray):
        if self.robot_state in ('done', 'erro'):
            return
        self.tags_visiveis = msg.tags
        self.instante_tags = self.agora()

    def receber_laser(self, msg: LaserScan):
        if self.robot_state in ('done', 'erro'):
            return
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

    def receber_imagem(self, msg: CompressedImage):
        if self.robot_state in ('done', 'erro') or not msg.data:
            return
        imagem = self.leitor_imagem.compressed_imgmsg_to_cv2(msg, 'bgr8')
        self.centro_imagem = imagem.shape[1] / 2.0
        self.altura_imagem = imagem.shape[0]
        self.instante_imagem = self.agora()

        if self.mostrar_imagem:
            if self.recente(self.instante_tags):
                for tag in self.tags_visiveis:
                    if tag.id == self.id_alvo:
                        centro = (int(tag.center.x), int(tag.center.y))
                        cv2.circle(imagem, centro, 7, (0, 255, 0), 2)
                        cv2.putText(
                            imagem, f'ID {tag.id}: {tag.distance:.2f} m',
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                            0.7, (0, 255, 0), 2,
                        )
            cv2.imshow(self.nome_janela, imagem)
            cv2.waitKey(1)
            self.janela_aberta = True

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
        if self.distancia_frontal_m <= 0.12:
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
            self.controla_garra('baixo')
            self.garra_abaixada = True
        elif not self.garra_aberta:
            self.controla_garra('abrir')
            self.garra_aberta = True
            self.robot_state = 'aproximar_final'

    def aproximar_final(self):
        if self.inicio_aproximacao_final is None:
            self.inicio_aproximacao_final = self.agora()
        if self.agora() - self.inicio_aproximacao_final >= self.tempo_final:
            self.robot_state = 'pegar'
            return
        if self.distancia_frontal_m <= 0.12:
            self.falhar('Obstaculo muito proximo no avanco final.')
            return
        # Avanco curto e limitado, mesmo se a tag sair do campo da camera.
        self.twist.linear.x = self.velocidade_frente

    def fechar_garra_no_creeper(self):
        self.parar_robo()
        if not self.garra_fechada:
            self.controla_garra('fechar')
            self.garra_fechada = True
        elif not self.garra_levantada:
            self.controla_garra('cima')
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
                    self.get_logger().warning('Aguardando dados atuais da camera, tags e laser.')
                    self.aviso_sensores = True
                self.parar_robo()
                return
            self.aviso_sensores = False
            if self.robot_state != 'aproximar_final':
                self.atualizar_alvo()

        self.state_machine[self.robot_state]()
        self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    rclpy.init(args=args)
    no_pega = PegaCreeper()
    no_pega.reset()
    while rclpy.ok() and no_pega.robot_state not in ('done', 'erro'):
        rclpy.spin_once(no_pega, timeout_sec=0.1)
    no_pega.encerrar()
    no_pega.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
