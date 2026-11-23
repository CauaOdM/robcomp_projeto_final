from copy import deepcopy
import math

import cv2
from action_msgs.msg import GoalStatus
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
import rclpy

if __package__:
    from .missao_1 import ClienteNavegacao
    from .missao_2 import ColetaCreeper
else:
    from missao_1 import ClienteNavegacao
    from missao_2 import ColetaCreeper


class Missao3(Node):
    def __init__(self):
        super().__init__('missao3_node')

        self.estado = 'aguardar_entrada'
        self.etapa_nav = None
        self.goal_nav = None
        self.coleta_iniciada = False
        self.aviso_nav2 = False
        self.aviso_localizacao = False

        self.x_entrada = None
        self.y_entrada = None
        self.robo_x = None
        self.robo_y = None
        self.raio_parada = 0.30

        self.bridge = CvBridge()
        self.twist = Twist()
        self.centro_faixa = None
        self.erro_lateral = None
        self.meia_largura = None
        self.velocidade_linha = 0.22
        self.kp = -0.15
        self.velocidade_busca = -0.4

        self.state_machine = {
            'aguardar_entrada': self.aguardar_goal,
            'aguardar_localizacao': self.aguardar_localizacao,
            'seguir_linha': self.seguir_linha,
            'procurar_linha': self.procurar_linha,
            'aguardar_creeper': self.aguardar_goal,
            'aguardar_nav2': self.aguardar_nav2,
            'navegando': self.navegando,
            'pegando': self.controlar_coleta,
            'aguardar_saida': self.aguardar_goal,
            'done': self.done,
            'erro': self.erro,
        }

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
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.receber_pose,
            10,
        )
        self.create_subscription(
            PoseStamped,
            '/missao3/goal_pose',
            self.receber_goal_rviz,
            10,
        )

        self.navegacao = ClienteNavegacao(self)
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.coleta_creeper = ColetaCreeper()
        self.timer = self.create_timer(0.1, self.control)

        self.get_logger().info(
            'Missao 3 pronta. No RViz2, publique em /missao3/goal_pose: '
            '1) entrada do labirinto; 2) ponto perto do creeper; 3) saida.'
        )

    def receber_pose(self, msg: PoseWithCovarianceStamped):
        self.robo_x = msg.pose.pose.position.x
        self.robo_y = msg.pose.pose.position.y

    def receber_goal_rviz(self, msg: PoseStamped):
        if msg.header.frame_id != 'map':
            self.get_logger().error(
                'Os goals do RViz2 precisam estar no frame map.'
            )
            self.estado = 'erro'
            return

        if self.estado == 'aguardar_entrada':
            self.x_entrada = msg.pose.position.x
            self.y_entrada = msg.pose.position.y
            self.estado = 'aguardar_localizacao'
            self.get_logger().info(
                f'Entrada definida em ({self.x_entrada:.2f}, '
                f'{self.y_entrada:.2f}).'
            )
        elif self.estado == 'aguardar_creeper':
            self.etapa_nav = 'creeper'
            self.goal_nav = deepcopy(msg)
            self.estado = 'aguardar_nav2'
            self.aviso_nav2 = False
            self.get_logger().info('Goal perto do creeper recebido.')
        elif self.estado == 'aguardar_saida':
            self.etapa_nav = 'saida'
            self.goal_nav = deepcopy(msg)
            self.estado = 'aguardar_nav2'
            self.aviso_nav2 = False
            self.get_logger().info('Goal da saida recebido.')

    def aguardar_goal(self):
        self.twist = Twist()

    def aguardar_localizacao(self):
        if self.robo_x is None or self.robo_y is None:
            if not self.aviso_localizacao:
                self.get_logger().info('Aguardando a localizacao do robo em /amcl_pose.')
                self.aviso_localizacao = True
            self.twist = Twist()
            return

        self.aviso_localizacao = False
        self.get_logger().info('Seguindo a linha ate a entrada do labirinto.')
        self.estado = 'seguir_linha'

    def seguir_linha(self):
        distancia = math.hypot(
            self.x_entrada - self.robo_x,
            self.y_entrada - self.robo_y,
        )
        if distancia <= self.raio_parada:
            self.twist = Twist()
            self.cmd_vel_pub.publish(self.twist)
            self.estado = 'aguardar_creeper'
            self.get_logger().info(
                'Entrada alcancada. Marque agora um goal perto do creeper.'
            )
            return

        if self.erro_lateral is None:
            self.twist = Twist()
            self.estado = 'procurar_linha'
            return

        self.twist.linear.x = self.velocidade_linha
        self.twist.angular.z = max(
            -0.5,
            min(0.5, self.kp * self.erro_lateral),
        )

    def procurar_linha(self):
        if self.erro_lateral is not None:
            self.estado = 'seguir_linha'
            self.seguir_linha()
            return

        self.twist = Twist()
        self.twist.angular.z = self.velocidade_busca

    def encontrar_faixa(self, imagem):
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        imagem_hsv = cv2.cvtColor(imagem.copy(), cv2.COLOR_BGR2HSV)
        mascara_amarela = cv2.inRange(
            imagem_hsv,
            (16, 50, 50),
            (33, 255, 255),
        )
        mascara_amarela = cv2.morphologyEx(
            mascara_amarela,
            cv2.MORPH_OPEN,
            kernel,
        )
        mascara_amarela = cv2.morphologyEx(
            mascara_amarela,
            cv2.MORPH_CLOSE,
            kernel,
        )

        contornos, _ = cv2.findContours(
            mascara_amarela,
            cv2.RETR_CCOMP,
            cv2.CHAIN_APPROX_NONE,
        )
        if not contornos:
            return None

        faixa_maior = max(contornos, key=cv2.contourArea)
        if cv2.contourArea(faixa_maior) < 800:
            return None

        momentos = cv2.moments(faixa_maior)
        if momentos['m00'] == 0:
            return None

        return int(momentos['m10'] / momentos['m00'])

    def receber_imagem(self, msg: CompressedImage):
        imagem = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')
        metade_altura = imagem.shape[0] // 2
        base_imagem = imagem[metade_altura:]
        self.meia_largura = base_imagem.shape[1] // 2
        self.centro_faixa = self.encontrar_faixa(base_imagem)

        if self.centro_faixa is None or self.meia_largura == 0:
            self.erro_lateral = None
            return

        self.erro_lateral = (
            self.centro_faixa - self.meia_largura
        ) / self.meia_largura

    def aguardar_nav2(self):
        if not self.navegacao.servidor_pronto():
            if not self.aviso_nav2:
                self.get_logger().info('Aguardando o servidor de navegacao do Nav2.')
                self.aviso_nav2 = True
            return

        self.estado = 'navegando'
        self.get_logger().info(f'Nav2 navegando ate {self.etapa_nav}.')
        self.navegacao.enviar(self.goal_nav, self.resultado_nav)

    def resultado_nav(self, sucesso, status):
        if not sucesso:
            if status == GoalStatus.STATUS_CANCELED:
                self.get_logger().warning('Navegacao cancelada.')
            else:
                self.get_logger().error(
                    f'Nav2 nao concluiu a navegacao. Status: {status}'
                )
            self.estado = 'erro'
            return

        if self.etapa_nav == 'creeper':
            self.get_logger().info(
                'Cheguei perto do creeper. Iniciando a coleta com a garra.'
            )
            self.coleta_iniciada = False
            self.estado = 'pegando'
            return

        self.get_logger().info(
            'MISSAO 3 CONCLUIDA: creeper levado ate a saida.'
        )
        self.estado = 'done'

    def controlar_coleta(self):
        if not self.coleta_iniciada:
            self.coleta_creeper.reset()
            self.coleta_iniciada = True
            return

        if self.coleta_creeper.robot_state == 'done':
            self.get_logger().info(
                'Creeper coletado. Marque agora a saida no RViz2.'
            )
            self.estado = 'aguardar_saida'

    def navegando(self):
        pass

    def done(self):
        self.twist = Twist()

    def erro(self):
        self.twist = Twist()
        self.cmd_vel_pub.publish(self.twist)

    def control(self):
        self.state_machine[self.estado]()

        if self.estado in ('seguir_linha', 'procurar_linha'):
            self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    rclpy.init(args=args)
    node = Missao3()

    while rclpy.ok() and node.estado not in ('done', 'erro'):
        rclpy.spin_once(node, timeout_sec=0.1)

        if node.estado == 'pegando':
            rclpy.spin_once(node.coleta_creeper, timeout_sec=0.05)

    node.coleta_creeper.destroy_node()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
