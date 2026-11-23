from copy import deepcopy

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from rclpy.node import Node
import rclpy

if __package__:
    from .missao_1 import ClienteNavegacao
    from .missao_2 import ColetaCreeper
    from .missao_3 import SeguidorFaixa
else:
    from missao_1 import ClienteNavegacao
    from missao_2 import ColetaCreeper
    from missao_3 import SeguidorFaixa


class Missao4(Node):
    def __init__(self):
        super().__init__('missao4_node')

        self.estado = 'aguardar_entrada'
        self.etapa_nav = None
        self.goal_nav = None
        self.goal_handle = None
        self.aviso_nav2 = False
        self.aviso_inicio = False
        self.coleta_iniciada = False
        self.seguidor_iniciado = False
        self.entrega_iniciada = False
        self.inicio_recuo = None

        self.x_inicio = None
        self.y_inicio = None
        self.robo_x = None
        self.robo_y = None
        self.x_entrada = None
        self.y_entrada = None
        self.raio_entrada = 0.30
        self.raio_inicio = 0.30

        self.state_machine = {
            'aguardar_entrada': self.aguardar_goal,
            'aguardar_localizacao': self.aguardar_localizacao,
            'seguir_entrada': self.seguir_entrada,
            'aguardar_creeper': self.aguardar_goal,
            'aguardar_nav2': self.aguardar_nav2,
            'navegando': self.navegando,
            'pegando': self.controlar_coleta,
            'aguardar_saida': self.aguardar_goal,
            'voltar_linha': self.voltar_linha,
            'entregar': self.entregar,
            'done': self.done,
            'erro': self.erro,
        }

        self.create_subscription(
            PoseWithCovarianceStamped,
            '/initialpose',
            self.receber_inicio,
            10,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.receber_pose,
            10,
        )
        self.create_subscription(
            PoseStamped,
            '/missao4/goal_pose',
            self.receber_goal_rviz,
            10,
        )

        self.navegacao = ClienteNavegacao(self)
        self.seguidor = SeguidorFaixa(self)
        self.coleta_creeper = ColetaCreeper()
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.control)

        self.get_logger().info(
            'Missao 4 pronta. No RViz2, publique 2D Pose Estimate para marcar '
            'a regiao inicial. Em /missao4/goal_pose, marque em sequencia: '
            'entrada, ponto perto do creeper e saida.'
        )

    def receber_inicio(self, msg: PoseWithCovarianceStamped):
        if self.estado not in ('aguardar_entrada', 'aguardar_localizacao'):
            return

        self.x_inicio = msg.pose.pose.position.x
        self.y_inicio = msg.pose.pose.position.y
        self.get_logger().info(
            f'Regiao inicial registrada em ({self.x_inicio:.2f}, '
            f'{self.y_inicio:.2f}).'
        )

    def receber_pose(self, msg: PoseWithCovarianceStamped):
        self.robo_x = msg.pose.pose.position.x
        self.robo_y = msg.pose.pose.position.y

    def receber_goal_rviz(self, msg: PoseStamped):
        if msg.header.frame_id != 'map':
            self.get_logger().error('Os goals do RViz2 precisam estar no frame map.')
            self.estado = 'erro'
            return

        if self.estado == 'aguardar_entrada':
            self.x_entrada = msg.pose.position.x
            self.y_entrada = msg.pose.position.y
            self.estado = 'aguardar_localizacao'
            self.get_logger().info('Ponto de parada na entrada recebido.')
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
        pass

    def aguardar_localizacao(self):
        if (
            self.x_inicio is None
            or self.y_inicio is None
            or self.robo_x is None
            or self.robo_y is None
        ):
            if not self.aviso_inicio:
                self.get_logger().info(
                    'Aguardando a pose inicial do RViz2 e a localizacao em /amcl_pose.'
                )
                self.aviso_inicio = True
            return

        self.aviso_inicio = False
        self.seguidor.reset(kp=-0.15)
        self.seguidor_iniciado = True
        self.estado = 'seguir_entrada'
        self.get_logger().info('Seguindo a linha da regiao inicial ate a entrada.')

    def seguir_entrada(self):
        distancia = ((self.x_entrada - self.robo_x) ** 2
                     + (self.y_entrada - self.robo_y) ** 2) ** 0.5
        if distancia <= self.raio_entrada:
            self.seguidor.stop()
            self.estado = 'aguardar_creeper'
            self.get_logger().info(
                'Entrada alcancada. Marque um goal perto do creeper.'
            )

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
                self.get_logger().error(f'Nav2 nao concluiu o goal. Status: {status}')
            self.estado = 'erro'
            return

        if self.etapa_nav == 'creeper':
            self.get_logger().info('Cheguei perto do creeper. Iniciando a coleta.')
            self.coleta_iniciada = False
            self.estado = 'pegando'
            return

        self.get_logger().info(
            'Cheguei a saida com o creeper. Comecando a seguir a linha de volta.'
        )
        self.seguidor.reset(kp=-0.30)
        self.estado = 'voltar_linha'

    def controlar_coleta(self):
        if not self.coleta_iniciada:
            self.coleta_creeper.reset()
            self.coleta_iniciada = True
            return

        if self.coleta_creeper.robot_state == 'done':
            self.get_logger().info('Creeper coletado. Marque a saida no RViz2.')
            self.estado = 'aguardar_saida'

    def voltar_linha(self):
        distancia = ((self.x_inicio - self.robo_x) ** 2
                     + (self.y_inicio - self.robo_y) ** 2) ** 0.5
        if distancia <= self.raio_inicio:
            self.seguidor.stop()
            self.estado = 'entregar'
            self.get_logger().info(
                f'Regiao inicial alcancada. Distancia: {distancia:.2f} m.'
            )

    def entregar(self):
        if not self.entrega_iniciada:
            self.cmd_vel_pub.publish(Twist())
            self.coleta_creeper.controla_garra('baixo')
            self.coleta_creeper.controla_garra('abrir')
            self.inicio_recuo = self.get_clock().now().nanoseconds / 1_000_000_000
            self.entrega_iniciada = True
            self.get_logger().info('Creeper colocado na regiao inicial.')

        tempo_recuo = (
            self.get_clock().now().nanoseconds / 1_000_000_000
            - self.inicio_recuo
        )
        if tempo_recuo <= 1.5:
            recuo = Twist()
            recuo.linear.x = -0.1
            self.cmd_vel_pub.publish(recuo)
            return

        self.cmd_vel_pub.publish(Twist())
        self.coleta_creeper.controla_garra('fechar')
        self.estado = 'done'
        self.get_logger().info('MISSAO 4 CONCLUIDA: creeper entregue na regiao inicial.')

    def navegando(self):
        pass

    def done(self):
        pass

    def erro(self):
        self.seguidor.stop()
        self.cmd_vel_pub.publish(Twist())

    def control(self):
        self.state_machine[self.estado]()


def main(args=None):
    rclpy.init(args=args)
    node = Missao4()

    while rclpy.ok() and node.estado not in ('done', 'erro'):
        rclpy.spin_once(node, timeout_sec=0.1)

        if node.estado == 'pegando':
            rclpy.spin_once(node.coleta_creeper, timeout_sec=0.05)

    node.coleta_creeper.destroy_node()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
