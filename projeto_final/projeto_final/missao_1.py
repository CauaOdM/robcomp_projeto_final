from copy import deepcopy

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
import rclpy


class ClienteNavegacao:
    """Cliente Nav2 reutilizado pelas missoes seguintes."""

    def __init__(self, no):
        self.no = no
        self.cliente = ActionClient(no, NavigateToPose, 'navigate_to_pose')
        self.goal_handle = None
        self.callback_final = None
        self.estado = 'pronto'

    def servidor_pronto(self):
        return self.cliente.server_is_ready()

    def enviar(self, destino: PoseStamped, callback_final):
        objetivo = NavigateToPose.Goal()
        objetivo.pose = deepcopy(destino)
        objetivo.pose.header.stamp = self.no.get_clock().now().to_msg()

        self.callback_final = callback_final
        self.estado = 'enviando'
        futuro = self.cliente.send_goal_async(objetivo)
        futuro.add_done_callback(self.resposta_objetivo)

    def resposta_objetivo(self, futuro):
        self.goal_handle = futuro.result()

        if not self.goal_handle.accepted:
            self.estado = 'erro'
            self.callback_final(False, None)
            return

        self.estado = 'navegando'
        futuro_resultado = self.goal_handle.get_result_async()
        futuro_resultado.add_done_callback(self.resultado_objetivo)

    def resultado_objetivo(self, futuro):
        status = futuro.result().status
        sucesso = status == GoalStatus.STATUS_SUCCEEDED
        self.estado = 'done' if sucesso else 'erro'
        self.callback_final(sucesso, status)


class Missao1(Node):
    def __init__(self):
        super().__init__('missao1_node')

        self.destino = None
        self.estado = 'aguardar_destino'
        self.aviso_nav2 = False
        self.navegacao = ClienteNavegacao(self)

        self.destino_sub = self.create_subscription(
            PoseStamped,
            '/missao1/goal_pose',
            self.receber_destino,
            10,
        )

        self.timer = self.create_timer(0.1, self.control)
        self.get_logger().info(
            'Missao 1 pronta. Localize o robo no RViz2 e marque a saida '
            'com 2D Goal Pose em /missao1/goal_pose.'
        )

    def receber_destino(self, msg: PoseStamped):
        if self.estado != 'aguardar_destino':
            return

        self.destino = deepcopy(msg)
        self.estado = 'aguardar_nav2'
        self.get_logger().info(
            f'Destino recebido: ({self.destino.pose.position.x:.2f}, '
            f'{self.destino.pose.position.y:.2f}) no frame '
            f'{self.destino.header.frame_id}.'
        )

    def finalizou_navegacao(self, sucesso, status):
        if sucesso:
            self.get_logger().info('MISSAO 1 CONCLUIDA: robo chegou a saida.')
            self.estado = 'done'
            return

        if status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warning('Navegacao cancelada.')
        else:
            self.get_logger().error(f'Nav2 nao concluiu o goal. Status: {status}')
        self.estado = 'erro'

    def control(self):
        if self.estado != 'aguardar_nav2':
            return

        if not self.navegacao.servidor_pronto():
            if not self.aviso_nav2:
                self.get_logger().info('Aguardando o servidor de navegacao do Nav2...')
                self.aviso_nav2 = True
            return

        self.aviso_nav2 = False
        self.estado = 'navegando'
        self.get_logger().info('Enviando o destino para o Nav2.')
        self.navegacao.enviar(self.destino, self.finalizou_navegacao)


def main(args=None):
    rclpy.init(args=args)
    node = Missao1()

    while rclpy.ok() and node.estado not in ('done', 'erro'):
        rclpy.spin_once(node, timeout_sec=0.1)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
