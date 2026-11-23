from copy import deepcopy

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
import rclpy

if __package__:
    from .missao_1 import ClienteNavegacao
    from .pega_creeper import PegaCreeper
else:
    from missao_1 import ClienteNavegacao
    from pega_creeper import PegaCreeper


class Missao2(Node):
    def __init__(self):
        super().__init__('missao2_node')

        self.estado = 'aguardar_creeper'
        self.etapa_navegacao = None
        self.destino = None
        self.aviso_nav2 = False
        self.coleta_iniciada = False

        # Reutiliza a navegacao da Missao 1 e a acao PegaCreeper do projeto.
        self.navegacao = ClienteNavegacao(self)
        self.pega_creeper = PegaCreeper()

        self.destino_sub = self.create_subscription(
            PoseStamped,
            '/missao2/goal_pose',
            self.receber_destino,
            10,
        )
        self.timer = self.create_timer(0.1, self.control)

        self.get_logger().info(
            'Missao 2 pronta. Marque primeiro um ponto perto do creeper em '
            '/missao2/goal_pose. Depois da coleta, marque a saida no mesmo topico.'
        )

    def receber_destino(self, msg: PoseStamped):
        if self.estado == 'aguardar_creeper':
            self.etapa_navegacao = 'creeper'
            self.estado = 'aguardar_nav2'
        elif self.estado == 'aguardar_saida':
            self.etapa_navegacao = 'saida'
            self.estado = 'aguardar_nav2'
        else:
            return

        self.destino = deepcopy(msg)
        nome_destino = 'perto do creeper' if self.etapa_navegacao == 'creeper' else 'saida'
        self.get_logger().info(
            f'Goal para {nome_destino} recebido no frame '
            f'{self.destino.header.frame_id}.'
        )

    def envia_goal(self):
        self.estado = 'navegando'
        self.get_logger().info(f'Usando a navegacao da Missao 1 para {self.etapa_navegacao}.')
        self.navegacao.enviar(self.destino, self.resultado_nav)

    def resultado_nav(self, sucesso, status):
        if not sucesso:
            if status == GoalStatus.STATUS_CANCELED:
                self.get_logger().warning('Navegacao cancelada.')
            else:
                self.get_logger().error(
                    f'Nav2 nao concluiu o goal. Status: {status}'
                )
            self.estado = 'erro'
            return

        if self.etapa_navegacao == 'creeper':
            self.get_logger().info('Cheguei perto do creeper. Acionando PegaCreeper.')
            self.coleta_iniciada = False
            self.estado = 'pegando'
            return

        self.get_logger().info(
            'MISSAO 2 CONCLUIDA: creeper transportado ate a saida.'
        )
        self.estado = 'done'

    def inicia_coleta(self):
        if not self.coleta_iniciada:
            self.pega_creeper.reset()
            self.coleta_iniciada = True
            self.get_logger().info('Acao PegaCreeper iniciada.')
            return

        if self.pega_creeper.robot_state == 'done':
            self.get_logger().info(
                'PegaCreeper terminou. Marque agora a saida no RViz2.'
            )
            self.estado = 'aguardar_saida'

    def control(self):
        if self.estado == 'aguardar_nav2':
            if not self.navegacao.servidor_pronto():
                if not self.aviso_nav2:
                    self.get_logger().info(
                        'Aguardando o servidor de navegacao do Nav2...'
                    )
                    self.aviso_nav2 = True
                return

            self.aviso_nav2 = False
            self.envia_goal()
        elif self.estado == 'pegando':
            self.inicia_coleta()


def main(args=None):
    rclpy.init(args=args)
    node = Missao2()

    while rclpy.ok() and node.estado not in ('done', 'erro'):
        rclpy.spin_once(node, timeout_sec=0.1)

        if node.estado == 'pegando':
            rclpy.spin_once(node.pega_creeper, timeout_sec=0.05)

    node.pega_creeper.destroy_node()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()