from copy import deepcopy

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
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
        self.destino_creeper = None
        self.destino_saida = None
        self.aviso_nav2 = False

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
            '/missao2/goal_pose e depois a saida no mesmo topico. '
            'A missao comeca apos receber os dois pontos.'
        )

    def receber_destino(self, msg: PoseStamped):
        if self.estado not in ('aguardar_creeper', 'aguardar_saida'):
            return
        if not msg.header.frame_id:
            self.get_logger().warning('Goal ignorado: informe o frame, normalmente map.')
            return

        if self.estado == 'aguardar_creeper':
            self.destino_creeper = deepcopy(msg)
            self.estado = 'aguardar_saida'
            self.get_logger().info('Ponto perto do creeper salvo. Marque agora a saida.')
        elif self.estado == 'aguardar_saida':
            self.destino_saida = deepcopy(msg)
            self.destino = self.destino_creeper
            self.etapa_navegacao = 'creeper'
            self.estado = 'aguardar_nav2'
            self.get_logger().info('Saida salva. Iniciando a navegacao ate o creeper.')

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
            self.pega_creeper.reset()
            self.estado = 'pegando'
            return

        self.get_logger().info(
            'MISSAO 2 CONCLUIDA: creeper transportado ate a saida.'
        )
        self.estado = 'done'

    def inicia_coleta(self):
        if self.pega_creeper.robot_state == 'erro':
            self.get_logger().error(
                f'Coleta interrompida: {self.pega_creeper.motivo_falha}'
            )
            self.estado = 'erro'
            return

        if self.pega_creeper.robot_state == 'done':
            if not self.pega_creeper.sucesso:
                self.get_logger().error('Coleta terminou sem concluir a sequencia da garra.')
                self.estado = 'erro'
                return
            self.get_logger().info('Coleta concluida. Navegando ate a saida salva.')
            self.destino = self.destino_saida
            self.etapa_navegacao = 'saida'
            self.estado = 'aguardar_nav2'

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
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(node.pega_creeper)

    while rclpy.ok() and node.estado not in ('done', 'erro'):
        executor.spin_once(timeout_sec=0.1)

    node.pega_creeper.encerrar()
    executor.shutdown()
    node.pega_creeper.destroy_node()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
