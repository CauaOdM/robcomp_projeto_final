"""Orquestrador do projeto. As próximas missões serão integradas neste nó.

Inicie com o robô logo dentro da entrada, apontando para o labirinto:
    ros2 run projeto_final projeto

O programa inicia Cartographer, Nav2 e a ponte de pose. Os sensores, a odometria
e o detector de tags do robô devem estar ativos. Os parâmetros padrão são
carregados de config/missao5.yaml e podem ser substituídos com --ros-args.
"""

from pathlib import Path
import sys
import time

from ament_index_python.packages import get_package_share_directory
import cv2
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from projeto_final.amcl import AMCL
from projeto_final.detecta_portais import DetectaPortais
from projeto_final.explorador import Explorador
from projeto_final.infraestrutura import Infraestrutura
from projeto_final.navegacao import Navegacao


class Projeto(Node):
    def __init__(self):
        super().__init__('projeto_node')
        self.declare_parameter('iniciar_infraestrutura', True)
        self.navegacao = Navegacao()
        self.portais = DetectaPortais()
        self.localizacao = AMCL(topico_pose='/map_pose')
        self.explorador = Explorador(self.navegacao, self.portais)
        self.acao_iniciada = False
        self.robot_state = 'missao_5'
        self.state_machine = {'missao_5': self.missao_5, 'done': self.done}
        self.timer = self.create_timer(0.1, self.control)

    def missao_5(self):
        if not self.acao_iniciada:
            self.explorador.reset()
            self.acao_iniciada = True
        elif self.explorador.robot_state == 'done':
            if self.explorador.sucesso:
                self.get_logger().info('Missão 5 concluída: saída alcançada.')
            else:
                self.get_logger().warning(f'Missão 5 não concluída: {self.explorador.resultado}.')
            self.robot_state = 'done'

    def done(self):
        pass

    def control(self):
        self.state_machine[self.robot_state]()


def main(args=None):
    config = Path(get_package_share_directory('projeto_final')) / 'config' / 'missao5.yaml'
    argumentos = sys.argv[1:] if args is None else args
    rclpy.init(args=['projeto', '--ros-args', '--params-file', str(config), '--', *argumentos],
               signal_handler_options=SignalHandlerOptions.NO)
    node = Projeto()
    infraestrutura = Infraestrutura(node.get_parameter('use_sim_time').value)
    executor = SingleThreadedExecutor()
    nos = (node, node.navegacao, node.portais, node.localizacao, node.explorador)
    codigo_saida = 0
    for no in nos:
        executor.add_node(no)
    try:
        if node.get_parameter('iniciar_infraestrutura').value:
            node.get_logger().info('Iniciando Cartographer e Nav2, sem launch.')
            infraestrutura.iniciar()
        while rclpy.ok() and node.robot_state != 'done':
            executor.spin_once(timeout_sec=0.1)
            falhas = infraestrutura.falhas()
            if falhas:
                node.get_logger().error(f'Infraestrutura encerrada: {falhas}')
                codigo_saida = 1
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.timer.cancel()
        node.explorador.timer.cancel()
        node.portais.timer_camera.cancel()
        node.portais.timer_fonte.cancel()
        node.localizacao.timer.cancel()
        if rclpy.ok():
            node.navegacao.stop()
            limite = time.monotonic() + 3.0
            while node.navegacao.robot_state != 'done' and time.monotonic() < limite:
                executor.spin_once(timeout_sec=0.1)
            node.explorador.cmd_pub.publish(Twist())
        infraestrutura.encerrar()
        executor.shutdown()
        for no in reversed(nos):
            no.destroy_node()
        if node.portais.exibir_camera:
            cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()
    return codigo_saida


if __name__ == '__main__':
    raise SystemExit(main())
