"""Orquestrador do projeto. As próximas missões serão integradas neste nó.

Inicie com o robô logo dentro da entrada, apontando para o labirinto:
    ros2 launch projeto_final exploracao.launch.py use_sim_time:=false

O launch inicia um SLAM novo. Os sensores, a odometria e o detector de tags
do robô devem estar ativos. A missão termina ao alcançar a tag da saída,
na distância câmera-tag definida em config/missao5.yaml.
"""

import time

import cv2
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from projeto_final.detecta_portais import DetectaPortais
from projeto_final.explorador import Explorador
from projeto_final.navegacao import Navegacao


class Projeto(Node):
    def __init__(self):
        super().__init__('projeto_node')
        self.navegacao = Navegacao()
        self.portais = DetectaPortais()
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
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Projeto()
    executor = SingleThreadedExecutor()
    nos = (node, node.navegacao, node.portais, node.explorador)
    for no in nos:
        executor.add_node(no)
    try:
        while rclpy.ok() and node.robot_state != 'done':
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.timer.cancel()
        node.explorador.timer.cancel()
        node.portais.timer_camera.cancel()
        if rclpy.ok():
            node.navegacao.stop()
            limite = time.monotonic() + 3.0
            while node.navegacao.robot_state != 'done' and time.monotonic() < limite:
                executor.spin_once(timeout_sec=0.1)
            node.explorador.cmd_pub.publish(Twist())
        executor.shutdown()
        for no in reversed(nos):
            no.destroy_node()
        if node.portais.exibir_camera:
            cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
