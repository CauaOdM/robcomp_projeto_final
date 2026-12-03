"""Orquestrador do projeto. As próximas missões serão integradas neste nó.

Inicie com o robô logo dentro da entrada, apontando para o labirinto:
    ros2 run projeto_final navigation_real  # primeiro terminal
    ros2 run projeto_final projeto_real     # segundo terminal

Os comandos *_real usam o relógio dos sensores, mesmo que o notebook e o robô
tenham datas diferentes. Não acrescente use_sim_time:=false a esses comandos.

Cartographer e Nav2 devem estar abertos com o mesmo use_sim_time. O nó da missão
inicia câmera, ponte de pose e exploração. Os parâmetros estão em config/missao5.yaml.

Para iniciar também Cartographer, Nav2 e RViz com o Burger do Gazebo, use:
    ros2 run projeto_final projeto --ros-args --params-file <caminho>/config/gazebo.yaml
Nesse modo, encerre as instâncias externas antes de iniciar; o SLAM começa sem mapa.
"""

import time
import signal

import cv2
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from projeto_final.amcl import AMCL
from projeto_final.detecta_portais import DetectaPortais
from projeto_final.explorador import Explorador
from projeto_final.infraestrutura import Infraestrutura, argumentos_config
from projeto_final.navegacao import Navegacao


class Projeto(Node):
    def __init__(self):
        super().__init__('projeto_node')
        self.declare_parameter('iniciar_infraestrutura', False)
        self.declare_parameter('exibir_mapa', True)
        self.navegacao = Navegacao()
        self.portais = DetectaPortais()
        self.localizacao = AMCL(topico_pose='/map_pose')
        self.explorador = Explorador(self.navegacao, self.portais, self.localizacao)
        self.acao_iniciada = False
        self.robot_state = 'missao_5'
        self.state_machine = {'missao_5': self.missao_5, 'falha': self.done, 'done': self.done}
        self.timer = self.create_timer(0.1, self.control)

    def missao_5(self):
        if not self.acao_iniciada:
            self.explorador.reset()
            self.acao_iniciada = True
        elif self.explorador.robot_state == 'done':
            if self.explorador.sucesso:
                self.get_logger().info('Missão 5 concluída: saída alcançada.')
                self.robot_state = 'done'
            else:
                self.get_logger().warning(f'Missão 5 não concluída: {self.explorador.resultado}.')
                self.portais.estado = 'falha'
                self.portais.status = f'Robo parado: {self.explorador.resultado}. Encerre com Ctrl+C.'
                self.robot_state = 'falha'

    def done(self):
        pass

    def control(self):
        self.state_machine[self.robot_state]()


def main(args=None):
    rclpy.init(args=argumentos_config(args), signal_handler_options=SignalHandlerOptions.NO)
    encerrar_solicitado = False

    def solicitar_encerramento(sinal, frame):
        nonlocal encerrar_solicitado
        encerrar_solicitado = True

    handler_anterior = signal.signal(signal.SIGINT, solicitar_encerramento)
    node = Projeto()
    infraestrutura = Infraestrutura(
        node.get_parameter('use_sim_time').value,
        exibir_mapa=node.get_parameter('exibir_mapa').value,
        raio_robo=node.explorador.raio_robo,
    )
    executor = SingleThreadedExecutor()
    nos = (node, node.navegacao, node.portais, node.localizacao, node.explorador)
    codigo_saida = 0
    ultimo_aviso_clock = time.monotonic()
    for no in nos:
        executor.add_node(no)
    try:
        if node.get_parameter('iniciar_infraestrutura').value:
            node.get_logger().info('Iniciando Cartographer e Nav2, sem launch.')
            infraestrutura.iniciar()
        else:
            node.get_logger().info('Usando o Cartographer e o Nav2 iniciados externamente.')
        while rclpy.ok() and node.robot_state != 'done' and not encerrar_solicitado:
            executor.spin_once(timeout_sec=0.1)
            if node.get_parameter('use_sim_time').value and node.get_clock().now().nanoseconds == 0:
                topico_clock = node.resolve_topic_name('/clock')
                node.portais.status = f'Aguardando {topico_clock}: fonte do relógio ROS.'
                if time.monotonic() - ultimo_aviso_clock >= 5.0:
                    node.get_logger().warning(
                        f'Ainda não chegou {topico_clock}. No robô real, inicie navigation_real '
                        'e confira o recebimento de /odom.'
                    )
                    ultimo_aviso_clock = time.monotonic()
            falhas = infraestrutura.falhas()
            if falhas:
                node.get_logger().error(f'Infraestrutura encerrada: {falhas}')
                codigo_saida = 1
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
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
        signal.signal(signal.SIGINT, handler_anterior)
    return codigo_saida


if __name__ == '__main__':
    raise SystemExit(main())
