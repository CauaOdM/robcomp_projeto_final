"""Relógio ROS local na época da odometria, sem alterar a data do computador."""

import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock as ClockMsg


TOPICO_RELOGIO_ROBO = '/projeto/clock'
NANOSEGUNDOS = 1_000_000_000
# O Humble não exporta qos_profile_clock; este é o perfil do seu TimeSource.
qos_profile_clock = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


class TempoRobo:
    """Avança entre medições usando somente o intervalo do relógio monotônico."""

    def __init__(self):
        self.inicio = time.monotonic()
        self.recebido = self.stamp = self.publicado = None
        self.erro = None

    def receber(self, stamp):
        if self.erro is not None or stamp <= 0:
            return
        agora = time.monotonic()
        if self.stamp is not None:
            diferenca = stamp - self.stamp
            if diferenca < -2 * NANOSEGUNDOS:
                self.erro = 'O relógio de /odom voltou mais de 2 s. Reinicie a navegação.'
                return
            if diferenca <= 0:
                return  # Duplicatas/reordenação não renovam a validade da fonte.
            decorrido = int((agora - self.recebido) * NANOSEGUNDOS)
            if abs(diferenca - decorrido) > 2 * NANOSEGUNDOS:
                self.erro = 'Salto no relógio de /odom maior que 2 s. Reinicie a navegação.'
                return
        self.stamp, self.recebido = stamp, agora

    def instante(self):
        if self.erro is not None:
            return None
        agora = time.monotonic()
        if self.stamp is None:
            if agora - self.inicio > 15.0:
                self.erro = 'Nenhuma odometria válida em /odom após 15 s. Confira o Wi-Fi do robô.'
            return None
        if agora - self.recebido > 1.0:
            self.erro = '/odom parou de atualizar por mais de 1 s. Encerrando a navegação.'
            return None
        instante = self.stamp + int((agora - self.recebido) * NANOSEGUNDOS)
        self.publicado = max(instante, self.publicado or instante)
        return self.publicado


class RelogioRobo(Node):
    def __init__(self):
        super().__init__('relogio_robo')
        if self.get_parameter('use_sim_time').value:
            self.destroy_node()
            raise ValueError('relogio_robo exige use_sim_time=false para produzir o relógio ROS.')
        self.fonte = TempoRobo()
        self.publicador = self.create_publisher(ClockMsg, TOPICO_RELOGIO_ROBO, qos_profile_clock)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, qos_profile_sensor_data
        )
        self.relogio_estavel = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.02, self.publicar, clock=self.relogio_estavel)
        self.get_logger().info(f'Aguardando /odom para publicar {TOPICO_RELOGIO_ROBO}.')

    def odom_callback(self, msg):
        self.fonte.receber(msg.header.stamp.sec * NANOSEGUNDOS + msg.header.stamp.nanosec)

    def publicar(self):
        instante = self.fonte.instante()
        if instante is not None:
            msg = ClockMsg()
            msg.clock.sec, msg.clock.nanosec = divmod(instante, NANOSEGUNDOS)
            self.publicador.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node, codigo = None, 0
    try:
        node = RelogioRobo()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.fonte.erro is not None:
                node.get_logger().error(node.fonte.erro)
                codigo = 1
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except ValueError as erro:
        rclpy.logging.get_logger('relogio_robo').error(str(erro))
        codigo = 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return codigo


if __name__ == '__main__':
    raise SystemExit(main())
