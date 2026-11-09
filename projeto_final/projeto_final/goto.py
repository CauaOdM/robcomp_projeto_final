import math

from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


def normalizar_angulo(angulo):
    return math.atan2(math.sin(angulo), math.cos(angulo))


def analisar_scan(msg):
    n = len(msg.ranges)
    if (n < 2 or not math.isfinite(msg.angle_increment)
            or not math.isfinite(msg.range_min)
            or not math.isfinite(msg.range_max)
            or not 0 <= msg.range_min < msg.range_max
            or abs(msg.angle_increment) * n < 2 * math.pi - 0.1):
        return False, 0.0
    validos = 0
    menor = math.inf
    for r in msg.ranges:
        if r == math.inf:
            validos += 1
        elif math.isfinite(r) and r > 0:
            if r < msg.range_min:
                return False, 0.0
            if r <= msg.range_max:
                validos += 1
                menor = min(menor, r)
    return validos >= 0.9 * n, menor


class GoTo(Node):
    def __init__(self):
        super().__init__('goto_missao1')
        self.frame_base = self.declare_parameter(
            'frame_base', 'base_footprint').value
        self.kp_linear = self.parametro_positivo('kp_linear', 0.5)
        self.kp_angular = self.parametro_positivo('kp_angular', 1.5)
        self.vel_max = self.parametro_positivo('vel_max', 0.10)
        self.angular_max = self.parametro_positivo('angular_max', 0.40)
        self.tolerancia_distancia = self.parametro_positivo(
            'tolerancia_distancia', 0.05)
        self.raio_parada = self.parametro_positivo('raio_parada', 0.25)
        self.timeout_sensor = self.parametro_positivo('timeout_sensor', 1.0)
        self.timeout_destino = self.parametro_positivo('timeout_destino', 120.0)
        self.tolerancia_angular = math.radians(5)
        self.limite_realinhamento = math.radians(20)

        self.x = self.y = self.yaw = 0.0
        self.destino = None
        self.robot_state = 'done'
        self.motivo = ''
        self.scan = None
        self.scan_recebido_em = None
        self.scan_valido = False
        self.distancia_obstaculo = 0.0
        self.inicio_destino = None
        self.twist = Twist()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.scan_sub = self.create_subscription(
            LaserScan, 'scan', self.scan_callback, qos_profile_sensor_data)
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.state_machine = {
            'center': self.center,
            'goto': self.goto,
            'stop': self.stop,
        }
        self.timer = self.create_timer(0.05, self.control)

    def parametro_positivo(self, nome, padrao):
        valor = float(self.declare_parameter(nome, padrao).value)
        if not math.isfinite(valor) or valor <= 0:
            raise ValueError(f'{nome} deve ser positivo e finito.')
        return valor

    def scan_callback(self, msg):
        self.scan = msg
        self.scan_recebido_em = self.get_clock().now()
        self.scan_valido, self.distancia_obstaculo = analisar_scan(msg)

    def idade(self, instante):
        return (self.get_clock().now() - instante).nanoseconds / 1e9

    def pronto(self):
        """Atualiza x, y, yaw e exige TF e laser recentes antes de mover."""
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', self.frame_base, Time())
        except TransformException:
            self.motivo = f'Sem TF map -> {self.frame_base}.'
            return False
        if not -0.2 <= self.idade(Time.from_msg(tf.header.stamp)) <= self.timeout_sensor:
            self.motivo = 'Transformacao do robo atrasada; confira localizacao e relogio.'
            return False
        t = tf.transform.translation
        q = tf.transform.rotation
        valores = (t.x, t.y, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in valores):
            self.motivo = 'Pose com valores invalidos.'
            return False
        norma = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if norma < 1e-6:
            self.motivo = 'Orientacao invalida.'
            return False
        qx, qy, qz, qw = (v / norma for v in (q.x, q.y, q.z, q.w))
        self.x, self.y = t.x, t.y
        self.yaw = math.atan2(2*(qw*qz + qx*qy), 1 - 2*(qy*qy + qz*qz))
        if self.scan is None or not self.scan_valido:
            self.motivo = 'Aguardando laser de 360 graus com leituras validas.'
            return False
        for instante in (self.scan_recebido_em, Time.from_msg(self.scan.header.stamp)):
            if not -0.2 <= self.idade(instante) <= self.timeout_sensor:
                self.motivo = 'Laser atrasado; confira /scan e use_sim_time.'
                return False
        self.motivo = ''
        return True

    def reset(self, point):
        """Inicia um destino, no frame map, apenas uma vez."""
        self.destino = point
        self.inicio_destino = self.get_clock().now()
        self.robot_state = 'center'
        self.publicar_zero()

    def get_distance(self):
        return math.hypot(self.destino.x - self.x, self.destino.y - self.y)

    def get_angular_error(self):
        angulo = math.atan2(self.destino.y - self.y, self.destino.x - self.x)
        return normalizar_angulo(angulo - self.yaw)

    def calcular_angular(self, erro):
        return max(-self.angular_max, min(self.angular_max, self.kp_angular * erro))

    def center(self):
        if self.get_distance() <= self.tolerancia_distancia:
            self.robot_state = 'stop'
        elif abs(self.get_angular_error()) <= self.tolerancia_angular:
            self.robot_state = 'goto'
        else:
            self.twist.angular.z = self.calcular_angular(self.get_angular_error())

    def goto(self):
        distancia = self.get_distance()
        erro = self.get_angular_error()
        if distancia <= self.tolerancia_distancia:
            self.robot_state = 'stop'
        elif abs(erro) > self.limite_realinhamento:
            self.robot_state = 'center'
        else:
            self.twist.linear.x = min(self.kp_linear * distancia, self.vel_max)
            self.twist.angular.z = self.calcular_angular(erro)

    def publicar_zero(self):
        self.twist = Twist()
        self.cmd_vel_pub.publish(self.twist)

    def stop(self):
        self.publicar_zero()
        self.robot_state = 'done'

    def falhar(self, motivo):
        self.motivo = motivo
        self.robot_state = 'failed'
        self.publicar_zero()
        self.get_logger().error(motivo)

    def control(self):
        self.twist = Twist()
        if self.robot_state not in ('done', 'failed'):
            if not self.pronto():
                self.falhar(self.motivo)
            elif self.distancia_obstaculo <= self.raio_parada:
                self.falhar('Obstaculo proximo: missao interrompida. Revise a rota.')
            elif self.idade(self.inicio_destino) > self.timeout_destino:
                self.falhar('Tempo limite para chegar ao ponto excedido.')
            else:
                self.state_machine[self.robot_state]()
        self.cmd_vel_pub.publish(self.twist)