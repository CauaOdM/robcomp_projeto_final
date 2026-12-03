"""Lê a pose map -> base_link usando a cadeia temporal do TF.

O nome AMCL é mantido por compatibilidade com o curso. Este auxiliar não
executa o algoritmo AMCL e não cria transformações em /tf.
"""

import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


class AMCL(Node):
    def __init__(self, topico_pose='/amcl_pose'):
        super().__init__('amcl_manual_pose_reader')
        self.declare_parameter('frame_base', 'base_link')
        self.frame_base = self.get_parameter('frame_base').value
        self.ultimo_odom_recebido = None
        self.ultimo_stamp_tf = None
        self.ultima_pose_nova = None
        self.pose_ready = False
        self.motivo_espera = 'Aguardando /odom e TF map -> base_link.'
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.odom_subscription = self.create_subscription(
            Odometry, '/odom', self.odom_callback, qos_profile_sensor_data
        )
        self.amcl_pose_publisher = self.create_publisher(
            PoseWithCovarianceStamped, topico_pose, 10
        )
        self.timer = self.create_timer(0.1, self.atualizar_pose)
        self.get_logger().info(self.motivo_espera)

    def odom_callback(self, msg):
        # O recebimento monitora o fluxo sem supor que o PC e o emissor têm a mesma data.
        self.ultimo_odom_recebido = time.monotonic()

    def aguardar(self, motivo):
        self.pose_ready = False
        self.motivo_espera = motivo
        self.get_logger().warning(motivo, throttle_duration_sec=5.0)

    def atualizar_pose(self):
        agora = time.monotonic()
        if self.ultimo_odom_recebido is None or agora - self.ultimo_odom_recebido > 1.0:
            self.aguardar('Aguardando mensagens recentes em /odom.')
            return
        try:
            # Time() consulta o instante comum mais recente da cadeia inteira.
            # O TF interpola odom -> base_link nesse mesmo instante.
            tf = self.tf_buffer.lookup_transform('map', self.frame_base, Time())
        except TransformException as erro:
            self.aguardar(f'Aguardando TF map -> {self.frame_base}: {erro}')
            return

        stamp = (tf.header.stamp.sec, tf.header.stamp.nanosec)
        if stamp == self.ultimo_stamp_tf:
            if agora - self.ultima_pose_nova > 1.0:
                self.aguardar(f'TF map -> {self.frame_base} parou de atualizar.')
            return

        self.ultimo_stamp_tf = stamp
        self.ultima_pose_nova = agora
        transformacao = tf.transform
        self.x, self.y = transformacao.translation.x, transformacao.translation.y
        q = transformacao.rotation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        msg = PoseWithCovarianceStamped()
        msg.header = tf.header
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation = q
        # Valores didáticos do auxiliar do curso, sem estimativa de incerteza.
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.05
        msg.pose.covariance[35] = 0.10
        self.amcl_pose_publisher.publish(msg)
        self.pose_ready = True
        self.motivo_espera = None


def main(args=None):
    rclpy.init(args=args)
    node = AMCL()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
