"""Ponte de pose do SLAM; o nome AMCL foi mantido por compatibilidade com o curso.

Compõe map -> odom com a odometria no instante em que ela foi medida.
Não executa o algoritmo AMCL e não publica transformações em /tf.
"""

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class AMCL(Node):
    def __init__(self, topico_pose='/amcl_pose'):
        super().__init__('amcl_manual_pose_reader')
        self.odom = None
        self.pose_ready = False
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.odom_subscription = self.create_subscription(
            Odometry, '/odom', self.odom_callback, qos_profile_sensor_data
        )
        self.amcl_pose_publisher = self.create_publisher(
            PoseWithCovarianceStamped, topico_pose, 10
        )
        self.timer = self.create_timer(0.1, self.atualizar_pose)
        self.get_logger().info('Aguardando /odom e TF map -> odom sincronizados.')

    def odom_callback(self, msg):
        self.odom = msg

    def atualizar_pose(self):
        self.pose_ready = False
        if self.odom is None:
            return
        instante = Time.from_msg(self.odom.header.stamp)
        atraso = (self.get_clock().now() - instante).nanoseconds / 1e9
        if atraso > 1.0 or atraso < -0.2:
            self.get_logger().warning(
                f'/odom fora da janela de tempo: agora - header.stamp = {atraso:.2f} s. '
                'Confira a sincronizacao dos relogios do PC e do robo e use_sim_time.',
                throttle_duration_sec=5.0,
            )
            return

        frame_odom = self.odom.header.frame_id.lstrip('/')
        try:
            transformacao = self.tf_buffer.lookup_transform('map', frame_odom, instante)
        except TransformException as erro:
            self.get_logger().warning(
                f'Aguardando TF map -> {frame_odom} no instante da odometria: {erro}',
                throttle_duration_sec=5.0,
            )
            return

        transformacao = transformacao.transform
        yaw_mapa = yaw_quaternion(transformacao.rotation)
        pose_odom = self.odom.pose.pose
        x, y = pose_odom.position.x, pose_odom.position.y
        self.x = transformacao.translation.x + x * math.cos(yaw_mapa) - y * math.sin(yaw_mapa)
        self.y = transformacao.translation.y + x * math.sin(yaw_mapa) + y * math.cos(yaw_mapa)
        yaw = yaw_mapa + yaw_quaternion(pose_odom.orientation)
        self.yaw = math.atan2(math.sin(yaw), math.cos(yaw))

        msg = PoseWithCovarianceStamped()
        # Preserva o instante da medição; uma pose antiga não vira uma pose atual.
        msg.header.stamp = self.odom.header.stamp
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        # Valores didáticos do auxiliar do curso, sem estimativa de incerteza.
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.05
        msg.pose.covariance[35] = 0.10
        self.amcl_pose_publisher.publish(msg)
        self.pose_ready = True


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
