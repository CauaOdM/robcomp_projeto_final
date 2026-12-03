"""Leitura das tags da entrada (200) e da saída (100)."""

import math

from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from robcomp_interfaces.msg import TaginfoArray
from sensor_msgs.msg import CompressedImage


class DetectaPortais(Node):
    def __init__(self):
        super().__init__('detecta_portais_node')
        self.declare_parameter('id_entrada', 200)
        self.declare_parameter('id_saida', 100)
        self.id_entrada = self.get_parameter('id_entrada').value
        self.id_saida = self.get_parameter('id_saida').value
        self.bridge = CvBridge()
        self.largura = None
        self.ultima_imagem = None
        self.ultima_tag = None
        self.tags = {}
        self.tag_sub = self.create_subscription(
            TaginfoArray, '/tag_list', self.tag_callback, qos_profile_sensor_data
        )
        self.image_sub = self.create_subscription(
            CompressedImage, '/camera/image_raw/compressed',
            self.image_callback, qos_profile_sensor_data,
        )

    def agora(self):
        return self.get_clock().now().nanoseconds / 1e9

    def image_callback(self, msg):
        imagem = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')
        self.largura = imagem.shape[1]
        self.ultima_imagem = self.agora()

    def tag_callback(self, msg):
        self.tags = {
            tag.id: tag for tag in msg.tags
            if math.isfinite(tag.distance) and tag.distance > 0.0
            and math.isfinite(tag.center.x)
        }
        self.ultima_tag = self.agora()

    def obter(self, identificador):
        if self.ultima_tag is None or self.agora() - self.ultima_tag > 0.5:
            return None
        return self.tags.get(identificador)

    def erro_horizontal(self, tag):
        if self.ultima_imagem is None or self.agora() - self.ultima_imagem > 1.0:
            return None
        centro = self.largura / 2.0
        return (centro - tag.center.x) / centro
