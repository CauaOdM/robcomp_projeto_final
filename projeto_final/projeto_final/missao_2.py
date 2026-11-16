from copy import deepcopy

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from robcomp_util.garra import Garra
from robcomp_util.laser import Laser
from sensor_msgs.msg import CompressedImage


class Missao2(Node, Garra, Laser):
    def __init__(self):
        Node.__init__(self, "missao2_node")
        Garra.__init__(self)
        Laser.__init__(self)

        self.bridge = CvBridge()
        self.kernel = np.ones((9, 9), np.uint8)

        self.pose_creeper = None
        self.pose_saida = None
        self.alvo = None
        self.largura = 0

        self.x = self.y = None
        self.x_ref = self.y_ref = None

        self.estado = "aguardar_poses"
        self.proximo_estado = None

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        self.pose_sub = self.create_subscription(
            PoseStamped,
            "/missao2/goal_pose",
            self.receber_pose,
            10,
        )

        self.image_sub = self.create_subscription(
            CompressedImage,
            "/camera/image_raw/compressed",
            self.image_callback,
            qos,
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            "/odom",
            self.odom_callback,
            qos,
        )

        self.timer = self.create_timer(0.1, self.control)
        self.get_logger().info(
            "Missao 2 pronta. No RViz (2D Goal Pose em /missao2/goal_pose): "
            "1o clique = creeper, 2o clique = saida."
        )

    def receber_pose(self, msg):
        if self.estado != "aguardar_poses":
            return

        if self.pose_creeper is None:
            self.pose_creeper = deepcopy(msg)
            self.get_logger().info("1/2 Pose do creeper recebida. Marque agora a saida.")
        elif self.pose_saida is None:
            self.pose_saida = deepcopy(msg)
            self.get_logger().info("2/2 Pose da saida recebida. Iniciando Missao 2!")
            self.estado = "ir_creeper"

    def odom_callback(self, msg):
        posicao = msg.pose.pose.position
        self.x = posicao.x
        self.y = posicao.y

    def enviar_meta(self, pose_destino, proximo_estado):
        self.nav_client.wait_for_server()

        goal = NavigateToPose.Goal()
        goal.pose = deepcopy(pose_destino)
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        self.proximo_estado = proximo_estado
        self.estado = "navegando"

        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self.resposta_nav)

    def resposta_nav(self, future):
        goal_handle = future.result()
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.resultado_nav)

    def resultado_nav(self, _future):
        self.estado = self.proximo_estado

    def segmenta_creepers(self, imagem):
        hsv = cv2.cvtColor(imagem, cv2.COLOR_BGR2HSV)
        area_minima = 0.01 * imagem.shape[0] * imagem.shape[1]
        creepers = []

        for cor, faixas in {
            "red": [
                ((0, 165, 120), (3, 255, 255)),
                ((162, 130, 100), (179, 255, 255)),
            ],
            "green": [((45, 45, 40), (92, 255, 255))],
            "blue": [((98, 60, 40), (122, 255, 255))],
        }.items():
            mascara = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for baixo, alto in faixas:
                mascara |= cv2.inRange(
                    hsv,
                    np.array(baixo, dtype=np.uint8),
                    np.array(alto, dtype=np.uint8),
                )

            mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, self.kernel)
            mascara = cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, self.kernel)

            contornos, _ = cv2.findContours(
                mascara,
                cv2.RETR_EXTERNAL,
                cv2.CHAIN_APPROX_SIMPLE,
            )

            for contorno in contornos:
                area = cv2.contourArea(contorno)
                if area < area_minima:
                    continue

                m = cv2.moments(contorno)
                centro = (
                    int(m["m10"] / m["m00"]),
                    int(m["m01"] / m["m00"]),
                )

                creepers.append({
                    "color": cor,
                    "center": centro,
                    "area": area,
                })

        return creepers

    def image_callback(self, msg):
        imagem = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
        self.largura = imagem.shape[1]

        creepers = self.segmenta_creepers(imagem)
        self.alvo = max(creepers, key=lambda c: c["area"]) if creepers else None

        if self.alvo is not None:
            cv2.circle(imagem, self.alvo["center"], 8, (0, 255, 255), -1)

        cv2.putText(
            imagem,
            f"Estado: {self.estado}",
            (10, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 255),
            2,
        )

        cv2.imshow("Missao 2", imagem)
        cv2.waitKey(1)

    def parar(self):
        self.cmd_pub.publish(Twist())

    def deslocar(self, distancia, velocidade, proximo_estado):
        percorrido = np.hypot(self.x - self.x_ref, self.y - self.y_ref)
        if percorrido >= distancia:
            self.parar()
            self.estado = proximo_estado
        else:
            twist = Twist()
            twist.linear.x = velocidade
            self.cmd_pub.publish(twist)

    def control(self):
        if self.estado in ("aguardar_poses", "navegando", "done"):
            return

        if self.estado == "ir_creeper":
            self.controla_garra("fechar")
            self.controla_garra("cima")
            self.enviar_meta(self.pose_creeper, "centralizar")
            return

        if self.estado == "preparar":
            self.parar()
            self.controla_garra("baixo")
            self.controla_garra("abrir")
            self.estado = "aproximar"
            return

        if self.estado == "aproximacao_final":
            self.deslocar(0.28, 0.03, "capturar")
            return

        if self.estado == "capturar":
            self.parar()
            self.controla_garra("fechar")
            self.controla_garra("cima")
            self.x_ref = self.x
            self.y_ref = self.y
            self.estado = "recuar"
            return

        if self.estado == "recuar":
            self.deslocar(0.15, -0.04, "ir_saida")
            return

        if self.estado == "ir_saida":
            self.enviar_meta(self.pose_saida, "done")
            return

        if self.alvo is None:
            self.parar()
            return

        centro = self.largura / 2
        erro = (centro - self.alvo["center"][0]) / centro

        twist = Twist()
        twist.angular.z = float(np.clip(0.4 * erro, -0.5, 0.5))

        if abs(erro) <= 0.05:
            if self.estado == "centralizar":
                self.parar()
                self.estado = "preparar"
                return

            if min(self.front) <= 0.40:
                self.parar()
                self.x_ref = self.x
                self.y_ref = self.y
                self.estado = "aproximacao_final"
                return

            twist.linear.x = 0.04

        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(
        args=args,
        signal_handler_options=SignalHandlerOptions.NO,
    )

    node = Missao2()

    while rclpy.ok() and node.estado != "done":
        rclpy.spin_once(node, timeout_sec=0.1)

    node.parar()
    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
