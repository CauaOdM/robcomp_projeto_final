from copy import deepcopy

from action_msgs.msg import GoalStatus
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
from robcomp_interfaces.msg import TaginfoArray


FAIXAS_HSV = {
    "red": [((0, 165, 120), (15, 255, 255)), ((165, 130, 100), (179, 255, 255))],
    "green": [((45, 45, 70), (92, 255, 255))],
    "blue": [((98, 115, 90), (122, 255, 255))],
}
AREA_MINIMA_REL = 0.015
MAX_DIST_H_REL = 0.2
TIMEOUT_TAGS = 1.0


class Missao2(Node, Garra, Laser):
    def __init__(self):
        Node.__init__(self, "missao2_node")
        self.front = []
        Garra.__init__(self)
        Laser.__init__(self)

        self.bridge = CvBridge()
        self.kernel = np.ones((9, 9), np.uint8)
        self.tags = []
        self.tags_time = None

        self.pose_creeper = None
        self.pose_saida = None
        self.alvo = None
        self.largura = 0

        self.x = self.y = None
        self.x_ref = self.y_ref = None

        self.estado = "aguardar_creeper"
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

        self.tag_sub = self.create_subscription(
            TaginfoArray,
            "/tag_list",
            self.tag_callback,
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
            "marque primeiro a pose do creeper."
        )

    def receber_pose(self, msg):
        if self.pose_creeper is None:
            self.pose_creeper = deepcopy(msg)
            self.get_logger().info(
                "Pose do creeper recebida! Saindo da entrada ate o creeper..."
            )
            if self.estado == "aguardar_creeper":
                self.estado = "ir_creeper"
        elif self.pose_saida is None:
            self.pose_saida = deepcopy(msg)
            if self.estado == "aguardar_saida":
                self.get_logger().info("Pose da saida recebida! Indo para a saida...")
                self.estado = "ir_saida"
            else:
                self.get_logger().info(
                    "Pose da saida salva! O robo ira para a saida apos pegar o creeper."
                )

    def odom_callback(self, msg):
        posicao = msg.pose.pose.position
        self.x = posicao.x
        self.y = posicao.y

    def tag_callback(self, msg):
        self.tags = list(msg.tags)
        self.tags_time = self.get_clock().now()

    def tags_atuais(self):
        if self.tags_time is None:
            return []
        idade = (self.get_clock().now() - self.tags_time).nanoseconds * 1e-9
        return self.tags if idade <= TIMEOUT_TAGS else []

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
        if not goal_handle.accepted:
            self.get_logger().error("Nav2 rejeitou o destino. Marque a pose novamente no RViz.")
            self.tratar_falha_nav()
            return

        self.get_logger().info("Destino aceito pelo Nav2.")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.resultado_nav)

    def resultado_nav(self, future):
        resultado = future.result()
        if resultado.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(
                f"Navegacao terminou sem sucesso (status: {resultado.status}). "
                "Marque a pose novamente no RViz."
            )
            self.tratar_falha_nav()
            return

        if self.proximo_estado == "done":
            self.get_logger().info("MISSAO 2 CONCLUIDA!")
        self.estado = self.proximo_estado

    def tratar_falha_nav(self):
        if self.proximo_estado == "centralizar":
            self.pose_creeper = None
            self.estado = "aguardar_creeper"
        else:
            self.pose_saida = None
            self.estado = "aguardar_saida"

    def segmenta_creepers(self, imagem):
        hsv = cv2.cvtColor(imagem, cv2.COLOR_BGR2HSV)
        area_minima = AREA_MINIMA_REL * imagem.shape[0] * imagem.shape[1]
        creepers = []

        for cor, faixas in FAIXAS_HSV.items():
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
                if m["m00"] == 0:
                    continue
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

    def combina_tags_creepers(self, tags, creepers):
        combinacoes = {}
        for tag in tags:
            centro_tag = (int(tag.center.x), int(tag.center.y))
            candidatos = [c for c in creepers if c["center"][1] > centro_tag[1]]
            if not candidatos:
                continue

            creeper = min(candidatos, key=lambda c: abs(c["center"][0] - centro_tag[0]))
            distancia_horizontal = abs(creeper["center"][0] - centro_tag[0])
            if distancia_horizontal > MAX_DIST_H_REL * self.largura:
                continue

            chave = (tag.id, creeper["center"])
            if chave not in combinacoes or distancia_horizontal < combinacoes[chave][0]:
                combinacoes[chave] = (distancia_horizontal, creeper)

        return [creeper for _, creeper in combinacoes.values()]

    def image_callback(self, msg):
        imagem = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
        self.largura = imagem.shape[1]

        creepers = self.segmenta_creepers(imagem)
        creepers_identificados = self.combina_tags_creepers(
            self.tags_atuais(), creepers
        )
        self.alvo = (
            max(creepers_identificados, key=lambda c: c["area"])
            if creepers_identificados
            else None
        )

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
        if self.x is None or self.y is None or self.x_ref is None or self.y_ref is None:
            self.parar()
            return

        percorrido = np.hypot(self.x - self.x_ref, self.y - self.y_ref)
        if percorrido >= distancia:
            self.parar()
            self.estado = proximo_estado
            if proximo_estado == "aguardar_saida" and self.pose_saida is None:
                self.get_logger().info(
                    "Creeper capturado! Marque agora a pose da saida no RViz "
                    "(2D Goal Pose em /missao2/goal_pose)."
                )
        else:
            twist = Twist()
            twist.linear.x = velocidade
            self.cmd_pub.publish(twist)

    def control(self):
        if self.estado in ("aguardar_creeper", "navegando", "done"):
            return

        if self.estado == "aguardar_saida":
            if self.pose_saida is not None:
                self.estado = "ir_saida"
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
            self.deslocar(0.15, -0.04, "aguardar_saida")
            return

        if self.estado == "ir_saida":
            self.enviar_meta(self.pose_saida, "done")
            return

        if self.alvo is None or self.largura == 0:
            if self.estado == "centralizar":
                twist = Twist()
                twist.angular.z = 0.25
                self.cmd_pub.publish(twist)
            else:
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

            if self.front and min(self.front) <= 0.40:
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
