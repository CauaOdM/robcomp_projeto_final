from copy import deepcopy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


class Missao1(Node):
    def __init__(self):
        super().__init__("missao1_node")

        self.destino = None
        self.estado = "aguardar_destino"

        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        self.destino_sub = self.create_subscription(
            PoseStamped,
            "/missao1/goal_pose",
            self.receber_destino,
            10,
        )

        self.timer = self.create_timer(0.1, self.control)
        self.get_logger().info(
            "Missao 1 pronta. No RViz (2D Goal Pose em /missao1/goal_pose): "
            "marque a saida do labirinto."
        )

    def receber_destino(self, msg):
        if self.estado != "aguardar_destino":
            return

        self.destino = deepcopy(msg)
        self.get_logger().info("Saida recebida. Iniciando navegacao!")
        self.estado = "ir_saida"

    def enviar_meta(self, pose_destino):
        self.nav_client.wait_for_server()

        goal = NavigateToPose.Goal()
        goal.pose = deepcopy(pose_destino)
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        self.estado = "navegando"

        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self.resposta_nav)

        def resposta_nav(self, future):
            goal_handle = future.result()

            if not goal_handle.accepted:
                self.get_logger().error("Nav2 rejeitou o destino.")
                self.estado = "done"
                return

            self.get_logger().info("Destino aceito pelo Nav2.")

            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(self.resultado_nav)

    def resultado_nav(self, future):
        resultado = future.result()

        if resultado.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("MISSAO 1 CONCLUIDA!")
        elif resultado.status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warning("Missao cancelada.")
        else:
            self.get_logger().error(
                f"Navegacao terminou sem sucesso. Status: {resultado.status}"
            )

        self.estado = "done"

    def control(self):
        if self.estado == "ir_saida":
            self.enviar_meta(self.destino)


def main(args=None):
    rclpy.init(
        args=args,
        signal_handler_options=SignalHandlerOptions.NO,
    )

    node = Missao1()

    while rclpy.ok() and node.estado != "done":
        rclpy.spin_once(node, timeout_sec=0.1)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
