import cv2
from geometry_msgs.msg import Point, Twist
from projeto_final.acao_goto import AcaoGoTo
from projeto_final.acao_pega_creeper import AcaoPegaCreeper
from projeto_final.acao_segue_linha import AcaoSegueLinha
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from robcomp_interfaces.msg import TaginfoArray


class Missao3(Node):
    def __init__(self):
        super().__init__('missao3_node')

        self.goto_node = AcaoGoTo(topico_pose='/map_pose')
        self.segue_node = AcaoSegueLinha()
        self.pega_node = AcaoPegaCreeper()

        # Ajustar conforme o mapa e a tag da entrada
        self.tag_entrada_id = 200
        self.dist_tag_entrada = 1.2
        self.pontos = [
            (0.8, 0.0), (0.8, 0.6), (1.9, 0.6), (1.9, 0.0),
            (1.7, 0.0), (1.9, 0.0), (1.9, 0.5), (3.0, 0.5),
            (3.0, 0.0),
        ]
        self.indice_creeper = 5

        self.tags = []
        self.ponto = 0
        self.pegou = False
        self.segue_iniciado = False
        self.twist = Twist()

        self.robot_state = 'segue_linha'
        self.estados_clientes = ['segue_linha', 'goto', 'pegar']
        self.state_machine = {
            'segue_linha': self.segue_linha,
            'goto': self.goto,
            'pegar': self.pegar,
            'done': self.done,
        }

        self.tag_sub = self.create_subscription(
            TaginfoArray,
            '/tag_list',
            self.tag_callback,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.control)

    def tag_callback(self, msg: TaginfoArray):
        self.tags = list(msg.tags)

    def segue_linha(self):
        if not self.segue_iniciado:
            self.segue_node.girar_sem_linha = False
            self.segue_node.kp = -0.15
            self.segue_node.reset()
            self.segue_iniciado = True

        rclpy.spin_once(self.segue_node, timeout_sec=0.05)

        for tag in self.tags:
            if tag.id == self.tag_entrada_id and tag.distance <= self.dist_tag_entrada:
                self.get_logger().info(
                    f'Tag {tag.id} detectada ({tag.distance:.2f} m). Entrando no labirinto!'
                )
                self.segue_node.stop()
                self.segue_iniciado = False
                self.pega_node.controla_garra('fechar')
                self.pega_node.controla_garra('cima')
                self.robot_state = 'goto'
                return

    def goto(self):
        if self.ponto == self.indice_creeper and not self.pegou:
            self.robot_state = 'pegar'
            return

        if self.ponto >= len(self.pontos):
            self.get_logger().info('Missao 3 concluida!')
            self.robot_state = 'done'
            return

        px, py = self.pontos[self.ponto]
        self.get_logger().info(f'Indo para ponto {self.ponto + 1}/{len(self.pontos)}: ({px:.2f}, {py:.2f})')
        self.goto_node.reset(Point(x=px, y=py))
        while rclpy.ok() and self.goto_node.robot_state != 'done':
            rclpy.spin_once(self.goto_node, timeout_sec=0.1)
        self.ponto += 1

    def pegar(self):
        self.pega_node.reset()
        while rclpy.ok() and self.pega_node.robot_state != 'done':
            rclpy.spin_once(self.pega_node, timeout_sec=0.1)
        self.pegou = True
        self.robot_state = 'goto'

    def done(self):
        self.twist = Twist()

    def control(self):
        self.state_machine[self.robot_state]()
        if self.robot_state not in self.estados_clientes:
            self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    rclpy.init(args=args)
    node = Missao3()

    while rclpy.ok() and node.robot_state != 'done':
        rclpy.spin_once(node, timeout_sec=0.1)

    node.goto_node.destroy_node()
    node.segue_node.destroy_node()
    node.pega_node.destroy_node()
    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
