import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from projeto_final.segue_linha_action import SegueLinha


class Missao3(Node):
    def __init__(self):
        super().__init__('missao3_node')
        self.declare_parameter('modo', 'ida')
        modo = self.get_parameter('modo').value
        if modo not in ('ida', 'volta'):
            raise ValueError('Use modo:=ida ou modo:=volta.')
        self.seguelinha_node = SegueLinha()
        self.robot_state = 'segue'
        self.state_machine = {'segue': self.segue, 'done': self.done}
        self.estados_clientes = ['segue']
        self.twist = Twist()
        self.amcl_x = None
        self.amcl_y = None
        self.amcl_o = None
        self.x_inicio = None
        self.y_inicio = None
        self.segue_iniciado = False
        self.comeco_labirinto = modo == 'volta'
        self.terminou_labirinto = modo == 'volta'
        self.seguelinha_node.girar_sem_linha = modo == 'volta'
        self.amcl_subscription = self.create_subscription(
            PoseWithCovarianceStamped, '/map_pose', self.amcl_callback,
            QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
                durability=DurabilityPolicy.VOLATILE,
            ),
        )
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.control)

    def yaw_from_quaternion(self, q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def amcl_callback(self, msg: PoseWithCovarianceStamped):
        self.amcl_x = msg.pose.pose.position.x
        self.amcl_y = msg.pose.pose.position.y
        self.amcl_o = self.yaw_from_quaternion(msg.pose.pose.orientation)
        if self.x_inicio is None:
            self.x_inicio, self.y_inicio = self.amcl_x, self.amcl_y
            print(f'Regiao inicial: ({self.x_inicio:.2f}, {self.y_inicio:.2f})')

    def segue(self):
        # Inicia a ação só uma vez (reset() zera a velocidade toda vez que é chamado)
        if not self.segue_iniciado:
            self.seguelinha_node.reset()
            self.segue_iniciado = True

        rclpy.spin_once(self.seguelinha_node, timeout_sec=0.05)

        if self.amcl_x is None or self.amcl_y is None:
            return
        # IDA: segue a linha ate a entrada do labirinto
        if not self.comeco_labirinto:
            if -0.2 <= self.amcl_y <= 0.2:
                # Encerra o segue linha antes de passar para o goto
                self.seguelinha_node.stop()
                self.twist = Twist()
                self.robot_state = 'done'
                self.comeco_labirinto = True
                self.segue_iniciado = False
            return

        # VOLTA: depois da saida, segue a linha ate chegar de novo na regiao inicial
        if self.terminou_labirinto:
            self.seguelinha_node.kp = -0.3
            dist = math.hypot(self.amcl_x - self.x_inicio, self.amcl_y - self.y_inicio)
            print(f'Distancia ate a regiao inicial: {dist:.2f}')
            if self.amcl_x < 0:
                self.seguelinha_node.stop()
                self.twist = Twist()
                self.robot_state = 'done'

    def done(self):
        self.twist = Twist()

    def control(self): # Controla a máquina de estados - eh chamado pelo timer
        print(f'Estado Atual: {self.robot_state}')
        print(self.amcl_x, self.amcl_y)
        self.state_machine[self.robot_state]() # Chama o método do estado atual 
        if self.robot_state not in self.estados_clientes: # Se o estado atual não é um estado "cliente de ação"
            self.cmd_vel_pub.publish(self.twist) # Publica a velocidade

def main(args=None):
    rclpy.init(args=args) # Inicia o ROS2
    ros_node = Missao3() # Cria o nó

    while not ros_node.robot_state == 'done': # Enquanto o robô não estiver parado
        rclpy.spin_once(ros_node) # Processa os callbacks e o timer

    ros_node.destroy_node() # Destroi o nó
    rclpy.shutdown() # Encerra o ROS2

if __name__ == '__main__':
    main()