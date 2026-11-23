import rclpy
import numpy as np
from rclpy.node import Node
from rclpy.qos import ReliabilityPolicy, QoSProfile
from geometry_msgs.msg import Twist, Point
# Importar a classe da acao do arquivo, como por exemplo
from entregavel_projeto.goto import GoTo
from geometry_msgs.msg import Point
import math
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import PoseWithCovariance
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)
import math
from entregavel_projeto.pega_creeper import PegaCreeper
# Adicione aqui os imports necessários

class Labirinto(Node): # Mude o nome da classe
    def __init__(self):
        super().__init__('labirinto_node') # Mude o nome do nó
        # Outra Herança que você queira fazer
        self.goto_node = GoTo() # Cria o nó da Acao
        self.pegacreeper_node = PegaCreeper()

        self.robot_state = 'goto'
        self.state_machine = {
            'goto': self.goto, # Estado para GERENCIAR a ação
            'pega': self.pega,
            'done': self.done
        }

        self.estados_clientes = ['goto'] # Coloque aqui os estados que são "cliente de ação".

        # Inicialização de variáveis
        self.twist = Twist()
        self.point = Point()
        self.vertices = None
        self.lados = 0
        self.amcl_x = None
        self.amcl_y = None
        self.amcl_o = None
        self.map_x = None
        self.map_y = None
        self.map_o = None
        self.pontos = [(0.8, 0.0), (0.8, 0.6), (1.9, 0.5), (1.9, 0.0),
                       (1.7, 0.0), (1.9, 0.0), (2.0, 0.5), (3.0, 0.5),
                        (3.0, -0.5)]
        self.ponto = 0
        self.pegou = False

        # QoS para /acml_pose
        amcl_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
        durability=DurabilityPolicy.VOLATILE,
        )
        
        # QoS para /map_pose
        map_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
        durability=DurabilityPolicy.VOLATILE,
        )
        
        
        # Subscribers
        ## Coloque aqui os subscribers
        self.amcl_subscription = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.amcl_callback,
            amcl_qos
        )

        self.map_subscription = self.create_subscription(
            PoseWithCovariance,
            '/map_pose',
            self.map_callback,
            map_qos
            )
        
        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        ## Coloque aqui os publishers

        ## Por fim, inicialize o timer
        self.timer = self.create_timer(0.1, self.control)

    def yaw_from_quaternion(self, q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def amcl_callback(self, msg: PoseWithCovarianceStamped):
        self.amcl_x = msg.pose.pose.position.x
        self.amcl_y = msg.pose.pose.position.y
        self.amcl_o = self.yaw_from_quaternion(msg.pose.pose.orientation)

    def map_callback(self, msg: PoseWithCovariance):
        self.map_x = msg.pose.position.x
        self.map_y = msg.pose.position.y
        self.map_o = self.yaw_from_quaternion(msg.pose.orientation)

    def goto(self):
        # if self.vertices is None:
        #     x0, y0, yaw0 = self.goto_node.x, self.goto_node.y, self.goto_node.yaw
        #     c, s = math.cos(yaw0), math.sin(yaw0)
        #     lado = 1.1 # Tamanho de cada lado do quadrado
        #     coordenadas = (1, 0), (1, 1), (0, 1), (0, 0) # Coordenadas dos vértices
        #     for a, b in coordenadas:
        #         self.vertices = [(x0 + lado * (a * c - b * s), y0 + lado * (a * s + b * c))]
        #     print(f'Vertices: {self.vertices}')
        # if not self.start:
        #     print(self.amcl_x, self.amcl_y)
        #     self.start = True
        #     for i in range(len(self.pontos)):
        #         self.pontos[i] = (self.pontos[i][0] - self.amcl_x, self.pontos[i][1] - self.amcl_y)

        if self.goto_node.robot_state == 'done':
            # Chegou no 5º ponto → pega o creeper antes de seguir
            if self.ponto == 5 and not self.pegou:
                self.robot_state = 'pega'
                return

            if self.ponto == len(self.pontos):
                print("[ACAO] Finalizada.")
                self.robot_state = 'done'
                return
    
            self.point.x, self.point.y = self.pontos[self.ponto]
            print(f'Indo para o ponto {self.ponto + 1}: ({self.point.x:.2f}, {self.point.y:.2f})')
            self.goto_node.reset(self.point)
            self.ponto += 1

        rclpy.spin_once(self.goto_node, timeout_sec=0.5)

    def pega(self):
        self.pegacreeper_node.reset()
        while self.pegacreeper_node.robot_state != 'done':
            rclpy.spin_once(self.pegacreeper_node)
        self.pegou = True
        self.robot_state = 'goto'

    def done(self):
        self.twist = Twist()

    def control(self): # Controla a máquina de estados - eh chamado pelo timer
        print(f'Estado Atual: {self.robot_state}')
        self.state_machine[self.robot_state]() # Chama o método do estado atual 
        if self.robot_state not in self.estados_clientes: # Se o estado atual não é um estado "cliente de ação"
            self.cmd_vel_pub.publish(self.twist) # Publica a velocidade
 
def main(args=None):
    rclpy.init(args=args) # Inicia o ROS2
    ros_node = Labirinto() # Cria o nó

    while not ros_node.robot_state == 'done': # Enquanto o robô não estiver parado
        rclpy.spin_once(ros_node) # Processa os callbacks e o timer

    ros_node.destroy_node() # Destroi o nó
    rclpy.shutdown() # Encerra o ROS2

if __name__ == '__main__':
    main()