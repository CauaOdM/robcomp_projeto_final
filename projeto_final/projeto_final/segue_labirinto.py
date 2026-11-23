import rclpy
import numpy as np
from rclpy.node import Node
from rclpy.qos import ReliabilityPolicy, QoSProfile
from geometry_msgs.msg import Twist, Point
# Importar a classe da acao do arquivo, como por exemplo
from entregavel_projeto.goto import GoTo
from entregavel_projeto.pega_creeper import PegaCreeper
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
import time
from entregavel_projeto.segue_linha_action import SegueLinha
# Adicione aqui os imports necessários

class Labirinto(Node): # Mude o nome da classe
    def __init__(self):
        super().__init__('labirinto_node') # Mude o nome do nó
        # Outra Herança que você queira fazer
        # Pose continua no frame map: auxiliar amcl.py remapeado para /map_pose.
        # O /amcl_pose do Nav2 so e publicado a cada 0.25 m / 0.2 rad (update_min_d/a),
        # lento demais para o controle proporcional do GoTo.
        self.goto_node = GoTo(topico_pose='/map_pose') # Cria o nó da Acao
        self.seguelinha_node = SegueLinha()
        self.pegacreeper_node = PegaCreeper()

        self.robot_state = 'segue'
        self.state_machine = {
            'goto': self.goto, # Estado para GERENCIAR a ação
            'segue': self.segue,
            'pega': self.pega,
            'entregar': self.entregar,
            'done': self.done
        }

        self.estados_clientes = ['goto', 'segue'] # Coloque aqui os estados que são "cliente de ação".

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
        self.pontos = [(0.8, 0.0), (0.8, 0.6), (1.9, 0.6), (1.9, 0.0),
                       (1.7, 0.0), (1.9, 0.0), (1.9, 0.5), (3.0, 0.5),
                        (3.0, 0.0)]
        self.ponto = 0
        self.segue_iniciado = False
        self.pegou = False
        self.comeco_labirinto = False
        self.terminou_labirinto = False
        # Regiao inicial = onde o robo estava quando o no comecou (primeira pose recebida)
        self.x_inicio = None
        self.y_inicio = None
        self.raio_inicio = 0.35   # chegou na regiao inicial se estiver a menos de X m dela - AJUSTAR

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
            '/map_pose',
            self.amcl_callback,
            amcl_qos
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
        if self.x_inicio is None:
            self.x_inicio, self.y_inicio = self.amcl_x, self.amcl_y
            print(f'Regiao inicial: ({self.x_inicio:.2f}, {self.y_inicio:.2f})')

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
                self.robot_state = 'segue'
                self.segue_iniciado = False
                self.terminou_labirinto = True
                self.seguelinha_node.girar_sem_linha = True # na volta: sem linha, para e gira
                return

            self.point.x, self.point.y = self.pontos[self.ponto]
            print(f'Indo para o ponto {self.ponto + 1}: ({self.point.x:.2f}, {self.point.y:.2f})')
            self.goto_node.reset(self.point)
            self.ponto += 1

        rclpy.spin_once(self.goto_node, timeout_sec=0.5)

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
                self.robot_state = 'goto'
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
                self.robot_state = 'entregar'

    def pega(self):
        self.pegacreeper_node.reset()
        while self.pegacreeper_node.robot_state != 'done':
            rclpy.spin_once(self.pegacreeper_node)
        self.pegou = True
        self.robot_state = 'goto'

    def entregar(self):
        '''Solta o creeper na regiao inicial e para com a garra abaixada e fechada.'''
        garra = self.pegacreeper_node            # tem o controla_garra (bloqueia 2 s por comando)
        self.cmd_vel_pub.publish(Twist())        # garante o robo parado
        garra.controla_garra('baixo')
        garra.controla_garra('abrir')
        # recua um pouco para a garra nao pegar o creeper de novo ao fechar
        re = Twist()
        re.linear.x = -0.1
        self.cmd_vel_pub.publish(re)
        time.sleep(1.5)
        self.cmd_vel_pub.publish(Twist())
        garra.controla_garra('fechar')
        self.twist = Twist()
        self.cmd_vel_pub.publish(self.twist)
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
    ros_node = Labirinto() # Cria o nó

    while not ros_node.robot_state == 'done': # Enquanto o robô não estiver parado
        rclpy.spin_once(ros_node) # Processa os callbacks e o timer

    ros_node.destroy_node() # Destroi o nó
    rclpy.shutdown() # Encerra o ROS2

if __name__ == '__main__':
    main()