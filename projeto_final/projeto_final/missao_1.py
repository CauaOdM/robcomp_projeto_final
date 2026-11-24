import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Point
from projeto_final.goto import GoTo


class Missao1(Node):
    def __init__(self):
        super().__init__('missao1_node')
        self.goto_node = GoTo()
        self.robot_state = 'goto'
        self.state_machine = {'goto': self.goto, 'done': self.done}
        self.estados_clientes = ['goto']
        self.twist = Twist()
        self.point = Point()
        self.pontos = [(0.8, 0.0), (0.8, 0.6), (1.9, 0.5), (1.9, 0.0), (1.7, 0.0), (1.9, 0.0), (2.0, 0.5), (3.0, 0.5), (3.0, -0.5)]
        self.ponto = 0
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.control)

    def goto(self):

        if self.goto_node.robot_state == 'done':
            if self.ponto == len(self.pontos):
                print("[ACAO] Finalizada.")
                self.robot_state = 'done'
                return
    
            self.point.x, self.point.y = self.pontos[self.ponto]
            print(f'Indo para o ponto {self.ponto + 1}: ({self.point.x:.2f}, {self.point.y:.2f})')
            self.goto_node.reset(self.point)
            self.ponto += 1

        rclpy.spin_once(self.goto_node, timeout_sec=0.5)

    def done(self):
        self.twist = Twist()

    def control(self): # Controla a máquina de estados - eh chamado pelo timer
        print(f'Estado Atual: {self.robot_state}')
        self.state_machine[self.robot_state]() # Chama o método do estado atual 
        if self.robot_state not in self.estados_clientes: # Se o estado atual não é um estado "cliente de ação"
            self.cmd_vel_pub.publish(self.twist) # Publica a velocidade

def main(args=None):
    rclpy.init(args=args) # Inicia o ROS2
    ros_node = Missao1() # Cria o nó

    while not ros_node.robot_state == 'done': # Enquanto o robô não estiver parado
        rclpy.spin_once(ros_node) # Processa os callbacks e o timer

    ros_node.destroy_node() # Destroi o nó
    rclpy.shutdown() # Encerra o ROS2

if __name__ == '__main__':
    main()