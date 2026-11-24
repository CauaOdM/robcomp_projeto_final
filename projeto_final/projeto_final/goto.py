import rclpy
import numpy as np
import math
from rclpy.node import Node
from geometry_msgs.msg import Twist, Point, PoseWithCovarianceStamped


class GoTo(Node):          # sem herdar Odom
    def __init__(self, topico_pose='/amcl_pose'):
        super().__init__('goto_node')
        self.timer = None
        self.twist = Twist()

        # Pose no frame map (vem do /amcl_pose)
        self.x = None
        self.y = None
        self.yaw = None

        self.robot_state = 'done'
        self.state_machine = {
            'center': self.center,
            'goto': self.goto,
            'stop': self.stop,
            'done': self.done,
        }

        self.destino = None
        self.erro = None
        self.distancia = None
        self.kp_angular = 0.4
        self.kp_linear = 1.0
        self.max_linear = 0.2
        self.max_angular = 0.5
        self.tol_dist = 0.08

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self.amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped, topico_pose, self.amcl_callback, 10)

    def amcl_callback(self, msg: PoseWithCovarianceStamped):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def reset(self, point : Point):
        self.twist = Twist()
        self.robot_state = 'center' # Inicie a ação
        if self.timer is None:
            self.timer = self.create_timer(0.25, self.control) # Timer para o controle
        ### Iniciar variaveis da ação
        # 1. Tempo inicial
        self.destino = (point.x, point.y)

    def center(self):
        if self.x is None:          # ainda não chegou /amcl_pose
            self.twist = Twist()
            return
    
        if self.yaw is not None:
            x_destino, y_destino = self.destino
            self.erro = self.get_angular_error(x_destino, y_destino)
            self.distancia = self.calcula_distancia(x_destino, y_destino)
            self.twist.angular.z = self.kp_angular * self.erro

            if abs(self.erro) < 0.1:
                self.robot_state = 'goto'

    def goto(self):
        if self.x is None:
            self.twist = Twist()
            return

        x_destino, y_destino = self.destino
        self.erro = self.get_angular_error(x_destino, y_destino)
        self.distancia = self.calcula_distancia(x_destino, y_destino)   # atualiza sempre
        print(f'dist={self.distancia:.3f}  erro_ang={self.erro:.2f}')

        # Chegou
        if self.distancia <= self.tol_dist:
            self.twist = Twist()
            self.robot_state = 'stop'
            return

        # Alvo ficou para trás / muito desalinhado → para e recentraliza
        if abs(self.erro) > math.pi / 2:
            self.twist = Twist()
            self.robot_state = 'center'
            return

        self.twist.linear.x = min(self.kp_linear * self.distancia, self.max_linear)
        self.twist.angular.z = float(np.clip(self.kp_angular * self.erro,
                                            -self.max_angular, self.max_angular))


    def get_angular_error(self, x_destino, y_destino):
        angulo = math.atan2(y_destino - self.y, x_destino - self.x)
        return self.ajuste_angulo(angulo - self.yaw)

    def ajuste_angulo(self, angulo):
        """Ajusta o ângulo para o intervalo [-pi, pi]."""
        return np.arctan2(np.sin(angulo), np.cos(angulo))

    def calcula_distancia(self, x_destino, y_destino):
        return math.sqrt((self.x - x_destino) ** 2 + (self.y - y_destino) ** 2)

    def stop(self):
        self.twist = Twist() # Zera a velocidade
        print("Parando o robô.")
        self.timer.cancel() # Finaliza o timer
        self.timer = None # Reseta a variável do timer
        self.robot_state = 'done' # Ação finalizada
    
    def done(self):
        self.twist = Twist() # Zera a velocidade

    def control(self): # Controla a máquina de estados - eh chamado pelo timer
        print(f'Estado Atual: {self.robot_state}')
        self.state_machine[self.robot_state]() # Chama o método do estado atual 
        self.cmd_vel_pub.publish(self.twist) # Publica a velocidade
 
def main(args=None):
    rclpy.init(args=args) # Inicia o ROS2
    ros_node = GoTo() # Cria o nó

    rclpy.spin_once(ros_node) # Processa as callbacks uma vez
    msg = Point()
    msg.x = 1.0
    msg.y = 1.0
    ros_node.reset(msg) # Reseta o nó para iniciar a ação

    while not ros_node.robot_state == 'done': # Enquanto a ação não estiver finalizada
        rclpy.spin_once(ros_node) # Processa os callbacks e o timer

    ros_node.destroy_node() # Destroi o nó
    rclpy.shutdown()    # Finaliza o ROS2

if __name__ == '__main__': # Executa apenas se for o arquivo principal
    main()