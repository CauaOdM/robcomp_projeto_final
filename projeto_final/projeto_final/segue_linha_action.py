import os
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, CompressedImage
from cv_bridge import CvBridge
from rclpy.qos import ReliabilityPolicy, QoSProfile
from std_msgs.msg import String
import cv2

class SegueLinha(Node): # Mude o nome da classe
    def __init__(self): # Mude o nome do nó
        super().__init__('seguelinha_node')
        self.timer = None
        self.running = True
        self.declare_parameter('mostrar_imagem', False)
        self.declare_parameter('idade_max_imagem_s', 1.0)
        self.declare_parameter('tempo_limite_sem_linha_s', 20.0)
        self.ultima_imagem_ns = None
        self.sem_linha_desde_ns = None
        self.failed = False

        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(
            CompressedImage,
            '/camera/image_raw/compressed',
            self.image_callback,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        

        self.robot_state = 'done' # Comece em 'done' - reset iniciará a ação
        self.state_machine = { # Adicione quantos estados forem necessários
            'seguir': self.seguir,
            'girar': self.girar,
            'stop': self.stop,
            'done': self.done,
        }

        # Inicialização de variáveis
        self.cx_linha = None
        self.erro = None
        self.w = None
        self.kp = -0.15
        self.w_busca = -0.4 # velocidade de giro sem linha (negativo = horario/direita)
        # False: sem linha, continua virando (truque do cx_linha na borda direita)
        # True: sem linha, para e gira no lugar ate achar (usado depois do labirinto)
        self.girar_sem_linha = False
    

        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        # Subscribers
        # ...

    def reset(self):
        self.twist = Twist()
        self.cx_linha = self.erro = None
        self.ultima_imagem_ns = None
        self.sem_linha_desde_ns = None
        self.failed = False
        self.robot_state = 'seguir' # Inicie a ação
        if self.timer is None:
            self.timer = self.create_timer(0.25, self.control) # Timer para o controle
        ### Iniciar variaveis da ação
        # 1. Tempo inicial

    def seguir(self):
        if self.cx_linha is None or self.erro is None:
            self.robot_state = 'girar' # perdeu a linha: para e gira ate achar
            self.girar()
            return
        vel = self.kp * self.erro
        if vel > 0.5:
            self.twist.angular.z = 0.5
        elif vel < -0.5:
            self.twist.angular.z = -0.5
        else:
            self.twist.angular.z = vel

        self.twist.linear.x = 0.22

    def girar(self):
        if self.cx_linha is not None and self.erro is not None:
            self.robot_state = 'seguir' # achou a linha: volta a seguir
            self.seguir()
            return
        self.twist = Twist()
        self.twist.linear.x = 0.0 # parado
        self.twist.angular.z = self.w_busca # gira no lugar

    def stop(self):
        self.twist = Twist() # Zera a velocidade
        self.cmd_vel_pub.publish(self.twist)
        if self.timer is not None:
            self.timer.cancel() # Finaliza o timer
            self.timer = None
        self.robot_state = 'done' # Ação finalizada
    
    def done(self):
        self.twist = Twist() # Zera a velocidade

    def control(self): # Controla a máquina de estados - eh chamado pelo timer
        if (self.ultima_imagem_ns is None or
                (self.get_clock().now().nanoseconds - self.ultima_imagem_ns) / 1e9 >
                self.get_parameter('idade_max_imagem_s').value):
            self.twist = Twist()
            self.cmd_vel_pub.publish(self.twist)
            return
        if (self.sem_linha_desde_ns is not None and
                (self.get_clock().now().nanoseconds - self.sem_linha_desde_ns) / 1e9 >
                self.get_parameter('tempo_limite_sem_linha_s').value):
            self.failed = True
            self.stop()
            return
        self.state_machine[self.robot_state]() # Chama o método do estado atual 
        self.cmd_vel_pub.publish(self.twist) # Publica a velocidade

    def image_callback(self, msg):
        cv_image = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8") # if CompressedImage
        self.ultima_imagem_ns = self.get_clock().now().nanoseconds
        self.h = cv_image.shape[0] // 2
        self.w = cv_image.shape[1] // 2
        cv_image = cv_image[self.h:self.h * 2]
        if self.get_parameter('mostrar_imagem').value and (os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY')):
            cv2.imshow('SegueLinha', cv_image)
            cv2.waitKey(1)
        # Faça aqui o processamento da imagem
        # ou chame uma classe ou função que faça isso
        self.cx_linha = self.encontra_segmento(cv_image.copy())
        if self.cx_linha is None:
            if self.sem_linha_desde_ns is None:
                self.sem_linha_desde_ns = self.ultima_imagem_ns
            if self.girar_sem_linha:
                self.erro = None # sem linha: o estado 'girar' cuida disso
                return
            # sem linha: finge que ela esta na borda DIREITA da imagem,
            # entao o robo continua andando e virando para a direita
            self.cx_linha = 1.5 * self.w
        else:
            self.sem_linha_desde_ns = None
        self.calcula_erro(self.cx_linha)

    def encontra_segmento(self, img):
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        img_hsv = cv2.cvtColor(img.copy(), cv2.COLOR_BGR2HSV)
        mask_amarela = cv2.inRange(img_hsv, (16,50,50), (33,255,255))
        mask_amarela = cv2.morphologyEx(mask_amarela, cv2.MORPH_OPEN, kernel)
        mask_amarela = cv2.morphologyEx(mask_amarela, cv2.MORPH_CLOSE, kernel)

        contornos, _ = cv2.findContours(mask_amarela, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
        try:
            maior = max(contornos, key=cv2.contourArea)
        except Exception:
            return None
        if cv2.contourArea(maior) < 800:
            return None
        cX, cY = self.find_center(maior)
        return cX

    def find_center(self, contorno):
        M = cv2.moments(contorno)
        cX = int(M["m10"] / M["m00"])
        cY = int(M["m01"] / M["m00"])
        return cX, cY

    def calcula_erro(self, cX):
        try:
            self.erro = (cX - self.w) / self.w
        except Exception as e:
            self.erro = 2 * self.w // 3
 
def main(args=None):
    rclpy.init(args=args) # Inicia o ROS2
    ros_node = SegueLinha() # Cria o nó

    rclpy.spin_once(ros_node) # Processa as callbacks uma vez
    ros_node.reset() # Reseta o nó para iniciar a ação

    while not ros_node.robot_state == 'done': # Enquanto a ação não estiver finalizada
        rclpy.spin_once(ros_node) # Processa os callbacks e o timer

    ros_node.destroy_node() # Destroi o nó
    rclpy.shutdown()    # Finaliza o ROS2

if __name__ == '__main__': # Executa apenas se for o arquivo principal
    main()
