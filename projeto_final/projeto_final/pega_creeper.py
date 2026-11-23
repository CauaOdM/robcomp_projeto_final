import rclpy
import numpy as np
from rclpy.node import Node
from geometry_msgs.msg import Twist
from robcomp_util.garra import Garra
from sensor_msgs.msg import Image, CompressedImage
from cv_bridge import CvBridge
from rclpy.qos import ReliabilityPolicy, QoSProfile
from std_msgs.msg import String
import cv2
import math
from robcomp_interfaces.msg import TaginfoArray
from robcomp_util.laser import Laser
from robcomp_util.odom import Odom

class PegaCreeper(Node, Garra, Laser, Odom): # Mude o nome da classe
    def __init__(self): # Mude o nome do nó
        Node.__init__(self, 'pega_creeper_node')
        Garra.__init__(self)
        Laser.__init__(self)
        Odom.__init__(self)

        self.robot_state = 'done'
        self.state_machine = { # Adicione quantos estados forem necessários
            'centralizar': self.centralizar,
            'aproximar': self.aproximar,
            'pegar': self.pegar,
            'devolver': self.devolver,
            'voltar': self.voltar,
            'stop': self.stop,
            'done': self.done,
        }

        # Inicialização de variáveis
        self.bridge = CvBridge()
        self.tags = []
        self.w = None
        self.cX = None # cX do marcador do creeper
        self.erro = None
        self.kp = -0.2
        self.cima = False
        self.abrir = False
        self.fechou = False
        self.baixo = False
        self.H = 9.5 # Distância entre centro do marcador e corpo de creeper
        self.timer = None
        self.f = 1412.3364253698408 # Obtido apos usar encontra_foco
        self.D = None
        self.start = None
        self.ultima_aprox = False
        self.erro_gir = None
        self.goal_yaw = math.radians(180)

        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        # Subscribers
        self.image_sub = self.create_subscription(
        CompressedImage,
        '/camera/image_raw/compressed',
        self.image_callback,
        QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))

        self.tag_sub = self.create_subscription(
        TaginfoArray,
        '/tag_list',
        self.tag_callback,
        QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))

    def tag_callback(self, msg: TaginfoArray):
        self.tags = msg.tags
    
    def reset(self):
        self.twist = Twist()
        self.robot_state = 'centralizar' # Inicie a ação
        # Reseta as flags da garra para a ação poder rodar de novo
        self.baixo = self.abrir = self.fechou = self.cima = False
        self.ultima_aprox = False
        self.D = None
        if self.timer is None:
            self.timer = self.create_timer(0.25, self.control) # Timer para o controle
        ### Iniciar variaveis da ação
        # 1. Tempo inicial
    
    def encontrar_foco(self, img, H, D, center):
        '''Calibrar a câmera do robô'''
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        img_hsv = cv2.cvtColor(img.copy(), cv2.COLOR_BGR2HSV)

        mask_vermelho = cv2.inRange(img_hsv, (161,120,120), (180,255,255))
        mask_vermelho = cv2.morphologyEx(mask_vermelho, cv2.MORPH_OPEN, kernel)
        mask_vermelho = cv2.morphologyEx(mask_vermelho, cv2.MORPH_CLOSE, kernel)

        # Encontra contornos
        contornos_azul, _ = cv2.findContours(mask_vermelho.copy(), cv2.RETR_TREE, cv2.CHAIN_APPROX_NONE)
        maior_azul = max(contornos_azul, key=cv2.contourArea)
        Ma = cv2.moments(maior_azul)

        # Distância entre centros
        h = math.sqrt((center[0] - int(Ma["m10"] / Ma["m00"])) ** 2 + (center[1] - int(Ma["m01"] / Ma["m00"])) ** 2)
        f = D * h / H
        return f

    def calcula_h(self, img, center):
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        img_hsv = cv2.cvtColor(img.copy(), cv2.COLOR_BGR2HSV)
        
        mask_vermelho = cv2.inRange(img_hsv, (161,120,120), (180,255,255))
        mask_vermelho = cv2.morphologyEx(mask_vermelho, cv2.MORPH_OPEN, kernel)
        mask_vermelho = cv2.morphologyEx(mask_vermelho, cv2.MORPH_CLOSE, kernel)

        # Encontra contornos
        contornos_azul, _ = cv2.findContours(mask_vermelho.copy(), cv2.RETR_TREE, cv2.CHAIN_APPROX_NONE)
        try:
            maior_azul = max(contornos_azul, key=cv2.contourArea)
        except ValueError:
            return None
        Ma = cv2.moments(maior_azul)

        h = math.sqrt((center[0] - int(Ma["m10"] / Ma["m00"])) ** 2 + (center[1] - int(Ma["m01"] / Ma["m00"])) ** 2)
        return h

    def calcula_D(self, h):
        return self.f * self.H / h

    def aproximar(self):
        print(self.D)
        if not self.ultima_aprox:
            if self.D is not None and abs(self.D) <= 27:
                self.robot_state = "pegar" 
                self.twist = Twist()
            elif self.erro <= 0.05:
                self.twist.linear.x = 0.1

            if abs(self.erro) > 0.05:
                self.robot_state = "centralizar"
                self.twist = Twist()

        else:
            now = self.get_clock().now().nanoseconds / (10 ** 9)
            dt = now - self.start
            if dt > 0.5:
                self.twist = Twist()
                self.robot_state = "pegar"
            else:
                self.twist.linear.x = 0.1

    def calcula_erro(self):
        try:
            self.erro = (self.cX - self.w) / self.w
        except Exception as e:
            self.erro = None
        
    def centralizar(self):
        try:
            vel = (self.kp * self.erro)
        except TypeError as t:
            self.twist = Twist()
            return None
        if vel > 0.5:
            self.twist.angular.z = 0.5
        elif vel < -0.5:
            self.twist.angular.z = -0.5
        else:
            self.twist.angular.z = vel

        # Se estiver quase centralizado
        if abs(self.erro) < 0.05:
            self.robot_state = 'aproximar'

    def pegar(self):
        if not self.baixo:
            self.controla_garra('baixo')
            self.baixo = True
        elif not self.abrir:
            self.controla_garra('abrir')
            self.abrir = True
            self.robot_state = "aproximar"
            self.start = self.get_clock().now().nanoseconds / (10 ** 9)
            self.ultima_aprox = True
        elif not self.fechou:
            self.controla_garra('fechar')
            self.fechou = True
        elif not self.cima:
            self.controla_garra('cima')
            self.cima = True

        if self.cima and self.fechou:
            self.robot_state = 'stop'
            self.baixo = False
            self.abrir = False

    def devolver(self):
        if not self.baixo:
            self.controla_garra('baixo')
            self.baixo = True
        elif not self.abrir:
            self.controla_garra('abrir')
            self.abrir = True

        if self.baixo and self.abrir:
            self.robot_state = 'voltar'
            self.start = self.get_clock().now().nanoseconds / (10 ** 9)

    def voltar(self):
        self.erro = math.degrees(self.ajuste_angulo(self.goal_yaw - self.yaw))
        if self.erro > 0:
            self.twist.angular.z = 0.5
        else:
            self.twist.angular.z = -0.5
        if abs(self.erro) < 2:
            now = self.get_clock().now().nanoseconds / (10 ** 9)
            self.twist.angular.z = 0.0
            self.twist.linear.x = 0.1

            if (now - self.start) > 3:
                self.robot_state = 'stop'


    def ajuste_angulo(self, angulo):
        """Ajusta o ângulo para o intervalo [-pi, pi]."""
        return np.arctan2(np.sin(angulo), np.cos(angulo))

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

    def image_callback(self, msg):
        cv_image = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8") # if CompressedImage
        if self.tags:
            center = (self.tags[0].center.x, self.tags[0].center.y)
            h = self.calcula_h(cv_image, center)
            self.D = self.calcula_D(h) if h is not None else 20
            print(h, self.D)
        # Perto do creeper a tag pode sair do campo de visão (self.tags vazio).
        # Nesse caso usamos o laser, senão self.D fica congelado num valor antigo
        # e o robô nunca entra no estado 'pegar'.
        if self.D is not None and self.D < 60 and hasattr(self, 'front'):
            self.D = min(self.front) * 100
        self.w = cv_image.shape[1] // 2
        try:
            self.cX = self.tags[0].center.x
        except Exception:
            self.cX = self.w
        self.calcula_erro()
        cv2.imshow('Image', cv_image)
        cv2.waitKey(1)
        # Faça aqui o processamento da imagem
        # ou chame uma classe ou função que faça isso
 
def main(args=None):
    rclpy.init(args=args) # Inicia o ROS2
    ros_node = PegaCreeper() # Cria o nó

    rclpy.spin_once(ros_node) # Processa as callbacks uma vez
    ros_node.reset() # Reseta o nó para iniciar a ação

    while not ros_node.robot_state == 'done': # Enquanto a ação não estiver finalizada
        rclpy.spin_once(ros_node) # Processa os callbacks e o timer

    ros_node.destroy_node() # Destroi o nó
    rclpy.shutdown()    # Finaliza o ROS2

if __name__ == '__main__': # Executa apenas se for o arquivo principal
    main()