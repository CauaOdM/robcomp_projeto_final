"""
Missao 5 - Explorar e encontrar a saida (labirinto desconhecido).

Ideia: exploracao por FRONTEIRAS.
  - O Cartographer constroi o mapa (/map, OccupancyGrid) enquanto o robo anda.
  - Uma "fronteira" e uma celula LIVRE (0) vizinha de uma celula DESCONHECIDA (-1).
    Ir ate uma fronteira = ir ate a borda do que ja conhecemos, para revelar mais mapa.
  - Agrupamos as celulas de fronteira em clusters, escolhemos o melhor cluster
    e mandamos o Nav2 (action NavigateToPose) levar o robo ate la.
    O Nav2 cuida do planejamento de trajetoria e de desviar de obstaculos.
  - Quando chega (ou falha), escolhe outra fronteira. Repete ate achar a saida.
  - MURO VIRTUAL: um segmento atras do ponto de partida fecha a entrada. So valem
    fronteiras alcancaveis pelo espaco livre sem cruzar o muro, senao o robo volta
    pela entrada e explora a arena aberta do lado de fora. O mapa com o muro e
    republicado em /map_explora para o Nav2 tambem nao planejar caminhos por ali.

Pre-requisitos (cada um em um terminal):
  ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True
  ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:='topic://map' \
      params_file:=$(ros2 pkg prefix entregavel_projeto)/share/entregavel_projeto/config/nav2_explora.yaml
  ros2 run entregavel_projeto amcl --ros-args -r /amcl_pose:=/map_pose -p use_sim_time:=True
  ros2 run entregavel_projeto explora
(no robo real troque para use_sim_time:=False)
"""
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus


class ExploraLabirinto(Node):
    def __init__(self):
        super().__init__('explora_labirinto_node')

        # ---------------- parametros ajustaveis ----------------
        self.min_cluster = 8          # fronteiras com menos celulas sao ignoradas (ruido)
        self.dist_min_alvo = 0.10     # nao escolhe fronteira colada no robo (m)
        self.dist_saida = 3.0         # HEURISTICA de saida: distancia do ponto inicial (m) - AJUSTAR
        self.raio_blacklist = 0.30    # fronteiras perto de alvos que falharam sao ignoradas (m)
        self.limiar_livre = 50        # celula com ocupacao < 50 (de 0..100) conta como livre
        self.dist_muro = 0.20         # muro virtual comeca X m atras do ponto inicial
        self.espessura_muro = 0.40    # e se estende mais X m para tras (cobre a fachada mesmo
                                      # se o robo comecar um pouco para dentro ou torto)
        self.meia_largura_muro = 0.80 # metade do comprimento do muro (m): entrada tem ~0.8 m, sobra folga

        # ---------------- estado ----------------
        self.mapa = None              # OccupancyGrid mais recente
        self.x = self.y = self.yaw = None
        self.x0 = self.y0 = None      # ponto de partida (entrada)
        self.yaw0 = None              # para onde o robo apontava no inicio (para dentro)
        self.blacklist = []           # alvos onde o Nav2 falhou
        self.goal_handle = None
        self.navegando = False

        self.robot_state = 'espera'
        self.state_machine = {
            'espera': self.espera,      # aguarda mapa + pose + Nav2
            'escolhe': self.escolhe,    # escolhe a proxima fronteira
            'navega': self.navega,      # Nav2 levando o robo ate a fronteira
            'done': self.done,
        }

        # ---------------- subscribers ----------------
        # /map e publicado com durabilidade TRANSIENT_LOCAL pelo Cartographer
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)

        pose_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(PoseWithCovarianceStamped, '/map_pose', self.pose_callback, pose_qos)

        # mapa com o muro virtual, para o costmap global do Nav2 (ver config/nav2_explora.yaml)
        self.map_explora_pub = self.create_publisher(OccupancyGrid, '/map_explora', map_qos)

        # ---------------- cliente de acao do Nav2 ----------------
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.timer = self.create_timer(0.5, self.control)

    # =============== callbacks ===============
    def map_callback(self, msg: OccupancyGrid):
        self.mapa = msg
        if self.x0 is None:
            self.map_explora_pub.publish(msg)   # ainda sem ponto inicial: repassa sem muro
            return
        muro = self.mascara_muro()
        grid = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        grid[muro] = 100                         # muro vira obstaculo
        copia = OccupancyGrid()
        copia.header = msg.header
        copia.info = msg.info
        copia.data = grid.flatten().tolist()
        self.map_explora_pub.publish(copia)

    def pose_callback(self, msg: PoseWithCovarianceStamped):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if self.x0 is None:
            self.x0, self.y0, self.yaw0 = self.x, self.y, self.yaw
            self.get_logger().info(
                f'Ponto inicial: ({self.x0:.2f}, {self.y0:.2f}), yaw {math.degrees(self.yaw0):.0f} graus')

    # =============== conversao celula <-> metro ===============
    def celula_para_mundo(self, linha, coluna):
        info = self.mapa.info
        x = info.origin.position.x + (coluna + 0.5) * info.resolution
        y = info.origin.position.y + (linha + 0.5) * info.resolution
        return x, y

    def mundo_para_celula(self, x, y):
        info = self.mapa.info
        coluna = int((x - info.origin.position.x) / info.resolution)
        linha = int((y - info.origin.position.y) / info.resolution)
        return linha, coluna

    # =============== muro virtual ===============
    def mascara_muro(self):
        """Celulas do muro virtual: segmento perpendicular a direcao inicial,
        dist_muro atras do ponto de partida. Retorna matriz booleana do tamanho do mapa."""
        info = self.mapa.info
        muro = np.zeros((info.height, info.width), dtype=bool)
        fx, fy = math.cos(self.yaw0), math.sin(self.yaw0)   # "frente" no inicio
        px, py = -fy, fx                                     # perpendicular
        cx, cy = self.x0 - self.dist_muro * fx, self.y0 - self.dist_muro * fy
        passo = info.resolution / 2
        n = int(self.meia_largura_muro / passo)
        camadas = [-k * passo for k in range(int(self.espessura_muro / passo) + 1)]
        for i in range(-n, n + 1):
            for esp in camadas:
                x = cx + i * passo * px + esp * fx
                y = cy + i * passo * py + esp * fy
                l, c = self.mundo_para_celula(x, y)
                if 0 <= l < info.height and 0 <= c < info.width:
                    muro[l, c] = True
        return muro

    def regiao_alcancavel(self, livre):
        """BFS (vizinhanca 4) pelas celulas livres a partir do robo, sem cruzar o muro."""
        info = self.mapa.info
        passavel = livre & ~self.mascara_muro()
        alcancavel = np.zeros_like(passavel)
        l0, c0 = self.mundo_para_celula(self.x, self.y)
        if not (0 <= l0 < info.height and 0 <= c0 < info.width):
            return alcancavel
        # a celula do robo as vezes nao conta como livre: comeca da livre mais proxima (raio 5)
        if not passavel[l0, c0]:
            candidatos = [(l0 + dl, c0 + dc) for dl in range(-5, 6) for dc in range(-5, 6)
                          if 0 <= l0 + dl < info.height and 0 <= c0 + dc < info.width
                          and passavel[l0 + dl, c0 + dc]]
            if not candidatos:
                return alcancavel
            l0, c0 = min(candidatos, key=lambda p: (p[0] - l0) ** 2 + (p[1] - c0) ** 2)
        fila = deque([(l0, c0)])
        alcancavel[l0, c0] = True
        while fila:
            l, c = fila.popleft()
            for nl, nc in ((l + 1, c), (l - 1, c), (l, c + 1), (l, c - 1)):
                if 0 <= nl < info.height and 0 <= nc < info.width \
                        and passavel[nl, nc] and not alcancavel[nl, nc]:
                    alcancavel[nl, nc] = True
                    fila.append((nl, nc))
        return alcancavel

    # =============== deteccao de fronteiras ===============
    def encontra_fronteiras(self):
        """Retorna lista de clusters; cada cluster e uma lista de (linha, coluna)."""
        info = self.mapa.info
        grid = np.array(self.mapa.data, dtype=np.int8).reshape(info.height, info.width)

        # O Cartographer publica PROBABILIDADE de ocupacao (0..100), nao so 0/100.
        # Celulas recem-vistas na borda do mapa ficam com valores intermediarios
        # (~40-50), entao "grid == 0" quase nunca encosta no desconhecido.
        # Consideramos livre tudo que e conhecido e com ocupacao < limiar_livre.
        livre = (grid >= 0) & (grid < self.limiar_livre)
        desconhecido = grid == -1

        # celula desconhecida em algum dos 4 vizinhos?
        viz_desc = np.zeros_like(desconhecido)
        viz_desc[1:, :] |= desconhecido[:-1, :]
        viz_desc[:-1, :] |= desconhecido[1:, :]
        viz_desc[:, 1:] |= desconhecido[:, :-1]
        viz_desc[:, :-1] |= desconhecido[:, 1:]

        # so fronteiras que o robo alcanca sem passar pelo muro virtual (ficar dentro do labirinto)
        fronteira = livre & viz_desc & self.regiao_alcancavel(livre)

        # agrupa celulas de fronteira conectadas (BFS, vizinhanca 8)
        visitado = np.zeros_like(fronteira)
        clusters = []
        for l, c in zip(*np.nonzero(fronteira)):
            if visitado[l, c]:
                continue
            fila = deque([(l, c)])
            visitado[l, c] = True
            cluster = []
            while fila:
                cl, cc = fila.popleft()
                cluster.append((cl, cc))
                for dl in (-1, 0, 1):
                    for dc in (-1, 0, 1):
                        nl, nc = cl + dl, cc + dc
                        if 0 <= nl < info.height and 0 <= nc < info.width \
                                and fronteira[nl, nc] and not visitado[nl, nc]:
                            visitado[nl, nc] = True
                            fila.append((nl, nc))
            if len(cluster) >= self.min_cluster:
                clusters.append(cluster)
        return clusters

    def escolhe_alvo(self, clusters):
        """Escolhe o cluster mais proximo do robo (estrategia simples - pode melhorar)."""
        melhor, melhor_custo = None, float('inf')
        for cluster in clusters:
            # usa a celula do cluster mais proxima do centroide (centroide pode cair numa parede)
            cl = np.mean([p[0] for p in cluster])
            cc = np.mean([p[1] for p in cluster])
            l, c = min(cluster, key=lambda p: (p[0] - cl) ** 2 + (p[1] - cc) ** 2)
            x, y = self.celula_para_mundo(l, c)

            dist = math.hypot(x - self.x, y - self.y)
            if dist < self.dist_min_alvo:
                continue
            if any(math.hypot(x - bx, y - by) < self.raio_blacklist for bx, by in self.blacklist):
                continue
            custo = dist - 0.01 * len(cluster)   # perto e grande = melhor
            if custo < melhor_custo:
                melhor, melhor_custo = (x, y), custo
        return melhor

    # =============== deteccao da saida ===============
    def chegou_na_saida(self):
        """
        TODO: esta e a parte que depende do cenario! Opcoes:
          - distancia ao ponto inicial maior que X (heuristica abaixo);
          - robo saiu da regiao do labirinto (coordenada passou de um limite);
          - camera viu a linha de volta (reaproveitar o segue-linha).
        """
        return math.hypot(self.x - self.x0, self.y - self.y0) > self.dist_saida

    # =============== estados ===============
    def espera(self):
        if self.mapa is None or self.x is None:
            self.get_logger().info('Aguardando /map e /map_pose...')
            return
        if not self.nav_client.wait_for_server(timeout_sec=0.1):
            self.get_logger().info('Aguardando Nav2 (navigate_to_pose)...')
            return
        self.robot_state = 'escolhe'

    def escolhe(self):
        if self.chegou_na_saida():
            self.get_logger().info('SAIDA encontrada!')
            self.robot_state = 'done'
            return

        alvo = self.escolhe_alvo(self.encontra_fronteiras())
        if alvo is None:
            self.get_logger().info('Sem fronteiras validas. Esperando o mapa atualizar...')
            return
        self.envia_goal(*alvo)
        self.robot_state = 'navega'

    def navega(self):
        if self.chegou_na_saida():
            self.cancela_goal()
            self.get_logger().info('SAIDA encontrada!')
            self.robot_state = 'done'
            return
        if not self.navegando:          # Nav2 terminou (sucesso ou falha)
            self.robot_state = 'escolhe'

    def done(self):
        pass

    # =============== Nav2 ===============
    def envia_goal(self, x, y):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.w = 1.0
        self.alvo_atual = (x, y)
        self.navegando = True
        self.get_logger().info(f'Indo para fronteira ({x:.2f}, {y:.2f})')
        self.nav_client.send_goal_async(goal).add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.get_logger().warn('Goal rejeitado pelo Nav2')
            self.blacklist.append(self.alvo_atual)
            self.navegando = False
            return
        self.goal_handle.get_result_async().add_done_callback(self.goal_result_callback)

    def goal_result_callback(self, future):
        status = future.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warn(f'Nav2 nao chegou (status {status}), blacklist no alvo')
            self.blacklist.append(self.alvo_atual)
        self.navegando = False

    def cancela_goal(self):
        if self.goal_handle is not None and self.navegando:
            self.goal_handle.cancel_goal_async()

    def control(self):
        self.state_machine[self.robot_state]()


def main(args=None):
    rclpy.init(args=args)
    node = ExploraLabirinto()
    while node.robot_state != 'done':
        rclpy.spin_once(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
