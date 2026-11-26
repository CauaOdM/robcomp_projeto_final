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

Executar com Cartographer (unico dono de map -> odom), Nav2 configurado para
/map_explora e a ponte de pose `ros2 run projeto_final amcl`.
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
from projeto_final.geometry import yaw_from_quaternion


class ExploraLabirinto(Node):
    def __init__(self):
        super().__init__('explora_labirinto_node')

        # ---------------- parametros ajustaveis ----------------
        self.min_cluster = 3          # boca de corredor pode gerar cluster pequeno
        self.dist_min_alvo = 0.10     # nao escolhe fronteira colada no robo (m)
        self.raio_blacklist = 0.30    # fronteiras perto de alvos que falharam sao ignoradas (m)
        self.limiar_livre = 50        # celula com ocupacao < 50 (de 0..100) conta como livre
        self.limiar_parede = 65       # entre 50 e 65, tratar como incerto
        self.dist_muro = 0.20         # muro virtual comeca X m atras do ponto inicial
        self.espessura_muro = 0.40    # e se estende mais X m para tras (cobre a fachada mesmo
                                      # se o robo comecar um pouco para dentro ou torto)
        self.meia_largura_muro = 1.00 # inclui folga lateral na entrada
        self.raio_robo = 0.20         # parede inflada para o centro da base
        self.raio_giro = 0.30         # inclui varredura da garra durante giro
        self.recuo_fronteira = 0.25   # para antes da celula junto ao desconhecido
        self.tempo_limite_goal_s = 120.0

        # ---------------- estado ----------------
        self.mapa = None              # OccupancyGrid mais recente
        self.x = self.y = self.yaw = None
        self.x0 = self.y0 = None      # ponto de partida (entrada)
        self.yaw0 = None              # para onde o robo apontava no inicio (para dentro)
        self.blacklist = []           # alvos onde o Nav2 falhou
        self.goal_handle = None
        self.navegando = False
        self.cancelar_pendente = False
        self.cancelamento_enviado = False
        self.saida_detectada = False
        self.alvo_atual = None
        self.fronteira_atual = None
        self.goal_inicio_ns = None
        self.pose_recebida_ns = self.mapa_recebido_ns = None
        self.muro_publicado_ns = None

        self.robot_state = 'espera'
        self.state_machine = {
            'espera': self.espera,      # aguarda mapa + pose + Nav2
            'escolhe': self.escolhe,    # escolhe a proxima fronteira
            'navega': self.navega,      # Nav2 levando o robo ate a fronteira
            'cancelando': self.cancelando,
            'cancelando_timeout': self.cancelando_timeout,
            'erro': self.done,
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
        self.mapa_recebido_ns = self.get_clock().now().nanoseconds
        self.publicar_mapa()

    def publicar_mapa(self):
        msg = self.mapa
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
        if self.muro_publicado_ns is None:
            self.muro_publicado_ns = self.get_clock().now().nanoseconds

    def pose_callback(self, msg: PoseWithCovarianceStamped):
        if msg.header.frame_id.lstrip('/') != 'map':
            return
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = yaw_from_quaternion(q)
        self.pose_recebida_ns = self.get_clock().now().nanoseconds
        if self.x0 is None:
            self.x0, self.y0, self.yaw0 = self.x, self.y, self.yaw
            self.get_logger().info(
                f'Ponto inicial: ({self.x0:.2f}, {self.y0:.2f}), yaw {math.degrees(self.yaw0):.0f} graus')
            if self.mapa is not None:
                self.publicar_mapa()

    # =============== conversao celula <-> metro ===============
    def celula_para_mundo(self, linha, coluna):
        info = self.mapa.info
        yaw = yaw_from_quaternion(info.origin.orientation)
        u, v = (coluna + 0.5) * info.resolution, (linha + 0.5) * info.resolution
        x = info.origin.position.x + math.cos(yaw) * u - math.sin(yaw) * v
        y = info.origin.position.y + math.sin(yaw) * u + math.cos(yaw) * v
        return x, y

    def mundo_para_celula(self, x, y):
        info = self.mapa.info
        yaw = yaw_from_quaternion(info.origin.orientation)
        dx, dy = x - info.origin.position.x, y - info.origin.position.y
        coluna = math.floor((math.cos(yaw) * dx + math.sin(yaw) * dy) / info.resolution)
        linha = math.floor((-math.sin(yaw) * dx + math.cos(yaw) * dy) / info.resolution)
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
        desconhecido = (grid == -1) | ((grid >= self.limiar_livre) & (grid < self.limiar_parede))

        # celula desconhecida em algum dos 4 vizinhos?
        viz_desc = np.zeros_like(desconhecido)
        viz_desc[1:, :] |= desconhecido[:-1, :]
        viz_desc[:-1, :] |= desconhecido[1:, :]
        viz_desc[:, 1:] |= desconhecido[:, :-1]
        viz_desc[:, :-1] |= desconhecido[:, 1:]

        # so fronteiras que o robo alcanca sem passar pelo muro virtual (ficar dentro do labirinto)
        fronteira = livre & viz_desc & self.regiao_alcancavel(livre)
        fronteira &= ~self.cria_bloqueado(self.raio_robo)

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

    def cria_bloqueado(self, raio):
        """Dilata parede e muro pelo raio fisico da base ou da garra."""
        info = self.mapa.info
        grid = np.array(self.mapa.data, dtype=np.int8).reshape(info.height, info.width)
        parede = (grid >= self.limiar_parede) | self.mascara_muro()
        r = max(1, math.ceil(raio / info.resolution))
        padded = np.pad(parede, r, constant_values=True)
        bloqueado = np.zeros_like(parede)
        for dl in range(-r, r + 1):
            for dc in range(-r, r + 1):
                if dl * dl + dc * dc <= r * r:
                    bloqueado |= padded[r + dl:r + dl + info.height,
                                        r + dc:r + dc + info.width]
        return bloqueado

    def escolhe_alvo(self, clusters):
        """Alvo livre e com folga, recuado da fronteira antes do desconhecido."""
        melhor, melhor_custo = None, float('inf')
        self.fronteira_atual = None
        bloqueado_giro = self.cria_bloqueado(self.raio_giro)
        info = self.mapa.info
        grid = np.array(self.mapa.data, dtype=np.int8).reshape(info.height, info.width)
        for cluster in clusters:
            cl = np.mean([p[0] for p in cluster])
            cc = np.mean([p[1] for p in cluster])
            for l, c in sorted(cluster, key=lambda p: (p[0] - cl) ** 2 + (p[1] - cc) ** 2):
                fx, fy = self.celula_para_mundo(l, c)
                dist = math.hypot(fx - self.x, fy - self.y)
                if dist < self.recuo_fronteira + self.dist_min_alvo:
                    continue
                if any(math.hypot(fx - bx, fy - by) < self.raio_blacklist for bx, by in self.blacklist):
                    continue
                k = (dist - self.recuo_fronteira) / dist
                x = self.x + k * (fx - self.x)
                y = self.y + k * (fy - self.y)
                al, ac = self.mundo_para_celula(x, y)
                if not (0 <= al < info.height and 0 <= ac < info.width):
                    continue
                if not 0 <= grid[al, ac] < self.limiar_livre or bloqueado_giro[al, ac]:
                    continue
                custo = dist - 0.01 * len(cluster)
                if custo < melhor_custo:
                    melhor, melhor_custo = (x, y), custo
                    self.fronteira_atual = (fx, fy)
                break
        return melhor

    # =============== deteccao da saida ===============
    def chegou_na_saida(self):
        """Heuristica da fachada: saiu por abertura lateral, longe da entrada fechada."""
        dx, dy = self.x - self.x0, self.y - self.y0
        frente = dx * math.cos(self.yaw0) + dy * math.sin(self.yaw0)
        lado = -dx * math.sin(self.yaw0) + dy * math.cos(self.yaw0)
        return frente < -self.dist_muro and abs(lado) > self.meia_largura_muro

    # =============== estados ===============
    def espera(self):
        if self.mapa is None or self.x is None:
            self.get_logger().info('Aguardando /map e /map_pose...')
            return
        # O costmap global publica a 1 Hz; aguarde receber o mapa com muro.
        if (self.muro_publicado_ns is None or
                (self.get_clock().now().nanoseconds - self.muro_publicado_ns) / 1e9 < 2.0):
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
        if self.goal_inicio_ns is not None and (
                self.get_clock().now().nanoseconds - self.goal_inicio_ns) / 1e9 > self.tempo_limite_goal_s:
            self.get_logger().warn('Tempo limite da fronteira; cancelando goal')
            self.cancela_goal()
            self.robot_state = 'cancelando_timeout'
            return
        if self.chegou_na_saida():
            self.saida_detectada = True
            self.cancela_goal()
            self.robot_state = 'cancelando'
            return
        if not self.navegando:          # Nav2 terminou (sucesso ou falha)
            self.robot_state = 'escolhe'

    def cancelando(self):
        if not self.navegando:
            self.get_logger().info('SAIDA encontrada; Nav2 encerrado')
            self.robot_state = 'done' if self.saida_detectada else 'erro'

    def cancelando_timeout(self):
        if not self.navegando:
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
        # Chegar olhando para o desconhecido aumenta a area observada pelo sensor.
        fx, fy = self.fronteira_atual
        yaw = math.atan2(fy - y, fx - x)
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        self.alvo_atual = (x, y)
        self.navegando = True
        self.goal_inicio_ns = self.get_clock().now().nanoseconds
        self.cancelar_pendente = False
        self.cancelamento_enviado = False
        self.goal_handle = None
        self.get_logger().info(f'Indo para fronteira ({x:.2f}, {y:.2f})')
        self.nav_client.send_goal_async(goal).add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.get_logger().warn('Goal rejeitado pelo Nav2')
            if self.fronteira_atual is not None:
                self.blacklist.append(self.fronteira_atual)
            self.navegando = False
            return
        self.goal_handle.get_result_async().add_done_callback(self.goal_result_callback)
        if self.cancelar_pendente:
            self.cancela_goal()

    def goal_result_callback(self, future):
        status = future.result().status
        if not self.saida_detectada and status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warn(f'Nav2 nao chegou (status {status}), blacklist no alvo')
        if self.fronteira_atual is not None and not self.saida_detectada:
            self.blacklist.append(self.fronteira_atual)
        self.navegando = False
        self.goal_handle = None

    def cancela_goal(self):
        self.cancelar_pendente = True
        if self.goal_handle is not None and self.navegando and not self.cancelamento_enviado:
            self.cancelamento_enviado = True
            self.goal_handle.cancel_goal_async()

    def control(self):
        now = self.get_clock().now().nanoseconds
        if self.robot_state in ('escolhe', 'navega') and (
                self.pose_recebida_ns is None or
                (now - self.pose_recebida_ns) / 1e9 > 2.0 or
                self.mapa_recebido_ns is None or
                (now - self.mapa_recebido_ns) / 1e9 > 5.0):
            self.get_logger().error('Mapa ou pose desatualizados; cancelando navegacao')
            if self.navegando:
                self.cancela_goal()
                self.robot_state = 'cancelando'
            else:
                self.robot_state = 'erro'
            return
        self.state_machine[self.robot_state]()


def main(args=None):
    rclpy.init(args=args)
    node = ExploraLabirinto()
    try:
        while rclpy.ok() and node.robot_state not in ('done', 'erro'):
            rclpy.spin_once(node)
    except KeyboardInterrupt:
        node.cancela_goal()
        while node.navegando:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
