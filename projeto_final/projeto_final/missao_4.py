from collections import deque
import math

from geometry_msgs.msg import Point, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid
import numpy as np
from projeto_final.acao_goto import AcaoGoTo
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from robcomp_util.odom import euler_from_quaternion


class Missao4(Node):
    def __init__(self):
        super().__init__('missao4_node')

        self.min_cluster = 3
        self.dist_min_alvo = 0.15
        self.raio_blacklist = 0.30
        self.limiar_livre = 50
        self.limiar_parede = 65
        self.dist_muro = 0.20
        self.espessura_muro = 0.40
        self.meia_largura_muro = 1.00
        self.raio_robo = 0.20
        self.raio_giro = 0.30
        self.recuo_fronteira = 0.25

        self.goto_node = AcaoGoTo(topico_pose='/map_pose')
        self.twist = Twist()

        self.mapa = None
        self.grid = None
        self.x = None
        self.y = None
        self.yaw = None
        self.x0 = None
        self.y0 = None
        self.yaw0 = None

        self.blacklist = []
        self.alvo = None
        self.fronteira_alvo = None

        self.robot_state = 'espera'
        self.estados_clientes = ['goto']
        self.state_machine = {
            'espera': self.espera,
            'escolhe': self.escolhe,
            'goto': self.goto,
            'stop': self.stop,
            'done': self.done,
        }

        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        pose_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/map_pose', self.pose_callback, pose_qos
        )
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.timer = self.create_timer(0.5, self.control)

    def map_callback(self, msg: OccupancyGrid):
        self.mapa = msg
        self.grid = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)

    def pose_callback(self, msg: PoseWithCovarianceStamped):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        _, _, self.yaw = euler_from_quaternion(msg.pose.pose.orientation)
        if self.x0 is None:
            self.x0 = self.x
            self.y0 = self.y
            self.yaw0 = self.yaw
            self.get_logger().info(
                f'Ponto inicial: ({self.x0:.2f}, {self.y0:.2f}), yaw={math.degrees(self.yaw0):.0f} deg'
            )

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

    def coord_relativas(self, x, y):
        dx = x - self.x0
        dy = y - self.y0
        frente = dx * math.cos(self.yaw0) + dy * math.sin(self.yaw0)
        lado = -dx * math.sin(self.yaw0) + dy * math.cos(self.yaw0)
        return frente, lado

    def cria_muro(self, margem=0.0):
        info = self.mapa.info
        colunas, linhas = np.meshgrid(np.arange(info.width), np.arange(info.height))
        x = info.origin.position.x + (colunas + 0.5) * info.resolution
        y = info.origin.position.y + (linhas + 0.5) * info.resolution
        frente, lado = self.coord_relativas(x, y)
        return (
            (frente <= -self.dist_muro + margem)
            & (frente >= -self.dist_muro - self.espessura_muro - margem)
            & (np.abs(lado) <= self.meia_largura_muro + margem)
        )

    def encontra_regiao(self, livre):
        info = self.mapa.info
        sem_parede = livre & ~self.cria_muro()
        alcancavel = np.zeros_like(sem_parede)
        linha, coluna = self.mundo_para_celula(self.x, self.y)

        if not (0 <= linha < info.height and 0 <= coluna < info.width):
            return alcancavel

        if not sem_parede[linha, coluna]:
            candidatos = []
            for dl in range(-5, 6):
                for dc in range(-5, 6):
                    nl, nc = linha + dl, coluna + dc
                    if 0 <= nl < info.height and 0 <= nc < info.width and sem_parede[nl, nc]:
                        candidatos.append((nl, nc))
            if not candidatos:
                return alcancavel
            linha, coluna = min(candidatos, key=lambda p: np.hypot(p[0] - linha, p[1] - coluna))

        alcancavel[linha, coluna] = True
        fila = deque([(linha, coluna)])
        while fila:
            l, c = fila.popleft()
            for nl, nc in ((l + 1, c), (l - 1, c), (l, c + 1), (l, c - 1)):
                if (
                    0 <= nl < info.height
                    and 0 <= nc < info.width
                    and sem_parede[nl, nc]
                    and not alcancavel[nl, nc]
                ):
                    alcancavel[nl, nc] = True
                    fila.append((nl, nc))
        return alcancavel

    def cria_bloqueado(self, raio=None):
        if raio is None:
            raio = self.raio_robo
        info = self.mapa.info
        parede = (self.grid >= self.limiar_parede) | self.cria_muro()

        bloqueado = parede.copy()
        r = int(math.ceil(raio / info.resolution))
        for dl in range(-r, r + 1):
            for dc in range(-r, r + 1):
                if dl * dl + dc * dc > r * r:
                    continue
                deslocada = np.zeros_like(parede)
                deslocada[
                    max(dl, 0):info.height + min(dl, 0),
                    max(dc, 0):info.width + min(dc, 0),
                ] = parede[
                    max(-dl, 0):info.height + min(-dl, 0),
                    max(-dc, 0):info.width + min(-dc, 0),
                ]
                bloqueado |= deslocada
        return bloqueado

    def encontra_fronteiras(self, bloqueado):
        info = self.mapa.info
        livre = (self.grid >= 0) & (self.grid < self.limiar_livre)
        desconhecido = (self.grid == -1) | (
            (self.grid >= self.limiar_livre) & (self.grid < self.limiar_parede)
        )

        viz_desc = np.zeros_like(desconhecido)
        viz_desc[1:, :] |= desconhecido[:-1, :]
        viz_desc[:-1, :] |= desconhecido[1:, :]
        viz_desc[:, 1:] |= desconhecido[:, :-1]
        viz_desc[:, :-1] |= desconhecido[:, 1:]

        fronteira = livre & viz_desc & self.encontra_regiao(livre) & ~bloqueado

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
                        if (
                            0 <= nl < info.height
                            and 0 <= nc < info.width
                            and fronteira[nl, nc]
                            and not visitado[nl, nc]
                        ):
                            visitado[nl, nc] = True
                            fila.append((nl, nc))
            clusters.append(cluster)

        return [c for c in clusters if len(c) >= self.min_cluster]

    def linha_livre(self, x1, y1, x2, y2, bloqueado):
        info = self.mapa.info
        dist = math.hypot(x2 - x1, y2 - y1)
        passos = max(1, int(dist / (info.resolution / 2)))
        escapando = True

        for i in range(passos + 1):
            t = i / passos
            x = x1 + t * (x2 - x1)
            y = y1 + t * (y2 - y1)
            l, c = self.mundo_para_celula(x, y)
            if not (0 <= l < info.height and 0 <= c < info.width):
                return False
            if self.grid[l, c] == -1 or self.grid[l, c] >= self.limiar_livre:
                return False
            if not bloqueado[l, c]:
                escapando = False
            elif not escapando:
                return False
        return not escapando

    def pode_girar(self, x, y, bloqueado_giro):
        info = self.mapa.info
        l, c = self.mundo_para_celula(x, y)
        return 0 <= l < info.height and 0 <= c < info.width and not bloqueado_giro[l, c]

    def escolhe_alvo(self, clusters, bloqueado, bloqueado_giro):
        melhor = None
        melhor_custo = float('inf')
        melhor_fronteira = None

        for cluster in clusters:
            cl = np.mean([p[0] for p in cluster])
            cc = np.mean([p[1] for p in cluster])
            for l, c in sorted(cluster, key=lambda p: (p[0] - cl) ** 2 + (p[1] - cc) ** 2):
                fx, fy = self.celula_para_mundo(l, c)
                dist = math.hypot(fx - self.x, fy - self.y)
                if any(math.hypot(fx - bx, fy - by) < self.raio_blacklist for bx, by in self.blacklist):
                    continue
                if dist - self.recuo_fronteira < self.dist_min_alvo:
                    continue

                k = (dist - self.recuo_fronteira) / dist
                x = self.x + k * (fx - self.x)
                y = self.y + k * (fy - self.y)
                if not self.pode_girar(x, y, bloqueado_giro):
                    continue
                if not self.linha_livre(self.x, self.y, x, y, bloqueado):
                    continue

                custo = dist - 0.01 * len(cluster)
                if custo < melhor_custo:
                    melhor = (x, y)
                    melhor_custo = custo
                    melhor_fronteira = (fx, fy)
                break

        return melhor, melhor_fronteira

    def ponto_intermediario(self, clusters, bloqueado, bloqueado_giro):
        info = self.mapa.info
        livre = (self.grid >= 0) & (self.grid < self.limiar_livre)
        passavel = livre & ~bloqueado

        eh_fronteira = np.zeros_like(passavel)
        for cluster in clusters:
            for l, c in cluster:
                eh_fronteira[l, c] = True

        inicio = self.mundo_para_celula(self.x, self.y)
        if not (0 <= inicio[0] < info.height and 0 <= inicio[1] < info.width):
            return None

        raio_escape = int(math.ceil(self.raio_giro / info.resolution))
        comecou_bloqueado = bool(bloqueado[inicio])
        veio_de = {inicio: None}
        fila = deque([inicio])
        chegada = None

        while fila:
            l, c = fila.popleft()
            if eh_fronteira[l, c] and (l, c) != inicio:
                chegada = (l, c)
                break
            for nl, nc in ((l + 1, c), (l - 1, c), (l, c + 1), (l, c - 1)):
                if not (0 <= nl < info.height and 0 <= nc < info.width) or (nl, nc) in veio_de:
                    continue
                pode_escapar = (
                    comecou_bloqueado
                    and (nl - inicio[0]) ** 2 + (nc - inicio[1]) ** 2 <= raio_escape ** 2
                )
                if passavel[nl, nc] or eh_fronteira[nl, nc] or (pode_escapar and livre[nl, nc]):
                    veio_de[(nl, nc)] = (l, c)
                    fila.append((nl, nc))

        if chegada is None:
            return None

        caminho = []
        celula = chegada
        while celula is not None:
            caminho.append(celula)
            celula = veio_de[celula]

        for exigir_giro in (True, False):
            for l, c in caminho:
                x, y = self.celula_para_mundo(l, c)
                if math.hypot(x - self.x, y - self.y) < self.dist_min_alvo:
                    continue
                if exigir_giro and not self.pode_girar(x, y, bloqueado_giro):
                    continue
                if self.linha_livre(self.x, self.y, x, y, bloqueado):
                    return (x, y)
        return None

    def chegou_na_saida(self):
        frente, lado = self.coord_relativas(self.x, self.y)
        return frente < -self.dist_muro and abs(lado) > self.meia_largura_muro

    def espera(self):
        if self.mapa is None or self.x is None:
            self.get_logger().info('Aguardando /map e /map_pose...')
            return
        self.robot_state = 'escolhe'

    def escolhe(self):
        if self.chegou_na_saida():
            self.get_logger().info('Saida encontrada!')
            self.robot_state = 'stop'
            return

        bloqueado = self.cria_bloqueado()
        bloqueado_giro = self.cria_bloqueado(self.raio_giro)
        clusters = self.encontra_fronteiras(bloqueado)

        self.alvo, self.fronteira_alvo = self.escolhe_alvo(clusters, bloqueado, bloqueado_giro)
        if self.alvo is None:
            self.alvo = self.ponto_intermediario(clusters, bloqueado, bloqueado_giro)
        if self.alvo is None:
            self.get_logger().info('Sem fronteiras alcancaveis, aguardando mapa...')
            return

        self.robot_state = 'goto'

    def goto(self):
        self.goto_node.reset(Point(x=self.alvo[0], y=self.alvo[1]))
        while rclpy.ok() and self.goto_node.robot_state != 'done':
            rclpy.spin_once(self.goto_node, timeout_sec=0.1)

        if self.fronteira_alvo is not None:
            self.blacklist.append(self.fronteira_alvo)
        self.robot_state = 'escolhe'

    def stop(self):
        self.twist = Twist()
        self.robot_state = 'done'

    def done(self):
        self.twist = Twist()

    def control(self):
        self.state_machine[self.robot_state]()
        if self.robot_state not in self.estados_clientes:
            self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    rclpy.init(args=args)
    node = Missao4()

    while rclpy.ok() and node.robot_state != 'done':
        rclpy.spin_once(node, timeout_sec=0.1)

    node.goto_node.destroy_node()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
