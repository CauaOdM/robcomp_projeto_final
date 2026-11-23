import math
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from geometry_msgs.msg import Twist, Point
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from entregavel_projeto.goto import GoTo


class ExploraLabirinto(Node):
    def __init__(self):
        super().__init__('explora_labirinto_node')

        # ---------------- parametros ajustaveis ----------------
        self.min_cluster = 3          # fronteiras com menos celulas sao ignoradas (ruido)
        self.dist_min_alvo = 0.15     # nao escolhe alvo colado no robo (m)
        self.dist_saida = 3.0         # HEURISTICA de saida: distancia do ponto inicial (m) - AJUSTAR
        self.raio_blacklist = 0.30    # fronteiras perto de uma ja visitada sao ignoradas (m)
        # O Cartographer publica probabilidade de ocupacao 0..100 (-1 = nunca visto):
        #   < limiar_livre                 -> livre
        #   limiar_livre .. limiar_parede  -> INCERTO (mal observado): tratado como desconhecido
        #   >= limiar_parede               -> parede (mesmo occupied_thresh 0.65 do Nav2)
        self.limiar_livre = 50
        self.limiar_parede = 65
        self.dist_muro = 0.20         # muro virtual comeca X m atras do ponto inicial
        self.espessura_muro = 0.40    # e se estende mais X m para tras (cobre a fachada mesmo
                                      # se o robo comecar um pouco para dentro ou torto)
        self.meia_largura_muro = 1.00 # metade do comprimento do muro (m): entrada tem ~0.8 m, sobra folga
        # Medidas do burger_insper (URDF): corpo ate 0.124 m do centro de giro; com a garra
        # para frente a ponta chega a ~0.26 m. Andando reto a garra vai na frente, entao basta
        # a meia-largura; girando parado ela varre um circulo de ~0.26 m.
        self.raio_robo = 0.20         # folga para ANDAR em linha reta (meia-largura + margem)
        self.raio_giro = 0.30         # folga para GIRAR parado: todo alvo precisa dela
                                      # (0.26 da garra + ~1 celula de arredondamento do mapa)
        self.recuo_fronteira = 0.25   # para X m ANTES da fronteira (depois dela pode ter parede nao vista)
        # durante o SLAM a pose vem do auxiliar amcl em /map_pose (ninguem publica /amcl_pose)
        self.goto_node = GoTo(topico_pose='/map_pose')
        self.estados_clientes = ["goto"]
        self.twist = Twist()

        # ---------------- estado ----------------
        self.mapa = None              # OccupancyGrid mais recente
        self.x = self.y = self.yaw = None
        self.x0 = self.y0 = None      # ponto de partida (entrada)
        self.yaw0 = None              # para onde o robo apontava no inicio (para dentro)
        self.blacklist = []           # fronteiras ja visitadas (nao volta nelas)
        self.goal_handle = None
        self.navegando = False
        self.alvo = None
        self.fronteira_alvo = None    # fronteira que motivou o alvo atual (None = ponto intermediario)

        self.robot_state = 'espera'
        self.state_machine = {
            'espera': self.espera,      # aguarda mapa + pose + Nav2
            'escolhe': self.escolhe,    # escolhe a proxima fronteira
            'goto': self.goto,      # Nav2 levando o robo ate a fronteira
            'stop': self.stop,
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
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        # ---------------- cliente de acao do Nav2 ----------------
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.timer = self.create_timer(0.5, self.control)

    # =============== callbacks ===============
    def map_callback(self, msg: OccupancyGrid):
        self.mapa = msg
        # converte o mapa para matriz uma vez so (linha_livre e chamada muitas vezes)
        self.grid = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        if self.x0 is None:
            self.map_explora_pub.publish(msg)   # ainda sem ponto inicial: repassa sem muro
            return
        muro = self.cria_muro()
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

    def coord_relativas(self, x, y):
        '''Converte (x, y) do mapa para coordenadas relativas ao ponto inicial:
        frente = quanto esta na frente do robo inicial (negativo = atras)
        lado   = quanto esta para o lado (esquerda positivo)
        Funciona com numeros ou com matrizes numpy.'''
        dx, dy = x - self.x0, y - self.y0
        frente = dx * math.cos(self.yaw0) + dy * math.sin(self.yaw0)
        lado = -dx * math.sin(self.yaw0) + dy * math.cos(self.yaw0)
        return frente, lado

    def cria_muro(self, margem=0.0):
        '''Muro virtual: um retangulo ATRAS do ponto inicial que tampa a entrada.
        Comprimento 2*meia_largura_muro, espessura espessura_muro, comeca dist_muro atras.
        margem > 0 aumenta o retangulo para todos os lados (usado para achar celulas
        "coladas" no muro).'''
        info = self.mapa.info
        # coordenadas (x, y) do centro de TODAS as celulas de uma vez
        colunas, linhas = np.meshgrid(np.arange(info.width), np.arange(info.height))
        x = info.origin.position.x + (colunas + 0.5) * info.resolution
        y = info.origin.position.y + (linhas + 0.5) * info.resolution
        frente, lado = self.coord_relativas(x, y)
        return ((frente <= -self.dist_muro + margem)
                & (frente >= -self.dist_muro - self.espessura_muro - margem)
                & (np.abs(lado) <= self.meia_largura_muro + margem))

    def encontra_regiao(self, livre):
        '''Recebe uma matriz de regiões livres e retorna as regioes alcancaveis
        a partir do robo (BFS), sem atravessar o muro virtual.'''
        info = self.mapa.info
        sem_parede = livre & ~self.cria_muro()
        alcancavel = np.zeros_like(sem_parede)
        linha, coluna = self.mundo_para_celula(self.x, self.y)

        # se a célula do robô não contar como livre, comeca da livre mais proxima
        if not sem_parede[linha, coluna]:
            candidatos = []
            for dl in range(-5, 6):          # dois for: percorre o QUADRADO 11x11 em volta
                for dc in range(-5, 6):      # (zip(range, range) so pegava a diagonal)
                    prox_linha = linha + dl
                    prox_coluna = coluna + dc
                    if 0 <= prox_linha < info.height and 0 <= prox_coluna < info.width and sem_parede[prox_linha, prox_coluna]:
                        candidatos.append([prox_linha, prox_coluna])

            if not candidatos:
                return alcancavel
            linha, coluna = min(candidatos, key = lambda x: np.hypot(x[0] - linha, x[1] - coluna))

        # BFS: espalha a partir do robo para as 4 vizinhas livres, ate nao ter mais para onde ir
        alcancavel[linha, coluna] = True
        fila = deque([(linha, coluna)])
        while fila:
            l, c = fila.popleft()
            for nl, nc in ((l + 1, c), (l - 1, c), (l, c + 1), (l, c - 1)):
                if 0 <= nl < info.height and 0 <= nc < info.width \
                        and sem_parede[nl, nc] and not alcancavel[nl, nc]:
                    alcancavel[nl, nc] = True
                    fila.append((nl, nc))
        return alcancavel

    def encontra_fronteiras(self):
        """Retorna lista de clusters; cada cluster e uma lista de (linha, coluna)."""
        info = self.mapa.info
        grid = np.array(self.mapa.data, dtype=np.int8).reshape(info.height, info.width)

        livre = (grid >= 0) & (grid < self.limiar_livre)
        # incerto conta como desconhecido: na borda do que foi visto de raspao o Cartographer
        # deixa uma faixa de celulas ~50 entre o livre e o -1
        desconhecido = (grid == -1) | ((grid >= self.limiar_livre) & (grid < self.limiar_parede))

        # fronteira = celula livre com pelo menos 1 vizinha (cima/baixo/esq/dir) desconhecida
        viz_desc = np.zeros_like(desconhecido)
        viz_desc[1:, :] |= desconhecido[:-1, :]   # vizinha de baixo e desconhecida
        viz_desc[:-1, :] |= desconhecido[1:, :]   # vizinha de cima
        viz_desc[:, 1:] |= desconhecido[:, :-1]   # vizinha da esquerda
        viz_desc[:, :-1] |= desconhecido[:, 1:]   # vizinha da direita

        # so fronteiras que o robo alcanca sem passar pelo muro virtual (ficar dentro do labirinto)
        fronteira = livre & viz_desc & self.encontra_regiao(livre)
        # descarta fronteiras dentro da faixa engordada (bloqueado). Sao falsas:
        #  - coladas nas paredes: o "miolo" da parede nunca e visto pelo LiDAR e fica -1,
        #    entao as celulas livres ao lado parecem fronteira (pedacinhos de 1-5 celulas);
        #  - coladas no muro virtual: do outro lado esta a arena de fora, desconhecida.
        # Alem disso o centro do robo nem pode ficar ali. Fronteira de verdade (ex.: a
        # boca de um corredor) tem o meio longe das paredes e continua valendo.
        fronteira &= ~self.cria_bloqueado()

        # agrupa celulas de fronteira conectadas
        visitado = np.zeros_like(fronteira)
        clusters = []
        for l, c in zip(*np.nonzero(fronteira)):
            if visitado[l, c]:              # ja faz parte de um cluster anterior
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
            clusters.append(cluster)        # so depois que o cluster terminou de crescer (fora do while)

        # so depois de olhar TODAS as celulas (fora do for).
        # Nao descarta cluster por ser "pequeno demais" alem de min_cluster: a boca de um
        # corredor vista de lado pode ter so ~5 celulas e ser a UNICA fronteira alcancavel,
        # enquanto uma fresta vista de raspao gera cluster grande e inalcancavel. O ruido
        # das paredes ja foi removido pelo filtro de bloqueado; o tamanho so entra como
        # preferencia no custo (escolhe_alvo).
        return [c for c in clusters if len(c) >= self.min_cluster]

    # =============== paredes e linha de visada ===============
    def cria_bloqueado(self, raio=None):
        '''Matriz booleana: True onde o CENTRO do robo nao pode ficar.
        = paredes (ocupacao >= limiar_parede) + muro virtual, "engordados" de raio
        (padrao raio_robo). Engordar a parede pelo raio do robo deixa a gente tratar o
        robo como um ponto. Com raio=raio_giro da os lugares onde ele pode GIRAR.'''
        if raio is None:
            raio = self.raio_robo
        info = self.mapa.info
        grid = np.array(self.mapa.data, dtype=np.int8).reshape(info.height, info.width)
        # so parede DE VERDADE e engordada; celula incerta nao (senao a faixa engordada
        # tampa a boca de corredores vistos de lado)
        parede = (grid >= self.limiar_parede) | self.cria_muro()

        bloqueado = parede.copy()
        r = int(math.ceil(raio / info.resolution))             # raio em celulas
        for dl in range(-r, r + 1):
            for dc in range(-r, r + 1):
                if dl * dl + dc * dc > r * r:                     # so dentro do circulo
                    continue
                # desloca a matriz de paredes por (dl, dc) e junta: cada parede "pinta" um circulo
                deslocada = np.zeros_like(parede)
                deslocada[max(dl, 0):info.height + min(dl, 0), max(dc, 0):info.width + min(dc, 0)] = \
                    parede[max(-dl, 0):info.height + min(-dl, 0), max(-dc, 0):info.width + min(-dc, 0)]
                bloqueado |= deslocada
        return bloqueado

    def linha_livre(self, x1, y1, x2, y2, bloqueado):
        '''True se o robo consegue ir em LINHA RETA de (x1, y1) ate (x2, y2):
        anda pela reta em passos de meia celula e confere cada celula.'''
        info = self.mapa.info
        grid = self.grid
        dist = math.hypot(x2 - x1, y2 - y1)
        passos = max(1, int(dist / (info.resolution / 2)))
        # Se o robo COMECA dentro da faixa engordada (encostado numa parede), deixa ele
        # SAIR dela: no trecho inicial so barra parede de verdade. Mas depois que a reta
        # sai da faixa, nao pode entrar de novo. (Antes a regra era "nos primeiros
        # raio_robo metros", e com passos curtos o robo ia se esgueirando ate a parede.)
        escapando = True
        for i in range(passos + 1):
            t = i / passos
            x, y = x1 + t * (x2 - x1), y1 + t * (y2 - y1)
            l, c = self.mundo_para_celula(x, y)
            if not (0 <= l < info.height and 0 <= c < info.width):
                return False
            if grid[l, c] == -1:                  # nao atravessa o desconhecido
                return False
            if grid[l, c] >= self.limiar_livre:   # parede ou incerto: nunca
                return False
            if not bloqueado[l, c]:
                escapando = False                 # saiu da faixa: daqui pra frente nao entra mais
            elif not escapando:
                return False
        return not escapando                      # o alvo precisa ficar FORA da faixa

    def pode_girar(self, x, y, bloqueado_giro):
        '''True se o robo pode parar e girar em (x, y) sem a garra bater na parede.'''
        l, c = self.mundo_para_celula(x, y)
        info = self.mapa.info
        return 0 <= l < info.height and 0 <= c < info.width and not bloqueado_giro[l, c]

    def escolhe_alvo(self, clusters, bloqueado, bloqueado_giro):
        """Escolhe o cluster mais proximo do robo que da para alcancar em linha reta.
        Retorna (alvo, fronteira): o alvo fica recuo_fronteira ANTES da fronteira, na
        reta robo -> fronteira, e precisa ter folga para o robo girar."""
        melhor, melhor_custo, melhor_fronteira = None, float('inf'), None
        for cluster in clusters:
            # testa as celulas do cluster da mais central para a mais da ponta,
            # e fica com a primeira que serve
            cl = np.mean([p[0] for p in cluster])
            cc = np.mean([p[1] for p in cluster])
            for l, c in sorted(cluster, key=lambda p: (p[0] - cl) ** 2 + (p[1] - cc) ** 2):
                fx, fy = self.celula_para_mundo(l, c)
                dist = math.hypot(fx - self.x, fy - self.y)
                if any(math.hypot(fx - bx, fy - by) < self.raio_blacklist for bx, by in self.blacklist):
                    continue
                if dist - self.recuo_fronteira < self.dist_min_alvo:
                    continue                         # fronteira ja esta praticamente aqui
                # alvo recuado: anda (dist - recuo) na direcao da fronteira
                k = (dist - self.recuo_fronteira) / dist
                x, y = self.x + k * (fx - self.x), self.y + k * (fy - self.y)
                if not self.pode_girar(x, y, bloqueado_giro):
                    continue
                if not self.linha_livre(self.x, self.y, x, y, bloqueado):
                    continue
                custo = dist - 0.01 * len(cluster)   # perto e grande = melhor
                if custo < melhor_custo:
                    melhor, melhor_custo, melhor_fronteira = (x, y), custo, (fx, fy)
                break                                # achou a celula que serve deste cluster
        return melhor, melhor_fronteira

    def ponto_intermediario(self, clusters, bloqueado, bloqueado_giro):
        '''Plano B, quando nenhuma fronteira e visivel em linha reta.
        1. BFS pelas celulas livres (nao bloqueadas) a partir do robo ate achar a
           fronteira mais proxima PELO CAMINHO, guardando de onde veio cada celula.
        2. Reconstroi o caminho de tras para frente.
        3. Retorna o ponto mais longe desse caminho que o robo enxerga em linha reta
           e onde ele pode girar.
        O robo vai ate la, escolhe de novo, e assim contorna as paredes por partes.'''
        info = self.mapa.info
        grid = np.array(self.mapa.data, dtype=np.int8).reshape(info.height, info.width)
        livre = (grid >= 0) & (grid < self.limiar_livre)
        passavel = livre & ~bloqueado

        eh_fronteira = np.zeros_like(passavel)
        for cluster in clusters:
            for l, c in cluster:
                eh_fronteira[l, c] = True

        inicio = self.mundo_para_celula(self.x, self.y)
        raio_escape = int(math.ceil(self.raio_giro / info.resolution))   # em celulas
        comecou_bloqueado = bool(bloqueado[inicio])  # robo comecou encostado numa parede?
        veio_de = {inicio: None}              # celula -> celula anterior no caminho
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
                # normalmente so anda por celula passavel. Se o robo comecou encostado numa
                # parede (dentro da faixa engordada), pode usar celulas livres da faixa SO
                # perto de onde ele esta, para sair dela; senao a BFS usaria a faixa colada
                # na parede como "atalho" e o caminho todo ficaria raspando a parede.
                pode_escapar = comecou_bloqueado and \
                    (nl - inicio[0]) ** 2 + (nc - inicio[1]) ** 2 <= raio_escape ** 2
                if passavel[nl, nc] or eh_fronteira[nl, nc] or (pode_escapar and livre[nl, nc]):
                    veio_de[(nl, nc)] = (l, c)
                    fila.append((nl, nc))
        if chegada is None:
            return None

        caminho = []                          # de tras para frente: chegada -> ... -> robo
        celula = chegada
        while celula is not None:
            caminho.append(celula)
            celula = veio_de[celula]

        # o caminho mais curto "raspa" nas quinas; por isso exige folga de giro no ponto
        # escolhido. Se nenhum ponto visivel tiver folga, aceita sem ela (melhor que travar).
        for exigir_giro in (True, False):
            for l, c in caminho:              # o primeiro que serve e o mais longe do robo
                x, y = self.celula_para_mundo(l, c)
                if math.hypot(x - self.x, y - self.y) < self.dist_min_alvo:
                    continue
                if exigir_giro and not self.pode_girar(x, y, bloqueado_giro):
                    continue
                if self.linha_livre(self.x, self.y, x, y, bloqueado):
                    return (x, y)
        return None

    def chegou_na_saida(self):
        '''Entrada e saida ficam na MESMA fachada. Se o robo esta atras da linha
        da entrada (do lado de fora) mas longe dela para o lado, so pode ter
        saido por outro buraco da fachada: a saida.'''
        frente, lado = self.coord_relativas(self.x, self.y)
        return frente < -self.dist_muro and abs(lado) > self.meia_largura_muro

    def espera(self):
        if self.mapa is None or self.x is None:
            self.get_logger().info('Aguardando /map e /map_pose...')
            return
        self.robot_state = 'escolhe'

    def escolhe(self):
        if self.chegou_na_saida():
            self.get_logger().info('SAIDA encontrada!')
            self.robot_state = 'stop'
            return
        
        clusters = self.encontra_fronteiras()
        bloqueado = self.cria_bloqueado()
        bloqueado_giro = self.cria_bloqueado(self.raio_giro)
        self.alvo, self.fronteira_alvo = self.escolhe_alvo(clusters, bloqueado, bloqueado_giro)
        if self.alvo is None:
            # nenhuma fronteira em linha reta: anda um pedaco do caminho ate a mais proxima
            self.alvo = self.ponto_intermediario(clusters, bloqueado, bloqueado_giro)
            if self.alvo is not None:
                self.get_logger().info(f'Ponto intermediario: ({self.alvo[0]:.2f}, {self.alvo[1]:.2f})')
        if self.alvo is None:
            self.get_logger().info(
                f'Sem fronteiras validas ({len(clusters)} clusters, nenhum alcancavel). '
                'Esperando o mapa atualizar...')
            return
        self.robot_state = 'goto'

    def goto(self):
        # mensagens ROS so aceitam argumentos nomeados: Point(x=..., y=...)
        self.goto_node.reset(Point(x=self.alvo[0], y=self.alvo[1]))
        while self.goto_node.robot_state != 'done':
            rclpy.spin_once(self.goto_node)
        # fronteira visitada: se o LiDAR revelou o que tinha la ela some sozinha; se nao
        # revelou (ex.: ponto cego), nao adianta voltar nela de novo
        if self.fronteira_alvo is not None:
            self.blacklist.append(self.fronteira_alvo)
        self.robot_state = 'escolhe'

    def stop(self):
        self.twist = Twist()
        self.robot_state = 'done'

    def done(self):
        pass

    def control(self):
        print(f'Estado Atual: {self.robot_state}')
        self.state_machine[self.robot_state]() # Chama o método do estado atual 
        if self.robot_state not in self.estados_clientes: # Se o estado atual não é um estado "cliente de ação"
            self.cmd_vel_pub.publish(self.twist) # Publica a velocidade



def main(args=None):
    rclpy.init(args=args)
    node = ExploraLabirinto()
    while node.robot_state != 'done':
        rclpy.spin_once(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main() 