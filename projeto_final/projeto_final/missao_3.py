"""Orquestra a linha amarela e reutiliza a missao 2 dentro do labirinto."""

from copy import deepcopy
import math

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

if __package__:
    from .missao_2 import Missao2
    from .segue_linha import SegueLinha
else:
    from missao_2 import Missao2
    from segue_linha import SegueLinha


class Missao3(Missao2):
    def __init__(
        self, nome_no='missao3_node', topico_destino='/missao3/goal_pose',
        modo_padrao='ida', destinos_integrada=3,
    ):
        # A missao 3 acrescenta a linha ao fluxo ja implementado na missao 2.
        super().__init__(nome_no=nome_no, topico_destino=None)
        self.declare_parameter('modo', modo_padrao)
        self.declare_parameter('raio_parada_m', 0.30)
        self.declare_parameter('tempo_limite_trajeto_s', 180.0)
        self.modo = self.get_parameter('modo').value
        self.raio_parada = self.get_parameter('raio_parada_m').value
        self.tempo_limite_trajeto = self.get_parameter('tempo_limite_trajeto_s').value
        if (
            self.modo not in ('integrada', 'ida', 'volta')
            or not math.isfinite(self.raio_parada) or self.raio_parada <= 0.0
            or not math.isfinite(self.tempo_limite_trajeto)
            or self.tempo_limite_trajeto <= 0.0
        ):
            raise ValueError('Parametros da missao 3 invalidos.')

        self.estado = 'aguardar_destinos'
        self.destinos = []
        self.nomes_destinos = (
            ['entrada', 'ponto perto do creeper', 'saida', 'regiao inicial'][:destinos_integrada]
            if self.modo == 'integrada' else
            ['entrada' if self.modo == 'ida' else 'regiao inicial']
        )
        self.robo_x = None
        self.robo_y = None
        self.inicio_movimento_sem_pose = None
        self.inicio_linha = None
        self.aviso_localizacao = False
        # A missao confere a chegada ANTES de cada comando de movimento.
        self.seguidor = SegueLinha(controle_externo=True)
        self.estados_linha = {
            'aguardar_localizacao': self.aguardar_localizacao,
            'seguir_linha': self.seguir_linha,
        }
        self.destino_sub = self.create_subscription(
            PoseStamped, topico_destino, self.receber_goal_rviz, 10,
        )
        # VOLATILE aceita tanto o AMCL do Nav2 quanto o auxiliar amcl.py
        # da disciplina, cujo publisher usa a durabilidade padrao.
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.receber_pose,
            QoSProfile(
                depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            ),
        )
        self.get_logger().info(
            f'{nome_no}: marque {", ".join(self.nomes_destinos)}, nessa ordem, '
            f'em {topico_destino}. '
            'O robo aguarda todos os pontos antes de partir.'
        )

    def receber_pose(self, msg: PoseWithCovarianceStamped):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if msg.header.frame_id != 'map' or not math.isfinite(x) or not math.isfinite(y):
            return
        self.robo_x = x
        self.robo_y = y
        self.inicio_movimento_sem_pose = None

    def receber_goal_rviz(self, msg: PoseStamped):
        if self.estado != 'aguardar_destinos':
            return
        if not self.destino_valido(msg):
            self.get_logger().warning('Goal ignorado: use coordenadas finitas no frame map.')
            return
        self.destinos.append(deepcopy(msg))
        if len(self.destinos) < len(self.nomes_destinos):
            proximo = self.nomes_destinos[len(self.destinos)]
            self.get_logger().info(f'Ponto salvo. Marque agora {proximo}.')
            return
        self.estado = 'aguardar_localizacao'
        self.get_logger().info('Destinos salvos; aguardando a localizacao para seguir a linha.')

    def agora(self):
        return self.get_clock().now().nanoseconds / 1_000_000_000

    def aguardar_localizacao(self):
        if self.robo_x is None or self.robo_y is None:
            if not self.aviso_localizacao:
                self.get_logger().info(
                    'Localize o robo com 2D Pose Estimate; aguardando /amcl_pose.'
                )
                self.aviso_localizacao = True
            return
        self.inicio_linha = self.agora()
        self.seguidor.reset()
        self.estado = 'seguir_linha'
        self.get_logger().info('Seguindo a linha amarela ate o ponto marcado.')

    def seguir_linha(self):
        if not self.seguir_ate(self.destinos[0]):
            return
        if self.modo == 'integrada':
            self.get_logger().info('Entrada alcancada. Iniciando a missao 2 no labirinto.')
            if not self.iniciar(self.destinos[1], self.destinos[2]):
                self.falhar_linha('Nao foi possivel iniciar o trecho do labirinto.')
        else:
            self.estado = 'done'
            self.get_logger().info(
                f'MISSAO 3 ({self.modo}) CONCLUIDA: ponto de parada alcancado.'
            )

    def seguir_ate(self, destino, raio=None):
        """Segue a linha ate um ponto do mapa; informa falhas sem continuar."""
        # O AMCL pode ficar sem publicar quando o robo esta parado. A espera
        # por novas poses so conta enquanto a linha comanda movimento.
        if (
            self.inicio_movimento_sem_pose is not None
            and self.agora() - self.inicio_movimento_sem_pose > 5.0
        ):
            self.falhar_linha('Localizacao AMCL sem atualizacao durante o trajeto.')
            return False
        if self.agora() - self.inicio_linha >= self.tempo_limite_trajeto:
            self.falhar_linha('Tempo limite do trajeto de linha excedido.')
            return False
        ponto = destino.pose.position
        distancia = math.hypot(ponto.x - self.robo_x, ponto.y - self.robo_y)
        if distancia <= (self.raio_parada if raio is None else raio):
            # stop publica zero e desativa o segue-linha antes de liberar o Nav2.
            self.seguidor.stop()
            return True
        self.seguidor.control()
        if self.seguidor.robot_state == 'erro':
            self.falhar_linha(self.seguidor.motivo_falha)
            return False
        movendo = (
            self.seguidor.twist.linear.x != 0.0
            or self.seguidor.twist.angular.z != 0.0
        )
        if not movendo:
            self.inicio_movimento_sem_pose = None
        elif self.inicio_movimento_sem_pose is None:
            self.inicio_movimento_sem_pose = self.agora()
        return False

    def falhar_linha(self, motivo):
        self.seguidor.stop()
        self.estado = 'erro'
        self.get_logger().error(motivo)

    def resultado_nav(self, sucesso, status):
        if sucesso and self.etapa_navegacao == 'saida':
            self.estado = 'done'
            self.get_logger().info('MISSAO 3 CONCLUIDA: linha, coleta e transporte ate a saida.')
            return
        super().resultado_nav(sucesso, status)

    def control(self):
        if self.estado in self.estados_linha:
            self.estados_linha[self.estado]()
        else:
            # Navegacao ate o creeper, coleta e saida pertencem a missao 2.
            super().control()


def executar(classe, args=None):
    rclpy.init(args=args)
    node = classe()
    executor = SingleThreadedExecutor()
    for no in (node, node.seguidor, node.pega_creeper):
        executor.add_node(no)
    while rclpy.ok() and node.estado not in ('done', 'erro'):
        executor.spin_once(timeout_sec=0.1)
    node.seguidor.stop()
    node.pega_creeper.encerrar()
    executor.shutdown()
    node.seguidor.destroy_node()
    node.pega_creeper.destroy_node()
    node.destroy_node()
    rclpy.shutdown()


def main(args=None):
    executar(Missao3, args=args)


if __name__ == '__main__':
    main()
