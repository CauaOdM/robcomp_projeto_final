from copy import deepcopy
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


class Missao1(Node):
    ESTADOS_FINAIS = {'done', 'failed', 'canceled'}

    def __init__(self):
        super().__init__('missao1')
        self.robot_state = 'aguardar_destino'
        self.destino = None
        self.goal_handle = None
        self.envio_future = None
        self.resultado_future = None
        self.cancelamento_future = None
        self.cancelamento_pedido = False

        self.cliente = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.destino_sub = self.create_subscription(
            PoseStamped, '/missao1/goal_pose', self.receber_destino, 10)
        self.timer = self.create_timer(0.2, self.control)
        self.get_logger().info(
            'Missao 1 pronta. No RViz: Fixed Frame = map; '
            '2D Goal Pose com Topic = /missao1/goal_pose. '
            'Marque apenas a saida. Ao soltar a seta, a missao sera iniciada.')

    def receber_destino(self, msg):
        # Uma execucao recebe um unico destino, sem alteracoes durante o trajeto.
        if self.robot_state != 'aguardar_destino' or self.cancelamento_pedido:
            self.get_logger().warning('Destino ignorado: a missao ja recebeu uma saida.')
            return
        if msg.header.frame_id != 'map':
            self.get_logger().error('Destino rejeitado: configure Fixed Frame = map no RViz.')
            return

        p = msg.pose.position
        q = msg.pose.orientation
        valores = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in valores):
            self.get_logger().error('Destino rejeitado: coordenadas/orientacao invalidas.')
            return
        norma = math.hypot(q.x, q.y, q.z, q.w)
        if not math.isfinite(norma) or norma < 1e-6:
            self.get_logger().error('Destino rejeitado: quaternion invalido.')
            return

        self.destino = deepcopy(msg)
        self.destino.pose.position.z = 0.0
        orientacao = self.destino.pose.orientation
        orientacao.x /= norma
        orientacao.y /= norma
        orientacao.z /= norma
        orientacao.w /= norma
        self.robot_state = 'aguardar_nav2'
        self.get_logger().info(f'Saida recebida: x={p.x:.3f}, y={p.y:.3f}. Aguardando Nav2.')

    def control(self):
        if self.robot_state != 'aguardar_nav2' or self.cancelamento_pedido:
            return
        if not self.cliente.server_is_ready():
            self.get_logger().info(
                'Aguardando a acao navigate_to_pose. Confira se o Nav2 esta ativo.',
                throttle_duration_sec=3.0)
            return

        goal = NavigateToPose.Goal()
        goal.pose = deepcopy(self.destino)
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.behavior_tree = ''  # Usa o planejamento e o controle configurados no Nav2.
        self.robot_state = 'enviando'
        try:
            self.envio_future = self.cliente.send_goal_async(
                goal, feedback_callback=self.feedback_callback)
            self.envio_future.add_done_callback(self.resposta_destino)
        except Exception as erro:
            self.falhar(f'Erro ao enviar destino ao Nav2: {erro}')

    def resposta_destino(self, future):
        try:
            self.goal_handle = future.result()
            if not self.goal_handle.accepted:
                self.falhar('Nav2 rejeitou o destino. Confira localizacao e estado da navegacao.')
                return
            self.resultado_future = self.goal_handle.get_result_async()
            self.resultado_future.add_done_callback(self.resultado_callback)
            if self.cancelamento_pedido:
                self.pedir_cancelamento()
            elif self.robot_state not in self.ESTADOS_FINAIS:
                self.robot_state = 'navegando'
                self.get_logger().info('Destino aceito. Nav2 conduzindo o robo ate a saida.')
        except Exception as erro:
            self.falhar(f'Erro ao receber resposta do Nav2: {erro}')

    def feedback_callback(self, msg):
        feedback = msg.feedback
        atual = feedback.current_pose
        p = atual.pose.position
        q = atual.pose.orientation
        alvo = self.destino.pose

        yaw_atual = math.atan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y**2 + q.z**2)
        )

        q_alvo = alvo.orientation
        yaw_alvo = math.atan2(
            2 * (q_alvo.w * q_alvo.z + q_alvo.x * q_alvo.y),
            1 - 2 * (q_alvo.y**2 + q_alvo.z**2)
        )

        erro_angular = math.atan2(
            math.sin(yaw_alvo - yaw_atual),
            math.cos(yaw_alvo - yaw_atual)
        )

        self.get_logger().info(
            f'Frame: {atual.header.frame_id} | '
            f'Posicao: x={p.x:.2f}, y={p.y:.2f} | '
            f'Distancia restante: {feedback.distance_remaining:.2f} m | '
            f'Erro angular: {math.degrees(erro_angular):.1f} graus',
            throttle_duration_sec=1.0
        )

    def resultado_callback(self, future):
        try:
            resposta = future.result()
        except Exception as erro:
            self.falhar(f'Nao foi possivel obter o resultado do Nav2: {erro}')
            return
        if resposta.status == GoalStatus.STATUS_SUCCEEDED:
            self.robot_state = 'done'
            self.get_logger().info('MISSAO 1 CONCLUIDA: Nav2 confirmou chegada a saida configurada.')
        elif resposta.status == GoalStatus.STATUS_CANCELED:
            self.robot_state = 'canceled'
            self.get_logger().info('Missao cancelada pelo Nav2; percurso nao concluido.')
        else:
            detalhe = getattr(resposta.result, 'error_msg', '')
            self.falhar(f'Navegacao nao concluida (status {resposta.status}). {detalhe}')

    def falhar(self, motivo):
        self.robot_state = 'failed'
        self.get_logger().error(motivo)

    def pedir_cancelamento(self):
        if (self.goal_handle is not None and self.goal_handle.accepted
                and self.cancelamento_future is None
                and not self.resultado_confirmado()):
            self.robot_state = 'cancelando'
            self.cancelamento_future = self.goal_handle.cancel_goal_async()

    def cancelar_antes_de_sair(self):
        """Cancela a meta propria, inclusive se Ctrl+C chegou durante o envio."""
        self.timer.cancel()
        self.cancelamento_pedido = True
        if self.envio_future is None:
            self.robot_state = 'canceled'
            return
        # Um resultado final recebido confirma que a acao ja terminou.
        if self.resultado_confirmado() or (
                self.goal_handle is not None and not self.goal_handle.accepted):
            return
        self.get_logger().info('Solicitando cancelamento ao Nav2...')
        limite = time.monotonic() + 5.0
        try:
            self.pedir_cancelamento()
            while rclpy.ok() and time.monotonic() < limite:
                if self.resultado_confirmado() or (
                        self.goal_handle is not None and not self.goal_handle.accepted):
                    return
                # Tambem processa a resposta de uma meta ainda sendo aceita.
                rclpy.spin_once(self, timeout_sec=0.1)
        except (KeyboardInterrupt, Exception) as erro:
            self.get_logger().error(f'Falha ao aguardar cancelamento: {erro}')
        self.get_logger().error(
            'Nao houve confirmacao de termino da acao. '
            'O Nav2 pode continuar executando a meta; confira o robo e interrompa a navegacao.')

    def resultado_confirmado(self):
        if self.resultado_future is None or not self.resultado_future.done():
            return False
        try:
            return self.resultado_future.result().status in (
                GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED,
                GoalStatus.STATUS_ABORTED)
        except Exception:
            return False


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = Missao1()
        while rclpy.ok() and node.robot_state not in node.ESTADOS_FINAIS:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.cancelar_antes_de_sair()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()