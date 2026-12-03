"""Ação de navegação no frame map, executada pelo Nav2."""

import math
import time

from action_msgs.msg import GoalStatus
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


class Navegacao(Node):
    def __init__(self):
        super().__init__('navegacao_node')
        self.cliente = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.robot_state = 'done'
        self.sucesso = False
        self.goal_handle = None
        self.cancelar_solicitado = False
        self.smoother_ativo = False
        self.consulta_estado = None
        self.inicio_consulta = 0.0
        self.estado_cliente = self.create_client(GetState, '/velocity_smoother/get_state')
        self.timer_estado = self.create_timer(1.0, self.consultar_estado)

    def consultar_estado(self):
        if not self.estado_cliente.service_is_ready():
            self.smoother_ativo = False
            return
        agora = time.monotonic()
        if self.consulta_estado is not None and not self.consulta_estado.done():
            if agora - self.inicio_consulta < 2.0:
                return
            # Um servidor reiniciado não responderá à consulta enviada à instância antiga.
            self.estado_cliente.remove_pending_request(self.consulta_estado)
            self.smoother_ativo = False
        self.inicio_consulta = agora
        self.consulta_estado = self.estado_cliente.call_async(GetState.Request())
        self.consulta_estado.add_done_callback(self.receber_estado)

    def receber_estado(self, futuro):
        self.smoother_ativo = futuro.result().current_state.id == State.PRIMARY_STATE_ACTIVE

    def pendencias(self):
        pendencias = []
        if not self.cliente.server_is_ready():
            pendencias.append('Nav2: /navigate_to_pose indisponivel')
        if not self.smoother_ativo:
            pendencias.append('Nav2: velocity_smoother inativo')
        return pendencias

    def reset(self, destino):
        if self.robot_state != 'done':
            return
        self.sucesso = False
        self.goal_handle = None
        self.cancelar_solicitado = False
        self.robot_state = 'enviando'
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(destino[0])
        goal.pose.pose.position.y = float(destino[1])
        goal.pose.pose.orientation.z = math.sin(destino[2] / 2.0)
        goal.pose.pose.orientation.w = math.cos(destino[2] / 2.0)
        futuro = self.cliente.send_goal_async(goal)
        futuro.add_done_callback(self.receber_goal)

    def receber_goal(self, futuro):
        self.goal_handle = futuro.result()
        if not self.goal_handle.accepted:
            self.robot_state = 'done'
            return
        self.robot_state = 'navegando'
        resultado = self.goal_handle.get_result_async()
        resultado.add_done_callback(self.receber_resultado)
        if self.cancelar_solicitado:
            self.stop()

    def receber_resultado(self, futuro):
        self.sucesso = futuro.result().status == GoalStatus.STATUS_SUCCEEDED
        self.robot_state = 'done'
        self.goal_handle = None

    def stop(self):
        # O resultado terminal, e não a solicitação de cancelamento, libera a ação.
        self.cancelar_solicitado = True
        if self.goal_handle is not None and self.robot_state == 'navegando':
            self.robot_state = 'cancelando'
            self.goal_handle.cancel_goal_async()
