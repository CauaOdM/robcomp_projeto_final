"""A ponte não combina medições de instantes ou relógios incompatíveis."""

import math
from types import SimpleNamespace

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.clock import ClockType
from rclpy.time import Time
from tf2_ros import Buffer

from projeto_final import amcl


def criar_ponte(agora=100.1, instante_odom=100):
    ponte = amcl.AMCL.__new__(amcl.AMCL)
    ponte.odom = Odometry()
    ponte.odom.header.frame_id = 'odom'
    ponte.odom.header.stamp.sec = instante_odom
    ponte.odom.pose.pose.orientation.w = 1.0
    ponte.pose_ready = False
    ponte.tf_buffer = Buffer()
    mensagens, avisos = [], []
    ponte.amcl_pose_publisher = SimpleNamespace(publish=mensagens.append)
    ponte.get_clock = lambda: SimpleNamespace(
        now=lambda: Time(seconds=agora, clock_type=ClockType.ROS_TIME)
    )
    ponte.get_logger = lambda: SimpleNamespace(warning=lambda texto, **kwargs: avisos.append(texto))
    return ponte, mensagens, avisos


def adicionar_tf(ponte, instante=100, x=0.0, y=0.0, yaw=0.0):
    tf = TransformStamped()
    tf.header.frame_id = 'map'
    tf.child_frame_id = 'odom'
    tf.header.stamp.sec = instante
    tf.transform.translation.x = x
    tf.transform.translation.y = y
    tf.transform.rotation.z = math.sin(yaw / 2.0)
    tf.transform.rotation.w = math.cos(yaw / 2.0)
    ponte.tf_buffer.set_transform(tf, 'teste')


def test_composicao_rotaciona_odom_e_preserva_instante_da_medicao():
    ponte, mensagens, _ = criar_ponte()
    ponte.odom.pose.pose.position.x = 1.0
    ponte.odom.pose.pose.orientation.z = math.sin(math.pi / 4)
    ponte.odom.pose.pose.orientation.w = math.cos(math.pi / 4)
    adicionar_tf(ponte, x=2.0, y=3.0, yaw=math.pi / 2)
    ponte.atualizar_pose()
    assert ponte.pose_ready
    assert math.isclose(ponte.x, 2.0)
    assert math.isclose(ponte.y, 4.0)
    assert math.isclose(abs(ponte.yaw), math.pi)
    assert mensagens[0].header.frame_id == 'map'
    assert mensagens[0].header.stamp == ponte.odom.header.stamp


def test_tf_e_interpolado_no_instante_da_odom_em_vez_de_usar_o_mais_recente():
    ponte, mensagens, _ = criar_ponte(agora=101.1, instante_odom=101)
    adicionar_tf(ponte, instante=100, x=0.0)
    adicionar_tf(ponte, instante=102, x=2.0)
    ponte.atualizar_pose()
    assert ponte.pose_ready
    assert math.isclose(mensagens[0].pose.pose.position.x, 1.0)


def test_tf_sem_sobreposicao_temporal_nao_publica_pose():
    ponte, mensagens, avisos = criar_ponte()
    adicionar_tf(ponte, instante=110, x=10000.0)
    ponte.atualizar_pose()
    assert not ponte.pose_ready
    assert not mensagens
    assert 'Aguardando TF' in avisos[0]


def test_relogios_do_log_separados_por_510_dias_bloqueiam_publicacao():
    ponte, mensagens, avisos = criar_ponte(agora=1796322974, instante_odom=1752257951)
    ponte.atualizar_pose()
    assert not ponte.pose_ready
    assert not mensagens
    assert 'sincronizacao dos relogios' in avisos[0]


def test_encerramento_externo_nao_chama_shutdown_novamente(monkeypatch):
    chamadas = []
    no = SimpleNamespace(destroy_node=lambda: chamadas.append('destroy'))
    monkeypatch.setattr(amcl.rclpy, 'init', lambda **kwargs: None)
    monkeypatch.setattr(amcl, 'AMCL', lambda: no)

    def encerrar(node):
        raise amcl.ExternalShutdownException()

    monkeypatch.setattr(amcl.rclpy, 'spin', encerrar)
    monkeypatch.setattr(amcl.rclpy, 'ok', lambda: False)
    monkeypatch.setattr(amcl.rclpy, 'shutdown', lambda: chamadas.append('shutdown'))
    amcl.main()
    assert chamadas == ['destroy']
