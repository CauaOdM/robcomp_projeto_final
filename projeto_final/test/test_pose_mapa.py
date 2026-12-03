"""Pose pelo tempo comum dos TFs, sem comparação com a data absoluta do PC."""

import math
import time
from types import SimpleNamespace

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.clock import ClockType
from rclpy.time import Time
from tf2_ros import Buffer

from projeto_final import amcl


def criar_ponte():
    ponte = amcl.AMCL.__new__(amcl.AMCL)
    ponte.frame_base = 'base_link'
    ponte.ultimo_odom_recebido = time.monotonic()
    ponte.ultimo_stamp_tf = None
    ponte.ultima_pose_nova = None
    ponte.pose_ready = False
    ponte.motivo_espera = None
    ponte.tf_buffer = Buffer()
    mensagens, avisos = [], []
    ponte.amcl_pose_publisher = SimpleNamespace(publish=mensagens.append)
    ponte.get_logger = lambda: SimpleNamespace(warning=lambda texto, **kwargs: avisos.append(texto))
    return ponte, mensagens, avisos


def adicionar_tf(ponte, instante=100, x=0.0, y=0.0, yaw=0.0, pai='map', filho='odom'):
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = pai, filho
    tf.header.stamp.sec = instante
    tf.transform.translation.x, tf.transform.translation.y = x, y
    tf.transform.rotation.z = math.sin(yaw / 2.0)
    tf.transform.rotation.w = math.cos(yaw / 2.0)
    ponte.tf_buffer.set_transform(tf, 'teste')


def test_pose_composta_pela_cadeia_completa_e_preserva_instante_do_tf():
    ponte, mensagens, _ = criar_ponte()
    adicionar_tf(ponte, x=2.0, y=3.0, yaw=math.pi / 2)
    adicionar_tf(ponte, x=1.0, yaw=math.pi / 2, pai='odom', filho='base_link')
    ponte.atualizar_pose()
    assert ponte.pose_ready
    assert math.isclose(ponte.x, 2.0)
    assert math.isclose(ponte.y, 4.0)
    assert math.isclose(abs(ponte.yaw), math.pi)
    assert mensagens[0].header.frame_id == 'map'
    assert mensagens[0].header.stamp.sec == 100


def test_tf_e_interpolado_no_instante_comum_dos_frames():
    ponte, mensagens, _ = criar_ponte()
    adicionar_tf(ponte, instante=100, x=0.0)
    adicionar_tf(ponte, instante=102, x=2.0)
    adicionar_tf(ponte, instante=101, pai='odom', filho='base_link')
    ponte.atualizar_pose()
    assert ponte.pose_ready
    assert math.isclose(mensagens[0].pose.pose.position.x, 1.0)
    assert mensagens[0].header.stamp.sec == 101


def test_cadeia_sem_sobreposicao_temporal_nao_publica_pose():
    ponte, mensagens, avisos = criar_ponte()
    adicionar_tf(ponte, instante=1796322974)
    adicionar_tf(ponte, instante=1752257951, pai='odom', filho='base_link')
    ponte.atualizar_pose()
    assert not ponte.pose_ready
    assert not mensagens
    assert 'Aguardando TF' in avisos[0]


def test_tf_coerente_em_outra_epoca_nao_e_descartado_pela_hora_do_pc():
    ponte, mensagens, _ = criar_ponte()
    ponte.get_clock = lambda: SimpleNamespace(
        now=lambda: Time(seconds=1796322974, clock_type=ClockType.ROS_TIME)
    )
    adicionar_tf(ponte, instante=1752257951, x=2.0)
    adicionar_tf(ponte, instante=1752257951, pai='odom', filho='base_link')
    ponte.atualizar_pose()
    assert ponte.pose_ready
    assert len(mensagens) == 1
    assert mensagens[0].header.stamp.sec == 1752257951


def test_tf_parado_nao_e_republicado_como_pose_nova():
    ponte, mensagens, avisos = criar_ponte()
    adicionar_tf(ponte)
    adicionar_tf(ponte, pai='odom', filho='base_link')
    ponte.atualizar_pose()
    ponte.ultima_pose_nova = time.monotonic() - 2.0
    ponte.atualizar_pose()
    assert len(mensagens) == 1
    assert not ponte.pose_ready
    assert 'parou de atualizar' in avisos[-1]


def test_odom_sem_recebimento_recente_bloqueia_publicacao():
    ponte, mensagens, avisos = criar_ponte()
    ponte.ultimo_odom_recebido = time.monotonic() - 2.0
    adicionar_tf(ponte)
    adicionar_tf(ponte, pai='odom', filho='base_link')
    ponte.atualizar_pose()
    assert not mensagens
    assert '/odom' in avisos[0]
    ponte.odom_callback(Odometry())
    ponte.atualizar_pose()
    assert ponte.pose_ready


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
