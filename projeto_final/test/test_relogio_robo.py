"""O relógio segue a época do robô e interrompe a navegação se a fonte falhar."""

from types import SimpleNamespace

import pytest
import rclpy
from nav_msgs.msg import Odometry
from rclpy.clock import ClockType

from projeto_final import relogio_robo


@pytest.fixture
def fonte(monkeypatch):
    tempo = [100.0]
    monkeypatch.setattr(relogio_robo.time, 'monotonic', lambda: tempo[0])
    monkeypatch.setattr(relogio_robo.time, 'time', lambda: 1796339331.115307)
    return relogio_robo.TempoRobo(), tempo


def test_epoca_do_robo_preserva_nanos_sem_usar_data_do_pc(fonte):
    origem, tempo = fonte
    origem.receber(1752257927_426716123)
    assert origem.instante() == 1752257927_426716123
    tempo[0] += 0.25
    assert origem.instante() == 1752257927_676716123


def test_jitter_e_amostras_reordenadas_nao_regridem_o_relogio(fonte):
    origem, tempo = fonte
    origem.receber(1752257927_000000000)
    tempo[0] += 0.25
    primeiro = origem.instante()
    origem.receber(1752257927_200000000)  # Chega 50 ms atrás da extrapolação.
    assert origem.instante() == primeiro
    tempo[0] += 0.125
    origem.receber(1752257927_100000000)  # Mensagem antiga não troca a referência.
    assert origem.instante() > primeiro
    assert origem.stamp == 1752257927_200000000


def test_duplicatas_nao_escondem_parada_da_odometria(fonte):
    origem, tempo = fonte
    stamp = 1752257927_000000000
    origem.receber(stamp)
    tempo[0] += 0.75
    origem.receber(stamp)
    tempo[0] += 0.5
    assert origem.instante() is None
    assert '/odom parou' in origem.erro


def test_sem_odometria_aguarda_quinze_segundos_e_falha(fonte):
    origem, tempo = fonte
    tempo[0] += 14.0
    assert origem.instante() is None
    assert origem.erro is None
    origem.receber(0)
    tempo[0] += 2.0
    assert origem.instante() is None
    assert '15 s' in origem.erro


@pytest.mark.parametrize('salto', [-3_000000000, 3_000000000])
def test_salto_da_data_exige_reinicio_sem_publicar_tempo_errado(fonte, salto):
    origem, tempo = fonte
    origem.receber(1752257927_000000000)
    origem.instante()
    tempo[0] += 0.125
    origem.receber(origem.stamp + salto)
    assert origem.erro is not None
    assert origem.instante() is None
    origem.receber(1752257928_000000000)
    assert origem.instante() is None


def test_timer_estavel_publica_nanos_sem_consultar_proprio_relogio_ros(monkeypatch):
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=false'])
    node = None
    try:
        node = relogio_robo.RelogioRobo()
        assert node.timer.clock.clock_type == ClockType.STEADY_TIME
        assert node.timer.timer_period_ns == 20_000_000
        monkeypatch.setattr(node, 'get_clock', lambda: pytest.fail('Consultou o relógio ROS.'))
        mensagens = []
        node.publicador = SimpleNamespace(publish=mensagens.append)
        msg = Odometry()
        msg.header.stamp.sec, msg.header.stamp.nanosec = 1752257927, 426716123
        monotono = [100.0]
        monkeypatch.setattr(relogio_robo.time, 'monotonic', lambda: monotono[0])
        node.odom_callback(msg)
        node.publicar()
        assert mensagens[-1].clock.sec == msg.header.stamp.sec
        assert mensagens[-1].clock.nanosec == msg.header.stamp.nanosec
        monotono[0] += 1.25
        node.publicar()
        assert len(mensagens) == 1
        assert node.fonte.erro is not None
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_fonte_recusa_usar_o_proprio_relogio_simulado():
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    try:
        with pytest.raises(ValueError, match='use_sim_time=false'):
            relogio_robo.RelogioRobo()
    finally:
        rclpy.shutdown()


def test_main_retorna_falha_e_limpa_no_se_fonte_parar(monkeypatch):
    chamadas = []
    no = SimpleNamespace(
        fonte=SimpleNamespace(erro='/odom parou'),
        get_logger=lambda: SimpleNamespace(error=chamadas.append),
        destroy_node=lambda: chamadas.append('destroy'),
    )
    monkeypatch.setattr(relogio_robo.rclpy, 'init', lambda **kwargs: None)
    monkeypatch.setattr(relogio_robo.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(relogio_robo.rclpy, 'spin_once', lambda *args, **kwargs: None)
    monkeypatch.setattr(relogio_robo.rclpy, 'shutdown', lambda: chamadas.append('shutdown'))
    monkeypatch.setattr(relogio_robo, 'RelogioRobo', lambda: no)
    assert relogio_robo.main() == 1
    assert chamadas == ['/odom parou', 'destroy', 'shutdown']
