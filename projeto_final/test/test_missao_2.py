"""Testes de navegacao e coleta sem iniciar DDS ou movimentar um robo."""

from copy import deepcopy
import math
from types import SimpleNamespace
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
import numpy as np
import pytest
from rclpy.node import Node
from robcomp_interfaces.msg import Taginfo, TaginfoArray
from sensor_msgs.msg import LaserScan

from projeto_final import missao_2
from projeto_final.pega_creeper import PegaCreeper


@pytest.fixture
def relogio(monkeypatch):
    """Substitui a infraestrutura ROS; preserva os callbacks e mensagens reais."""
    tempo = SimpleNamespace(segundos=0.0)

    def iniciar(no, *args, **kwargs):
        no.parametros_teste = {}
        no.logger_teste = Mock()

    def declarar(no, nome, valor):
        no.parametros_teste[nome] = valor

    def publisher(no, *args, **kwargs):
        mensagens = []
        return SimpleNamespace(
            mensagens=mensagens,
            publish=lambda msg: mensagens.append(deepcopy(msg)),
        )

    monkeypatch.setattr(Node, '__init__', iniciar)
    monkeypatch.setattr(Node, 'declare_parameter', declarar)
    monkeypatch.setattr(
        Node, 'get_parameter',
        lambda no, nome: SimpleNamespace(value=no.parametros_teste[nome]),
    )
    monkeypatch.setattr(Node, 'create_publisher', publisher)
    monkeypatch.setattr(Node, 'create_subscription', lambda *args, **kwargs: Mock())
    monkeypatch.setattr(Node, 'create_timer', lambda *args, **kwargs: Mock())
    monkeypatch.setattr(Node, 'get_logger', lambda no: no.logger_teste)
    monkeypatch.setattr(
        Node, 'get_clock',
        lambda no: SimpleNamespace(now=lambda: SimpleNamespace(
            nanoseconds=int(tempo.segundos * 1_000_000_000),
        )),
    )
    return tempo


@pytest.fixture
def imagem():
    """Cria uma imagem comprimida para testar a conversao da camera."""
    return CvBridge().cv2_to_compressed_imgmsg(np.zeros((240, 320, 3), dtype=np.uint8))


@pytest.fixture
def coleta(relogio, monkeypatch):
    """Cria a coleta e simula a espera real de cada comando da garra."""
    no = PegaCreeper()
    no.comandos_teste = []

    def controlar(comando):
        ultima = no.cmd_vel_pub.mensagens[-1]
        assert ultima.linear.x == 0.0
        assert ultima.angular.z == 0.0
        no.comandos_teste.append(comando)
        relogio.segundos += no.delay

    monkeypatch.setattr(no, 'controla_garra', controlar)
    no.reset()
    return no


def tag(identificador=11, x=160.0, distancia=0.8):
    """Monta uma deteccao com o centro em pixels e a distancia em metros."""
    deteccao = Taginfo()
    deteccao.id = identificador
    deteccao.center.x = x
    deteccao.center.y = 60.0
    deteccao.distance = distancia
    return deteccao


def sensores(no, imagem, tags=(), frontal=1.0):
    """Entrega dados atuais pelos mesmos callbacks usados no robo."""
    no.receber_imagem(imagem)
    mensagem = TaginfoArray()
    mensagem.tags = list(tags)
    no.receber_tags(mensagem)
    scan = LaserScan()
    scan.angle_min = 0.0
    scan.angle_increment = 1.0
    scan.range_min = 0.1
    scan.range_max = 10.0
    scan.ranges = [frontal]
    no.receber_laser(scan)


def test_inativa_nao_publica_velocidade(relogio):
    """A coleta nao disputa o controle com o Nav2 quando esta inativa."""
    no = PegaCreeper()
    no.control()
    assert no.cmd_vel_pub.mensagens == []


def test_aguarda_sensores_e_encerra_por_tempo(coleta, relogio):
    """Sem percepcao, o robo para e informa falha em vez de fingir coleta."""
    coleta.control()
    assert coleta.cmd_vel_pub.mensagens[-1].linear.x == 0.0
    relogio.segundos = 91.0
    coleta.control()
    assert coleta.robot_state == 'erro'
    assert not coleta.sucesso
    assert coleta.comandos_teste == []


def test_seleciona_creeper_e_preserva_id(coleta, imagem):
    """Mudancas na ordem de /tag_list nao trocam o creeper pelo totem."""
    sensores(coleta, imagem, [tag(100), tag(12, x=240.0), tag(11)])
    coleta.control()
    assert coleta.id_alvo == 11
    sensores(coleta, imagem, [tag(12), tag(11, x=220.0), tag(100)])
    coleta.control()
    assert coleta.id_alvo == 11
    assert coleta.erro_horizontal > 0.0
    assert coleta.cmd_vel_pub.mensagens[-1].linear.x == 0.0


def test_id_configurado_tem_prioridade(coleta, imagem):
    """O ID pedido e encontrado mesmo quando outra tag esta mais central."""
    coleta.id_configurado = 23
    coleta.reset()
    sensores(coleta, imagem, [tag(11), tag(23, x=240.0)])
    coleta.control()
    assert coleta.id_alvo == 23
    assert coleta.cmd_vel_pub.mensagens[-1].angular.z < 0.0


def test_usa_distancia_da_tag_sem_cor_ou_parede(coleta, imagem):
    """Uma parede proxima no laser nao substitui a distancia de uma tag visivel."""
    sensores(coleta, imagem, [tag(distancia=0.8)], frontal=0.2)
    coleta.control()
    coleta.control()
    assert coleta.distancia_creeper_m == pytest.approx(0.8)
    assert coleta.cmd_vel_pub.mensagens[-1].linear.x > 0.0
    assert coleta.comandos_teste == []


@pytest.mark.parametrize('distancia', [math.nan, math.inf, 0.0, -1.0])
def test_distancia_invalida_nao_autoriza_avanco(coleta, imagem, distancia):
    """Uma tag sem distancia valida permite alinhar, mas nao avancar ou pegar."""
    sensores(coleta, imagem, [tag(distancia=distancia)])
    coleta.control()
    coleta.control()
    assert coleta.distancia_creeper_m is None
    assert coleta.cmd_vel_pub.mensagens[-1].linear.x == 0.0
    assert coleta.comandos_teste == []


def test_tag_proxima_desalinhada_nao_inicia_garra(coleta, imagem):
    """Estar perto nao basta: o alvo precisa estar centralizado."""
    sensores(coleta, imagem, [tag(x=280.0, distancia=0.2)], frontal=0.2)
    coleta.control()
    coleta.control()
    assert coleta.robot_state == 'alinhar'
    assert coleta.cmd_vel_pub.mensagens[-1].angular.z < 0.0
    assert coleta.comandos_teste == []


def test_dados_antigos_interrompem_movimento(coleta, imagem, relogio):
    """Mesmo com uma tag armazenada, os dados vencidos nao comandam avanco."""
    sensores(coleta, imagem, [tag()])
    coleta.control()
    coleta.control()
    assert coleta.cmd_vel_pub.mensagens[-1].linear.x > 0.0
    relogio.segundos += 1.1
    coleta.control()
    assert coleta.cmd_vel_pub.mensagens[-1].linear.x == 0.0
    assert coleta.cmd_vel_pub.mensagens[-1].angular.z == 0.0
    assert coleta.comandos_teste == []


def test_tag_distante_perdida_nao_captura_parede(coleta, imagem):
    """O laser so pode assumir apos deteccao proxima do creeper alinhado."""
    sensores(coleta, imagem, [tag(distancia=1.0)])
    coleta.control()
    coleta.control()
    sensores(coleta, imagem, [], frontal=0.24)
    coleta.control()
    assert coleta.robot_state == 'alinhar'
    assert coleta.cmd_vel_pub.mensagens[-1].linear.x == 0.0
    assert coleta.comandos_teste == []


def test_laser_completa_trecho_curto_apos_perder_tag(coleta, imagem, relogio):
    """Ha tempo para percorrer os 15 cm finais a 0,08 m/s sem a tag visivel."""
    sensores(coleta, imagem, [tag(distancia=0.4)], frontal=0.4)
    coleta.control()
    coleta.control()
    for instante, distancia in [(0.5, 0.36), (1.0, 0.32), (1.5, 0.28)]:
        relogio.segundos = instante
        sensores(coleta, imagem, [], frontal=distancia)
        coleta.control()
        assert coleta.cmd_vel_pub.mensagens[-1].linear.x > 0.0
    relogio.segundos = 2.0
    sensores(coleta, imagem, [], frontal=0.25)
    coleta.control()
    assert coleta.robot_state == 'preparar_garra'


def test_perda_prolongada_de_tag_nao_usa_laser(coleta, imagem, relogio):
    """Uma deteccao antiga nao autoriza capturar outro obstaculo."""
    sensores(coleta, imagem, [tag(distancia=0.35)], frontal=0.35)
    coleta.control()
    coleta.control()
    relogio.segundos = 3.1
    sensores(coleta, imagem, [], frontal=0.25)
    coleta.control()
    assert coleta.robot_state == 'alinhar'
    assert coleta.cmd_vel_pub.mensagens[-1].linear.x == 0.0
    assert coleta.comandos_teste == []


def test_coleta_completa_com_tag_fora_da_camera(coleta, imagem, relogio):
    """Perder a tag perto da garra nao trava o avanco curto nem a coleta."""
    sensores(coleta, imagem, [tag(distancia=0.35)], frontal=0.35)
    coleta.control()
    coleta.control()
    sensores(coleta, imagem, [], frontal=0.25)
    coleta.control()
    assert coleta.robot_state == 'preparar_garra'
    coleta.control()
    coleta.control()
    assert coleta.comandos_teste == ['baixo', 'abrir']
    assert relogio.segundos == 4.0
    assert coleta.inicio_aproximacao_final is None

    # As esperas da garra nao podem consumir o tempo de deslocamento final.
    sensores(coleta, imagem, [], frontal=0.25)
    coleta.control()
    assert coleta.cmd_vel_pub.mensagens[-1].linear.x == 0.08
    relogio.segundos += 0.51
    sensores(coleta, imagem, [], frontal=0.23)
    coleta.control()
    assert coleta.robot_state == 'pegar'
    assert coleta.cmd_vel_pub.mensagens[-1].linear.x == 0.0
    coleta.control()
    coleta.control()
    coleta.control()
    assert coleta.robot_state == 'done'
    assert coleta.sucesso
    assert coleta.comandos_teste == ['baixo', 'abrir', 'fechar', 'cima']
    assert coleta.cmd_vel_pub.mensagens[-1].linear.x == 0.0

    coleta.reset()
    assert not coleta.sucesso
    assert coleta.tags_visiveis == []
    assert coleta.inicio_aproximacao_final is None


def test_perda_de_sensor_no_avanco_final_informa_falha(coleta, imagem, relogio):
    """Uma falha de percepcao durante o movimento nao vira sucesso de coleta."""
    sensores(coleta, imagem, [tag(distancia=0.25)], frontal=0.25)
    coleta.control()
    coleta.control()
    coleta.control()
    coleta.control()
    sensores(coleta, imagem, [], frontal=0.25)
    coleta.control()
    assert coleta.robot_state == 'aproximar_final'
    relogio.segundos += 1.1
    coleta.control()
    assert coleta.robot_state == 'erro'
    assert coleta.cmd_vel_pub.mensagens[-1].linear.x == 0.0
    assert coleta.comandos_teste == ['baixo', 'abrir']


def test_laser_respeita_angulos_e_descarta_invalidos(coleta):
    """A frente funciona com scans iniciados em -pi ou zero, sem usar a traseira."""
    scan = LaserScan()
    scan.angle_min = -math.pi
    scan.angle_increment = math.pi / 2.0
    scan.range_min = 0.1
    scan.range_max = 10.0
    scan.ranges = [0.15, 0.2, 0.4, 0.2, 0.15]
    coleta.receber_laser(scan)
    assert coleta.distancia_frontal_m == pytest.approx(0.4)
    scan.angle_min = 0.0
    scan.ranges = [math.nan, 0.2, 0.15, 0.2, 0.3]
    coleta.receber_laser(scan)
    assert coleta.distancia_frontal_m == pytest.approx(0.3)
    scan.ranges = [0.0, 0.2, 0.15, 0.2, -math.inf]
    coleta.receber_laser(scan)
    assert coleta.distancia_frontal_m is None
    scan.ranges = [math.inf]
    coleta.receber_laser(scan)
    assert coleta.distancia_frontal_m == math.inf


@pytest.fixture
def missao(relogio, monkeypatch):
    """Mantem a coleta real com a camada de transporte do Nav2 simulada."""
    navegacao = Mock()
    navegacao.servidor_pronto.return_value = True
    monkeypatch.setattr(missao_2, 'ClienteNavegacao', lambda no: navegacao)
    return missao_2.Missao2()


def destino(x):
    """Monta um destino equivalente a um clique do RViz2."""
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = x
    pose.pose.orientation.w = 1.0
    return pose


def test_missao_salva_dois_goals_e_transporta_automaticamente(missao):
    """A saida fica salva antes da partida e e usada apos a coleta."""
    primeiro = destino(1.0)
    missao.receber_destino(primeiro)
    primeiro.pose.position.x = 99.0
    missao.control()
    missao.navegacao.enviar.assert_not_called()
    missao.receber_destino(destino(2.0))
    missao.control()
    assert missao.navegacao.enviar.call_args.args[0].pose.position.x == 1.0
    missao.resultado_nav(True, GoalStatus.STATUS_SUCCEEDED)
    assert missao.estado == 'pegando'
    assert missao.pega_creeper.robot_state == 'alinhar'

    # Durante a coleta, novos cliques nao substituem os destinos ja salvos.
    missao.receber_destino(destino(99.0))
    missao.pega_creeper.sucesso = True
    missao.pega_creeper.robot_state = 'done'
    missao.control()
    missao.control()
    assert missao.navegacao.enviar.call_count == 2
    assert missao.navegacao.enviar.call_args.args[0].pose.position.x == 2.0
    missao.resultado_nav(True, GoalStatus.STATUS_SUCCEEDED)
    assert missao.estado == 'done'


@pytest.mark.parametrize('falha', ['nav2', 'coleta', 'coleta_incompleta'])
def test_missao_nao_continua_apos_falha(missao, falha):
    """Rejeicao do Nav2 ou falha de coleta impedem o transporte para a saida."""
    missao.receber_destino(destino(1.0))
    missao.receber_destino(destino(2.0))
    missao.control()
    if falha == 'nav2':
        missao.resultado_nav(False, GoalStatus.STATUS_ABORTED)
    else:
        missao.resultado_nav(True, GoalStatus.STATUS_SUCCEEDED)
        if falha == 'coleta':
            missao.pega_creeper.falhar('Tag nao encontrada.')
        else:
            missao.pega_creeper.robot_state = 'done'
        missao.control()
    assert missao.estado == 'erro'
    assert missao.navegacao.enviar.call_count == 1
