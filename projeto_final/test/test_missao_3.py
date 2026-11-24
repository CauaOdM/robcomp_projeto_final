"""Testes da faixa amarela e do encadeamento com a navegacao e a coleta."""

import math
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
import numpy as np
import pytest
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSCompatibility, QoSProfile, qos_check_compatible

from projeto_final import missao_2
from projeto_final.missao_3 import Missao3
from projeto_final.segue_linha import SegueLinha


def imagem_faixa(x=None, superior=False, cor=(0, 255, 255)):
    """Desenha uma faixa para exercitar segmentacao, ROI e controle reais."""
    matriz = np.zeros((240, 320, 3), dtype=np.uint8)
    if x is not None:
        y1, y2 = (0, 100) if superior else (130, 239)
        cv2.rectangle(matriz, (x - 10, y1), (x + 10, y2), cor, -1)
    return CvBridge().cv2_to_compressed_imgmsg(matriz)


def goal(x, y=0.0):
    """Cria um ponto do mapa equivalente a um goal do RViz2."""
    mensagem = PoseStamped()
    mensagem.header.frame_id = 'map'
    mensagem.pose.position.x = float(x)
    mensagem.pose.position.y = float(y)
    mensagem.pose.orientation.w = 1.0
    return mensagem


def localizar(missao, x, y=0.0):
    """Atualiza a pose do robo pelo callback de AMCL."""
    mensagem = PoseWithCovarianceStamped()
    mensagem.header.frame_id = 'map'
    mensagem.pose.pose.position.x = float(x)
    mensagem.pose.pose.position.y = float(y)
    missao.receber_pose(mensagem)


@pytest.fixture
def seguidor(relogio):
    """Usa o controle da linha com relogio e publicacao simulados."""
    return SegueLinha()


def test_seguidor_inativo_nao_disputa_cmd_vel(seguidor):
    """O timer e os callbacks inativos nao alteram o movimento do Nav2."""
    seguidor.control()
    seguidor.receber_imagem(imagem_faixa(160))
    assert seguidor.cmd_vel_pub.mensagens == []


@pytest.mark.parametrize('x, sinal_giro', [(80, 1), (160, 0), (240, -1)])
def test_amarelo_comanda_giro_para_a_faixa(seguidor, x, sinal_giro):
    """A cor e o erro da imagem geram correcao no sentido certo."""
    seguidor.reset()
    seguidor.receber_imagem(imagem_faixa(x))
    seguidor.control()
    comando = seguidor.cmd_vel_pub.mensagens[-1]
    assert comando.linear.x > 0.0
    assert abs(comando.angular.z) <= 0.5
    if sinal_giro == 0:
        assert comando.angular.z == pytest.approx(0.0, abs=0.01)
    else:
        assert comando.angular.z * sinal_giro > 0.0


@pytest.mark.parametrize('opcoes', [{'superior': True}, {'cor': (255, 0, 0)}])
def test_ignora_amarelo_no_alto_e_outras_cores(seguidor, opcoes):
    """Objetos fora da ROI e faixas azuis nao viram uma deteccao de linha."""
    seguidor.reset()
    seguidor.receber_imagem(imagem_faixa(160, **opcoes))
    seguidor.control()
    assert seguidor.erro_lateral is None
    assert seguidor.cmd_vel_pub.mensagens[-1].linear.x == 0.0


def test_sem_imagem_para_e_sem_faixa_procura_no_lugar(seguidor, relogio):
    """A busca so gira com camera atual e nao inventa um centro de faixa."""
    seguidor.reset()
    seguidor.control()
    assert seguidor.cmd_vel_pub.mensagens[-1].angular.z == 0.0
    seguidor.receber_imagem(imagem_faixa(80))
    seguidor.control()
    seguidor.receber_imagem(imagem_faixa())
    seguidor.control()
    assert seguidor.cmd_vel_pub.mensagens[-1].linear.x == 0.0
    assert seguidor.cmd_vel_pub.mensagens[-1].angular.z > 0.0
    relogio.segundos = 1.1
    seguidor.control()
    assert seguidor.cmd_vel_pub.mensagens[-1].linear.x == 0.0
    assert seguidor.cmd_vel_pub.mensagens[-1].angular.z == 0.0
    seguidor.receber_imagem(imagem_faixa(160))
    seguidor.control()
    assert seguidor.cmd_vel_pub.mensagens[-1].linear.x > 0.0


@pytest.mark.parametrize('camera_ativa', [True, False])
def test_perda_prolongada_informa_erro(seguidor, relogio, camera_ativa):
    """Camera ausente ou busca sem sucesso encerram o comportamento parado."""
    seguidor.reset()
    relogio.segundos = 20.1
    if camera_ativa:
        seguidor.receber_imagem(imagem_faixa())
    seguidor.control()
    assert seguidor.robot_state == 'erro'
    assert seguidor.cmd_vel_pub.mensagens[-1].linear.x == 0.0
    assert seguidor.cmd_vel_pub.mensagens[-1].angular.z == 0.0
    seguidor.stop()
    assert seguidor.robot_state == 'erro'


def test_stop_e_reset_descartam_deteccao_antiga(seguidor):
    """Um novo trecho precisa de uma imagem nova antes de movimentar."""
    seguidor.reset()
    seguidor.receber_imagem(imagem_faixa(240))
    seguidor.control()
    seguidor.stop()
    quantidade = len(seguidor.cmd_vel_pub.mensagens)
    seguidor.control()
    assert len(seguidor.cmd_vel_pub.mensagens) == quantidade
    seguidor.reset()
    seguidor.control()
    assert seguidor.erro_lateral is None
    assert seguidor.cmd_vel_pub.mensagens[-1].linear.x == 0.0


@pytest.fixture
def criar_missao(relogio, monkeypatch, parametros_ros):
    """Cria a orquestracao real substituindo somente o transporte do Nav2."""
    navegacao = Mock()
    navegacao.servidor_pronto.return_value = True
    monkeypatch.setattr(missao_2, 'ClienteNavegacao', lambda no: navegacao)
    parametros_ros['modo'] = 'integrada'
    return Missao3


def test_missao3_padrao_demonstra_somente_linha(criar_missao, parametros_ros):
    """Sem selecionar integrada, a missao 3 pede so o ponto da entrada."""
    parametros_ros.pop('modo')
    missao = criar_missao()
    assert missao.modo == 'ida'
    missao.receber_goal_rviz(goal(1))
    localizar(missao, 0)
    missao.control()
    assert missao.estado == 'seguir_linha'
    localizar(missao, 1)
    missao.control()
    assert missao.estado == 'done'
    missao.navegacao.enviar.assert_not_called()


def test_localizacao_compativel_com_amcl_da_aula_e_nav2(criar_missao, monkeypatch):
    """Os dois publishers de pose da disciplina devem casar com o subscriber."""
    assinar = Mock()
    monkeypatch.setattr(Node, 'create_subscription', assinar)
    criar_missao()
    assinatura = next(
        chamada.args[3] for chamada in assinar.call_args_list
        if chamada.args[1] == '/amcl_pose'
    )
    for durabilidade in (DurabilityPolicy.VOLATILE, DurabilityPolicy.TRANSIENT_LOCAL):
        publisher = QoSProfile(depth=10, durability=durabilidade)
        compatibilidade, motivo = qos_check_compatible(publisher, assinatura)
        assert compatibilidade != QoSCompatibility.ERROR, motivo


def test_linha_aceita_o_mesmo_transporte_raw_da_coleta(relogio, parametros_ros):
    """O parametro de camera deve funcionar nos dois comportamentos da missao 4."""
    parametros_ros['imagem_comprimida'] = False
    seguidor = SegueLinha()
    seguidor.reset()
    bridge = CvBridge()
    matriz = bridge.compressed_imgmsg_to_cv2(imagem_faixa(160), 'bgr8')
    seguidor.receber_imagem(bridge.cv2_to_imgmsg(matriz, 'bgr8'))
    seguidor.control()
    assert seguidor.erro_lateral == pytest.approx(0.0, abs=0.01)
    assert seguidor.cmd_vel_pub.mensagens[-1].linear.x > 0.0


def preparar_integrada(missao):
    """Marca o percurso e localiza o robo antes da partida."""
    for x in (1, 2, 3):
        missao.receber_goal_rviz(goal(x))
    localizar(missao, 0)
    missao.control()


def test_aguarda_todos_os_goals_e_a_localizacao(criar_missao):
    """Marcar os destinos nao inicia a navegacao nem permite movimento prematuro."""
    missao = criar_missao()
    primeiro = goal(1)
    missao.receber_goal_rviz(primeiro)
    primeiro.pose.position.x = 99.0
    missao.receber_goal_rviz(goal(2))
    missao.control()
    assert missao.estado == 'aguardar_destinos'
    missao.receber_goal_rviz(goal(3))
    missao.control()
    assert missao.estado == 'aguardar_localizacao'
    assert missao.seguidor.cmd_vel_pub.mensagens == []
    missao.navegacao.enviar.assert_not_called()
    localizar(missao, 0)
    missao.control()
    assert missao.estado == 'seguir_linha'
    assert missao.destinos[0].pose.position.x == 1.0


def test_linha_missao2_e_saida_sem_novos_cliques(criar_missao):
    """Um unico fluxo entrega o controle da linha ao Nav2 e depois a coleta."""
    missao = criar_missao()
    preparar_integrada(missao)
    missao.seguidor.receber_imagem(imagem_faixa(160))
    missao.control()
    assert missao.seguidor.cmd_vel_pub.mensagens[-1].linear.x > 0.0
    missao.navegacao.enviar.assert_not_called()

    localizar(missao, 0.75)
    missao.control()
    assert missao.seguidor.robot_state == 'done'
    assert missao.seguidor.cmd_vel_pub.mensagens[-1].linear.x == 0.0
    assert missao.estado == 'aguardar_nav2'
    missao.control()
    assert missao.navegacao.enviar.call_args.args[0].pose.position.x == 2.0
    publicacoes = len(missao.seguidor.cmd_vel_pub.mensagens)
    missao.seguidor.control()
    assert len(missao.seguidor.cmd_vel_pub.mensagens) == publicacoes

    missao.resultado_nav(True, GoalStatus.STATUS_SUCCEEDED)
    assert missao.estado == 'pegando'
    assert missao.pega_creeper.robot_state == 'alinhar'
    missao.pega_creeper.sucesso = True
    missao.pega_creeper.robot_state = 'done'
    missao.control()
    missao.control()
    assert missao.navegacao.enviar.call_args.args[0].pose.position.x == 3.0
    assert missao.navegacao.enviar.call_count == 2
    missao.resultado_nav(True, GoalStatus.STATUS_SUCCEEDED)
    assert missao.estado == 'done'


@pytest.mark.parametrize('modo', ['ida', 'volta'])
def test_trechos_de_linha_param_na_regiao_marcada(criar_missao, parametros_ros, modo):
    """Os dois trechos do enunciado podem ser demonstrados sem navegar ou coletar."""
    parametros_ros['modo'] = modo
    missao = criar_missao()
    missao.receber_goal_rviz(goal(1))
    localizar(missao, 0)
    missao.control()
    missao.seguidor.receber_imagem(imagem_faixa(160))
    missao.control()
    localizar(missao, 0.75)
    missao.control()
    assert missao.estado == 'done'
    assert missao.seguidor.cmd_vel_pub.mensagens[-1].linear.x == 0.0
    assert missao.pega_creeper.robot_state == 'done'
    missao.navegacao.enviar.assert_not_called()


@pytest.mark.parametrize('problema', ['frame', 'nan'])
def test_goals_invalidos_nao_iniciam_percurso(criar_missao, problema):
    """A entrada precisa estar no mesmo sistema de coordenadas do AMCL."""
    missao = criar_missao()
    mensagem = goal(1)
    if problema == 'frame':
        mensagem.header.frame_id = 'odom'
    else:
        mensagem.pose.position.x = math.nan
    missao.receber_goal_rviz(mensagem)
    assert missao.destinos == []
    assert missao.estado == 'aguardar_destinos'


def test_amcl_antigo_interrompe_a_linha(criar_missao, relogio):
    """O robo nao passa da entrada usando uma localizacao que deixou de atualizar."""
    missao = criar_missao()
    preparar_integrada(missao)
    missao.seguidor.receber_imagem(imagem_faixa(160))
    missao.control()
    relogio.segundos = 5.1
    missao.seguidor.receber_imagem(imagem_faixa(160))
    missao.control()
    assert missao.estado == 'erro'
    assert missao.seguidor.cmd_vel_pub.mensagens[-1].linear.x == 0.0
    missao.navegacao.enviar.assert_not_called()


def test_espera_parado_nao_exige_atualizacao_do_amcl(criar_missao, relogio):
    """Sem movimento, a pose latched do AMCL continua util enquanto espera a camera."""
    missao = criar_missao()
    preparar_integrada(missao)
    missao.control()
    relogio.segundos = 6.0
    missao.control()
    assert missao.estado == 'seguir_linha'
    assert missao.seguidor.twist.linear.x == 0.0
    missao.seguidor.receber_imagem(imagem_faixa(160))
    missao.control()
    assert missao.seguidor.twist.linear.x > 0.0


def test_falha_da_busca_nao_inicia_labirinto(criar_missao, relogio):
    """Uma camera ativa sem faixa nao libera a navegacao no labirinto."""
    missao = criar_missao()
    preparar_integrada(missao)
    relogio.segundos = 20.1
    localizar(missao, 0)
    missao.seguidor.receber_imagem(imagem_faixa())
    missao.control()
    assert missao.estado == 'erro'
    assert missao.seguidor.robot_state == 'erro'
    missao.navegacao.enviar.assert_not_called()


@pytest.mark.parametrize('etapa', ['navegacao', 'coleta'])
def test_falhas_da_missao2_chegam_a_orquestracao(criar_missao, etapa):
    """A linha concluida nao mascara uma falha posterior do Nav2 ou da garra."""
    missao = criar_missao()
    preparar_integrada(missao)
    localizar(missao, 0.75)
    missao.control()
    missao.control()
    if etapa == 'navegacao':
        missao.resultado_nav(False, GoalStatus.STATUS_ABORTED)
    else:
        missao.resultado_nav(True, GoalStatus.STATUS_SUCCEEDED)
        missao.pega_creeper.falhar('Tempo limite da coleta excedido.')
        missao.control()
    assert missao.estado == 'erro'
    assert missao.navegacao.enviar.call_count == 1
