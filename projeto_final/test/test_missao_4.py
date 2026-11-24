"""Verifica a expedicao continua e a entrega com a base parada na garra."""

from unittest.mock import Mock

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
import pytest

from projeto_final import missao_2
from projeto_final.missao_4 import Missao4


@pytest.fixture
def missao(relogio, monkeypatch):
    """Usa as missoes reais substituindo somente transporte e motores."""
    navegacao = Mock()
    navegacao.servidor_pronto.return_value = True
    monkeypatch.setattr(missao_2, 'ClienteNavegacao', lambda no: navegacao)
    no = Missao4()
    no.comandos_teste = []

    def controlar(comando):
        ultima = no.pega_creeper.cmd_vel_pub.mensagens[-1]
        assert ultima.linear.x == 0.0
        assert ultima.angular.z == 0.0
        no.comandos_teste.append(comando)
        relogio.segundos += no.pega_creeper.delay

    monkeypatch.setattr(no.pega_creeper, 'controla_garra', controlar)
    return no


def goal(x):
    """Cria um destino equivalente a um clique do RViz2."""
    mensagem = PoseStamped()
    mensagem.header.frame_id = 'map'
    mensagem.pose.position.x = float(x)
    mensagem.pose.orientation.w = 1.0
    return mensagem


def localizar(missao, x):
    """Atualiza a pose no mapa sem executar o AMCL."""
    mensagem = PoseWithCovarianceStamped()
    mensagem.header.frame_id = 'map'
    mensagem.pose.pose.position.x = float(x)
    missao.receber_pose(mensagem)


def iniciar_labirinto(missao):
    """Salva os quatro pontos e conclui a linha na entrada."""
    for x in (1, 2, 3, 0):
        missao.receber_goal_rviz(goal(x))
    localizar(missao, 1)
    missao.control()
    missao.control()
    missao.control()
    assert missao.estado == 'navegando'


def iniciar_volta(missao):
    """Conclui os dois goals do Nav2 e a sequencia de coleta."""
    iniciar_labirinto(missao)
    missao.resultado_nav(True, GoalStatus.STATUS_SUCCEEDED)
    missao.pega_creeper.robot_state = 'done'
    missao.pega_creeper.sucesso = True
    missao.control()
    missao.control()
    localizar(missao, 3)
    missao.resultado_nav(True, GoalStatus.STATUS_SUCCEEDED)
    assert missao.estado == 'voltar_linha'


def test_aguarda_quatro_destinos_antes_da_partida(missao):
    """A expedição nao pode pedir cliques durante o trajeto."""
    localizar(missao, 0)
    for x in (1, 2, 3):
        missao.receber_goal_rviz(goal(x))
        missao.control()
        assert missao.estado == 'aguardar_destinos'
    missao.navegacao.enviar.assert_not_called()
    assert missao.seguidor.cmd_vel_pub.mensagens == []
    missao.receber_goal_rviz(goal(0))
    missao.control()
    assert missao.estado == 'seguir_linha'


def test_expedicao_termina_com_entrega_garra_baixa_fechada_e_base_parada(missao, relogio):
    """A entrega solta, afasta a base e fecha sem levantar o ombro."""
    iniciar_volta(missao)
    assert [
        chamada.args[0].pose.position.x
        for chamada in missao.navegacao.enviar.call_args_list
    ] == [2.0, 3.0]
    missao.receber_goal_rviz(goal(99))
    assert len(missao.destinos) == 4
    missao.seguidor.erro_lateral = 0.0
    missao.seguidor.instante_imagem = relogio.segundos
    missao.control()
    assert missao.seguidor.cmd_vel_pub.mensagens[-1].linear.x > 0.0
    localizar(missao, 0)
    missao.control()
    assert missao.estado == 'entregar'
    assert missao.seguidor.cmd_vel_pub.mensagens[-1].linear.x == 0.0
    missao.control()
    assert missao.comandos_teste == ['baixo', 'abrir']
    assert missao.inicio_recuo == relogio.segundos
    assert missao.pega_creeper.cmd_vel_pub.mensagens[-1].linear.x < 0.0
    relogio.segundos += missao.tempo_recuo + 0.01
    localizar(missao, -0.15)
    missao.control()
    assert missao.estado == 'done'
    assert missao.comandos_teste == ['baixo', 'abrir', 'fechar']
    assert missao.pega_creeper.cmd_vel_pub.mensagens[-1].linear.x == 0.0


@pytest.mark.parametrize('etapa', ['nav2', 'coleta'])
def test_falha_no_labirinto_impede_volta_e_entrega(missao, etapa):
    """A integracao preserva os erros da missao 2."""
    iniciar_labirinto(missao)
    if etapa == 'nav2':
        missao.resultado_nav(False, GoalStatus.STATUS_ABORTED)
    else:
        missao.resultado_nav(True, GoalStatus.STATUS_SUCCEEDED)
        missao.pega_creeper.falhar('Falha de coleta.')
        missao.control()
    assert missao.estado == 'erro'
    assert missao.navegacao.enviar.call_count == 1
    assert missao.comandos_teste == []


def test_falha_da_linha_de_volta_impede_entrega(missao):
    """A perda da linha nao pode ser declarada como chegada a regiao inicial."""
    iniciar_volta(missao)
    missao.seguidor.falhar('Linha perdida.')
    missao.control()
    assert missao.estado == 'erro'
    assert missao.comandos_teste == []


def test_volta_reserva_espaco_para_recuar_dentro_da_regiao(missao, relogio):
    """Chegar so na borda da tolerancia nao basta para iniciar a entrega."""
    iniciar_volta(missao)
    localizar(missao, 0.25)
    missao.seguidor.erro_lateral = 0.0
    missao.seguidor.instante_imagem = relogio.segundos
    missao.control()
    assert missao.estado == 'voltar_linha'
    assert missao.comandos_teste == []


def test_recuo_excessivo_para_o_raio_e_rejeitado(missao, parametros_ros):
    """O movimento de liberar o objeto precisa caber no raio configurado."""
    parametros_ros['tempo_recuo_s'] = 2.0
    with pytest.raises(ValueError, match='metade de raio_parada_m'):
        Missao4()


def test_entrega_sem_controlador_para_e_informa_falha(missao, relogio):
    """Um driver desconectado na volta nao produz uma entrega ficticia."""
    iniciar_volta(missao)
    localizar(missao, 0)
    missao.control()
    missao.pega_creeper.garra_pub.get_subscription_count = lambda: 0
    missao.control()
    relogio.segundos += 10.1
    missao.control()
    assert missao.estado == 'erro'
    assert missao.comandos_teste == []
    assert missao.pega_creeper.cmd_vel_pub.mensagens[-1].linear.x == 0.0
