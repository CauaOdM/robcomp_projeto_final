"""Transições que evitam disputa de controle e conclusão indevida da missão."""

import math
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist

from projeto_final.detecta_portais import DetectaPortais
from projeto_final.explorador import Explorador
from projeto_final.navegacao import Navegacao


def test_cancelamento_antes_da_aceitacao_aguarda_resultado_terminal():
    navegacao = Navegacao.__new__(Navegacao)
    navegacao.robot_state = 'enviando'
    navegacao.goal_handle = None
    navegacao.cancelar_solicitado = False
    navegacao.sucesso = False
    chamadas = []
    resultado = SimpleNamespace(add_done_callback=lambda callback: chamadas.append(callback))
    handle = SimpleNamespace(
        accepted=True,
        get_result_async=lambda: resultado,
        cancel_goal_async=lambda: chamadas.append('cancelar'),
    )
    navegacao.stop()
    assert navegacao.robot_state == 'enviando'
    navegacao.receber_goal(SimpleNamespace(result=lambda: handle))
    assert navegacao.robot_state == 'cancelando'
    assert 'cancelar' in chamadas
    navegacao.receber_resultado(SimpleNamespace(
        result=lambda: SimpleNamespace(status=GoalStatus.STATUS_CANCELED)
    ))
    assert navegacao.robot_state == 'done'
    assert not navegacao.sucesso


def explorador_stub(tag=None, erro=0.0):
    explorador = Explorador.__new__(Explorador)
    explorador.portais = SimpleNamespace(
        id_saida=100, obter=lambda identificador: tag, erro_horizontal=lambda alvo: erro,
    )
    explorador.distancia_saida = 0.45
    explorador.tolerancia_saida = 0.05
    explorador.raio_robo = 0.18
    explorador.vel_angular = 0.35
    explorador.vel_linear = 0.06
    explorador.frente = explorador.menor_distancia = 1.0
    explorador.pose = (2.0, 3.0, 0.0)
    explorador.pose_saida = None
    explorador.perdeu_saida = None
    explorador.twist = Twist()
    explorador.robot_state = 'aproximar'
    explorador.resultado = None
    explorador.sucesso = False
    explorador.agora = lambda: 10.0
    return explorador


def test_ver_tag_distante_nao_conclui_a_missao():
    explorador = explorador_stub(SimpleNamespace(distance=1.5))
    explorador.aproximar()
    assert explorador.robot_state == 'aproximar'
    assert explorador.twist.linear.x > 0.0
    assert not explorador.sucesso


def test_tag_fora_da_camera_nao_produz_avanco_cego():
    explorador = explorador_stub()
    explorador.aproximar()
    assert explorador.twist == Twist()
    assert not explorador.sucesso


def test_obstaculo_antes_da_saida_nao_conta_como_sucesso():
    explorador = explorador_stub(SimpleNamespace(distance=1.5))
    explorador.frente = 0.20
    explorador.aproximar()
    assert explorador.twist == Twist()
    assert explorador.resultado == 'saida_bloqueada'
    assert not explorador.sucesso


def test_sucesso_exige_distancia_e_alinhamento_com_tag():
    explorador = explorador_stub(SimpleNamespace(distance=0.44), erro=0.4)
    explorador.aproximar()
    assert not explorador.sucesso
    assert explorador.twist.linear.x == 0.0
    explorador.portais.erro_horizontal = lambda alvo: 0.0
    explorador.aproximar()
    assert explorador.sucesso
    assert explorador.resultado == 'saida_alcancada'
    assert explorador.pose_saida == explorador.pose


def test_controle_proporcional_conclui_aproximacao_em_tempo_finito():
    tag = SimpleNamespace(distance=1.5)
    explorador = explorador_stub(tag)
    for _ in range(600):  # Até 60 s de uma aproximação ideal, sem ruído.
        explorador.twist = Twist()
        explorador.aproximar()
        if explorador.sucesso:
            break
        tag.distance -= explorador.twist.linear.x * 0.1
    assert explorador.sucesso
    assert explorador.distancia_saida <= tag.distance <= 0.5


def test_aproximacao_so_comeca_apos_cancelamento_terminal():
    explorador = explorador_stub()
    explorador.navegacao = SimpleNamespace(robot_state='cancelando')
    explorador.robot_state = 'cancelar'
    explorador.proximo_estado = 'aproximar'
    explorador.cancelar()
    assert explorador.robot_state == 'cancelar'
    explorador.navegacao.robot_state = 'done'
    explorador.cancelar()
    assert explorador.robot_state == 'aproximar'


def test_tag_200_nao_e_saida_e_deteccao_antiga_expira():
    portais = DetectaPortais.__new__(DetectaPortais)
    portais.agora = lambda: 10.0
    tag = SimpleNamespace(id=200, distance=1.0, center=SimpleNamespace(x=320.0, y=240.0))
    portais.tag_callback(SimpleNamespace(tags=[tag]))
    assert portais.obter(100) is None
    assert portais.obter(200) is tag
    portais.agora = lambda: 10.6
    assert portais.obter(200) is None
    portais.tag_callback(SimpleNamespace(tags=[]))
    assert not portais.tags


def test_erro_visual_usa_largura_real_da_camera():
    portais = DetectaPortais.__new__(DetectaPortais)
    portais.agora = lambda: 10.0
    portais.ultima_imagem = 10.0
    portais.largura = 1280
    tag = SimpleNamespace(center=SimpleNamespace(x=960.0))
    assert portais.erro_horizontal(tag) == -0.5


def test_scan_respeita_angulos_em_vez_de_assumir_indice_zero_a_frente():
    explorador = explorador_stub()
    distancias = [math.inf] * 360
    distancias[0] = 0.20  # -pi, atrás do robô.
    distancias[180] = 0.75  # zero, à frente do robô.
    explorador.scan_callback(SimpleNamespace(
        ranges=distancias, angle_min=-math.pi, angle_increment=math.pi / 180,
        range_min=0.1, range_max=5.0,
    ))
    assert explorador.frente == 0.75
    assert explorador.menor_distancia == 0.20


def test_sensor_desatualizado_cancela_nav2_sem_publicar_comando_concorrente():
    explorador = explorador_stub()
    chamadas = []
    explorador.robot_state = 'navegar'
    explorador.pendencias_dados = lambda: ['/scan']
    explorador.informar_status = lambda mensagem: None
    explorador.navegacao = SimpleNamespace(
        robot_state='navegando', stop=lambda: chamadas.append('cancelar'),
        pendencias=lambda: [],
    )
    explorador.cmd_pub = SimpleNamespace(publish=lambda msg: chamadas.append(msg))
    explorador.control()
    assert explorador.robot_state == 'cancelar'
    assert explorador.proximo_estado == 'aguardar'
    assert chamadas == ['cancelar']


def test_action_server_disponivel_nao_basta_se_smoother_esta_inativo():
    navegacao = Navegacao.__new__(Navegacao)
    navegacao.cliente = SimpleNamespace(server_is_ready=lambda: True)
    navegacao.smoother_ativo = False
    assert navegacao.pendencias() == ['Nav2: velocity_smoother inativo']
    navegacao.smoother_ativo = True
    assert navegacao.pendencias() == []


def test_diagnostico_identifica_dados_ausentes_e_desatualizados():
    explorador = explorador_stub()
    explorador.ultimo_mapa = 9.0
    explorador.ultima_pose = None
    explorador.ultimo_odom = None
    explorador.ultimo_scan = 9.9
    explorador.portais.ultima_imagem = 8.0
    explorador.portais.topico_imagem = '/camera/image_raw/compressed'
    assert explorador.pendencias_dados() == [
        '/map_pose (TF map -> odom)', '/odom', '/camera/image_raw/compressed',
    ]


def test_smoother_inativo_impede_giro_e_informa_o_motivo():
    explorador = explorador_stub()
    comandos, mensagens = [], []
    explorador.robot_state = 'observar'
    explorador.pendencias_dados = lambda: []
    explorador.informar_status = mensagens.append
    explorador.navegacao = SimpleNamespace(
        robot_state='done', pendencias=lambda: ['Nav2: velocity_smoother inativo'],
    )
    explorador.cmd_pub = SimpleNamespace(publish=comandos.append)
    explorador.control()
    assert comandos == [Twist()]
    assert mensagens == ['Aguardando: Nav2: velocity_smoother inativo']
