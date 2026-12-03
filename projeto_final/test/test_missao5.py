"""Transições que evitam disputa de controle e conclusão indevida da missão."""

import math
from types import SimpleNamespace

import pytest

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from lifecycle_msgs.msg import State

from projeto_final.detecta_portais import DetectaPortais
from projeto_final.explorador import Explorador
from projeto_final.navegacao import Navegacao
from projeto_final.projeto import Projeto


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
    explorador.localizacao = None
    explorador.transformacao_laser = (0.0, 0.0, 0.0)
    explorador.portais = SimpleNamespace(
        id_saida=100, obter=lambda identificador: tag, erro_horizontal=lambda alvo: erro,
        idade_tag=lambda identificador: 0.0,
    )
    explorador.distancia_saida = 0.45
    explorador.tolerancia_saida = 0.05
    explorador.raio_robo = 0.18
    explorador.vel_angular = 0.35
    explorador.vel_linear = 0.06
    explorador.frente = explorador.menor_distancia = 1.0
    explorador.pose = (2.0, 3.0, 0.0)
    explorador.entrada = (2.0, 3.0, 0.0)
    explorador.mapear_tudo = False
    explorador.mapeamento_concluido = False
    explorador.pose_observacao_saida = None
    explorador.distancia_observacao_saida = math.inf
    explorador.mapas_sem_fronteiras = 0
    explorador.estado_retomada = 'navegar'
    explorador.pose_saida = None
    explorador.visitados = []
    explorador.ignorados = []
    explorador.retomar_destino = False
    explorador.ultima_observacao = None
    explorador.ultima_tentativa_observacao = None
    explorador.distancia_observacao = 1.0
    explorador.perdeu_saida = None
    explorador.ultimo_erro_saida = 0.0
    explorador.motivo_busca = None
    explorador.twist = Twist()
    explorador.robot_state = 'aproximar'
    explorador.resultado = None
    explorador.sucesso = False
    explorador.ultimo_status_log = None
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
    assert explorador.twist.linear.x == 0.0
    assert abs(explorador.twist.angular.z) <= 0.15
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
    portais.tags, portais.tempo_tags, portais.contagem_tags = {}, {}, {}
    portais.memoria_tag, portais.confirmacoes_tag = 0.8, 2
    tag = SimpleNamespace(id=200, distance=1.0, center=SimpleNamespace(x=320.0, y=240.0))
    portais.tag_callback(SimpleNamespace(tags=[tag]))
    portais.tag_callback(SimpleNamespace(tags=[tag]))
    assert portais.obter(100) is None
    assert portais.obter(200) is tag
    portais.agora = lambda: 10.9
    assert portais.obter(200) is None
    portais.tag_callback(SimpleNamespace(tags=[]))
    assert not portais.tags_atuais()


@pytest.mark.parametrize('id_tag', [100, 200])
def test_so_saida_confirmada_interrompe_exploracao_sem_esgotar_fronteiras(id_tag):
    explorador = explorador_stub()
    portais = DetectaPortais.__new__(DetectaPortais)
    portais.id_entrada, portais.id_saida = 200, 100
    portais.agora = lambda: 10.0
    portais.tags, portais.tempo_tags, portais.contagem_tags = {}, {}, {}
    portais.memoria_tag, portais.confirmacoes_tag = 0.8, 2
    portais.erro_horizontal = lambda tag: 0.0
    tag = SimpleNamespace(id=id_tag, distance=1.5, center=SimpleNamespace(x=320.0, y=240.0))
    for _ in range(portais.confirmacoes_tag):
        portais.tag_callback(SimpleNamespace(tags=[tag]))
    explorador.portais = portais
    explorador.robot_state = 'navegar'
    explorador.pendencias_dados = lambda: []
    explorador.informar_status = lambda mensagem: None
    explorador.atualizar_mapa = lambda: None
    explorador.get_logger = lambda: SimpleNamespace(info=lambda mensagem: None)
    chamadas, comandos = [], []

    def cancelar_nav2():
        chamadas.append('cancelar')
        explorador.navegacao.robot_state = 'cancelando'

    explorador.navegacao = SimpleNamespace(
        robot_state='navegando', pendencias=lambda: [], stop=cancelar_nav2,
    )
    explorador.cmd_pub = SimpleNamespace(publish=comandos.append)
    explorador.state_machine = {
        'navegar': lambda: chamadas.append('navegar'),
        'cancelar': explorador.cancelar,
        'aproximar': explorador.aproximar,
    }

    explorador.control()

    assert not explorador.mapear_tudo
    assert not explorador.mapeamento_concluido
    assert explorador.mapas_sem_fronteiras == 0
    if id_tag == portais.id_entrada:
        assert explorador.robot_state == 'navegar'
        assert chamadas == ['navegar']
        return

    assert chamadas == ['cancelar']
    assert explorador.robot_state == 'cancelar'
    assert explorador.proximo_estado == 'aproximar'
    assert not comandos
    explorador.navegacao.robot_state = 'done'
    explorador.control()
    assert explorador.robot_state == 'aproximar'
    explorador.control()
    assert comandos[-1].linear.x > 0.0
    assert not explorador.sucesso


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


def test_folga_considera_deslocamento_do_laser_em_relacao_ao_corpo():
    explorador = explorador_stub()
    explorador.transformacao_laser = (-0.032, 0.0, 0.0)
    distancias = [math.inf] * 360
    distancias[0] = 0.17  # Obstáculo atrás do laser, a 20,2 cm do corpo.
    explorador.scan_callback(SimpleNamespace(
        ranges=distancias, angle_min=-math.pi, angle_increment=math.pi / 180,
        range_min=0.1, range_max=5.0,
    ))
    assert math.isclose(explorador.menor_distancia, 0.202)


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


def test_consulta_perdida_no_reinicio_do_nav2_nao_bloqueia_retomada(monkeypatch):
    navegacao = Navegacao.__new__(Navegacao)
    antiga = SimpleNamespace(done=lambda: False)
    callbacks, removidas = [], []
    nova = SimpleNamespace(add_done_callback=callbacks.append)
    navegacao.consulta_estado = antiga
    navegacao.inicio_consulta = 10.0
    navegacao.smoother_ativo = False
    navegacao.estado_cliente = SimpleNamespace(
        service_is_ready=lambda: True,
        remove_pending_request=removidas.append,
        call_async=lambda pedido: nova,
    )
    monkeypatch.setattr('projeto_final.navegacao.time.monotonic', lambda: 11.0)
    navegacao.consultar_estado()
    assert not removidas
    monkeypatch.setattr('projeto_final.navegacao.time.monotonic', lambda: 13.0)
    navegacao.consultar_estado()
    assert removidas == [antiga]
    assert navegacao.consulta_estado is nova
    callbacks[0](SimpleNamespace(result=lambda: SimpleNamespace(
        current_state=SimpleNamespace(id=State.PRIMARY_STATE_ACTIVE)
    )))
    assert navegacao.smoother_ativo


def test_diagnostico_identifica_dados_ausentes_e_desatualizados():
    explorador = explorador_stub()
    explorador.ultimo_mapa = 9.0
    explorador.ultima_pose = None
    explorador.ultimo_odom = None
    explorador.ultimo_scan = 9.9
    explorador.portais.ultima_imagem = 8.0
    explorador.portais.topico_imagem = '/camera/image_raw/compressed'
    assert explorador.pendencias_dados() == [
        '/map_pose (TF map -> base_link)', '/odom', '/camera/image_raw/compressed',
    ]


def test_camera_atrasada_nao_cancela_navegacao_por_laser():
    explorador = explorador_stub()
    explorador.robot_state = 'navegar'
    explorador.ultimo_mapa = explorador.ultima_pose = 9.9
    explorador.ultimo_odom = explorador.ultimo_scan = 9.9
    explorador.portais.ultima_imagem = 5.0
    explorador.portais.topico_imagem = '/camera/image_raw'
    assert explorador.pendencias_dados() == []
    explorador.robot_state = 'aproximar'
    assert explorador.pendencias_dados() == ['/camera/image_raw']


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


def test_log_de_espera_nao_inunda_terminal_quando_timestamp_muda(monkeypatch):
    explorador = explorador_stub()
    explorador.robot_state = 'aguardar'
    explorador.ultimo_estado_log = None
    explorador.ultimo_aviso = 0.0
    mensagens = []
    explorador.get_logger = lambda: SimpleNamespace(info=mensagens.append)
    monkeypatch.setattr('projeto_final.explorador.time.monotonic', lambda: 10.0)
    explorador.informar_status('TF indisponivel no instante 100')
    explorador.informar_status('TF indisponivel no instante 101')
    assert len(mensagens) == 1
    assert explorador.portais.status == 'TF indisponivel no instante 101'


def test_tag_intermitente_e_confirmada_sem_sumir_a_cada_quadro_vazio():
    portais = DetectaPortais.__new__(DetectaPortais)
    portais.tags, portais.tempo_tags, portais.contagem_tags = {}, {}, {}
    portais.memoria_tag, portais.confirmacoes_tag = 0.8, 2
    tag = SimpleNamespace(id=100, distance=1.0, center=SimpleNamespace(x=320.0, y=240.0))
    portais.agora = lambda: 10.0
    portais.tag_callback(SimpleNamespace(tags=[tag]))
    assert portais.obter(100) is None
    portais.agora = lambda: 10.1
    portais.tag_callback(SimpleNamespace(tags=[]))
    portais.agora = lambda: 10.3
    portais.tag_callback(SimpleNamespace(tags=[tag]))
    assert portais.obter(100) is tag
    portais.agora = lambda: 10.5
    portais.tag_callback(SimpleNamespace(tags=[]))
    assert portais.obter(100) is tag
    portais.agora = lambda: 11.2
    portais.tag_callback(SimpleNamespace(tags=[]))
    assert portais.obter(100) is None


def test_memoria_da_tag_nao_autoriza_avanco_com_medicao_antiga():
    explorador = explorador_stub(SimpleNamespace(distance=1.5))
    explorador.portais.idade_tag = lambda identificador: 0.5
    explorador.aproximar()
    assert explorador.twist == Twist()
    assert explorador.robot_state == 'aproximar'


def test_primeira_deteccao_da_saida_pausa_giro_para_confirmacao():
    explorador = explorador_stub()
    explorador.robot_state = 'observar'
    explorador.giro = 2.0
    explorador.portais.tags_atuais = lambda: {100: SimpleNamespace(distance=1.0)}
    explorador.observar()
    assert explorador.twist == Twist()
    assert explorador.robot_state == 'observar'


def test_sem_destino_aguarda_outro_mapa_sem_concluir_ou_encerrar():
    explorador = explorador_stub()
    explorador.ultimo_mapa = 10.0
    explorador.mapa_verificado = None
    explorador.ignorados = []
    explorador.ultima_observacao = explorador.pose[:2]
    explorador.ultima_tentativa_observacao = explorador.pose[:2]
    explorador.planejador = SimpleNamespace(
        escolher=lambda pose, ignorados, visitados, folga_atual=None: None, motivo_sem_alvo='Sem fronteira neste mapa.',
    )
    explorador.escolher()
    assert explorador.robot_state == 'aguardar_fronteira'
    assert explorador.resultado is None
    explorador.aguardar_fronteira()
    assert explorador.robot_state == 'aguardar_fronteira'
    explorador.ultimo_mapa = 11.0
    explorador.aguardar_fronteira()
    assert explorador.robot_state == 'aguardar_fronteira'
    assert explorador.mapa_verificado == 11.0


def test_partida_escolhe_destino_sem_exigir_volta_completa():
    explorador = explorador_stub()
    explorador.aguardar()
    assert explorador.robot_state == 'escolher'
    assert explorador.twist == Twist()


def test_primeiro_mapa_sem_fronteira_permite_uma_varredura_apenas():
    explorador = explorador_stub()
    explorador.ultimo_mapa = 10.0
    explorador.mapa_verificado = None
    explorador.portais.tags_atuais = lambda: {}
    explorador.planejador = SimpleNamespace(
        escolher=lambda pose, ignorados, visitados, folga_atual=None: None, motivo_sem_alvo='Sem fronteira.',
    )
    explorador.escolher()
    assert explorador.robot_state == 'observar'
    explorador.giro = 2.0 * math.pi
    explorador.observar()
    explorador.escolher()
    assert explorador.robot_state == 'aguardar_fronteira'
    assert not explorador.sucesso


def test_pouca_folga_para_girar_busca_outro_destino_sem_encerrar_missao():
    explorador = explorador_stub()
    explorador.robot_state = 'observar'
    explorador.portais.tags_atuais = lambda: {}
    explorador.giro = 1.5
    explorador.menor_distancia = 0.17
    explorador.get_logger = lambda: SimpleNamespace(info=lambda texto: None)
    explorador.observar()
    assert explorador.robot_state == 'escolher'
    assert explorador.twist == Twist()
    assert explorador.resultado is None
    explorador.ultimo_mapa = 10.0
    explorador.planejador = SimpleNamespace(
        escolher=lambda pose, ignorados, visitados, folga_atual=None: None, motivo_sem_alvo='Sem fronteira.',
    )
    explorador.escolher()
    assert explorador.robot_state == 'aguardar_fronteira'


def test_avanco_curto_escolhe_outro_destino_sem_girar_e_guarda_visitado():
    explorador = explorador_stub()
    explorador.robot_state = 'navegar'
    explorador.pose_inicio_destino = (2.0, 3.0)
    explorador.pose = (2.5, 3.0, 0.0)
    explorador.destino = (2.55, 3.0, 0.0)
    explorador.navegacao = SimpleNamespace(robot_state='done', sucesso=True)
    explorador.get_logger = lambda: SimpleNamespace(info=lambda texto: None)
    explorador.navegar()
    assert explorador.robot_state == 'escolher'
    assert explorador.visitados == [(2.55, 3.0)]
    assert explorador.ultima_observacao is None


def test_varredura_visual_apos_um_metro_nao_apos_cada_destino():
    explorador = explorador_stub()
    explorador.pose = (3.05, 3.0, 0.0)
    explorador.iniciar_observacao()
    assert explorador.robot_state == 'observar'
    explorador.portais.tags_atuais = lambda: {}
    explorador.giro = 2.0 * math.pi
    explorador.observar()
    explorador.pose = (3.55, 3.0, 0.0)
    explorador.iniciar_observacao()
    assert explorador.robot_state == 'escolher'
    assert explorador.ultima_observacao == (3.05, 3.0)


def test_nav2_sem_avanco_nao_marca_fronteira_como_explorada():
    explorador = explorador_stub()
    explorador.pose_inicio_destino = explorador.pose[:2]
    explorador.destino = (2.6, 3.0, 0.0)
    explorador.navegacao = SimpleNamespace(robot_state='done', sucesso=True)
    explorador.get_logger = lambda: SimpleNamespace(info=lambda texto: None)
    explorador.navegar()
    assert not explorador.visitados
    assert explorador.ignorados == [(2.6, 3.0, 70.0)]
    assert explorador.robot_state == 'escolher'


def test_interrupcao_do_sensor_retoma_mesmo_destino_sem_recomecar_varredura():
    explorador = explorador_stub()
    explorador.robot_state = 'navegar'
    explorador.destino = (3.0, 3.0, 0.0)
    explorador.pose_inicio_destino = explorador.pose[:2]
    explorador.inicio_destino = 5.0
    explorador.pendencias_dados = lambda: ['/scan']
    explorador.informar_status = lambda mensagem: None
    destinos = []
    explorador.navegacao = SimpleNamespace(
        robot_state='navegando', stop=lambda: None, reset=destinos.append,
        pendencias=lambda: [],
    )
    explorador.get_logger = lambda: SimpleNamespace(info=lambda texto: None)
    explorador.control()
    assert explorador.robot_state == 'cancelar'
    explorador.navegacao.robot_state = 'done'
    explorador.cancelar()
    assert explorador.robot_state == 'aguardar'
    explorador.aguardar()
    assert destinos == [(3.0, 3.0, 0.0)]
    assert explorador.robot_state == 'navegar'
    assert not explorador.retomar_destino
    assert explorador.inicio_destino == 5.0


def test_falha_mantem_o_orquestrador_e_a_camera_abertos():
    projeto = Projeto.__new__(Projeto)
    projeto.acao_iniciada = True
    projeto.portais = SimpleNamespace()
    projeto.explorador = SimpleNamespace(
        robot_state='done', sucesso=False, resultado='saida_bloqueada',
    )
    projeto.get_logger = lambda: SimpleNamespace(warning=lambda texto: None)
    projeto.missao_5()
    assert projeto.robot_state == 'falha'
    assert projeto.portais.estado == 'falha'
    assert 'saida_bloqueada' in projeto.portais.status


def test_mapeamento_completo_exige_tres_mapas_sem_fronteiras_antes_de_voltar():
    explorador = explorador_stub()
    explorador.mapear_tudo = True
    explorador.pose_observacao_saida = (0.5, 0.5, 1.0)
    explorador.ultima_tentativa_observacao = explorador.pose[:2]
    explorador.mapa_verificado = None
    explorador.planejador = SimpleNamespace(
        escolher=lambda *args, **kwargs: None, motivo_sem_alvo='Sem fronteira.', inicio_acessivel=True,
    )
    destinos = []
    explorador.navegacao = SimpleNamespace(reset=destinos.append)
    explorador.get_logger = lambda: SimpleNamespace(info=lambda texto: None)
    for instante in (10.0, 11.0):
        explorador.ultimo_mapa = instante
        explorador.escolher()
        assert not destinos
        assert not explorador.mapeamento_concluido
    explorador.ultimo_mapa = 12.0
    explorador.escolher()
    assert destinos == [(0.5, 0.5, 1.0)]
    assert explorador.mapeamento_concluido
    assert explorador.robot_state == 'voltar_saida'


def test_saida_ja_registrada_nao_prende_varredura_do_mapa_completo():
    explorador = explorador_stub()
    explorador.mapear_tudo = True
    explorador.pose_observacao_saida = (0.5, 0.5, 1.0)
    explorador.robot_state = 'observar'
    explorador.giro = 1.0
    explorador.portais.tags_atuais = lambda: {100: SimpleNamespace()}
    explorador.observar()
    assert explorador.twist.angular.z > 0.0


def test_inicio_invalido_nao_conta_como_mapa_totalmente_explorado():
    explorador = explorador_stub()
    explorador.mapear_tudo = True
    explorador.pose_observacao_saida = (0.5, 0.5, 1.0)
    explorador.ultima_tentativa_observacao = explorador.pose[:2]
    explorador.mapa_verificado = None
    explorador.planejador = SimpleNamespace(
        escolher=lambda *args, **kwargs: None, motivo_sem_alvo='Partida sem folga.', inicio_acessivel=False,
    )
    for instante in range(5):
        explorador.ultimo_mapa = instante
        explorador.escolher()
    assert not explorador.mapeamento_concluido
