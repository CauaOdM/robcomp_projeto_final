"""Inicialização direta dos serviços e encerramento dos processos criados."""

import json
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import pytest
import yaml

from projeto_final import infraestrutura


def test_comandos_iniciam_slam_e_nav2_com_os_remapeamentos_necessarios(monkeypatch):
    monkeypatch.setattr(infraestrutura, 'get_package_prefix', lambda nome: '/opt/ros/humble')
    monkeypatch.setattr(infraestrutura, 'get_package_share_directory',
                        lambda nome: str(Path(__file__).resolve().parents[1]) if nome == 'projeto_final'
                        else f'/opt/ros/humble/share/{nome}')
    infra = infraestrutura.Infraestrutura(use_sim_time=True)
    comandos = dict(infra.comandos())
    infra.encerrar()
    assert len(comandos) == 10
    assert all('use_sim_time:=true' in comando for comando in comandos.values())
    assert all(Path(comando[0]).name == nome for nome, comando in comandos.items())
    assert all('ros2' not in comando and 'launch' not in comando for comando in comandos.values())
    assert '-configuration_basename' in comandos['cartographer_node']
    assert '-load_state_filename' not in comandos['cartographer_node']
    assert 'cmd_vel:=cmd_vel_nav' in comandos['controller_server']
    assert 'cmd_vel:=cmd_vel_nav' in comandos['velocity_smoother']
    assert 'cmd_vel_smoothed:=cmd_vel' in comandos['velocity_smoother']
    manager = comandos['lifecycle_manager']
    assert '__node:=lifecycle_manager_navigation' in manager
    lista = next(arg for arg in manager if arg.startswith('node_names:='))
    assert json.loads(lista.split(':=', 1)[1]) == [
        nome for _, nome in infraestrutura.SERVIDORES_NAV2
    ]
    assert 'map_server' not in comandos and 'amcl' not in comandos


def test_processo_encerrado_e_reportado_para_o_orquestrador():
    infra = infraestrutura.Infraestrutura()
    infra.processos = [
        ('cartographer_node', SimpleNamespace(poll=lambda: 2, returncode=2)),
        ('controller_server', SimpleNamespace(poll=lambda: None, returncode=None)),
    ]
    assert infra.falhas() == [('cartographer_node', 2)]


def test_navigation_inclui_rviz_com_a_configuracao_do_curso(monkeypatch):
    monkeypatch.setattr(infraestrutura, 'get_package_prefix', lambda nome: '/opt/ros/humble')
    monkeypatch.setattr(infraestrutura, 'get_package_share_directory',
                        lambda nome: f'/opt/ros/humble/share/{nome}')
    comandos = dict(infraestrutura.Infraestrutura(exibir_mapa=True).comandos())
    assert len(comandos) == 11
    assert comandos['rviz2'][1:3] == [
        '-d', '/opt/ros/humble/share/turtlebot3_cartographer/rviz/tb3_cartographer.rviz',
    ]


def test_fechar_rviz_nao_encerra_a_navegacao():
    infra = infraestrutura.Infraestrutura()
    infra.processos = [('rviz2', SimpleNamespace(poll=lambda: 0, returncode=0))]
    assert infra.falhas() == []


def test_nav2_usa_o_mesmo_raio_do_explorador_sem_alterar_perfil_fisico(monkeypatch):
    raiz = Path(__file__).resolve().parents[1]
    monkeypatch.setattr(infraestrutura, 'get_package_share_directory', lambda nome: str(raiz))
    infra = infraestrutura.Infraestrutura(use_sim_time=True, raio_robo=0.14)
    arquivo = infra.parametros_nav2()
    try:
        gerados = yaml.safe_load(arquivo.read_text())
        originais = yaml.safe_load((raiz / 'config/nav2_explora.yaml').read_text())
        for nome in ('local_costmap', 'global_costmap'):
            assert gerados[nome][nome]['ros__parameters']['robot_radius'] == 0.14
            assert gerados[nome][nome]['ros__parameters']['use_sim_time'] is True
            assert originais[nome][nome]['ros__parameters']['robot_radius'] == 0.18
        for nome in ('controller_server', 'planner_server', 'behavior_server', 'velocity_smoother'):
            assert gerados[nome]['ros__parameters']['use_sim_time'] is True
    finally:
        infra.encerrar()
    assert not arquivo.exists()


def test_argumentos_do_usuario_prevalecem_sobre_yaml_especifico_do_no():
    codigo = '''
import rclpy
from rclpy.node import Node
from projeto_final.infraestrutura import argumentos_config
rclpy.init(args=argumentos_config(['--ros-args', '-p', 'raio_robo:=0.13', '-p', 'bloquear_entrada:=false']))
node = Node('explorador_node')
node.declare_parameter('raio_robo', 0.18)
node.declare_parameter('bloquear_entrada', True)
assert node.get_parameter('raio_robo').value == 0.13
assert node.get_parameter('bloquear_entrada').value is False
node.destroy_node()
rclpy.shutdown()
'''
    ambiente = dict(os.environ, ROS_DOMAIN_ID='219', ROS_LOCALHOST_ONLY='1', ROS_LOG_DIR='/tmp/projeto_teste_argumentos')
    subprocess.run([sys.executable, '-c', codigo], env=ambiente, check=True, timeout=12)


def test_encerramento_finaliza_os_processos_criados_sem_deixar_filhos():
    infra = infraestrutura.Infraestrutura()
    try:
        for indice in range(2):
            processo = subprocess.Popen(
                [sys.executable, '-c', 'import time; time.sleep(60)'],
                start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            )
            infra.processos.append((str(indice), processo))
        processos = [p for _, p in infra.processos]
    finally:
        infra.encerrar()
    assert all(p.poll() is not None for p in processos)
    assert not infra.processos


def test_modo_real_isola_clock_e_so_a_fonte_usa_relogio_de_parede(monkeypatch):
    raiz = Path(__file__).resolve().parents[1]
    monkeypatch.setattr(infraestrutura, 'get_package_prefix', lambda nome: '/opt/ros/humble')
    monkeypatch.setattr(infraestrutura, 'get_package_share_directory',
                        lambda nome: str(raiz) if nome == 'projeto_final'
                        else f'/opt/ros/humble/share/{nome}')
    infra = infraestrutura.Infraestrutura(use_sim_time=True, relogio_robo=True, exibir_mapa=True)
    try:
        comandos = dict(infra.comandos())
        assert len(comandos) == 12
        assert next(iter(comandos)) == 'relogio_robo'
        for nome, comando in comandos.items():
            assert '/clock:=/projeto/clock' in comando
            esperado = 'false' if nome == 'relogio_robo' else 'true'
            assert f'use_sim_time:={esperado}' in comando
        parametros = yaml.safe_load(infra.parametros_nav2().read_text())
        for nome in ('local_costmap', 'global_costmap'):
            assert parametros[nome][nome]['ros__parameters']['use_sim_time'] is True
    finally:
        infra.encerrar()


def test_relogio_privado_rejeita_navegacao_em_outra_epoca():
    with pytest.raises(ValueError, match='use_sim_time=true'):
        infraestrutura.Infraestrutura(use_sim_time=False, relogio_robo=True)


@pytest.mark.parametrize('nome_wrapper,nome_modulo', [
    ('navigation_main', 'projeto_final.infraestrutura'),
    ('projeto_main', 'projeto_final.projeto'),
])
def test_atalhos_reais_carregam_perfil_e_preservam_argumentos(monkeypatch, nome_wrapper, nome_modulo):
    import importlib
    from projeto_final import robo_real

    raiz = Path(__file__).resolve().parents[1]
    monkeypatch.setattr(robo_real, 'get_package_share_directory', lambda nome: str(raiz))
    chamadas = []
    monkeypatch.setattr(importlib.import_module(nome_modulo), 'main',
                        lambda args: chamadas.append(args) or 7)
    argumentos = ['--ros-args', '-p', 'exibir_mapa:=false']
    assert getattr(robo_real, nome_wrapper)(args=argumentos) == 7
    assert chamadas == [[
        '--ros-args', '--params-file', str(raiz / 'config' / 'robo_real.yaml'),
        '-r', '/clock:=/projeto/clock', '--', *argumentos,
    ]]


def test_perfil_real_aplica_relogio_privado_a_todos_os_nos_em_ros_isolado():
    codigo = '''
from pathlib import Path
import time
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from projeto_final import infraestrutura, robo_real

raiz = Path(infraestrutura.__file__).resolve().parents[1]
infraestrutura.get_package_share_directory = lambda nome: str(raiz)
robo_real.get_package_share_directory = lambda nome: str(raiz)
rclpy.init(args=infraestrutura.argumentos_config(robo_real.argumentos_robo_real([])))
nomes = ('navigation_node', 'projeto_node', 'navegacao_node',
         'detecta_portais_node', 'amcl_manual_pose_reader', 'explorador_node')
nos = [Node(nome) for nome in nomes]
fonte = Node('fonte_teste', use_global_arguments=False)
executor = SingleThreadedExecutor()
for node in nos:
    assert node.get_parameter('use_sim_time').value is True
    topicos = [sub.topic_name for sub in node.subscriptions]
    assert '/projeto/clock' in topicos
    assert '/clock' not in topicos
    executor.add_node(node)
nav, projeto, _, detector, _, explorador = nos
assert nav.declare_parameter('relogio_robo', False).value is True
assert projeto.declare_parameter('iniciar_infraestrutura', True).value is False
assert explorador.declare_parameter('mapear_tudo', True).value is False
assert detector.declare_parameter('id_entrada', 0).value == 200
assert detector.declare_parameter('id_saida', 0).value == 100
privado = fonte.create_publisher(Clock, '/projeto/clock', 10)
externo = fonte.create_publisher(Clock, '/clock', 10)
correto, ruido = Clock(), Clock()
correto.clock.sec, ruido.clock.sec = 1752257951, 1796322974
limite = time.monotonic() + 4.0
while time.monotonic() < limite:
    privado.publish(correto)
    externo.publish(ruido)
    for _ in range(len(nos)):
        executor.spin_once(timeout_sec=0.02)
    if all(node.get_clock().now().nanoseconds == 1752257951000000000 for node in nos):
        break
assert all(node.get_clock().now().nanoseconds == 1752257951000000000 for node in nos)
executor.shutdown()
fonte.destroy_node()
for node in nos:
    node.destroy_node()
rclpy.shutdown()
'''
    ambiente = dict(os.environ, ROS_DOMAIN_ID='219', ROS_LOCALHOST_ONLY='1',
                    ROS_LOG_DIR='/tmp/projeto_teste_relogio_privado')
    subprocess.run([sys.executable, '-c', codigo], env=ambiente, check=True, timeout=12)


def test_falha_da_fonte_real_publica_parada_antes_e_depois_de_encerrar(monkeypatch):
    from geometry_msgs.msg import Twist

    eventos = []
    parametros = {'use_sim_time': True, 'exibir_mapa': False, 'raio_robo': 0.18, 'relogio_robo': True}

    def criar_publicador(tipo, topico, fila):
        assert tipo is Twist
        assert topico == '/cmd_vel'
        return SimpleNamespace(publish=lambda mensagem: eventos.append(('parar', mensagem)))

    node = SimpleNamespace(
        declare_parameter=lambda nome, valor: None,
        get_parameter=lambda nome: SimpleNamespace(value=parametros[nome]),
        create_publisher=criar_publicador,
        get_logger=lambda: SimpleNamespace(info=lambda texto: None, error=lambda texto: None),
        destroy_node=lambda: eventos.append(('destroy', None)),
    )
    infra = SimpleNamespace(
        relogio_robo=True,
        iniciar=lambda: None,
        falhas=lambda: [('relogio_robo', 1)],
        encerrar=lambda: eventos.append(('encerrar', None)),
    )
    monkeypatch.setattr(infraestrutura, 'argumentos_config', lambda args: [])
    monkeypatch.setattr(infraestrutura, 'Node', lambda nome: node)
    monkeypatch.setattr(infraestrutura, 'Infraestrutura', lambda **kwargs: infra)
    monkeypatch.setattr(infraestrutura.rclpy, 'init', lambda **kwargs: None)
    monkeypatch.setattr(infraestrutura.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(infraestrutura.rclpy, 'spin_once', lambda *args, **kwargs: None)
    monkeypatch.setattr(infraestrutura.rclpy, 'shutdown', lambda: None)
    assert infraestrutura.main(args=[]) == 1
    assert eventos == [('parar', Twist()), ('encerrar', None), ('parar', Twist()), ('destroy', None)]
