"""Inicia e encerra os executáveis do Cartographer e do Nav2, sem launch."""

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import yaml

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from projeto_final.relogio_robo import TOPICO_RELOGIO_ROBO


SERVIDORES_NAV2 = (
    ('nav2_controller', 'controller_server'),
    ('nav2_smoother', 'smoother_server'),
    ('nav2_planner', 'planner_server'),
    ('nav2_behaviors', 'behavior_server'),
    ('nav2_bt_navigator', 'bt_navigator'),
    ('nav2_waypoint_follower', 'waypoint_follower'),
    ('nav2_velocity_smoother', 'velocity_smoother'),
)


class Infraestrutura:
    def __init__(self, use_sim_time=False, exibir_mapa=False, raio_robo=None, relogio_robo=False):
        self.use_sim_time = str(use_sim_time).lower()
        self.relogio_robo = relogio_robo
        if relogio_robo and self.use_sim_time != 'true':
            raise ValueError('O relógio do robô exige use_sim_time=true nos nós de navegação.')
        self.exibir_mapa = exibir_mapa
        self.processos = []
        self.raio_robo = raio_robo
        self.config_nav2 = None

    def parametros_nav2(self):
        origem = Path(get_package_share_directory('projeto_final')) / 'config' / 'nav2_explora.yaml'
        if self.raio_robo is None and self.use_sim_time == 'false':
            return origem
        if self.config_nav2 is None:
            parametros = yaml.safe_load(origem.read_text())

            def ajustar(campos):
                for nome, valor in campos.items():
                    if isinstance(valor, dict):
                        ajustar(valor)
                    elif nome == 'use_sim_time':
                        campos[nome] = self.use_sim_time == 'true'
                    elif nome == 'robot_radius' and self.raio_robo is not None:
                        campos[nome] = self.raio_robo

            ajustar(parametros)
            with tempfile.NamedTemporaryFile(mode='w', prefix='projeto_nav2_', suffix='.yaml', delete=False) as arquivo:
                yaml.safe_dump(parametros, arquivo)
                self.config_nav2 = Path(arquivo.name)
        return self.config_nav2

    def comando(self, pacote, executavel, argumentos=(), remapeamentos=(), parametros=(), nome=None,
                use_sim_time=None):
        caminho = Path(get_package_prefix(pacote)) / 'lib' / pacote / executavel
        relogio = self.use_sim_time if use_sim_time is None else str(use_sim_time).lower()
        comando = [str(caminho), *argumentos, '--ros-args',
                   '-r', f'__node:={nome or executavel}', '-p', f'use_sim_time:={relogio}']
        comando.extend(parametros)
        if self.relogio_robo:
            comando.extend(['-r', f'/clock:={TOPICO_RELOGIO_ROBO}'])
        for remapeamento in remapeamentos:
            comando.extend(['-r', remapeamento])
        return comando

    def comandos(self):
        cartographer = Path(get_package_share_directory('turtlebot3_cartographer')) / 'config'
        nav2 = self.parametros_nav2()
        comandos = [
            ('cartographer_node', self.comando('cartographer_ros', 'cartographer_node', (
                '-configuration_directory', str(cartographer),
                '-configuration_basename', 'turtlebot3_lds_2d.lua',
            ))),
            ('cartographer_occupancy_grid_node', self.comando(
                'cartographer_ros', 'cartographer_occupancy_grid_node',
                ('-resolution', '0.05', '-publish_period_sec', '1.0'),
            )),
        ]
        if self.relogio_robo:
            # Esta fonte usa um timer monotônico, independente do relógio que produz.
            comandos.insert(0, ('relogio_robo', self.comando(
                'projeto_final', 'relogio_robo', use_sim_time=False,
            )))
        for pacote, executavel in SERVIDORES_NAV2:
            remapeamentos = []
            if executavel in ('controller_server', 'velocity_smoother'):
                remapeamentos.append('cmd_vel:=cmd_vel_nav')
            if executavel == 'velocity_smoother':
                remapeamentos.append('cmd_vel_smoothed:=cmd_vel')
            comandos.append((executavel, self.comando(
                pacote, executavel, remapeamentos=remapeamentos,
                parametros=('--params-file', str(nav2)),
            )))
        nomes = json.dumps([nome for _, nome in SERVIDORES_NAV2])
        comandos.append(('lifecycle_manager', self.comando(
            'nav2_lifecycle_manager', 'lifecycle_manager', parametros=(
                '-p', 'autostart:=true', '-p', f'node_names:={nomes}',
            ), nome='lifecycle_manager_navigation',
        )))
        if self.exibir_mapa:
            # A mesma configuração visual usada pelo comando Cartographer do curso.
            rviz = cartographer.parent / 'rviz' / 'tb3_cartographer.rviz'
            comandos.append(('rviz2', self.comando('rviz2', 'rviz2', ('-d', str(rviz)))))
        return comandos

    def iniciar(self):
        comandos = self.comandos()
        for nome, comando in comandos:
            if not Path(comando[0]).is_file():
                raise FileNotFoundError(f'Executável ROS ausente: {nome}: {comando[0]}')
        for nome, comando in comandos:
            processo = subprocess.Popen(comando, start_new_session=True)
            self.processos.append((nome, processo))

    def falhas(self):
        return [(nome, processo.returncode) for nome, processo in self.processos
                if processo.poll() is not None
                and not (nome == 'rviz2' and processo.returncode == 0)]

    def encerrar(self):
        # Cada grupo pertence a este processo; Ctrl+C também encerra a infraestrutura.
        for sinal, espera in ((signal.SIGINT, 3.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
            vivos = [p for _, p in reversed(self.processos) if p.poll() is None]
            if not vivos:
                break
            for processo in vivos:
                try:
                    os.killpg(processo.pid, sinal)
                except ProcessLookupError:
                    pass
            limite = time.monotonic() + espera
            for processo in vivos:
                try:
                    processo.wait(timeout=max(0.0, limite - time.monotonic()))
                except subprocess.TimeoutExpired:
                    pass
        self.processos.clear()
        if self.config_nav2 is not None:
            self.config_nav2.unlink(missing_ok=True)
            self.config_nav2 = None


def argumentos_config(args=None):
    config = Path(get_package_share_directory('projeto_final')) / 'config' / 'missao5.yaml'
    argumentos = list(sys.argv[1:] if args is None else args)
    arquivos = [config]
    for indice, argumento in enumerate(argumentos[:-1]):
        if argumento == '--params-file':
            arquivos.append(Path(argumentos[indice + 1]))
    parametros_nos = {}
    for arquivo in arquivos:
        for nome, conteudo in yaml.safe_load(arquivo.read_text()).items():
            if '*' not in nome:
                parametros_nos.setdefault(nome, {}).update(conteudo.get('ros__parameters', {}))
    sobrescritas = []
    for indice, argumento in enumerate(argumentos[:-1]):
        if argumento not in ('-p', '--param'):
            continue
        atribuicao = argumentos[indice + 1]
        nome_parametro = atribuicao.split(':=', 1)[0]
        # No Humble, um parâmetro do YAML específico do nó prevalece sobre um
        # -p global. Repete a escolha explícita do usuário no mesmo escopo.
        for nome_no, parametros in parametros_nos.items():
            if nome_parametro in parametros:
                sobrescritas.extend(['-p', f'{nome_no}:{atribuicao}'])
    extras = ['--ros-args', *sobrescritas] if sobrescritas else []
    return ['projeto_final', '--ros-args', '--params-file', str(config), '--', *argumentos, *extras]


def main(args=None):
    rclpy.init(args=argumentos_config(args), signal_handler_options=SignalHandlerOptions.NO)
    node = Node('navigation_node')
    node.declare_parameter('exibir_mapa', True)
    node.declare_parameter('raio_robo', 0.18)
    node.declare_parameter('relogio_robo', False)
    infraestrutura = Infraestrutura(
        use_sim_time=node.get_parameter('use_sim_time').value,
        exibir_mapa=node.get_parameter('exibir_mapa').value,
        raio_robo=node.get_parameter('raio_robo').value,
        relogio_robo=node.get_parameter('relogio_robo').value,
    )
    parada_pub = node.create_publisher(Twist, '/cmd_vel', 10) if infraestrutura.relogio_robo else None
    codigo_saida = 0
    try:
        node.get_logger().info('Iniciando Cartographer, Nav2 e visualizacao do mapa.')
        infraestrutura.iniciar()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            falhas = infraestrutura.falhas()
            if falhas:
                node.get_logger().error(f'Infraestrutura encerrada: {falhas}')
                codigo_saida = 1
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        handler_sigint = signal.signal(signal.SIGINT, signal.SIG_IGN)
        if parada_pub is not None and rclpy.ok():
            parada_pub.publish(Twist())
        infraestrutura.encerrar()
        if parada_pub is not None and rclpy.ok():
            parada_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        signal.signal(signal.SIGINT, handler_sigint)
    return codigo_saida
