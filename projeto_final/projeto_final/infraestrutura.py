"""Inicia e encerra os executáveis do Cartographer e do Nav2, sem launch."""

import json
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory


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
    def __init__(self, use_sim_time=False):
        self.use_sim_time = str(use_sim_time).lower()
        self.processos = []

    def comando(self, pacote, executavel, argumentos=(), remapeamentos=(), parametros=(), nome=None):
        caminho = Path(get_package_prefix(pacote)) / 'lib' / pacote / executavel
        comando = [str(caminho), *argumentos, '--ros-args',
                   '-r', f'__node:={nome or executavel}', '-p', f'use_sim_time:={self.use_sim_time}']
        comando.extend(parametros)
        for remapeamento in remapeamentos:
            comando.extend(['-r', remapeamento])
        return comando

    def comandos(self):
        cartographer = Path(get_package_share_directory('turtlebot3_cartographer')) / 'config'
        nav2 = Path(get_package_share_directory('projeto_final')) / 'config' / 'nav2_explora.yaml'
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
                if processo.poll() is not None]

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
