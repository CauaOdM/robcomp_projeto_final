"""Inicialização direta dos serviços e encerramento dos processos criados."""

import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

from projeto_final import infraestrutura


def test_comandos_iniciam_slam_e_nav2_com_os_remapeamentos_necessarios(monkeypatch):
    monkeypatch.setattr(infraestrutura, 'get_package_prefix', lambda nome: '/opt/ros/humble')
    monkeypatch.setattr(infraestrutura, 'get_package_share_directory',
                        lambda nome: f'/opt/ros/humble/share/{nome}')
    comandos = dict(infraestrutura.Infraestrutura(use_sim_time=True).comandos())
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
