"""Infraestrutura ROS simulada para os testes de comportamento das missoes."""

from copy import deepcopy
from types import SimpleNamespace
from unittest.mock import Mock

from cv_bridge import CvBridge
import numpy as np
import pytest
from rclpy.node import Node


@pytest.fixture
def parametros_ros():
    """Permite testar parametros de partida sem iniciar um contexto ROS."""
    return {'mostrar_imagem': False}


@pytest.fixture
def relogio(monkeypatch, parametros_ros):
    """Substitui o transporte ROS; preserva os callbacks e mensagens reais."""
    tempo = SimpleNamespace(segundos=0.0)

    def iniciar(no, *args, **kwargs):
        no.parametros_teste = {}
        no.logger_teste = Mock()

    def declarar(no, nome, valor):
        no.parametros_teste[nome] = parametros_ros.get(nome, valor)

    def publisher(no, *args, **kwargs):
        mensagens = []
        return SimpleNamespace(
            mensagens=mensagens,
            publish=lambda msg: mensagens.append(deepcopy(msg)),
            topic_name=args[1],
            get_subscription_count=lambda: 1,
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
