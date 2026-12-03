"""Controle seguro da garra compatível com robcomp_util.garra.Garra."""

from __future__ import annotations

import time
from typing import Callable, Iterable

from rclpy.node import Node
from std_msgs.msg import Float64

from projeto_final.core.config import GripperConfig, TopicsConfig


class SafeGripper:
    """Encapsula os tópicos de ombro e garra garantindo parada prévia do robô."""

    def __init__(
        self,
        node: Node,
        topics: TopicsConfig,
        cfg: GripperConfig,
        stop_robot_cb: Callable[[], None],
    ) -> None:
        self._node = node
        self._cfg = cfg
        self._stop_robot_cb = stop_robot_cb

        self.ombro_pub = node.create_publisher(Float64, topics.ombro_cmd, 10)
        self.garra_pub = node.create_publisher(Float64, topics.garra_cmd, 10)

    def execute_command(self, comando: str) -> None:
        """Executa um único comando da garra ('abrir', 'fechar', 'cima', 'baixo', 'frente')."""
        cmd_map = {
            'abrir': (self.garra_pub, self._cfg.garra_abrir),
            'fechar': (self.garra_pub, self._cfg.garra_fechar),
            'cima': (self.ombro_pub, self._cfg.ombro_cima),
            'baixo': (self.ombro_pub, self._cfg.ombro_baixo),
            'frente': (self.ombro_pub, self._cfg.ombro_frente),
        }
        if comando not in cmd_map:
            raise ValueError(f'Comando inválido para garra: "{comando}"')

        # Regra obrigatória do Cap. 7: sempre publicar Twist zerado antes de bloquear no sleep
        self._stop_robot_cb()

        pub, value = cmd_map[comando]
        msg = Float64()
        msg.data = float(value)
        pub.publish(msg)

        subs = pub.get_subscription_count()
        if subs == 0:
            self._node.get_logger().warning(
                f'[Garra] Comando "{comando}" ({value:.2f}) publicado sem subscriber ativo '
                '(comum em alguns mundos simulados sem controlador de garra).'
            )
        else:
            self._node.get_logger().info(f'[Garra] Executando "{comando}" ({value:.2f}).')

        time.sleep(self._cfg.delay_s)
        self._stop_robot_cb()

    def execute_sequence(self, comandos: Iterable[str]) -> None:
        for comando in comandos:
            self.execute_command(comando)
