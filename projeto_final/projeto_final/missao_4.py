"""Expedicao conhecida: ida, resgate, volta e entrega sem intervencao."""

import math

from geometry_msgs.msg import Twist

if __package__:
    from .missao_3 import Missao3, executar
else:
    from missao_3 import Missao3, executar


class Missao4(Missao3):
    def __init__(self):
        super().__init__(
            nome_no='missao4_node', topico_destino='/missao4/goal_pose',
            modo_padrao='integrada', destinos_integrada=4,
        )
        if self.modo != 'integrada':
            raise ValueError('A missao 4 exige o modo integrada.')
        self.declare_parameter('tempo_recuo_s', 1.5)
        self.tempo_recuo = self.get_parameter('tempo_recuo_s').value
        if (
            not math.isfinite(self.tempo_recuo)
            or not 0.0 < self.tempo_recuo <= 5.0 * self.raio_parada
        ):
            raise ValueError('O recuo a 0,1 m/s deve caber em metade de raio_parada_m.')
        self.inicio_recuo = None

    def resultado_nav(self, sucesso, status):
        if sucesso and self.etapa_navegacao == 'saida':
            self.inicio_linha = self.agora()
            self.inicio_movimento_sem_pose = None
            self.seguidor.reset()
            self.estado = 'voltar_linha'
            self.get_logger().info('Saida alcancada. Seguindo a linha de volta.')
        else:
            super().resultado_nav(sucesso, status)

    def voltar_linha(self):
        # Reserva metade do raio para afastar a base do creeper solto.
        if self.seguir_ate(self.destinos[3], raio=self.raio_parada / 2.0):
            self.estado = 'entregar'
            self.get_logger().info('Regiao inicial alcancada. Iniciando a entrega.')

    def entregar(self):
        if self.pega_creeper.aguardar_garra():
            if self.pega_creeper.robot_state == 'erro':
                self.falhar_linha(self.pega_creeper.motivo_falha)
            return
        if self.inicio_recuo is None:
            self.pega_creeper.comandar_garra('baixo')
            self.pega_creeper.comandar_garra('abrir')
            self.inicio_recuo = self.agora()

        recuo = Twist()
        if self.agora() - self.inicio_recuo < self.tempo_recuo:
            recuo.linear.x = -0.1
            self.pega_creeper.cmd_vel_pub.publish(recuo)
            return

        self.pega_creeper.comandar_garra('fechar')
        self.estado = 'done'
        self.get_logger().info(
            'MISSAO 4 CONCLUIDA: creeper entregue; garra baixa e fechada.'
        )

    def control(self):
        if self.estado == 'voltar_linha':
            self.voltar_linha()
        elif self.estado == 'entregar':
            self.entregar()
        else:
            super().control()


def main(args=None):
    executar(Missao4, args=args)


if __name__ == '__main__':
    main()
