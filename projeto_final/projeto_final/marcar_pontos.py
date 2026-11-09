import json
import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


class MarcarPontos(Node):
    def __init__(self):
        super().__init__('marcar_pontos')
        arquivo = self.declare_parameter('arquivo_pontos', '').value
        if not arquivo:
            raise ValueError('Informe -p arquivo_pontos:=/caminho/pontos_missao1.json')
        self.arquivo = Path(arquivo).expanduser()
        self.pontos = []
        # Nao sobrescreve silenciosamente uma rota ja preenchida.
        if self.arquivo.exists():
            dados = json.loads(self.arquivo.read_text(encoding='utf-8'))
            if dados != {'frame_id': 'map', 'pontos': []}:
                raise ValueError('Esse arquivo ja tem dados. Escolha outro nome para uma nova rota.')
        self.arquivo.parent.mkdir(parents=True, exist_ok=True)
        self.sub = self.create_subscription(PointStamped, 'clicked_point', self.callback, 10)
        self.get_logger().info(
            'RViz: Fixed Frame = map. Use Publish Point. '
            'Clique: ENTRADA, curvas/intermediarios, SAIDA. Ctrl+C para encerrar.')

    def callback(self, msg):
        if msg.header.frame_id != 'map':
            self.get_logger().error('Clique rejeitado: configure Fixed Frame = map no RViz.')
            return
        x, y = msg.point.x, msg.point.y
        if not (math.isfinite(x) and math.isfinite(y)):
            self.get_logger().error('Clique rejeitado: coordenadas invalidas.')
            return
        candidatos = self.pontos + [[round(x, 4), round(y, 4)]]
        dados = {'frame_id': 'map', 'pontos': candidatos}
        temporario = self.arquivo.with_suffix(self.arquivo.suffix + '.tmp')
        try:
            temporario.write_text(json.dumps(dados, indent=2) + '\n', encoding='utf-8')
            temporario.replace(self.arquivo)
        except OSError as erro:
            self.get_logger().error(f'Ponto nao foi salvo: {erro}')
            return
        self.pontos = candidatos
        self.get_logger().info(f'Ponto {len(self.pontos)-1} salvo: x={x:.3f}, y={y:.3f}')


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = MarcarPontos()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except (ValueError, OSError) as erro:
        print(f'Nao foi possivel marcar os pontos: {erro}')
    finally:
        if node is not None:
            print(f'{len(node.pontos)} pontos salvos em {node.arquivo}')
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()