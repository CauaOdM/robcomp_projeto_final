"""Entrada compativel da missao de linha."""

import rclpy
from rclpy.executors import SingleThreadedExecutor

from projeto_final.missao_conhecida import MissaoConhecida


class Missao3(MissaoConhecida):
    def __init__(self):
        super().__init__(modo='linha')
        self.declare_parameter('modo', 'ida')
        self.sentido_linha = self.get_parameter('modo').value
        if self.sentido_linha not in ('ida', 'volta'):
            raise ValueError('Use modo:=ida ou modo:=volta')
        self.seguelinha_node.girar_sem_linha = self.sentido_linha == 'volta'


def main(args=None):
    rclpy.init(args=args)
    node = Missao3()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(node.seguelinha_node)
    try:
        while rclpy.ok() and node.robot_state not in ('done', 'erro'):
            executor.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        node.parar()
    finally:
        node.parar()
        executor.remove_node(node.seguelinha_node)
        executor.remove_node(node)
        node.seguelinha_node.destroy_node()
        node.destroy_node()
        executor.shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
