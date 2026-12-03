"""Dois terminais usando a mesma época dos sensores do TurtleBot real."""

from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory

from projeto_final.relogio_robo import TOPICO_RELOGIO_ROBO


def argumentos_robo_real(args=None):
    perfil = Path(get_package_share_directory('projeto_final')) / 'config' / 'robo_real.yaml'
    argumentos = list(sys.argv[1:] if args is None else args)
    return ['--ros-args', '--params-file', str(perfil),
            '-r', f'/clock:={TOPICO_RELOGIO_ROBO}', '--', *argumentos]


def navigation_main(args=None):
    from projeto_final.infraestrutura import main
    return main(args=argumentos_robo_real(args))


def projeto_main(args=None):
    from projeto_final.projeto import main
    return main(args=argumentos_robo_real(args))
