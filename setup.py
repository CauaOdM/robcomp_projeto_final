from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'projeto_final'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['tests', 'test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.json')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='joaovcs1',
    maintainer_email='joaovcs1@al.insper.edu.br',
    description='Missões 1 a 9 do Projeto de Robótica Computacional (Insper).',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'executar_missao = projeto_final.ros.mission_node:main',
            'missao_1 = projeto_final.ros.mission_node:main_m1',
            'missao_2 = projeto_final.ros.mission_node:main_m2',
            'missao_3_ida = projeto_final.ros.mission_node:main_m3_ida',
            'missao_3_volta = projeto_final.ros.mission_node:main_m3_volta',
            'missao_4 = projeto_final.ros.mission_node:main_m4',
            'missao_5 = projeto_final.ros.mission_node:main_m5',
            'missao_6 = projeto_final.ros.mission_node:main_m6',
            'missao_7 = projeto_final.ros.mission_node:main_m7',
            'missao_8 = projeto_final.ros.mission_node:main_m8',
            'missao_9 = projeto_final.ros.mission_node:main_m9',
            'gravar_pontos = projeto_final.tools.record_waypoints:main',
            'calibrar_hsv = projeto_final.tools.calibrate_hsv:main',
            'relogio_robo = projeto_final.tools.robot_clock_bridge:main',
        ],
    },
)
