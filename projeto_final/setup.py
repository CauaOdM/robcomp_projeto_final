from glob import glob
from setuptools import find_packages, setup

package_name = 'projeto_final'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='borg',
    maintainer_email='cauaomsf@al.insper.edu.br',
    description='Missões autônomas de navegação e resgate com ROS 2.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'projeto = projeto_final.projeto:main',
            'navigation = projeto_final.infraestrutura:main',
            'navigation_real = projeto_final.robo_real:navigation_main',
            'projeto_real = projeto_final.robo_real:projeto_main',
            'relogio_robo = projeto_final.relogio_robo:main',
            'amcl = projeto_final.amcl:main',
            'goto = projeto_final.goto:main',
            'segue_linha = projeto_final.seguidor_de_linha:main',
        ],
    },
)
