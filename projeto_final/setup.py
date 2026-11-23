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
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='borg',
    maintainer_email='cauaomsf@al.insper.edu.br',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'missao1 = projeto_final.missao_1:main',
            'missao2 = projeto_final.missao_2:main',
            'missao3 = projeto_final.missao_3:main',
            'missao4 = projeto_final.missao_4:main',
            'map_pose = projeto_final.map_pose:main',
            'acao_goto = projeto_final.acao_goto:main',
            'acao_segue_linha = projeto_final.acao_segue_linha:main',
            'acao_pega_creeper = projeto_final.acao_pega_creeper:main',
        ],
    },
)
