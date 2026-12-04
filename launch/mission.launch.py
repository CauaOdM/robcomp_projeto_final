"""Launch parametrizado para executar qualquer uma das Missões 1 a 9 (sim ou real)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    args = [
        DeclareLaunchArgument(
            'mission',
            default_value='m1',
            description='Missão a executar: m1, m2, m3_ida, m3_volta, m4, m5, m6, m7, m8 ou m9.',
        ),
        DeclareLaunchArgument(
            'robot_mode',
            default_value='real',
            description='Perfil de configuração: "sim" (Gazebo) ou "real" (TurtleBot3).',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Usar relógio simulado (/clock). Use true no Gazebo e false no robô real.',
        ),
        DeclareLaunchArgument(
            'config_dir',
            default_value='',
            description='Diretório opcional contendo sim.json, real.json e known_maze.json.',
        ),
        DeclareLaunchArgument(
            'known_maze_path',
            default_value='',
            description='Caminho opcional para um known_maze.json específico.',
        ),
        DeclareLaunchArgument(
            'camera_topic',
            default_value='',
            description='Override opcional do tópico de imagem comprimida.',
        ),
        DeclareLaunchArgument(
            'entry_tag_id',
            default_value='-1',
            description='Override opcional do ID da AprilTag de entrada (-1 mantém o do JSON).',
        ),
        DeclareLaunchArgument(
            'exit_tag_id',
            default_value='-1',
            description='Override opcional do ID da AprilTag de saída (-1 mantém o do JSON).',
        ),
        DeclareLaunchArgument(
            'home_tag_id',
            default_value='-1',
            description='Override opcional do ID da AprilTag de entrega/início (-1 mantém o do JSON, padrão 250).',
        ),
        DeclareLaunchArgument(
            'entry_trigger_dist_m',
            default_value='-1.0',
            description='Override opcional da distância de disparo da Tag de entrada (-1.0 mantém o do JSON).',
        ),
        DeclareLaunchArgument(
            'target_tag_id',
            default_value='-1',
            description='Override opcional do ID da AprilTag escondida alvo (-1 aceita qualquer uma).',
        ),
        DeclareLaunchArgument(
            'target_creeper_id',
            default_value='-1',
            description='Override opcional do ID da tag do creeper alvo (-1 aceita qualquer um).',
        ),
        DeclareLaunchArgument(
            'target_creeper_color',
            default_value='',
            description='Override opcional da cor do creeper alvo (red, green, blue ou vazio).',
        ),
        DeclareLaunchArgument(
            'debug_view',
            default_value='true',
            description='Exibe janela OpenCV de depuração (use false via SSH sem X11).',
        ),
        DeclareLaunchArgument(
            'report_path',
            default_value='',
            description='Caminho opcional de saída para o relatório apriltag_report.json.',
        ),
    ]

    mission_node = Node(
        package='projeto_final',
        executable='executar_missao',
        name='projeto_final_mission_node',
        output='screen',
        emulate_tty=True,
        parameters=[
            {
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'mission': ParameterValue(LaunchConfiguration('mission'), value_type=str),
                'robot_mode': ParameterValue(LaunchConfiguration('robot_mode'), value_type=str),
                'config_dir': ParameterValue(LaunchConfiguration('config_dir'), value_type=str),
                'known_maze_path': ParameterValue(LaunchConfiguration('known_maze_path'), value_type=str),
                'camera_topic': ParameterValue(LaunchConfiguration('camera_topic'), value_type=str),
                'entry_tag_id': ParameterValue(LaunchConfiguration('entry_tag_id'), value_type=int),
                'exit_tag_id': ParameterValue(LaunchConfiguration('exit_tag_id'), value_type=int),
                'home_tag_id': ParameterValue(LaunchConfiguration('home_tag_id'), value_type=int),
                'entry_trigger_dist_m': ParameterValue(LaunchConfiguration('entry_trigger_dist_m'), value_type=float),
                'target_tag_id': ParameterValue(LaunchConfiguration('target_tag_id'), value_type=int),
                'target_creeper_id': ParameterValue(LaunchConfiguration('target_creeper_id'), value_type=int),
                'target_creeper_color': ParameterValue(LaunchConfiguration('target_creeper_color'), value_type=str),
                'debug_view': ParameterValue(LaunchConfiguration('debug_view'), value_type=bool),
                'report_path': ParameterValue(LaunchConfiguration('report_path'), value_type=str),
            }
        ],
    )

    return LaunchDescription(args + [mission_node])
