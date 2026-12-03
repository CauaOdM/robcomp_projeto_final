"""Atalho opcional para os dois comandos ros2 run: navigation e projeto."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('exibir_camera', default_value='true'),
        DeclareLaunchArgument('exibir_mapa', default_value='true'),
        Node(
            package='projeto_final', executable='navigation', output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'exibir_mapa': ParameterValue(LaunchConfiguration('exibir_mapa'), value_type=bool),
            }],
        ),
        Node(
            package='projeto_final', executable='projeto', output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'iniciar_infraestrutura': False,
                'exibir_camera': ParameterValue(LaunchConfiguration('exibir_camera'), value_type=bool),
            }],
        ),
    ])
