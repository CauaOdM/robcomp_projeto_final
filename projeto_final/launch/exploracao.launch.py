"""Compatibilidade: o programa também pode ser iniciado diretamente com ros2 run."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('exibir_camera', default_value='true'),
        Node(
            package='projeto_final', executable='projeto', output='screen',
            parameters=[{
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'exibir_camera': ParameterValue(LaunchConfiguration('exibir_camera'), value_type=bool),
            }],
        ),
    ])
