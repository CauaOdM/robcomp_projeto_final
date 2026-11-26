"""SLAM + navegacao por fronteiras sem iniciar o AMCL do Nav2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    params = os.path.join(get_package_share_directory('projeto_final'),
                          'config', 'nav2_explora.yaml')
    cartographer = os.path.join(get_package_share_directory('turtlebot3_cartographer'),
                                'launch', 'cartographer.launch.py')
    navigation = os.path.join(get_package_share_directory('nav2_bringup'),
                              'launch', 'navigation_launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(cartographer),
                                 launch_arguments={'use_sim_time': use_sim_time,
                                                   'use_rviz': 'false'}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(navigation),
                                 launch_arguments={'use_sim_time': use_sim_time,
                                                   'params_file': params}.items()),
        Node(package='projeto_final', executable='amcl', name='map_pose_bridge',
             parameters=[{'use_sim_time': use_sim_time}]),
        Node(package='projeto_final', executable='explora', name='explora_labirinto_node',
             parameters=[{'use_sim_time': use_sim_time}]),
    ])
