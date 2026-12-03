"""Launch do simulador Gazebo com o mundo espelho do projeto (Tag 200 entrada, 100 saída, 150 escondida)."""

import os
import socket
import subprocess
import time
from urllib.parse import urlparse

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _gazebo_port() -> int:
    uri = os.environ.get('GAZEBO_MASTER_URI', 'http://localhost:11345')
    return urlparse(uri).port or 11345


def _port_busy(port: int) -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.settimeout(0.3)
        return s.connect_ex(('127.0.0.1', port)) == 0


def _cleanup_old_gazebo(_context):
    running = subprocess.run(
        ['pgrep', '-x', 'gzserver|gzclient'],
        capture_output=True,
    ).returncode == 0
    if not running:
        return [LogInfo(msg='[sim_world] Nenhum Gazebo antigo em execução.')]

    subprocess.run(['pkill', '-9', '-x', 'gzserver|gzclient'])
    port = _gazebo_port()
    for _ in range(50):
        if not _port_busy(port):
            break
        time.sleep(0.1)
    return [LogInfo(msg='[sim_world] Gazebo antigo encerrado com segurança.')]


def generate_launch_description() -> LaunchDescription:
    pkg_projeto = get_package_share_directory('projeto_final')
    pkg_my_gazebo = get_package_share_directory('my_gazebo')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    pkg_gazebo_aux = get_package_share_directory('gazebo_aux')

    # Garante que os modelos de my_gazebo (Pista24B, casa26B, Creepers/toten_*) sejam encontrados
    my_models = os.path.join(pkg_my_gazebo, 'models')
    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    combined_model_path = (
        f'{my_models}:{existing_model_path}' if existing_model_path else my_models
    )

    # Garante modelo com câmera (waffle_pi) caso TURTLEBOT3_MODEL não esteja definido ou seja burger
    tb3_model = os.environ.get('TURTLEBOT3_MODEL', 'waffle_pi')
    if tb3_model == 'burger':
        tb3_model = 'waffle_pi'
    os.environ['TURTLEBOT3_MODEL'] = tb3_model

    use_sim_time = LaunchConfiguration('use_sim_time')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    yaw_pose = LaunchConfiguration('yaw_pose')

    world = os.path.join(pkg_projeto, 'worlds', 'pista26B_projeto.world')
    my_gazebo_launch = os.path.join(pkg_my_gazebo, 'launch')

    args = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('x_pose', default_value='2.9'),
        DeclareLaunchArgument('y_pose', default_value='2.75'),
        DeclareLaunchArgument('yaw_pose', default_value='1.5697835'),
    ]

    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world}.items(),
    )

    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')
        )
    )

    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(my_gazebo_launch, 'robot_state_publisher.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    spawn_turtlebot_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(my_gazebo_launch, 'spawn_turtlebot3.launch.py')
        ),
        launch_arguments={
            'x_pose': x_pose,
            'y_pose': y_pose,
            'yaw_pose': yaw_pose,
        }.items(),
    )

    deteccoes_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_aux, 'launch', 'deteccoes.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    return LaunchDescription([
        *args,
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', combined_model_path),
        SetEnvironmentVariable('TURTLEBOT3_MODEL', tb3_model),
        OpaqueFunction(function=_cleanup_old_gazebo),
        gzserver_cmd,
        gzclient_cmd,
        robot_state_publisher_cmd,
        spawn_turtlebot_cmd,
        deteccoes_cmd,
    ])
