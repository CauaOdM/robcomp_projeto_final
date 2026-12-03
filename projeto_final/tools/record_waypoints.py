"""Ferramenta interativa para gravar waypoints no frame 'map' em config/known_maze.json."""

from __future__ import annotations

import json
import math
from pathlib import Path
import threading

import rclpy
from rclpy.node import Node

from projeto_final.core.config import default_config_dir, load_project_config
from projeto_final.ros.pose_provider import PoseProvider


class WaypointRecorderNode(Node):
    def __init__(self) -> None:
        super().__init__('gravar_pontos_node')
        self.declare_parameter('robot_mode', 'sim')
        self.declare_parameter('output_path', str(default_config_dir() / 'known_maze.json'))
        robot_mode = str(self.get_parameter('robot_mode').value)
        self.output_path = Path(str(self.get_parameter('output_path').value))
        self.cfg = load_project_config(robot_mode=robot_mode)
        self.pose_provider = PoseProvider(self, self.cfg)

    def current_xy_yaw(self):
        pose = self.pose_provider.get_map_pose()
        source = 'map'
        if pose is None:
            pose = self.pose_provider.get_odom_pose()
            source = 'odom (fallback - verifique TF/AMCL!)'
        return pose, source


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WaypointRecorderNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    data = {
        'description': 'Gerado por ros2 run projeto_final gravar_pontos',
        'initial_region_center': [0.0, 0.0],
        'initial_region_radius_m': 0.35,
        'maze_entry_pose': [0.0, 0.0],
        'maze_exit_pose': [0.0, 0.0],
        'waypoints_entry_to_exit': [],
        'waypoints_entry_to_creeper': [],
        'creeper_approach_pose': [0.0, 0.0],
        'waypoints_creeper_to_exit': [],
        'exit_heading_deg': 0.0,
    }
    if node.output_path.exists():
        try:
            data.update(json.loads(node.output_path.read_text(encoding='utf-8')))
        except Exception:
            pass

    menu = (
        '\n=== GRAVADOR DE WAYPOINTS (known_maze.json) ===\n'
        'Teleopere o robô até o ponto desejado e escolha a opção:\n'
        '  [1] Gravar initial_region_center\n'
        '  [2] Gravar maze_entry_pose\n'
        '  [3] Adicionar ponto em waypoints_entry_to_exit\n'
        '  [4] Adicionar ponto em waypoints_entry_to_creeper\n'
        '  [5] Gravar creeper_approach_pose\n'
        '  [6] Adicionar ponto em waypoints_creeper_to_exit\n'
        '  [7] Gravar maze_exit_pose + exit_heading_deg\n'
        '  [c] Limpar listas de waypoints\n'
        '  [p] Mostrar pose atual\n'
        '  [s] Salvar arquivo JSON e sair\n'
        '  [q] Sair sem salvar\n'
    )

    try:
        while rclpy.ok():
            print(menu)
            choice = input('Opção: ').strip().lower()
            pose, src = node.current_xy_yaw()

            if choice == 'q':
                break
            if choice == 's':
                node.output_path.parent.mkdir(parents=True, exist_ok=True)
                node.output_path.write_text(
                    json.dumps(data, indent=2, ensure_ascii=False), encoding='utf-8'
                )
                print(f'Salvo com sucesso em: {node.output_path.resolve()}')
                break
            if choice == 'c':
                data['waypoints_entry_to_exit'] = []
                data['waypoints_entry_to_creeper'] = []
                data['waypoints_creeper_to_exit'] = []
                print('Listas de waypoints limpas.')
                continue
            if pose is None:
                print('Ainda sem pose recebida! Verifique /tf, /amcl_pose ou /odom.')
                continue

            pt = [round(pose.x, 3), round(pose.y, 3)]
            yaw_deg = round(math.degrees(pose.yaw), 1)
            print(f'Pose atual [{src}]: x={pt[0]}, y={pt[1]}, yaw={yaw_deg}°')

            if choice == '1':
                data['initial_region_center'] = pt
            elif choice == '2':
                data['maze_entry_pose'] = pt
            elif choice == '3':
                data['waypoints_entry_to_exit'].append(pt)
            elif choice == '4':
                data['waypoints_entry_to_creeper'].append(pt)
            elif choice == '5':
                data['creeper_approach_pose'] = pt
            elif choice == '6':
                data['waypoints_creeper_to_exit'].append(pt)
            elif choice == '7':
                data['maze_exit_pose'] = pt
                data['exit_heading_deg'] = yaw_deg
            elif choice == 'p':
                pass
            else:
                print('Opção inválida.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
