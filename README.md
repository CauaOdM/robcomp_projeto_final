# Projeto Final — Missões de Navegação e Resgate (`projeto_final`)

Projeto da disciplina **Robótica Computacional — Insper** ([Enunciado oficial](https://insper.github.io/robotica-computacional/projeto/enunciado/)).

## Integrantes do Grupo

- **[PREENCHER: Nome Completo Integrante 1]** (`@usuario1`)
- **[PREENCHER: Nome Completo Integrante 2]** (`@usuario2`)
- **[PREENCHER: Nome Completo Integrante 3]** (`@usuario3`)
- **[PREENCHER: Nome Completo Integrante 4]** (`@usuario4`)

---

## Documentação

- **Manual passo a passo (instalação, calibração, simulação, robô real e Gemini CLI):** [MANUAL_INSTRUCOES.md](MANUAL_INSTRUCOES.md)
- **Relatório Técnico:** [RELATORIO_TECNICO_TEMPLATE.md](RELATORIO_TECNICO_TEMPLATE.md)

---

## Estrutura do Pacote ROS 2 (`projeto_final`)

```text
projeto_final/
├── config/
│   ├── sim.json                  # Perfil Gazebo (pista-26B, /camera/image_raw/compressed)
│   ├── real.json                 # Perfil TurtleBot3 real (/image_raw/compressed, params das APS)
│   └── known_maze.json           # Coordenadas gravadas no labirinto conhecido (Missões 1, 2 e 4)
├── launch/
│   └── mission.launch.py         # Launch parametrizado para todas as missões
├── projeto_final/
│   ├── core/                     # Lógica pura Python/NumPy (testável sem ROS 2 via pytest)
│   │   ├── config.py             # Carregamento tipado dos perfis sim/real
│   │   ├── geometry.py           # Pose2D, ângulos, TF planar e projeção AprilTag -> map
│   │   ├── laser.py              # Setores LiDAR e camada anticolisão reativa
│   │   ├── vision.py             # Linha amarela, creepers HSV e associação Tag-Creeper
│   │   ├── costmap.py            # OccupancyGrid com inflação letal e custo suave
│   │   ├── planner.py            # A* 8-conectado + suavização Bresenham
│   │   ├── frontier.py           # Exploração autônoma por fronteiras + blacklist
│   │   ├── controllers.py        # Segue-linha, GoTo, PathFollower e Coleta de Creeper
│   │   └── mission_sm.py         # Máquina de estados unificada das Missões 1 a 9
│   ├── ros/                      # Adaptadores ROS 2
│   │   ├── pose_provider.py      # Pose unificada (TF map->base_link, /amcl_pose, /odom)
│   │   ├── gripper.py            # Controle seguro da garra (zera Twist antes de atuar)
│   │   └── mission_node.py       # Nó coordenador único (publisher exclusivo de /cmd_vel)
│   └── tools/
│       ├── record_waypoints.py   # Utilitário 'gravar_pontos' para known_maze.json
│       └── calibrate_hsv.py      # Utilitário 'calibrar_hsv' para ajuste rápido no laboratório
├── tests/                        # Suíte pytest (unitários + simulações E2E Missões 1..9)
├── MANUAL_INSTRUCOES.md
├── RELATORIO_TECNICO_TEMPLATE.md
├── package.xml
├── setup.cfg
└── setup.py
```

---

## Quadro de Missões, Código e Vídeos Comprobatórios (YouTube)

> **Importante:** Não adicione arquivos de vídeo ao Git — preencha apenas os links públicos/não-listados do YouTube abaixo após gravar no robô real.

| Parte | Missão | Pontos | Comando de Execução (Robô Real) | Módulos Principais | Link do Vídeo (YouTube) |
|---|---|---:|---|---|---|
| 1 — Conhecido | **1** — Atravessar o labirinto | 1,0 | `ros2 launch projeto_final mission.launch.py mission:=m1 robot_mode:=real use_sim_time:=false` | `mission_sm.py`, `controllers.py` (`GoToController`, `PathFollowerController`) | `[INSERIR LINK]` |
| 1 — Conhecido | **2** — Buscar o creeper | 1,0 | `ros2 launch projeto_final mission.launch.py mission:=m2 robot_mode:=real use_sim_time:=false` | `mission_sm.py`, `vision.py`, `controllers.py` (`CreeperCollectController`), `gripper.py` | `[INSERIR LINK]` |
| 1 — Conhecido | **3** — Seguir as linhas (ida e volta) | 1,0 | `mission:=m3_ida` e `mission:=m3_volta` | `vision.py`, `controllers.py` (`LineFollowerController`) | `[INSERIR LINK]` |
| 1 — Conhecido | **4** — Expedição conhecida | 1,0 | `ros2 launch projeto_final mission.launch.py mission:=m4 robot_mode:=real use_sim_time:=false` | `mission_sm.py`, `pose_provider.py`, `gripper.py`, `controllers.py` | `[INSERIR LINK]` |
| 2 — Desconhecido | **5** — Explorar e encontrar saída | 1,0 | `ros2 launch projeto_final mission.launch.py mission:=m5 robot_mode:=real use_sim_time:=false` | `costmap.py`, `frontier.py`, `planner.py` (A*), `laser.py` | `[INSERIR LINK]` |
| 2 — Desconhecido | **6** — Encontrar o creeper | 1,0 | `ros2 launch projeto_final mission.launch.py mission:=m6 robot_mode:=real use_sim_time:=false` | `frontier.py`, `planner.py`, `vision.py`, `controllers.py` | `[INSERIR LINK]` |
| 2 — Desconhecido | **7** — Encontrar o AprilTag | 1,0 | `ros2 launch projeto_final mission.launch.py mission:=m7 robot_mode:=real use_sim_time:=false` | `frontier.py`, `vision.py`, `geometry.py` (`project_tag_to_map`, `TagPositionEstimator`) | `[INSERIR LINK]` |
| 2 — Desconhecido | **8** — Resgatar e retornar | 1,0 | `ros2 launch projeto_final mission.launch.py mission:=m8 robot_mode:=real use_sim_time:=false` | `frontier.py`, `planner.py`, `controllers.py`, `gripper.py` | `[INSERIR LINK]` |
| 2 — Desconhecido | **9** — Expedição completa | 2,0 | `ros2 launch projeto_final mission.launch.py mission:=m9 robot_mode:=real use_sim_time:=false` | Todos os módulos (`mission_sm.py` integrado) | `[INSERIR LINK]` |

---

## Verificação Rápida

```bash
# Testes automatizados (Windows ou Linux)
pytest tests -v

# Build no Linux ROS 2
cd ~/colcon_ws
colcon build --packages-select projeto_final --symlink-install
source install/setup.bash
```
