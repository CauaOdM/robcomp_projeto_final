# Manual de Instruções — Execução das Missões (`projeto_final`)

Este manual reúne o passo a passo completo para compilar o pacote `projeto_final`, rodar os testes automatizados e executar todas as **Missões 1 a 9** no **Simulador (Gazebo — mundo espelho `sim_world.launch.py`)** e no **TurtleBot3 real**.

---

## 1. Compilação e Verificação (`colcon build` e `pytest`)

### 1.1 Compilar no workspace ROS 2

Sempre que alterar arquivos de build, launch ou worlds no `projeto_final`:

```bash
cd ~/colcon_ws
colcon build --packages-select projeto_final --symlink-install
source ~/colcon_ws/install/setup.bash
```

*(Caso `robcomp_interfaces`, `my_gazebo` ou `gazebo_aux` ainda não estejam compilados em `~/colcon_ws/install`, compile todos juntos: `colcon build --packages-select robcomp_interfaces robcomp_util my_gazebo my_simulations gazebo_aux projeto_final --symlink-install`.)*

### 1.2 Rodar os testes automatizados (sem abrir o simulador)

```bash
cd ~/colcon_ws/src/robcomp_projeto_final
pytest tests -v
```

---

## 2. Pré-requisitos no Simulador (Mundo Espelho `sim_world.launch.py`)

O launch `ros2 launch projeto_final sim_world.launch.py` carrega `worlds/pista26B_projeto.world` (mesma pista amarela e casa da `pista-26B`, mas com as tags nos locais e IDs do mundo real), sobe o TurtleBot3 **`waffle_pi`** (com câmera PiCam `640×480`) e inicia o detector de AprilTag (`gazebo_aux/deteccoes.launch.py`) automaticamente — **sem alterar o `my_gazebo` original**.

### 2.1 Elementos do mundo espelho (`worlds/pista26B_projeto.world`)

| Elemento no Gazebo | Coordenada `(x, y)` | Observação |
|---|---|---|
| Spawn padrão (região inicial) | `(2.90, 2.75)`, `yaw=1.57` | Início da linha de ida |
| Entrada da casa (`A0`) | `(-1.325, -0.55)` | Apontando para dentro: `yaw=-1.57` |
| **Tag de Entrada (`toten_200`)** | `(-1.08, -0.78)` | ID **`200`** (mesmo ID do robô real!) |
| **Tag de Saída (`toten_100`)** | `(1.14, -0.48)` | ID **`100`** (mesmo ID do robô real!) |
| **AprilTag Escondido (`toten_150`)** | `(1.82, -2.37)`, `yaw=1.57` | ID **`150`** dentro da Sala leste (Missões 7 e 9) |
| **Creeper verde (`creeper_verde_11`)** | `(-1.15, -4.35)` | ID **`11`** na sala dos fundos à esquerda |
| Saída da casa (`D0`) | `(1.525, -0.55)` | Apontando para fora: `yaw=1.57` |

### 2.2 Subir o simulador

Em todos os terminais novos, carregue o workspace e o modelo `waffle_pi`:

```bash
source ~/colcon_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
```

**Terminal 1 — Simulador na posição inicial padrão:**
```bash
ros2 launch projeto_final sim_world.launch.py
```

Para nascer em outra pose (ex.: na entrada ou dentro do labirinto), passe `x_pose`, `y_pose`, `yaw_pose`:
```bash
ros2 launch projeto_final sim_world.launch.py x_pose:=-1.325 y_pose:=-0.65 yaw_pose:=-1.57
```

---

## 3. Parte 1 no Simulador — Labirinto Conhecido (Missões 1 a 4)

A **Missão 3** só usa câmera, `/tag_list`, `/odom` e `/scan`. Já as **Missões 1, 2 e 4** usam coordenadas no frame `map` salvas em `config/known_maze.json` junto com um mapa salvo no **Nav2 / AMCL**.

### 3.1 Missão 3 — Seguir a linha amarela (Ida e Volta)
*(Não precisa de Nav2 nem Cartographer.)*

- **Ida (região inicial → Tag 200 → entrada da casa):**
  - Terminal 1: `ros2 launch projeto_final sim_world.launch.py`
  - Terminal 2:
    ```bash
    ros2 launch projeto_final mission.launch.py mission:=m3_ida robot_mode:=sim use_sim_time:=true
    ```
- **Volta (saída da casa → região inicial):**
  - Terminal 1: `ros2 launch projeto_final sim_world.launch.py x_pose:=1.525 y_pose:=-0.45 yaw_pose:=1.57`
  - Terminal 2:
    ```bash
    ros2 launch projeto_final mission.launch.py mission:=m3_volta robot_mode:=sim use_sim_time:=true
    ```

### 3.2 Preparação única para Missões 1, 2 e 4 (Mapa + Waypoints)

**Passo A — Mapear e salvar o mapa (faça uma vez):**
1. **Terminal 1:** `ros2 launch projeto_final sim_world.launch.py`
2. **Terminal 2 (Cartographer):**
   ```bash
   ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=true
   ```
3. **Terminal 3 (Teleop):**
   ```bash
   ros2 run turtlebot3_teleop teleop_keyboard
   ```
   Dirija pela pista e por dentro da casa até o mapa fechar no RViz.
4. **Terminal 4 (Salvar o mapa):**
   ```bash
   mkdir -p ~/colcon_ws/src/robcomp_projeto_final/maps
   ros2 run nav2_map_server map_saver_cli -f ~/colcon_ws/src/robcomp_projeto_final/maps/pista26B
   ```
5. Feche o Cartographer (`Ctrl+C`).

**Passo B — Subir Nav2/AMCL e gravar `config/known_maze.json`:**
1. **Terminal 1:** `ros2 launch projeto_final sim_world.launch.py`
2. **Terminal 2 (Nav2/AMCL):**
   ```bash
   ros2 launch turtlebot3_navigation2 navigation2.launch.py \
     use_sim_time:=true \
     map:=$HOME/colcon_ws/src/robcomp_projeto_final/maps/pista26B.yaml
   ```
   No RViz, use **2D Pose Estimate** sobre a posição inicial do robô.
3. **Terminal 3 (Teleop):** `ros2 run turtlebot3_teleop teleop_keyboard`
4. **Terminal 4 (Gravador de waypoints):**
   ```bash
   ros2 run projeto_final gravar_pontos --ros-args \
     -p robot_mode:=sim \
     -p use_sim_time:=true \
     -p output_path:=$HOME/colcon_ws/src/robcomp_projeto_final/config/known_maze.json
   ```
   Grave `[1]` região inicial, `[2]` entrada, `[3]` pontos entrada→saída (M1), `[4]` pontos entrada→creeper (M2/M4), `[5]` pose do creeper, `[6]` pontos creeper→saída (M2/M4), `[7]` saída e `[s]` para salvar.
5. **Feche o `teleop_keyboard`** antes de rodar qualquer missão.

### 3.3 Executar Missões 1, 2 e 4

> Sempre faça **2D Pose Estimate** no RViz após iniciar o `navigation2.launch.py` e execute **uma missão por vez**.

- **Missão 1 (atravessar labirinto conhecido):**
  - Terminal 1: `ros2 launch projeto_final sim_world.launch.py x_pose:=-1.325 y_pose:=-0.65 yaw_pose:=-1.57`
  - Terminal 2: `ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=true map:=$HOME/colcon_ws/src/robcomp_projeto_final/maps/pista26B.yaml`
  - Terminal 3:
    ```bash
    ros2 launch projeto_final mission.launch.py mission:=m1 robot_mode:=sim use_sim_time:=true
    ```

- **Missão 2 (buscar creeper conhecido e sair):**
  - Mesmos Terminais 1 e 2 da Missão 1.
  - Terminal 3:
    ```bash
    ros2 launch projeto_final mission.launch.py mission:=m2 robot_mode:=sim use_sim_time:=true
    ```

- **Missão 4 (expedição conhecida completa):**
  - Terminal 1: `ros2 launch projeto_final sim_world.launch.py`
  - Terminal 2: `ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=true map:=$HOME/colcon_ws/src/robcomp_projeto_final/maps/pista26B.yaml`
  - Terminal 3:
    ```bash
    ros2 launch projeto_final mission.launch.py mission:=m4 robot_mode:=sim use_sim_time:=true
    ```

---

## 4. Parte 2 no Simulador — Labirinto Desconhecido (Missões 5 a 9)

As **Missões 5 a 9** usam **Cartographer SLAM** do zero (sem `turtlebot3_navigation2` e sem mapa prévio).

> **Regra:** Feche a missão anterior e reinicie o Cartographer do zero antes de cada nova missão.

- **Missão 5 — Explorar e encontrar a saída (Tag 100):**
  - Terminal 1: `ros2 launch projeto_final sim_world.launch.py x_pose:=-1.325 y_pose:=-0.65 yaw_pose:=-1.57`
  - Terminal 2: `ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=true`
  - Terminal 3:
    ```bash
    ros2 launch projeto_final mission.launch.py mission:=m5 robot_mode:=sim use_sim_time:=true
    ```

- **Missão 6 — Explorar e coletar o creeper (verde ID 11):**
  - Mesmos Terminais 1 e 2 da M5.
  - Terminal 3:
    ```bash
    ros2 launch projeto_final mission.launch.py mission:=m6 robot_mode:=sim use_sim_time:=true
    ```

- **Missão 7 — Explorar e localizar o AprilTag escondido (ID 150 na Sala leste):**
  - Mesmos Terminais 1 e 2 da M5.
  - Terminal 3:
    ```bash
    ros2 launch projeto_final mission.launch.py mission:=m7 robot_mode:=sim use_sim_time:=true report_path:=relatorio_m7.json
    ```

- **Missão 8 — Resgatar (já com creeper) e retornar à região inicial:**
  - Terminal 1: `ros2 launch projeto_final sim_world.launch.py x_pose:=-0.375 y_pose:=-2.825 yaw_pose:=-1.57`
  - Terminal 2: `ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=true`
  - Terminal 3:
    ```bash
    ros2 launch projeto_final mission.launch.py mission:=m8 robot_mode:=sim use_sim_time:=true
    ```

- **Missão 9 — Expedição completa (linha ida → Tag 200 → SLAM + creeper 11 + Tag 150 → Tag 100 → linha volta → entrega):**
  - Terminal 1: `ros2 launch projeto_final sim_world.launch.py`
  - Terminal 2: `ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=true`
  - Terminal 3:
    ```bash
    ros2 launch projeto_final mission.launch.py mission:=m9 robot_mode:=sim use_sim_time:=true report_path:=relatorio_m9.json
    ```

---

## 5. Resumo Rápido para o Robô Real (TurtleBot3)

No robô real, os IDs (`200` e `100`) e o tópico `/camera/image_raw/compressed` já são o padrão em `config/real.json`.

- **Se o relógio do robô estiver dessincronizado com o PC** (comum na Raspberry Pi sem NTP), mantenha a ponte de relógio rodando em um terminal dedicado e passe `use_sim_time:=true` no Cartographer/Nav2 e na missão:
  ```bash
  # Terminal 1 — Ponte /odom -> /clock
  python3 -m projeto_final.tools.robot_clock_bridge
  # (ou após recompilar: ros2 run projeto_final relogio_robo)

  # Terminal 2 — Cartographer ou Nav2 com use_sim_time:=true
  ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=true

  # Terminal 3 — Missão no robô real sincronizada com /clock
  ros2 launch projeto_final mission.launch.py mission:=m9 robot_mode:=real use_sim_time:=true
  ```
- **Se os relógios do robô e do PC estiverem sincronizados** (ou na Missão 3 sem SLAM/Nav2), use `use_sim_time:=false`:
  ```bash
  ros2 launch projeto_final mission.launch.py mission:=m3_ida robot_mode:=real use_sim_time:=false
  ```

> Em SSH sem tela, adicione `debug_view:=false`.

---

## 6. Calibração e Solução de Problemas

- **Calibrar HSV:** `ros2 run projeto_final calibrar_hsv --ros-args -p robot_mode:=sim -p use_sim_time:=true` (pressione `p` para imprimir os valores e `q` para sair).
- **Robô não sai do lugar / sem câmera no Gazebo:** garanta `export TURTLEBOT3_MODEL=waffle_pi` (o `sim_world.launch.py` já força `waffle_pi` automaticamente se estiver `burger`).
- **Aviso `[Garra] Comando publicado sem subscriber ativo`:** esperado no Gazebo sem plugin de garra; a missão continua normalmente.
