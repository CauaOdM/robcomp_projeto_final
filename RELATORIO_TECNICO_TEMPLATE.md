# Relatório Técnico — Projeto de Navegação e Resgate (`projeto_final`)

> **Instrução de uso:** Este documento já contém toda a descrição técnica fiel ao código implementado (incluindo os algoritmos extras exigidos pelo enunciado para avaliação e prova). Após gravar os vídeos no TurtleBot3 real, preencha apenas os trechos marcados com `[PREENCHER]` na seção de **Resultados e Condições Iniciais**.

---

## 1. Introdução e Arquitetura Geral

O pacote ROS 2 `projeto_final` implementa de forma modular e testável todas as nove missões de navegação e resgate no percurso completo (*região inicial → linha de ida → entrada [Tag 200] → labirinto → saída [Tag 100] → linha de volta → região inicial*).

Para evitar conflitos de comandos de velocidade em `/cmd_vel`, toda a execução é centralizada em um único nó ROS 2 (`MissionNode` em `projeto_final/ros/mission_node.py`), que atua como **publisher exclusivo de `/cmd_vel`** a 10 Hz (`control_dt_s = 0,10 s`). A lógica de decisão, controle, visão e planejamento reside na camada pura `projeto_final/core/`, completamente desacoplada do `rclpy`, o que viabiliza validação determinística por testes automatizados (`pytest`). Os comportamentos são orquestrados pela máquina de estados `MissionStateMachine` (`projeto_final/core/mission_sm.py`), enquanto perfis de parâmetros separados (`config/sim.json` e `config/real.json`) isolam diferenças entre o Gazebo (`/camera/image_raw/compressed`, `use_sim_time=true`) e o TurtleBot3 real (`/image_raw/compressed`, `use_sim_time=false`), mantendo os ganhos, faixas HSV e tempos validados nas APS 3, 6, 7 e 8.

```mermaid
stateDiagram-v2
    [*] --> RECORD_START: Missões 4 e 9
    RECORD_START --> FOLLOW_OUTBOUND_LINE: Pose inicial registrada
    FOLLOW_OUTBOUND_LINE --> ENTER_MAZE_ADVANCE: Tag 200 <= 0.65 m
    ENTER_MAZE_ADVANCE --> NAV_KNOWN_TO_CREEPER: Missão 4
    ENTER_MAZE_ADVANCE --> INITIAL_SCAN: Missão 9
    INITIAL_SCAN --> EXPLORE_UNKNOWN: Varredura 360° concluída
    EXPLORE_UNKNOWN --> COLLECT_CREEPER: Creeper detectado
    COLLECT_CREEPER --> EXPLORE_UNKNOWN: Ainda falta AprilTag ou Saída
    EXPLORE_UNKNOWN --> NAV_TO_EXIT_TAG: Alvos concluídos e Tag 100 localizada
    EXPLORE_UNKNOWN --> EXPLORE_RECOVERY: Travamento detectado
    EXPLORE_RECOVERY --> EXPLORE_UNKNOWN: Recuo + giro livre
    NAV_TO_EXIT_TAG --> EXIT_MAZE_ADVANCE: Tag 100 <= 0.45 m
    EXIT_MAZE_ADVANCE --> ACQUIRE_RETURN_LINE: Saída atravessada
    ACQUIRE_RETURN_LINE --> FOLLOW_RETURN_LINE: Linha amarela encontrada
    FOLLOW_RETURN_LINE --> DELIVER_CREEPER: Região inicial alcançada (<= 0.35 m)
    DELIVER_CREEPER --> DONE: Solta, recua e fecha garra abaixada
```

---

## 2. Metodologia

### 2.1 Localização e Representação do Mapa
- **Provedor Unificado (`PoseProvider` em `projeto_final/ros/pose_provider.py`):** obtém a pose global `(x, y, yaw)` no frame `map` consultando primariamente a árvore de transformações TF (`map -> base_link` / `base_footprint`), que funciona de maneira idêntica tanto com o AMCL do `turtlebot3_navigation2` (Parte 1 — mapa prévio) quanto com o `turtlebot3_cartographer` (Parte 2 — SLAM online). Caso a TF não esteja disponível momentaneamente, utiliza `/amcl_pose` ou `/map_pose` como fallback, além de manter `/odom` para deslocamentos curtos (entrada, avanço final da garra e recuo de entrega).
- **Costmap com Inflação e Campo de Custo Suave (`OccupancyCostmap` em `projeto_final/core/costmap.py`):** técnica complementar adicionada para navegação segura no labirinto desconhecido. O tópico `/map` (`nav_msgs/OccupancyGrid`) é convertido em uma matriz 2D onde células `< 0` são desconhecidas e `>= 50` são obstáculos. Em vez de planejar encostado às paredes, calculamos a distância euclidiana exata de cada célula ao obstáculo mais próximo (usando deslocamentos vetoriais em NumPy):
  1. **Camada letal (`lethal_radius = robot_radius + safety_margin = 0,21 m`):** marca células proibidas ao redor de todas as paredes, impedindo colisões considerando o raio físico do TurtleBot3.
  2. **Camada de custo suave (`soft_radius = 0,28 m`):** atribui penalidade linear decrescente de `4,0` até `0,0` conforme a distância às paredes aumenta, induzindo o planejador a trafegar pelo centro dos corredores.

### 2.2 Planejamento de Trajetórias e Exploração Autônoma (Técnicas Complementares)
- **Planejador A\* 8-Conectado e Suavização por Linha de Visão (`projeto_final/core/planner.py`):** escolhido por ser ótimo em grade, determinístico e rápido. Expande vizinhos ortogonais (custo `1`) e diagonais (custo `√2`), somando a penalidade suave do costmap e proibindo movimentos diagonais quando qualquer uma das duas células ortogonais adjacentes é letal (*corner-cutting prevention*). Na exploração, células desconhecidas (`-1`) são proibidas (`allow_unknown=False`), garantindo que o robô só transite por espaço comprovadamente livre. Após obter o caminho em células, aplicamos simplificação por linha de visão (algoritmo de Bresenham), eliminando waypoints intermediários redundantes desde que o segmento direto permaneça livre e fora da faixa de custo alto.
- **Exploração por Fronteiras (`projeto_final/core/frontier.py`):** escolhida para guiar autonomamente o robô nas Missões 5 a 9 sem mapa prévio. Definimos como *fronteira* toda célula navegável (`navigable_mask`) adjacente (vizinhança-4) a pelo menos uma célula desconhecida (`unknown_mask`). Essas células são agrupadas em clusters conexos via BFS (vizinhança-8), descartando ruídos menores que `6` células. Cada cluster é pontuado por `score = ln(1 + tamanho) / (distância + 0,35)`, priorizando fronteiras próximas com alto ganho de informação, e validado por alcançabilidade via A\*. Se o controlador `PathFollowerController` detectar falta de progresso (`< 0,08 m` em `6,0 s`), a fronteira atual entra em *blacklist* (raio `0,25 m`) e o estado `EXPLORE_RECOVERY` executa recuo controlado e giro para o lado mais aberto segundo o LiDAR.
- **Camada Reativa Anticolisão (`apply_laser_safety` em `projeto_final/core/laser.py`):** opera em paralelo sobre `/scan` usando os ângulos reais (`angle_min`, `angle_increment`) divididos em 6 setores (`front`, `front_left`, `front_right`, `left`, `right`, `rear`). Reduz linearmente a velocidade de avanço entre `0,38 m` e `0,20 m` e força parada + desvio angular para o lado mais livre se um obstáculo ficar abaixo de `0,20 m`.

### 2.3 Segue-Linha, Detecção de Alvos, Coleta e Entrega
- **Segue-Linha (`vision.py` e `LineFollowerController`):** recorta os 40% inferiores da imagem (`roi_y_start = 0,60`), aplica máscara HSV amarela `[18, 80, 60]..[38, 255, 255]` (validada na APS 7), refinamento morfológico (`kernel = 5`) e seleciona o maior contorno acima de `100 px²`. O erro normalizado `e = (W/2 - cx)/(W/2)` alimenta controle proporcional `w = clip(0,7 * e, -0,5, 0,5)` com velocidade linear `0,05 m/s` (real). Em perda temporária de linha, gira no sentido do último erro válido até `20 s`. Na ida, a **Tag 200** (`<= 0,65 m`) dispara o avanço controlado de entrada no labirinto (`0,45 m`).
- **Detecção de Creepers e AprilTags (`vision.py` e `geometry.py`):** consome `/tag_list` (`TaginfoArray`) e segmenta corpos vermelho, verde e azul com as faixas HSV e morfologia (`kernel = 9`, `area_min_rel = 0,015`) validadas nas APS 6 e 7. Tags de infraestrutura (`200` e `100`) são excluídas da associação com creepers. Qualquer outra tag **não** associada a um corpo colorido de creeper é classificada como **AprilTag escondido**. Sua posição global no mapa é estimada pelo modelo pinhole horizontal:
  `fx = (W/2) / tan(HFOV/2)`, `alpha = atan2(W/2 - cx, fx)`, projetando `(x_tag, y_tag) = (x_cam + d*cos(yaw + alpha), y_cam + d*sin(yaw + alpha))`. O acumulador `TagPositionEstimator` agrega múltiplas leituras e calcula a **mediana** (rejeitando outliers do `solvePnP`), registrando ID e coordenadas em `apriltag_report.json`. A mesma projeção salva a coordenada da saída (**Tag 100**) assim que avistada durante a Missão 9.
- **Coleta e Entrega (`CreeperCollectController` e `SafeGripper`):** replica a sequência validada na APS 7: centralização visual (`kp = 0,4`, erro `<= 5%`) → parada e preparação da garra (`baixo`, `abrir`) → aproximação a `0,04 m/s` até distância da tag `<= 0,40 m` → avanço final por odometria de `0,28 m` a `0,03 m/s` → captura (`fechar`) → elevação (`cima`). Na entrega na região inicial (`<= 0,35 m` da pose inicial registrada ou fim da linha de volta na Missão 8), o robô para, abaixa e abre a garra, recua `0,22 m` a `0,05 m/s`, fecha a garra mantendo-a abaixada e encerra parado. Toda chamada de `SafeGripper` publica `Twist()` zerado antes do `sleep(2,0 s)`.

---

## 3. Resultados e Condições Iniciais

> `[PREENCHER APÓS OS TESTES NO ROBÔ REAL]`

| Missão | Conquistada? | Condição Inicial Utilizada | Observações / Tempo | Link do Vídeo |
|---|---|---|---|---|
| 1 — Atravessar labirinto | `[Sim/Não]` | Entrada do labirinto, AMCL inicializado | `[PREENCHER]` | `[LINK]` |
| 2 — Buscar creeper | `[Sim/Não]` | Entrada do labirinto, creeper em `(x, y)` | `[PREENCHER]` | `[LINK]` |
| 3 — Seguir linhas | `[Sim/Não]` | Região inicial (ida) / Saída (volta) | `[PREENCHER]` | `[LINK]` |
| 4 — Expedição conhecida | `[Sim/Não]` | Região inicial, execução contínua | `[PREENCHER]` | `[LINK]` |
| 5 — Explorar e sair | `[Sim/Não]` | Entrada, Cartographer do zero | `[PREENCHER]` | `[LINK]` |
| 6 — Encontrar creeper | `[Sim/Não]` | Entrada, Cartographer do zero | `[PREENCHER]` | `[LINK]` |
| 7 — Encontrar AprilTag | `[Sim/Não]` | Entrada, Cartographer do zero; ID/pose obtidos | `[PREENCHER]` | `[LINK]` |
| 8 — Resgatar e retornar | `[Sim/Não]` | Dentro do labirinto com creeper, sem mapa prévio | `[PREENCHER]` | `[LINK]` |
| 9 — Expedição completa | `[Sim/Não]` | Região inicial, Cartographer do zero, contínua | `[PREENCHER]` | `[LINK]` |

*(Opcional: inserir aqui prints do mapa gerado no Cartographer / RViz e do conteúdo final do `apriltag_report.json`.)*

---

## 4. Dificuldades e Limitações

- **Ausência de sensor de confirmação na garra:** a captura do creeper depende do alinhamento visual prévio e da calibração do avanço final (`0,28 m`); não há chave de fim de curso para confirmar fisicamente se o objeto foi preso.
- **Sensibilidade à iluminação nas máscaras HSV:** variações fortes de luz natural no laboratório podem exigir rápida recalibração via `ros2 run projeto_final calibrar_hsv`.
- **Bloqueio durante acionamento da garra:** o `time.sleep(2.0)` dentro da movimentação dos servos pausa temporariamente o loop de controle; o risco de movimento residual é mitigado pela publicação obrigatória de `Twist()` zerado antes e depois de cada comando.
- **Deriva acumulada em ambientes sem feições:** na Missão 8 e na Missão 9, a qualidade da estimativa de posição do AprilTag e do retorno à região inicial depende da precisão da TF `map -> odom` fornecida pelo Cartographer.
- `[PREENCHER com dificuldades reais observadas durante os testes físicos no laboratório]`
