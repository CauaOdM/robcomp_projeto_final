# Projeto Final de Robótica Computacional

**Cauã Oliveira de Moraes Sarraf Ferri** — cauaomsf@al.insper.edu.br

**João Victor Santos da Cruz** — joaovcs1@al.insper.edu.br

Leia [ARQUITETURA.md](ARQUITETURA.md) para a auditoria dos arquivos originais, os frames, as transições, as heurísticas e as limitações das missões 5–9.

O [relatório técnico das missões 1–4](Relatorio_Tecnico_Robcomp.pdf) está na raiz do repositório. Para gerá-lo novamente, execute `python3 relatorio/gerar_relatorio.py` com ReportLab, Matplotlib, NumPy, Pillow e as fontes Lato e DejaVu instalados.

## Pacote e preparação

O pacote ROS 2 desta árvore é **`projeto_final`**. A cópia indicada em `~/Desktop/robcomp_projeto-main` se chama `entregavel_projeto` e não foi alterada. Após compilar no workspace ROS 2:

```bash
cd ~/colcon_ws
colcon build --packages-select projeto_final --symlink-install
source install/setup.bash
```

Inicie os drivers do TurtleBot3, câmera, LiDAR, detector de AprilTag, controladores da garra e TF do robô antes das missões. Ajuste `use_sim_time` de todos os nós ao relógio utilizado.

## Mapa conhecido: missões 1 a 4

Inicie mapa salvo e AMCL real pelo Nav2. O AMCL publica `map→odom`; a ponte abaixo compõe esse TF com `/odom` e publica a pose contínua em `/map_pose` para o GoTo e para a máquina:

```bash
ros2 launch turtlebot3_navigation2 navigation2.launch.py \
  use_sim_time:=false map:=$HOME/colcon_ws/src/robcomp_projeto_final/mapas/map.yaml
ros2 run projeto_final amcl --ros-args -p use_sim_time:=false
ros2 run projeto_final missao4 --ros-args -p use_sim_time:=false
```

Use terminais separados para cada comando. Na simulação, use `true` em todos. Execute apenas **uma** missão por vez. As entradas `missao1`, `missao2`, `missao3` (`-p modo:=ida` ou `volta`) e `missao4` continuam disponíveis. Missões 1 e 2 preservam uma lista de pontos do protótipo; missão 4 preserva a lista da expedição. Esses pontos são absolutos no frame `map` e devem corresponder ao mapa/pista usados na prova. GoTo percorre os pontos sem planejamento entre eles; o Nav2 nesta configuração fornece mapa e AMCL, mas não recebe goals da missão conhecida.

Missão 4 executa linha de ida, pontos do labirinto, coleta após o quinto ponto, pontos restantes, linha de volta e entrega na região inicial. A coleta seleciona automaticamente uma tag de ID 0–99, ou usa `-p id_tag:=11` no comando `missao4` para escolher um ID específico. A janela de câmera é opcional (`mostrar_imagem`) e desativada por padrão.

## Mapa desconhecido: exploração por fronteiras

O launch inicia Cartographer, Nav2 de navegação **sem AMCL**, ponte `/map_pose` e exploração:

```bash
ros2 launch projeto_final exploracao.launch.py use_sim_time:=false
```

O driver e a odometria do robô já devem estar ativos. Coloque o robô dentro da entrada, apontando para dentro, antes de iniciar: a pose inicial define o muro virtual. `/map_explora` é o mapa com o muro que alimenta o costmap global do Nav2. `explora_labirinto.py` é apenas alias de `explora.py` e não deve ser lançado em paralelo. A detecção atual da saída é uma heurística geométrica da fachada, não uma detecção semântica garantida.

## Verificação sem movimento do robô

```bash
cd ~/colcon_ws/src/robcomp_projeto_final
PYTHONPATH=projeto_final:$PYTHONPATH python3 -B -m pytest -p no:cacheprovider \
  projeto_final/test/test_geometry_explora.py -q
```

O build e esses testes verificam instalação, importação, geometria e heurísticas básicas. Eles não substituem validação no RViz e na pista, especialmente do espaço para a garra, dos parâmetros do costmap e da sequência de entrega.
