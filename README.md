# Projeto Final:

## Integrantes do grupo:

**Nome 1:** Cauã Oliveira de Moraes Sarraf Ferri

* **email:** cauaomsf@al.insper.edu.br

**Nome 2:** João Victor Santos da Cruz

* **email:** joaovcs1@al.insper.edu.br

## Link de vídeos do youtube (quando houver):

**Link 1:**   ___

**Link 2:**   ___

## Missao 2: buscar o creeper

A `missao_2.py` reutiliza `ClienteNavegacao` da missao 1 para os dois
trechos: entrada ate perto do creeper e coleta ate a saida. Entre eles,
`PegaCreeper` identifica uma AprilTag, alinha pela camera, aproxima, abaixa
e abre a garra, avanca um trecho curto, fecha e levanta o creeper. A missao 1
nao precisa ser executada junto.

Com a simulacao ou o robo, o mapa, a localizacao AMCL e o Nav2 preparados
como na missao 1, compile e execute:

```bash
cd ~/colcon_ws
colcon build --packages-select projeto_final --symlink-install
source install/setup.bash
ros2 run projeto_final missao2 --ros-args -p use_sim_time:=true
```

No robo real, use `-p use_sim_time:=false`. A janela `PegaCreeper` fica
habilitada por padrao e mostra a imagem desde a inicializacao, inclusive
enquanto aguarda os destinos e durante a navegacao. Ela desenha o centro
da imagem, os IDs/distancias das tags visiveis e o estado da coleta.
Execute em um terminal do computador com interface grafica. Em SSH sem
`DISPLAY`/`WAYLAND_DISPLAY`, o programa avisa e processa as imagens sem
abrir janela. Para desativar a janela explicitamente, use
`-p mostrar_imagem:=false`.

A missao recebe a imagem publicada pelo robo usando `CvBridge` e QoS
`BEST_EFFORT`, conforme o capitulo de visao na ROS 2. Ela nao inicia um
driver de camera nem abre a webcam do computador. O formato padrao e
`CompressedImage` em `/camera/image_raw/compressed`. Se o robo publicar
somente `sensor_msgs/msg/Image`, acrescente `-p imagem_comprimida:=false`
para receber `/camera/image_raw`. O parametro `topico_camera` permite
informar outro topico, mantendo o tipo selecionado por `imagem_comprimida`.

No RViz2:

1. Localize o robo com **2D Pose Estimate**, como na missao 1.
2. Em **Tool Properties**, configure a ferramenta **2D Goal Pose** para
   publicar no topico `/missao2/goal_pose`, com o frame global `map`.
3. Marque um ponto livre a aproximadamente 0,5 a 0,8 m do creeper, com a
   seta apontando para ele. Marque um ponto em que o Nav2 consiga parar,
   sem colocar o goal sobre o proprio creeper.
4. Marque a saida com a mesma ferramenta. O robo aguarda esses dois pontos
   antes de partir e depois executa navegacao, coleta e transporte sozinho.

O topico `/tag_list` deve publicar `robcomp_interfaces/msg/TaginfoArray`,
incluindo listas vazias quando nao ha deteccoes. A coleta usa `tag.id`,
`tag.center` em pixels e `tag.distance` em **metros**, conforme a disciplina.
Nao depende de o corpo do creeper ser vermelho. A camera e o detector de
tags devem usar a mesma imagem e resolucao.

Para escolher um creeper especifico, acrescente, por exemplo, `-p id_tag:=11`
ao comando, substituindo `11` pelo ID desejado. Com `id_tag:=-1` (padrao),
o robo seleciona o marcador de creeper mais central na imagem e mantem esse
ID ate terminar. Nessa selecao automatica, considera IDs de 0 a 99, que sao
os marcadores pequenos da simulacao instalada; os totens usam IDs a partir
de 100. Um ID configurado explicitamente tem prioridade sobre esse filtro.
Se houver creepers com o mesmo ID, o ID sozinho nao os distingue.

A coleta recebe a imagem configurada e `/scan`. Sem dados atuais
da camera, das tags ou do laser, para o movimento. Perto do alvo, aceita o
laser por ate 3 s apos perder uma tag que estava proxima e alinhada. Depois
de abrir a garra, o avanco final dura 0,5 s e permite que a tag saia da imagem.
Durante esse avanco, camera e laser precisam continuar ativos. Um limite
de 90 s encerra a coleta com erro se ela nao terminar; nesse caso, a missao
nao segue para a saida. O controlador da coleta fica inativo durante o Nav2;
a visualizacao da camera permanece funcionando sem publicar velocidade ou
mover a garra.

Os comandos da garra seguem o capitulo de controle: mensagens
`std_msgs/msg/Float64` em `/joint1_position_controller/command` para o
ombro e `/joint2_position_controller/command` para a garra. Antes de
movimentar a base na coleta, o programa aguarda assinantes nos dois
topicos. Se algum faltar por mais de `tempo_limite_garra_s` (10 s), encerra
com erro, sem informar que coletou o objeto. Os logs mostram cada comando
(`baixo`, `abrir`, `fechar`, `cima`) e as transicoes de estado. Enquanto o
programa esta aberto, tambem avisa quando faltam imagens, tags, laser ou
assinantes dos comandos. A presenca de assinantes confirma a conexao ROS;
nao confirma o funcionamento mecanico dos motores.

Os parametros `distancia_captura_m` (0,27 m), `tempo_aproximacao_final_s`
(0,5 s) e `tempo_limite_coleta_s` (90 s) podem ser ajustados com `-p`.
O limite de obstaculo do laser e configuravel por `distancia_minima_laser_m`
(0,12 m). A distancia da tag e medida a partir da camera, enquanto o laser
mede a partir do seu proprio sensor. Calibre o ponto de captura com o
creeper dentro do alcance da garra baixa e aberta, medindo a distancia
publicada em `/tag_list` nessa posicao e considerando o avanco posterior.
O tamanho curto da garra, sozinho, nao determina a distancia camera-tag.
A velocidade de aproximacao e 0,08 m/s; o avanco final padrao percorre cerca
de 4 cm. Esses valores precisam ser conferidos com a geometria da garra e
a estimativa de distancia da camera do robo usado. A conclusao indica que
a sequencia de fechar e levantar terminou; nao ha sensor de objeto preso
na garra neste codigo. Na missao 2, o creeper permanece erguido na saida.

Para executar somente a coleta, com o robo ja perto do creeper:

```bash
ros2 run projeto_final pega_creeper --ros-args -p use_sim_time:=true
```

Para testar no robo real, comece pela garra isolada, com espaco para os
movimentos do braco. Esse comando nao depende de camera, tags, laser,
mapa ou Nav2 e publica somente velocidade zero para a base:

```bash
ros2 run projeto_final teste_garra --ros-args -p use_sim_time:=false
```

O teste espera a descoberta dos controladores e executa baixar, abrir,
fechar e levantar. Se informar falta de controlador, confira os drivers
do robo e os assinantes, sem iniciar outra missao em paralelo:

```bash
ros2 topic info /joint1_position_controller/command --verbose
ros2 topic info /joint2_position_controller/command --verbose
```

Depois, teste a aproximacao e coleta em uma area livre. Troque `11` pelo
ID observado no creeper:

```bash
ros2 run projeto_final pega_creeper --ros-args -p use_sim_time:=false -p id_tag:=11
```

Com imagem, aproximacao e garra verificadas, execute a missao completa
com mapa, AMCL e Nav2 preparados e marque os dois destinos no RViz2:

```bash
ros2 run projeto_final missao2 --ros-args -p use_sim_time:=false -p id_tag:=11
```

O ZIP foi consultado como referencia para separar navegacao e coleta e para
a sequencia da garra. A implementacao mantem as classes e a navegacao deste
projeto, sem `try/except`, e usa a distancia da propria tag em vez da
calibracao de cor do ZIP. Material consultado:

- [AprilTags e estrutura de TaginfoArray](https://insper.github.io/robotica-computacional/modulos/06-visao-p3/atividades/3-reconhecimento-marcadores/).
- [Recepcao de Image/CompressedImage com CvBridge e QoS](https://insper.github.io/robotica-computacional/modulos/06-visao-p3/atividades/1-image_subscriber/).
- [Exibicao com imshow e waitKey](https://insper.github.io/robotica-computacional/modulos/04-visao-p1/atividades/1-leitura_e_webcam/).
- [Garra e parada antes dos comandos bloqueantes](https://insper.github.io/robotica-computacional/modulos/07-controle/atividades/3-garra/).
- [Maquina de estados](https://insper.github.io/robotica-computacional/modulos/03-laser-e-robo/atividades/1-maquina-de-estados/).

Os testes de comportamento usam mensagens ROS e simulam o relogio, os
publishers e a garra, sem comandar o robo:

```bash
cd ~/colcon_ws/src/robcomp_projeto_final/projeto_final
python3 -m pytest test/test_missao_2.py -q
```

## Localizacao e mapa para as missoes 2, 3 e 4

Essas missoes usam um labirinto conhecido. Prepare e salve o mapa conforme
a aula de SLAM; depois encerre Cartographer e teleoperacao, mantenha os
sensores do robo ligados e inicie o Nav2 com o mapa salvo:

```bash
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=false \
  map:=$HOME/colcon_ws/src/robcomp_projeto_final/mapas/map.yaml
```

Depois de iniciar o no da missao escolhida, localize o robo com
**2D Pose Estimate** no RViz2, antes de marcar o ultimo destino. Assim o
subscriber recebe uma nova pose mesmo com o robo parado. O AMCL do Nav2 ja publica
`/amcl_pose`; use esse topico diretamente. O arquivo didatico `amcl.py`
combina `/odom` e `/tf` para ler a pose no mapa, sem implementar o algoritmo
AMCL. Nao o execute publicando no mesmo topico do AMCL do Nav2. Se a
infraestrutura exigir esse auxiliar, remapeie sua saida para `/map_pose`
e acrescente `-r /amcl_pose:=/map_pose` ao comando da missao. O subscriber
usa `VOLATILE`, compativel com ambos os publishers.

Os comandos abaixo usam o robo real. Na simulacao, troque para
`use_sim_time:=true` em todos os nos. Execute uma missao por vez.

## Missao 3: seguir as linhas

O modo padrao e `ida`: partindo da regiao inicial, segue a linha ate a
entrada e para. O modo `volta` permite a outra demonstracao prevista no
enunciado: partindo da saida, segue a linha e para na regiao inicial.

```bash
ros2 run projeto_final missao3 --ros-args -p use_sim_time:=false
ros2 run projeto_final missao3 --ros-args -p use_sim_time:=false -p modo:=volta
```

Escolha um dos comandos. Prepare o robo sobre a linha, apontando no sentido
do percurso. Configure **2D Goal Pose** para `/missao3/goal_pose`, no frame
`map`, e marque um unico ponto: a entrada no modo `ida`, ou um ponto dentro
da regiao inicial no modo `volta`. O robo aguarda esse ponto e a localizacao
antes de partir. Nesses modos, nao ha navegacao ao creeper nem coleta.

O modo opcional `-p modo:=integrada` mantem o trecho linha de ida + missao 2.
Nele, marque antes da partida tres pontos: entrada, ponto perto do creeper
e saida. Esse modo termina na saida com o creeper erguido. A expedicao com
volta e entrega e executada por `missao4`.

`SegueLinha` usa a metade inferior da imagem, mascara HSV amarela,
morfologia e centroide do maior contorno. O giro e proporcional ao erro
horizontal normalizado; a velocidade diminui nas curvas. Quando perde a
faixa, procura girando no lugar para o lado da ultima deteccao. Sem imagens
atuais, publica velocidade zero. O transporte de imagem segue os mesmos
parametros `imagem_comprimida` e `topico_camera` usados pela coleta.

Parametros principais:

- `velocidade_linha`: 0,18 m/s.
- `ganho_linha`: -0,8, com giro limitado a 0,5 rad/s em modulo.
- `tempo_limite_sem_linha_s`: 20 s.
- `raio_parada_m`: 0,30 m.
- `tempo_limite_trajeto_s`: 180 s por trecho de linha.

A chegada depende da pose no mapa. Escolha os pontos sobre o trajeto da
linha e suficientemente dentro da regiao desejada, considerando o raio
de parada e o tamanho do robo. Durante o movimento da linha, mais de 5 s
sem atualizacao de pose encerra a missao com erro. Uma falha da linha,
do Nav2 ou da coleta impede a continuacao para a etapa seguinte.

## Missao 4: expedicao conhecida

`Missao4` reutiliza a missao 3 para as linhas e a missao 2 para navegacao
e coleta. Execute apenas este comando, com o robo na regiao inicial, sobre
a linha de ida e apontando para a entrada:

```bash
ros2 run projeto_final missao4 --ros-args -p use_sim_time:=false -p id_tag:=11
```

Substitua `11` pelo ID do creeper. Configure **2D Goal Pose** para
`/missao4/goal_pose`, no frame `map`. Marque os quatro pontos antes da
partida, nesta ordem:

1. Entrada do labirinto, sobre a linha de ida.
2. Ponto livre perto do creeper, com a seta apontando para ele.
3. Saida, sobre o inicio da linha de volta, com a seta no sentido da regiao inicial.
4. Ponto de entrega sobre a linha, dentro da regiao inicial.

O quarto ponto libera a partida assim que houver localizacao. O percurso
segue sem novos cliques, reposicionamento ou reinicializacao de nos:

```text
regiao inicial -> linha de ida -> Nav2 ate o creeper -> coleta
              -> Nav2 ate a saida -> linha de volta -> entrega
```

Na entrega, o robo para, abaixa o ombro, abre a garra, recua e fecha a garra,
mantendo o ombro baixo. O recuo padrao e de 1,5 s a 0,1 m/s, cerca de 15 cm.
Seu tempo e configuravel por `tempo_recuo_s`. A volta termina a ate metade
de `raio_parada_m` do ponto de entrega; o recuo nominal deve caber na outra
metade. Escolha o ponto de modo que esse circulo, incluindo o tamanho do
robo e o creeper solto, caiba dentro da regiao inicial. Confira no robo
o deslocamento real e o espaco de recuo. A sequencia nao possui sensor
para confirmar que o objeto foi solto.

O mixin `Garra` e o ciclo `reset`/controle/`stop` seguem os arquivos da
disciplina. A velocidade zero e publicada antes dos comandos bloqueantes
da garra. A navegacao pelo Nav2 segue a aula de SLAM; o GoTo direto por
odometria da APS 8 nao inclui o planejamento necessario para atravessar
as paredes do labirinto.

Referencias:

- [Enunciado e condicoes de entrega](https://insper.github.io/robotica-computacional/projeto/enunciado/).
- [Controle proporcional](https://insper.github.io/robotica-computacional/modulos/07-controle/atividades/1-controle-proporcional/).
- [Garra](https://insper.github.io/robotica-computacional/modulos/07-controle/atividades/3-garra/).
- [GoTo](https://insper.github.io/robotica-computacional/modulos/08-slam/atividades/1-goto/).
- [SLAM, Nav2 e auxiliar de pose](https://insper.github.io/robotica-computacional/modulos/08-slam/atividades/2-slam/).

Para verificar coleta, linha e expedicao sem movimentar o robo:

```bash
cd ~/colcon_ws/src/robcomp_projeto_final/projeto_final
python3 -B -m pytest -p no:cacheprovider test -q
```
