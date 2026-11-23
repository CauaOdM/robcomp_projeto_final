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

No robo real, use `-p use_sim_time:=false`. Para mostrar a camera em uma
janela, acrescente `-p mostrar_imagem:=true` em um computador com interface
grafica. Por padrao, a coleta funciona sem abrir janela.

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

A coleta recebe `/camera/image_raw/compressed` e `/scan`. Sem dados atuais
da camera, das tags ou do laser, para o movimento. Perto do alvo, aceita o
laser por ate 3 s apos perder uma tag que estava proxima e alinhada. Depois
de abrir a garra, o avanco final dura 0,5 s e permite que a tag saia da imagem.
Durante esse avanco, camera e laser precisam continuar ativos. Um limite
de 90 s encerra a coleta com erro se ela nao terminar; nesse caso, a missao
nao segue para a saida. O controlador da coleta fica inativo durante o Nav2.

Os parametros `distancia_captura_m` (0,27 m), `tempo_aproximacao_final_s`
(0,5 s) e `tempo_limite_coleta_s` (90 s) podem ser ajustados com `-p`.
A velocidade de aproximacao e 0,08 m/s; o avanco final padrao percorre cerca
de 4 cm. Esses valores precisam ser conferidos com a geometria da garra e
a estimativa de distancia da camera do robo usado. A conclusao indica que
a sequencia de fechar e levantar terminou; nao ha sensor de objeto preso
na garra neste codigo. Na missao 2, o creeper permanece erguido na saida.

Para executar somente a coleta, com o robo ja perto do creeper:

```bash
ros2 run projeto_final pega_creeper --ros-args -p use_sim_time:=true
```

O ZIP foi consultado como referencia para separar navegacao e coleta e para
a sequencia da garra. A implementacao mantem as classes e a navegacao deste
projeto, sem `try/except`, e usa a distancia da propria tag em vez da
calibracao de cor do ZIP. Material consultado:

- [AprilTags e estrutura de TaginfoArray](https://insper.github.io/robotica-computacional/modulos/06-visao-p3/atividades/3-reconhecimento-marcadores/).
- [Garra e parada antes dos comandos bloqueantes](https://insper.github.io/robotica-computacional/modulos/07-controle/atividades/3-garra/).
- [Maquina de estados](https://insper.github.io/robotica-computacional/modulos/03-laser-e-robo/atividades/1-maquina-de-estados/).

Os testes de comportamento usam mensagens ROS e simulam o relogio, os
publishers e a garra, sem comandar o robo:

```bash
cd ~/colcon_ws/src/robcomp_projeto_final/projeto_final
python3 -m pytest test/test_missao_2.py -q
```

## Missao 3: linha amarela e encadeamento das missoes

O arquivo `segue_linha.py` concentra a visao e o controle da faixa amarela.
A classe `Missao3` estende `Missao2`: acrescenta o trecho de linha ate a
entrada e depois chama `iniciar(destino_creeper, destino_saida)` da missao 2.
Assim, a navegacao continua usando `ClienteNavegacao` da missao 1 e a coleta
continua usando `PegaCreeper`. Execute apenas `missao3` para esse percurso;
ela instancia os comportamentos necessarios.

O modo padrao, `integrada`, executa o percurso solicitado:

```text
regiao inicial -> linha amarela -> entrada do labirinto
               -> Nav2 ate o creeper -> coleta -> Nav2 ate a saida
```

Com o mapa, o AMCL e o Nav2 preparados, compile e execute:

```bash
cd ~/colcon_ws
colcon build --packages-select projeto_final --symlink-install
source install/setup.bash
ros2 run projeto_final missao3 --ros-args -p use_sim_time:=true
```

No robo real, use `-p use_sim_time:=false`. Os parametros de coleta da
missao 2, como `id_tag`, continuam disponiveis. Para abrir as janelas de
camera da linha e da coleta, acrescente `-p mostrar_imagem:=true`.

Prepare o robo sobre a linha de ida, orientado no sentido da entrada, e
localize-o com **2D Pose Estimate**. Na ferramenta **2D Goal Pose** do RViz2,
configure o topico `/missao3/goal_pose`, com frame global `map`. Marque antes
da partida, nessa ordem:

1. Um ponto na entrada do labirinto, sobre o trajeto da linha.
2. Um ponto livre perto do creeper, com a seta apontando para ele.
3. A saida do labirinto.

O robo aguarda os tres pontos e uma pose em `/amcl_pose` antes de comecar.
Ao ficar a ate 0,30 m do ponto da entrada, publica a parada do segue-linha
e inicia a missao 2 com os dois destinos restantes. Nao pede novos cliques
durante o percurso. Na saida, para mantendo o creeper erguido.

O trecho do enunciado da missao 3 avalia tambem a linha de volta, da saida
ate a regiao inicial. Os modos abaixo permitem demonstrar separadamente
os dois trechos de linha:

| Modo | Comando adicional | Ponto a marcar em `/missao3/goal_pose` | Execucao |
| --- | --- | --- | --- |
| `ida` | `-p modo:=ida` | Entrada do labirinto | Segue a linha da regiao inicial ate a entrada e para. |
| `volta` | `-p modo:=volta` | Ponto dentro da regiao inicial | Partindo da saida, segue a linha de volta e para dentro da regiao. |

Por exemplo:

```bash
ros2 run projeto_final missao3 --ros-args -p use_sim_time:=true -p modo:=volta
```

No modo `volta`, prepare o robo na saida, sobre a linha e apontando no
sentido da regiao inicial. Marque um ponto suficientemente dentro dessa
regiao, considerando o raio de parada de 0,30 m. Nos modos `ida` e `volta`,
nao ha navegacao para o creeper nem comandos de coleta.

O segue-linha usa a metade inferior da imagem, mascara HSV amarela,
morfologia, centroide do maior contorno e erro horizontal normalizado,
com controle proporcional. O ZIP foi referencia para essa divisao e para
a busca da faixa. Quando perde a linha, procura girando no lugar para o
lado da ultima deteccao. Sem imagens atuais, publica velocidade zero.
Uma busca sem sucesso por 20 s encerra o comportamento com erro.

Parametros para ajuste no robo:

- `velocidade_linha`: 0,18 m/s, com reducao nas curvas.
- `ganho_linha`: -0,8; o giro e limitado a 0,5 rad/s em modulo.
- `tempo_limite_sem_linha_s`: 20 s.
- `raio_parada_m`: 0,30 m.
- `tempo_limite_trajeto_s`: 180 s para o trecho de linha.

A parada depende da localizacao no mapa, nao do desaparecimento da faixa.
Durante o movimento, a missao interrompe o trecho se o AMCL ficar mais
de 5 s sem atualizar. Uma falha da linha, do Nav2 ou da coleta impede a
continuacao automatica para a etapa seguinte.

Para testar somente o controlador, sem parada por ponto do mapa:

```bash
ros2 run projeto_final segue_linha --ros-args -p use_sim_time:=true
```

O programa independente segue enquanto encontra a linha; a missao e quem
determina onde terminar o trajeto. Os ganhos, a mascara e as distancias
precisam ser conferidos na pista e com a camera usadas na demonstracao.

Referencias da disciplina:

- [Segue-linha e controle proporcional](https://insper.github.io/robotica-computacional/modulos/07-controle/atividades/2-segue-linha/).
- [Enunciado das missoes](https://insper.github.io/robotica-computacional/projeto/enunciado/).
- [Publicacao de pose do AMCL no Nav2 Humble](https://api.nav2.org/nav2-humble/html/amcl__node_8cpp_source.html).

Para verificar os testes de linha, encadeamento e regressao da coleta:

```bash
cd ~/colcon_ws/src/robcomp_projeto_final/projeto_final
python3 -m pytest test -q
```
