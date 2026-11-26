# Arquitetura e auditoria das missões

## Escopo da refatoração

Os oito arquivos indicados foram lidos em `~/Desktop/robcomp_projeto-main/entregavel_projeto/entregavel_projeto`. A árvore editável deste workspace se chama `projeto_final`; seus arquivos `amcl.py`, `goto.py`, `pega_creeper.py` e `segue_linha_action.py` eram iguais aos indicados. Os scripts `labirinto.py` e `segue_labirinto.py` tinham as mesmas rotas e transições que `missao_2.py` e `missao_4.py` do workspace. As alterações foram feitas em `projeto_final`, sem escrever na cópia do Desktop.

## Auditoria rápida

| Achado | Consequência | Tratamento |
| --- | --- | --- |
| Quaternion → yaw e normalização repetidos em GoTo, AMCL, missões e exploração | Convenções divergentes | `geometry.py` concentra as operações planas. |
| `amcl.py` publicava `/amcl_pose` apesar de apenas compor `/odom` com `map→odom` | Colisão com AMCL verdadeiro e covariância enganosa | Ponte publica `/map_pose`; a origem de `map→odom` é AMCL no mapa conhecido e SLAM no desconhecido. |
| `labirinto.py`/`segue_labirinto.py` e missões 1–4 repetiam rotas e máquinas de estados | Correções não se propagavam | `missao_conhecida.py` concentra o fluxo; entradas `missao_1.py` a `missao_4.py` continuam disponíveis. As duas listas de pontos originais foram mantidas separadas. |
| `explora.py` tinha GoTo direto com recuo/folga; `explora_labirinto.py` tinha Nav2 e muro no costmap | Duas estratégias inconciliáveis em execução simultânea | `explora.py` é a implementação única: Nav2 para planejar ao redor das paredes, com muro, recuo e folga; `explora_labirinto.py` virou alias. A busca de ponto intermediário do GoTo direto deixou de ser necessária porque o Nav2 calcula o caminho. |
| Timers de GoTo, linha, coleta e missão publicavam em `cmd_vel`; `pega()` fazia `spin_once` bloqueante dentro de timer | Comandos concorrentes e callbacks atrasados | Executor único processa todos os nós; transição cancela timer da ação anterior e publica zero. Apenas entrega publica velocidade diretamente na missão. Não execute outra missão/teleop junto. |
| Linha podia usar detecção antiga ou continuar avançando sem linha; coleta podia usar `D` congelado e `D=20` fictício | Movimento sem evidência atual | Prazo de imagem, tag, laser e pose; limite sem linha; seleção de ID; distância só calculada com medida válida. O giro à direita ao perder a linha na ida foi preservado, limitado a 20 s. |
| `cv2.imshow` era chamado sempre e as janelas tinham o mesmo nome | Falha em SSH/headless e disputa de janela | Exibição opcional (`mostrar_imagem:=true`) e nomes distintos. |
| `reset()` não limpava todas as flags e temporizadores | Próximo ciclo herdava detecção ou estado | Estados de GoTo, linha e coleta reiniciados em `reset()`; `stop()` publica zero e cancela timer uma vez. |

## Módulos e responsabilidades

```text
geometry.py                 matemática planar comum
amcl.py                     ponte /odom + TF map→odom -> /map_pose
goto.py                     controle proporcional para ponto no frame map; sem planejamento
segue_linha_action.py       visão da faixa amarela e controle da base
pega_creeper.py             ID da AprilTag, aproximação, laser e sequência da garra
missao_conhecida.py         máquina das missões 1–4 e entrega final
missao_1.py ... missao_4.py  entradas ROS 2 compatíveis
labirinto.py, segue_labirinto.py aliases das entradas antigas
explora.py                  fronteiras, muro virtual, blacklist, Nav2 assíncrono
explora_labirinto.py        alias de importação da exploração
config/nav2_explora.yaml    costmap global lê /map_explora
launch/exploracao.launch.py SLAM + Nav2 sem AMCL + ponte + exploração
```

### Frames e modos

**Conhecido:** mapa salvo → `map_server`; AMCL real corrige `map→odom`; odometria fornece `odom→base`; `amcl.py` compõe ambos a cada `/odom` e publica `/map_pose`. GoTo e a máquina consomem `/map_pose`. A rota fixa preservada das missões 1–4 é executada por GoTo. Para um destino novo entre paredes, use o Nav2, pois GoTo não planeja desvios.

**Desconhecido:** Cartographer constrói `/map` e publica `map→odom`; a mesma ponte de pose publica `/map_pose`. A exploração calcula fronteiras em `/map`, publica `/map_explora` com muro atrás da entrada e envia `NavigateToPose` ao Nav2. O launch inicia `navigation_launch.py`, sem AMCL ou map server: há um único autor de `map→odom`. O Nav2 usa `/map_explora` na camada estática global e não planeja pelo desconhecido. O costmap local ainda usa LiDAR; o muro virtual só está no global.

`/map_pose` traz a covariância de odometria sem a incerteza adicional de `map→odom`. Ela serve para controle, não para inferência estatística ou substituição de `/amcl_pose`. A ponte usa o TF recebido mais recentemente e rejeita TF antigo; não faz interpolação temporal entre as amostras de TF e odometria.

### Transições e posse de `cmd_vel`

```text
missão 4: espera_pose → segue ida → goto pontos 1–5 → pega
          → goto pontos 6–9 → segue volta → entregar → done
                                  erro → parada

exploração: espera mapa/pose/Nav2 → escolhe fronteira → navega
             → escolhe ... → cancela goal ao detectar saída → done
```

Na missão conhecida, `transicao()` para a ação anterior, publica zero e só então ativa a próxima. GoTo e linha apenas têm timer enquanto ativos. A coleta somente publica movimento quando é dona da base. A entrega para a base antes de baixar/abrir a garra, recua por tempo e fecha a garra com o ombro baixo. Falta de pose, falha da coleta, perda longa da linha ou prazo de GoTo encerram a missão com erro. O recuo da entrega ainda é movimento de malha aberta: confirme o espaço livre antes da prova.

### Heurísticas de fronteira que devem ser demonstradas

- **Muro virtual:** retângulo atrás da pose inicial, perpendicular ao yaw de entrada. Entra no mapa publicado para o Nav2 e no teste de conectividade das fronteiras. Requer que o robô seja inicializado dentro do labirinto, apontando para dentro. Largura e distância precisam refletir a fachada real.
- **Ocupação incerta:** células `<50` são livres, `50–64` são tratadas como desconhecidas e `≥65` como parede. Isso inclui faixas que o Cartographer viu de raspão e evita `grid == 0` como única fronteira.
- **Folga:** parede e muro são dilatados em 0,20 m para filtrar fronteiras falsas e 0,30 m para escolher parada com espaço de giro da garra. Essas medidas vêm do protótipo original e dependem da geometria real.
- **Recuo:** destino Nav2 fica 0,25 m antes da célula de fronteira, na direção robô→fronteira, com orientação voltada para a área a observar. Clusters com 3 ou mais células preservam bocas estreitas; blacklist de 0,30 m evita repetir tentativas.
- **Saída:** a condição atual é geométrica: passar para trás da fachada inicial fora da largura do muro. Só vale para o cenário em que a saída está na mesma fachada. Precisa ser substituída por evidência visual/AprilTag quando o cenário mudar.

## Ganchos para as missões 5–9

1. **AprilTag no mapa:** `MissaoConhecida.registrar_tag_no_mapa(id, x, y)` guarda a associação. O detector futuro deve transformar a posição estimada `camera→tag` via TF `map→base→camera`, com timestamp da imagem, antes de chamar esse método. `tag.center` em pixels e `tag.distance` sozinhos não dão posição 2D no mapa sem intrínsecos, extrínsecos e direção da tag. IDs repetidos exigem mais que um dicionário por ID.
2. **Busca do creeper:** depois de mapear/explorar, criar estado `busca_creeper` que escolhe observações confiáveis, envia goal Nav2 a um ponto livre a 0,5–0,8 m do objeto, cancela o goal e só então chama `PegaCreeper.reset()`. O controlador de coleta já aceita `id_tag` e evita marcadores de totem (`ID ≥100`) na seleção automática. O comportamento de busca e a verificação de objeto preso ainda não estão implementados.
3. **Retorno e entrega:** guardar a pose inicial no frame map, planejar volta com Nav2 (no mapa construído ou salvo), iniciar linha de retorno quando houver transição visual clara e acionar a entrega na região inicial. A entrega conhecida já termina com ombro baixo e garra fechada; a volta no mapa desconhecido ainda precisa ser integrada.

## Para o relatório técnico e a prova

Registrar diagrama de frames e quem publica `map→odom`, `/map_pose`, `/map`, `/map_explora` e `cmd_vel` em cada etapa. Mostrar capturas do RViz com muro e fronteiras, mais o motivo do recuo e da blacklist. Medir taxas e idade da pose, duração dos goals, taxa de falhas de fronteira, erro de parada e espaço de giro/recuo. Demonstrar a sequência completa com uma missão por vez e registrar casos de falha (sem tag, sem câmera, sem laser, sem controladores, pose antiga, goal rejeitado). Os limiares de HSV, câmera, distância, muro, garra e saída são específicos do cenário. Não há confirmação física de apreensão ou soltura do objeto.

## Arquivos externos ainda necessários para integração completa

`robcomp_util.garra`, `robcomp_util.odom` e `robcomp_interfaces/msg/TaginfoArray` estão instalados no ambiente, mas não têm fonte neste repositório. Para validar no robô: driver de câmera e tópico `/camera/image_raw/compressed`, detector que publica `/tag_list`, calibração câmera/TF para posição da tag no mapa, controladores da garra e configuração do robô. O launch da exploração foi adicionado aqui; não havia launch de missões conhecidas nesta árvore. O comportamento final das missões 6–9 depende também das condições exatas do enunciado e dos marcos físicos da pista.
