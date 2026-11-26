"""Gera o relatório técnico em PDF a partir do código da revisão 75e5c06."""

from pathlib import Path
from xml.sax.saxutils import escape

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image as PILImage
from reportlab.lib import colors
from reportlab.lib.enums import TA_JUSTIFY
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (
    SimpleDocTemplate, Paragraph, PageBreak, Image, Flowable,
)


ROOT = Path(__file__).resolve().parents[1]
OUT = Path(__file__).resolve().parent
PDF = ROOT / 'Relatorio_Tecnico_Robcomp.pdf'
REPO = 'https://github.com/CauaOdM/robcomp_projeto_final/blob/75e5c0660b229d8943add5b613debdb7f86f5928/'
ACCENT = colors.HexColor('#17636b')
INK = colors.HexColor('#172e3b')
GRAY = colors.HexColor('#54636b')
PALE = colors.HexColor('#edf5f5')

pdfmetrics.registerFont(TTFont('Lato', '/usr/share/fonts/truetype/lato/Lato-Regular.ttf'))
pdfmetrics.registerFont(TTFont('LatoBold', '/usr/share/fonts/truetype/lato/Lato-Bold.ttf'))
pdfmetrics.registerFont(TTFont('LatoItalic', '/usr/share/fonts/truetype/lato/Lato-Italic.ttf'))
pdfmetrics.registerFont(TTFont('Mono', '/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf'))
pdfmetrics.registerFontFamily('Lato', normal='Lato', bold='LatoBold', italic='LatoItalic', boldItalic='LatoBold')

styles = {
    'title': ParagraphStyle('title', fontName='LatoBold', fontSize=22, leading=26,
                            textColor=INK, spaceAfter=8),
    'subtitle': ParagraphStyle('subtitle', fontName='Lato', fontSize=11, leading=15,
                               textColor=GRAY, spaceAfter=10),
    'meta': ParagraphStyle('meta', fontName='Lato', fontSize=9, leading=12,
                           textColor=GRAY, spaceAfter=12),
    'h': ParagraphStyle('h', fontName='LatoBold', fontSize=14, leading=18,
                        textColor=ACCENT, spaceBefore=10, spaceAfter=9,
                        keepWithNext=True),
    'body': ParagraphStyle('body', fontName='Lato', fontSize=10.6, leading=14.5,
                           alignment=TA_JUSTIFY, textColor=INK, spaceAfter=9),
    'caption': ParagraphStyle('caption', fontName='LatoItalic', fontSize=8.5,
                              leading=11.2, textColor=GRAY, spaceBefore=4, spaceAfter=10),
    'ref': ParagraphStyle('ref', fontName='Lato', fontSize=8.2, leading=10.6,
                          textColor=GRAY, spaceAfter=5),
}


def code(text):
    return f'<font name="Mono" size="9.1">{escape(text)}</font>'


def source(name, path):
    return f'<link href="{REPO}{path}" color="#17636b"><u>{escape(name)}</u></link>'


def para(text, style='body'):
    return Paragraph(text, styles[style])


class MissionFlow(Flowable):
    """Diagrama vetorial do fluxo principal; as setas são transições de estado."""
    def __init__(self, width):
        Flowable.__init__(self)
        self.width, self.height = width, 121

    def draw(self):
        c = self.canv
        w = (self.width - 36) / 4
        h = 39
        boxes = [
            (0, 77, 'LINHA DE IDA', 'SegueLinha'),
            (w + 12, 77, 'PONTOS 1–5', 'GoTo'),
            (2 * (w + 12), 77, 'COLETA', 'PegaCreeper'),
            (3 * (w + 12), 77, 'PONTOS 6–9', 'GoTo'),
            (3 * (w + 12), 8, 'LINHA DE VOLTA', 'SegueLinha'),
            (2 * (w + 12), 8, 'ENTREGA', 'MissaoConhecida'),
            (w + 12, 8, 'PARADA FINAL', 'garra baixa e fechada'),
        ]
        for x, y, title, subtitle in boxes:
            c.setFillColor(PALE)
            c.setStrokeColor(colors.HexColor('#c7dfe1'))
            c.roundRect(x, y, w, h, 5, fill=1, stroke=1)
            c.setFillColor(INK)
            c.setFont('LatoBold', 8.7)
            c.drawCentredString(x + w/2, y + 24, title)
            c.setFont('Lato', 8)
            c.drawCentredString(x + w/2, y + 11, subtitle)

        def arrow(x1, y1, x2, y2):
            c.setStrokeColor(ACCENT)
            c.setLineWidth(1.1)
            c.line(x1, y1, x2, y2)
            angle = np.arctan2(y2-y1, x2-x1)
            for offset in (-0.5, 0.5):
                c.line(x2, y2, x2 - 4*np.cos(angle + offset), y2 - 4*np.sin(angle + offset))
        for i in range(3):
            arrow(i * (w + 12) + w + 2, 96, (i + 1) * (w + 12) - 2, 96)
        arrow(3 * (w + 12) + w/2, 75, 3 * (w + 12) + w/2, 49)
        for i in (3, 2):
            arrow(i * (w + 12) - 2, 27, (i - 1) * (w + 12) + w + 2, 27)
        c.setFont('LatoItalic', 8.2)
        c.setFillColor(GRAY)
        c.drawString(0, 58, 'Pose válida libera a partida. Falha do comportamento interrompe a sequência.')


def make_map():
    pixels = np.array(PILImage.open(ROOT / 'mapas/map.pgm'))
    resolution = 0.05
    ox, oy = -3.7, -5.8
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 8})
    fig, ax = plt.subplots(figsize=(3.3, 2.9), dpi=190)
    ax.imshow(np.flipud(pixels), origin='lower', cmap='gray', vmin=0, vmax=255,
              extent=(ox, ox + pixels.shape[1]*resolution,
                      oy, oy + pixels.shape[0]*resolution), interpolation='nearest')
    ax.set_xlim(0.2, 3.1)
    ax.set_ylim(-3.7, 0.9)
    ax.set_xlabel('x no mapa (m)')
    ax.set_ylabel('y no mapa (m)')
    ax.set_xticks([0.5, 1.5, 2.5])
    ax.set_yticks([-3, -2, -1, 0])
    ax.spines[['top', 'right']].set_visible(False)
    fig.tight_layout(pad=0.5)
    path = OUT / 'mapa_relatorio.png'
    fig.savefig(path, bbox_inches='tight', facecolor='white')
    plt.close(fig)
    return path


def page_decoration(c, doc):
    width, height = A4
    c.saveState()
    if doc.page > 1:
        c.setFillColor(GRAY)
        c.setFont('Lato', 8)
        c.drawString(doc.leftMargin, height - 29, 'PROJETO FINAL • ROBÓTICA COMPUTACIONAL')
        c.setStrokeColor(colors.HexColor('#d7e1e5'))
        c.line(doc.leftMargin, height - 35, width - doc.rightMargin, height - 35)
    c.setStrokeColor(colors.HexColor('#d7e1e5'))
    c.line(doc.leftMargin, 34, width - doc.rightMargin, 34)
    c.setFillColor(GRAY)
    c.setFont('Lato', 8)
    c.drawString(doc.leftMargin, 21, 'Cauã Ferri e João Cruz  •  ROS 2 / TurtleBot3')
    c.drawRightString(width - doc.rightMargin, 21, str(doc.page))
    c.restoreState()


def main():
    story = []
    def add(text, style='body'):
        story.append(para(text, style))
    def heading(text):
        add(text, 'h')

    add('Navegação e manipulação<br/>em labirinto conhecido', 'title')
    add('Relatório técnico • Missões 1 a 4', 'subtitle')
    add('Cauã Oliveira de Moraes Sarraf Ferri · João Victor Santos da Cruz<br/>'
        '25 de novembro de 2026 · Pacote projeto_final · Revisão 75e5c06', 'meta')

    heading('1. Metodologia: organização e localização')
    add('O sistema controla um TurtleBot3 com câmera, LiDAR, odometria e garra. '
        'As quatro missões reutilizam três comportamentos: seguir a linha, navegar até pontos '
        'conhecidos e aproximar-se do creeper para coletá-lo. A classe '
        + source('MissaoConhecida', 'projeto_final/projeto_final/missao_conhecida.py') +
        ' escolhe o comportamento ativo e determina quando passar à próxima etapa. '
        'A figura 1 mostra a sequência prevista para a expedição completa.')
    story.append(MissionFlow(A4[0] - 96))
    add('Figura 1 — Fluxo implementado para a missão 4. Cada caixa indica uma etapa; '
        'as setas representam as transições comandadas pela máquina de estados.', 'caption')
    add('Um nó ROS 2 reúne comunicação e processamento. As mensagens recebidas acionam '
        'callbacks, que atualizam pose, imagem, tags e laser. Um executor de uma única thread '
        'atende os nós da missão; o controle da missão roda a cada 0,1 s e os comportamentos '
        'locais, a cada 0,25 s. Ao trocar de estado, o método ' + code('transicao()') +
        ' chama ' + code('stop()') + ' na ação anterior, publica velocidade zero e inicia a '
        'seguinte com ' + code('reset()') + '. Isso evita que dois comportamentos da missão '
        'enviem ordens simultâneas à base pelo tópico ' + code('/cmd_vel') + '.')
    add('A localização utiliza um mapa salvo e o AMCL do Nav2. O AMCL mantém várias hipóteses '
        'de posição, chamadas partículas, e favorece as que melhor explicam as leituras do LiDAR '
        'no mapa; a odometria ajuda a prever o deslocamento entre observações [1]. '
        'O frame ' + code('odom') + ' descreve o movimento acumulado, enquanto ' + code('map') +
        ' fornece a referência global. A transformação TF ' + code('map → odom') +
        ' corrige a relação entre essas referências.')
    add('O arquivo ' + source('amcl.py', 'projeto_final/projeto_final/amcl.py') +
        ' funciona como ponte de pose: rotaciona e translada a posição de ' + code('/odom') +
        ' usando o TF recebido, soma as orientações e publica ' + code('/map_pose') +
        '. Esse cálculo mantém a pose disponível à frequência da odometria. O algoritmo '
        'AMCL é executado pelo Nav2; a classe local apenas compõe as transformações. '
        'A orientação usada no controle é o yaw, isto é, o ângulo do robô no plano do chão.')

    story.append(PageBreak())
    heading('2. Metodologia: navegação e segue-linha')
    add('O mapa é representado por uma grade de ocupação: cada célula descreve uma pequena '
        'área como livre, ocupada ou desconhecida. O arquivo ' + code('mapas/map.yaml') +
        ' associa a imagem ' + code('map.pgm') + ' a uma resolução de 0,05 m por célula e '
        'à origem (−3,7; −5,8) m. O mapa orienta a localização e a escolha prévia dos pontos. '
        'O planejamento das missões 1–4 é manual: duas listas fixas armazenam os destinos '
        'das missões 1/2 e da missão 4, sempre no frame ' + code('map') + '.')
    path = make_map()
    # Preserva a proporção da imagem para não deformar distâncias no mapa.
    with PILImage.open(path) as map_image:
        picture = Image(str(path), width=210 * map_image.width / map_image.height,
                        height=210)
    picture.hAlign = 'CENTER'
    story.append(picture)
    add('Figura 2 — Recorte da região do labirinto na imagem armazenada em mapas/map.pgm. '
        'As regiões escuras representam paredes. Os eixos usam a resolução e a origem do YAML. '
        'A figura apresenta o mapa salvo; não há trajetória medida sobreposta.', 'caption')
    add('A classe ' + source('GoTo', 'projeto_final/projeto_final/goto.py') +
        ' calcula a distância até o destino e a diferença entre a direção do alvo e o yaw. '
        'Essa diferença é normalizada para [−π, π], evitando giros longos ao cruzar a origem '
        'dos ângulos. Primeiro o robô gira até o erro ficar abaixo de 0,1 rad; depois avança '
        'com velocidade proporcional à distância, limitada a 0,20 m/s, e corrige o rumo '
        'com giro limitado a 0,50 rad/s. A chegada ocorre a até 0,08 m do alvo. '
        'Se o alvo ficar mais de 90° fora da frente, o robô para e realinha.')
    add('O GoTo não consulta células do mapa nem calcula desvios. A passagem livre depende '
        'da escolha correta dos pontos e dos trechos entre eles. Portanto, essa navegação '
        'não garante evitar obstáculos novos ou áreas desconhecidas. A* e campos de custo '
        'não são usados pelo controlador das missões 1–4. Os módulos de exploração presentes '
        'no pacote pertencem a um fluxo separado e não são acionados por essas missões.')
    add('Em ' + source('SegueLinha', 'projeto_final/projeto_final/segue_linha_action.py') +
        ', a metade inferior da imagem é convertida para HSV, que separa tonalidade, saturação '
        'e brilho. Uma máscara seleciona o amarelo; abertura morfológica remove pequenos '
        'ruídos e fechamento preenche pequenas falhas [2]. O centro do maior contorno '
        'válido é comparado ao centro da imagem. O giro é proporcional a esse erro, enquanto '
        'o avanço é de 0,22 m/s. Na ida, perder a faixa mantém a curva à direita; na volta '
        'integrada, o robô gira parado para recuperá-la. A busca é limitada a 20 s. '
        'Sem imagem recente, a base recebe velocidade zero.')

    story.append(PageBreak())
    heading('3. Metodologia: identificação, coleta e entrega')
    add('A busca das missões 2 e 4 leva o robô a uma posição previamente conhecida. '
        'Após chegar ao quinto ponto, a navegação cede o controle à classe '
        + source('PegaCreeper', 'projeto_final/projeto_final/pega_creeper.py') +
        '. O reconhecimento do AprilTag é feito por um detector externo, que identifica '
        'o padrão quadrado e seu ID. O código recebe em ' + code('/tag_list') +
        ' o ID, o centro em pixels e uma distância estimada. O parâmetro ' + code('id_tag') +
        ' permite escolher um alvo; em seleção automática, usa-se a tag mais central entre '
        'os IDs 0–99, mantendo esse ID durante a coleta. Esse filtro evita os totens do '
        'cenário, mas não distingue dois creepers com o mesmo ID. A posição da tag no '
        'mapa ainda não é calculada automaticamente; o ID guia a coleta visual.')
    add('Na infraestrutura de simulação consultada, a distância da tag é obtida por '
        + code('solvePnP') + '. Esse método usa os quatro cantos vistos na imagem, '
        'o tamanho físico do marcador e a calibração da câmera para estimar sua posição '
        'em relação à câmera [3]. Ele permite obter distância a partir de uma única imagem. '
        'A classe de coleta também preserva a calibração visual do protótipo: detecta o '
        'corpo vermelho e estima D = f·H/h, em que f é o foco calibrado, H a separação física '
        'entre marcador e corpo e h essa separação em pixels. A relação vem de triângulos '
        'semelhantes: a mesma separação ocupa menos pixels quando o objeto se afasta. '
        'Se essa medida não estiver '
        'disponível, usa a distância da tag, convertida de metros para centímetros.')
    add('O estado ' + code('centralizar') + ' gira para reduzir o erro horizontal da tag. '
        'Quando o erro normalizado fica abaixo de 0,05, ' + code('aproximar') +
        ' avança a 0,10 m/s. A coleta começa ao atingir uma distância estimada de 27 cm. '
        'Perto do objeto, o laser auxilia quando a tag sai da imagem: a detecção anterior '
        'a menos de 60 cm pode habilitar esse apoio por até 3 s. A câmera e o laser precisam '
        'estar atuais; uma leitura frontal inferior a 12 cm interrompe o movimento. '
        'O laser mede o obstáculo à frente e não identifica, sozinho, qual objeto é o creeper.')
    add('A coleta para a base, abaixa o ombro, abre a garra, avança durante 0,5 s, fecha '
        'e levanta o objeto. O avanço nominal é de 5 cm, calculado por velocidade vezes '
        'tempo; seu valor real depende do movimento do robô. A classe ' + code('Garra') +
        ', de ' + code('robcomp_util') + ', envia mensagens ' + code('Float64') +
        ' aos controladores do ombro e da garra e espera 2 s por comando. Por isso, o '
        'programa publica velocidade zero antes dessas esperas. A missão só continua '
        'se ' + code('succeeded') + ' indicar que a sequência terminou.')
    add('Na missão 4, a primeira pose recebida define o centro da região inicial. '
        'Depois da saída, o robô segue a linha de volta e inicia a entrega quando fica '
        'a menos de 0,35 m desse centro. A entrega baixa o ombro, abre a garra, recua '
        'a 0,10 m/s por 1,5 s e fecha a garra, mantendo-a baixa. O recuo nominal é de '
        '15 cm e precisa caber na região de entrega. O código confirma a execução dos '
        'comandos; não há sensor que confirme objeto preso ou efetivamente solto.')
    heading('Relação entre executável, parâmetro e comportamento')
    add('Em ' + source('setup.py', 'projeto_final/setup.py') + ', a entrada '
        + code('missao4 = projeto_final.missao_4:main') + ' associa o nome executado '
        'por ' + code('ros2 run projeto_final missao4') + ' à função ' + code('main') +
        ', que seleciona o modo ' + code('completa') + '. O parâmetro '
        + code('use_sim_time:=true') + ' faz os timers e prazos ROS seguirem o relógio do '
        'simulador; as esperas bloqueantes da garra continuam usando tempo real. '
        'Alterar uma tolerância muda a condição de chegada; aumentar um ganho aumenta '
        'a correção para o mesmo erro, até o limite de velocidade, e pode causar oscilações.')

    story.append(PageBreak())
    heading('4. Resultados e condições de execução')
    add('A versão analisada implementa os quatro fluxos e foi compilada com sucesso. '
        'Os dois testes automatizados disponíveis passaram: composição planar da pose '
        'e uma verificação de muro/recuo do módulo auxiliar de exploração. A inicialização '
        'dos nós, a propagação de parâmetros e o cancelamento dos timers nas transições '
        'também foram verificados. Esses resultados validam partes do software; a '
        'conclusão física das quatro missões nesta revisão permanece em validação.')
    add('<b>Missão 1 — Atravessar o labirinto.</b> A entrada '
        + source('missao_1.py', 'projeto_final/projeto_final/missao_1.py') +
        ' seleciona o modo ' + code('navegacao') + ' de ' + code('MissaoConhecida') +
        ', que envia os destinos ao ' + code('GoTo') + ' até finalizar a lista. '
        'A condição inicial prevista é o robô na entrada, localizado no mapa correspondente '
        'à rota. O último ponto deve estar dentro da saída.')
    add('<b>Missão 2 — Buscar o creeper.</b> '
        + source('missao_2.py', 'projeto_final/projeto_final/missao_2.py') +
        ' escolhe o modo ' + code('coleta') + '. A rota é interrompida após o quinto ponto '
        'para executar ' + code('PegaCreeper') + '; a navegação restante transporta o objeto '
        'até a saída. O robô parte da entrada, com alvo em posição conhecida, tag visível '
        'na aproximação, câmera e LiDAR ativos e controladores da garra conectados.')
    add('<b>Missão 3 — Seguir as linhas.</b> '
        + source('missao_3.py', 'projeto_final/projeto_final/missao_3.py') +
        ' e ' + code('SegueLinha') + ' executam ' + code('modo:=ida') + ' ou '
        + code('modo:=volta') + '. O robô deve começar sobre a faixa e orientado no '
        'sentido do percurso. A ida termina na faixa de coordenadas −0,2 ≤ y ≤ 0,2; '
        'a volta isolada termina quando x &lt; 0. Essas condições representam regiões '
        'do cenário original e precisam coincidir com a pista usada.')
    add('<b>Missão 4 — Expedição conhecida.</b> '
        + source('missao_4.py', 'projeto_final/projeto_final/missao_4.py') +
        ' seleciona o modo ' + code('completa') + '. O robô começa na região inicial, '
        'sobre a linha de ida, localizado e orientado para seguir a faixa. '
        'A máquina reúne as etapas anteriores em uma execução contínua e termina '
        'com a entrega e a garra baixa e fechada, conforme a figura 1.')
    heading('5. Dificuldades e limitações')
    add('A principal dependência é a coerência entre mapa, pontos e posição inicial. '
        'GoTo não protege contra uma rota que atravesse paredes; na pista-26B instalada, '
        'mapa e pontos ainda precisam ser adaptados. O modelo burger_insper consultado '
        'tem garra fixa, sem os controladores exigidos pela coleta. Além disso, iluminação '
        'e resolução da câmera afetam a segmentação e a distância estimada, que devem '
        'ser calibradas para o equipamento usado.')
    add('Pose desatualizada interrompe a navegação e o segue-linha; câmera ou LiDAR '
        'desatualizados interrompem a aproximação. Ausência prolongada da linha, dos '
        'controladores da garra ou de sucesso no GoTo/coleta impede prosseguir. Esses limites não substituem '
        'detecção geral de colisão. A próxima validação integrada deve verificar os '
        'trechos livres, a aproximação e a permanência do robô e do objeto na região '
        'inicial após o recuo. Não foram medidos tempo total de missão, taxa de sucesso '
        'ou erro final de entrega nesta revisão.')
    heading('Referências técnicas')
    add('[1] Nav2. <link color="#17636b" href="https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/others/configuring_amcl/">AMCL — configuração e localização por partículas</link>. '
        '[2] OpenCV. <link color="#17636b" href="https://docs.opencv.org/4.8.0/d9/d61/tutorial_py_morphological_ops.html">Morphological Transformations</link>. '
        '[3] OpenCV. <link color="#17636b" href="https://docs.opencv.org/4.13.0/d5/d1f/calib3d_solvePnP.html">Perspective-n-Point pose computation</link>. '
        'Fontes consultadas para os conceitos; a descrição da implementação segue os arquivos '
        'do pacote na revisão indicada. Os nomes de arquivos no texto têm links para essa revisão.', 'ref')

    doc = SimpleDocTemplate(str(PDF), pagesize=A4, leftMargin=48, rightMargin=48,
                            topMargin=45, bottomMargin=46,
                            title='Relatório técnico — Missões 1 a 4',
                            author='Cauã Oliveira de Moraes Sarraf Ferri e João Victor Santos da Cruz',
                            subject='Navegação, visão, localização e coleta com ROS 2 e TurtleBot3')
    doc.build(story, onFirstPage=page_decoration, onLaterPages=page_decoration)
    print(PDF)


if __name__ == '__main__':
    main()
