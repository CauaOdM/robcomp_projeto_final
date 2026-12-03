"""Leitura das tags da entrada (200) e da saída (100)."""

import math
import textwrap

import cv2
import numpy as np
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from robcomp_interfaces.msg import TaginfoArray
from sensor_msgs.msg import CompressedImage, Image


class DetectaPortais(Node):
    def __init__(self):
        super().__init__('detecta_portais_node')
        self.declare_parameter('id_entrada', 200)
        self.declare_parameter('id_saida', 100)
        self.declare_parameter('exibir_camera', True)
        self.declare_parameter('topico_imagem', '/camera/image_raw')
        self.declare_parameter('imagem_comprimida', False)
        self.declare_parameter('memoria_tag', 0.8)
        self.declare_parameter('confirmacoes_tag', 2)
        self.id_entrada = self.get_parameter('id_entrada').value
        self.id_saida = self.get_parameter('id_saida').value
        self.exibir_camera = self.get_parameter('exibir_camera').value
        self.topico_imagem = self.get_parameter('topico_imagem').value
        self.imagem_comprimida = self.get_parameter('imagem_comprimida').value
        self.memoria_tag = self.get_parameter('memoria_tag').value
        self.confirmacoes_tag = self.get_parameter('confirmacoes_tag').value
        self.bridge = CvBridge()
        self.imagem = None
        self.largura = None
        self.ultima_imagem = None
        self.ultima_tag = None
        self.tags = {}
        self.tempo_tags = {}
        self.contagem_tags = {}
        self.estado = 'aguardar'
        self.status = 'Aguardando sensores e Nav2'
        self.tag_sub = self.create_subscription(
            TaginfoArray, '/tag_list', self.tag_callback, qos_profile_sensor_data
        )
        self.criar_subscricao_imagem()
        self.timer_camera = self.create_timer(0.1, self.atualizar_janela)
        self.timer_fonte = self.create_timer(1.0, self.verificar_fonte)

    def criar_subscricao_imagem(self):
        self.image_sub = self.create_subscription(
            CompressedImage if self.imagem_comprimida else Image, self.topico_imagem,
            self.image_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.get_logger().info(f'Camera: aguardando {self.topico_imagem}.')

    def verificar_fonte(self):
        if self.ultima_imagem is not None and self.agora() - self.ultima_imagem <= 1.0:
            return
        # Um atraso não deve alternar entre raw/compressed e interromper a missão.
        if self.count_publishers(self.topico_imagem) > 0:
            return
        for topico, comprimida in (
            ('/camera/image_raw', False),
            ('/camera/image_raw/compressed', True),
        ):
            if topico != self.topico_imagem and self.count_publishers(topico) > 0:
                self.destroy_subscription(self.image_sub)
                self.topico_imagem = topico
                self.imagem_comprimida = comprimida
                self.criar_subscricao_imagem()
                return

    def agora(self):
        return self.get_clock().now().nanoseconds / 1e9

    def image_callback(self, msg):
        if self.imagem_comprimida:
            self.imagem = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')
        else:
            self.imagem = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        self.largura = self.imagem.shape[1]
        self.ultima_imagem = self.agora()
        # Atualiza a cada imagem recebida, mesmo enquanto a navegação aguarda dados.
        self.mostrar_camera()

    def tag_callback(self, msg):
        deteccoes = {
            tag.id: tag for tag in msg.tags
            if math.isfinite(tag.distance) and tag.distance > 0.0
            and math.isfinite(tag.center.x) and math.isfinite(tag.center.y)
        }
        agora = self.agora()
        for identificador, tag in deteccoes.items():
            if self.idade_tag(identificador) > self.memoria_tag:
                self.contagem_tags[identificador] = 0
            self.contagem_tags[identificador] = min(
                self.confirmacoes_tag, self.contagem_tags.get(identificador, 0) + 1
            )
            self.tags[identificador] = tag
            self.tempo_tags[identificador] = agora
        self.ultima_tag = agora

    def obter(self, identificador):
        if self.contagem_tags.get(identificador, 0) < self.confirmacoes_tag:
            return None
        return self.tags_atuais().get(identificador)

    def idade_tag(self, identificador):
        return self.agora() - self.tempo_tags.get(identificador, -math.inf)

    def tags_atuais(self):
        return {identificador: tag for identificador, tag in self.tags.items()
                if self.idade_tag(identificador) <= self.memoria_tag}

    def desenhar_tags(self, imagem):
        tags = self.tags_atuais()
        for tag in tags.values():
            if tag.id == self.id_entrada:
                nome, cor = 'ENTRADA', (255, 180, 0)
            elif tag.id == self.id_saida:
                nome, cor = 'SAIDA', (0, 255, 0)
            else:
                nome, cor = 'ALVO', (0, 255, 255)
            centro = (int(tag.center.x), int(tag.center.y))
            cv2.circle(imagem, centro, 8, cor, 2)
            texto = f'ID {tag.id} | {nome} | {tag.distance:.2f} m'
            if self.contagem_tags.get(tag.id, 0) < self.confirmacoes_tag:
                texto += ' | confirmando'
            elif self.idade_tag(tag.id) > 0.35:
                texto += ' | recuperando'
            largura_texto = cv2.getTextSize(texto, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 2)[0][0]
            x = max(0, min(centro[0] - largura_texto // 2, imagem.shape[1] - largura_texto))
            y = max(20, min(centro[1] - 15, imagem.shape[0] - 10))
            cv2.putText(imagem, texto, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, cor, 2)
        return 'Tags: ' + ', '.join(map(str, tags)) if tags else 'Nenhuma tag detectada'

    def atualizar_janela(self):
        # Mantém a janela responsiva durante uma interrupção da câmera.
        if self.ultima_imagem is None or self.agora() - self.ultima_imagem > 0.5:
            self.mostrar_camera()

    def mostrar_camera(self):
        if not self.exibir_camera:
            return
        recente = self.ultima_imagem is not None and self.agora() - self.ultima_imagem <= 1.0
        imagem = self.imagem.copy() if self.imagem is not None else np.zeros((480, 640, 3), dtype=np.uint8)
        if recente:
            tags = self.desenhar_tags(imagem)
        else:
            tags = 'Imagem desatualizada' if self.imagem is not None else 'Aguardando imagem'
        textos = (f'Estado: {self.estado} | {tags}', f'Camera: {self.topico_imagem}', self.status)
        largura_texto = max(20, (imagem.shape[1] - 20) // 9)
        linhas = [linha for texto in textos for linha in textwrap.wrap(texto, largura_texto)]
        altura, largura = imagem.shape[:2]
        painel = np.zeros((altura + 25 * len(linhas) + 10, largura, 3), dtype=np.uint8)
        painel[:altura] = imagem
        for indice, texto in enumerate(linhas):
            cv2.putText(painel, texto, (10, altura + 22 + 25 * indice),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        cv2.imshow('Projeto - Camera e AprilTags', painel)
        cv2.waitKey(1)

    def erro_horizontal(self, tag):
        if self.ultima_imagem is None or self.agora() - self.ultima_imagem > 1.0:
            return None
        centro = self.largura / 2.0
        return (centro - tag.center.x) / centro
