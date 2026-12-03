"""A imagem continua visível enquanto a missão aguarda a navegação."""

from types import SimpleNamespace

import cv2
from cv_bridge import CvBridge
import numpy as np
from sensor_msgs.msg import CompressedImage

from projeto_final.detecta_portais import DetectaPortais


def criar_camera(monkeypatch, comprimida=False):
    camera = DetectaPortais.__new__(DetectaPortais)
    camera.bridge = CvBridge()
    camera.imagem = None
    camera.imagem_comprimida = comprimida
    camera.topico_imagem = '/camera/image_raw/compressed' if comprimida else '/camera/image_raw'
    camera.ultima_imagem = camera.ultima_tag = None
    camera.tags = {}
    camera.tempo_tags, camera.contagem_tags = {}, {}
    camera.memoria_tag, camera.confirmacoes_tag = 0.8, 2
    camera.exibir_camera = True
    camera.estado = 'aguardar'
    camera.status = 'Aguardando /map_pose e Nav2'
    camera.agora = lambda: 10.0
    quadros = []
    monkeypatch.setattr(cv2, 'imshow', lambda nome, imagem: quadros.append(imagem.copy()))
    monkeypatch.setattr(cv2, 'waitKey', lambda atraso: -1)
    return camera, quadros


def test_imagem_raw_atualiza_a_janela_a_cada_quadro_sem_esperar_nav2(monkeypatch):
    camera, quadros = criar_camera(monkeypatch)
    for cor in ((20, 80, 140), (120, 60, 30)):
        imagem = np.full((240, 320, 3), cor, dtype=np.uint8)
        msg = camera.bridge.cv2_to_imgmsg(imagem, 'bgr8')
        # A exibição usa o recebimento da imagem, independentemente do relógio do robô.
        msg.header.stamp.sec = 1756225992
        camera.image_callback(msg)
        assert np.array_equal(quadros[-1][:240], imagem)
    assert len(quadros) == 2
    assert camera.largura == 320
    assert camera.ultima_imagem == 10.0
    assert camera.estado == 'aguardar'


def test_interrupcao_preserva_ultimo_quadro_e_bloqueia_controle_visual(monkeypatch):
    camera, quadros = criar_camera(monkeypatch)
    imagem = np.full((240, 320, 3), 130, dtype=np.uint8)
    camera.image_callback(camera.bridge.cv2_to_imgmsg(imagem, 'bgr8'))
    camera.agora = lambda: 12.0
    camera.atualizar_janela()
    assert np.array_equal(quadros[-1][:240], imagem)
    assert camera.erro_horizontal(SimpleNamespace(center=SimpleNamespace(x=160))) is None


def test_camera_comprimida_continua_suportada(monkeypatch):
    camera, quadros = criar_camera(monkeypatch, comprimida=True)
    imagem = np.full((240, 320, 3), 90, dtype=np.uint8)
    camera.image_callback(camera.bridge.cv2_to_compressed_imgmsg(imagem))
    assert quadros[-1].shape[1] == 320
    assert np.mean(quadros[-1][:240]) > 80


def test_selecao_de_fonte_troca_assinatura_quando_so_ha_compressed(monkeypatch):
    camera, _ = criar_camera(monkeypatch)
    antigas, novas = [], []
    camera.image_sub = 'raw'
    camera.count_publishers = lambda topico: int(topico.endswith('/compressed'))
    camera.destroy_subscription = antigas.append
    camera.create_subscription = lambda tipo, topico, callback, qos: novas.append((tipo, topico)) or 'compressed'
    camera.get_logger = lambda: SimpleNamespace(info=lambda texto: None)
    camera.verificar_fonte()
    assert antigas == ['raw']
    assert novas == [(CompressedImage, '/camera/image_raw/compressed')]
    assert camera.imagem_comprimida
    assert camera.topico_imagem == '/camera/image_raw/compressed'


def test_fluxo_ativo_nao_e_trocado(monkeypatch):
    camera, _ = criar_camera(monkeypatch)
    camera.ultima_imagem = 10.0
    camera.verificar_fonte()
    assert not camera.imagem_comprimida
    assert camera.topico_imagem == '/camera/image_raw'


def test_atraso_com_publisher_presente_nao_alterna_raw_e_compressed(monkeypatch):
    camera, _ = criar_camera(monkeypatch)
    camera.ultima_imagem = 8.0
    camera.count_publishers = lambda topico: 1
    destruicoes = []
    camera.destroy_subscription = destruicoes.append
    camera.verificar_fonte()
    assert not destruicoes
    assert camera.topico_imagem == '/camera/image_raw'
