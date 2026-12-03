"""Escolha de destinos no mapa construído durante a exploração."""

import copy
import math
from collections import deque

import cv2
import numpy as np


def yaw_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class Fronteiras:
    def __init__(self, mapa, raio_robo=0.18, distancia_preferida=0.6):
        self.mapa = copy.deepcopy(mapa)
        self.info = self.mapa.info
        self.resolucao = self.info.resolution
        self.yaw = yaw_quaternion(self.info.origin.orientation)
        self.grade = np.array(mapa.data, dtype=np.int16).reshape(
            self.info.height, self.info.width
        )
        self.raio_robo = raio_robo
        self.distancia_preferida = distancia_preferida
        self.entrada = None
        self.motivo_sem_alvo = None
        self.inicio_acessivel = False

    def mundo_para_celula(self, x, y):
        dx = x - self.info.origin.position.x
        dy = y - self.info.origin.position.y
        coluna = (dx * math.cos(self.yaw) + dy * math.sin(self.yaw))
        linha = (-dx * math.sin(self.yaw) + dy * math.cos(self.yaw))
        return math.floor(linha / self.resolucao), math.floor(coluna / self.resolucao)

    def celula_para_mundo(self, linha, coluna):
        x = (coluna + 0.5) * self.resolucao
        y = (linha + 0.5) * self.resolucao
        return (
            self.info.origin.position.x + x * math.cos(self.yaw) - y * math.sin(self.yaw),
            self.info.origin.position.y + x * math.sin(self.yaw) + y * math.cos(self.yaw),
        )

    def fechar_entrada(self, entrada, largura, recuo=0.4):
        """Barreira local atrás da pose inicial, que deve apontar para dentro."""
        self.entrada = entrada
        linhas, colunas = np.indices(self.grade.shape)
        x, y = self.celula_para_mundo(linhas, colunas)
        dx, dy = x - entrada[0], y - entrada[1]
        longitudinal = dx * math.cos(entrada[2]) + dy * math.sin(entrada[2])
        lateral = -dx * math.sin(entrada[2]) + dy * math.cos(entrada[2])
        parede = (
            (np.abs(longitudinal + recuo) <= max(0.075, self.resolucao))
            & (np.abs(lateral) <= largura / 2.0)
        )
        self.grade[parede] = 100
        self.mapa.data = self.grade.ravel().tolist()

    def distancias(self, navegavel, inicio):
        """BFS em espaço livre: a distância respeita paredes e becos."""
        distancias = np.full(self.grade.shape, -1, dtype=np.int32)
        linha, coluna = inicio
        if not (0 <= linha < self.info.height and 0 <= coluna < self.info.width):
            return distancias
        if not navegavel[linha, coluna]:
            return distancias

        fila = deque([inicio])
        distancias[inicio] = 0
        while fila:
            linha, coluna = fila.popleft()
            for dl, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                l, c = linha + dl, coluna + dc
                if (0 <= l < self.info.height and 0 <= c < self.info.width
                        and navegavel[l, c] and distancias[l, c] < 0):
                    distancias[l, c] = distancias[linha, coluna] + 1
                    fila.append((l, c))
        return distancias

    def fechar_saida(self, observacao, distancia, largura):
        """Limita a exploração ao lado interno de um portal visto de frente."""
        linhas, colunas = np.indices(self.grade.shape)
        x, y = self.celula_para_mundo(linhas, colunas)
        dx, dy = x - observacao[0], y - observacao[1]
        longitudinal = dx * math.cos(observacao[2]) + dy * math.sin(observacao[2])
        lateral = -dx * math.sin(observacao[2]) + dy * math.cos(observacao[2])
        parede = ((np.abs(longitudinal - distancia - 0.2) <= max(0.075, self.resolucao))
                  & (np.abs(lateral) <= largura / 2.0))
        self.grade[parede] = 100
        self.mapa.data = self.grade.ravel().tolist()

    def escolher(self, pose, ignorados=(), visitados=(), folga_atual=None):
        """Retorna (x, y, yaw) em área livre próxima de uma fronteira acessível."""
        self.motivo_sem_alvo = None
        self.inicio_acessivel = False
        livre = (self.grade >= 0) & (self.grade < 50)
        # Desconhecido e bordas também limitam o espaço para o corpo do robô.
        borda = np.pad(livre.astype(np.uint8), 1)
        folga = cv2.distanceTransform(borda, cv2.DIST_L2, 5)[1:-1, 1:-1]
        margem_celula = self.resolucao * math.sqrt(2.0) / 2.0
        navegavel = folga * self.resolucao > self.raio_robo + margem_celula
        inicio = self.mundo_para_celula(*pose[:2])
        inicio = self.inicio_navegavel(navegavel, livre, inicio, folga_atual)
        if inicio is None:
            self.motivo_sem_alvo = 'Posicao atual sem passagem segura no mapa; confira a folga e o raio do robo.'
            return None
        self.inicio_acessivel = True
        distancias = self.distancias(navegavel, inicio)
        alcancavel = (distancias * self.resolucao >= 0.25) & navegavel
        linhas, colunas = np.indices(self.grade.shape)
        xs, ys = self.celula_para_mundo(linhas, colunas)
        alcancavel &= np.hypot(xs - pose[0], ys - pose[1]) >= 0.25
        for x, y in ignorados:
            alcancavel &= np.hypot(xs - x, ys - y) > 0.3
        for x, y in visitados:
            # Evita repetir destinos; esses lugares continuam disponíveis para passagem.
            alcancavel &= np.hypot(xs - x, ys - y) > 0.4

        desconhecido = (self.grade < 0).astype(np.uint8)
        vizinhos = cv2.dilate(desconhecido, np.ones((3, 3), np.uint8))
        fronteira = (livre & (vizinhos > 0)).astype(np.uint8)
        if self.entrada is not None:
            dx, dy = xs - self.entrada[0], ys - self.entrada[1]
            longitudinal = dx * math.cos(self.entrada[2]) + dy * math.sin(self.entrada[2])
            # Não explora de novo a borda desconhecida imediatamente atrás da entrada.
            regiao_entrada = (np.hypot(dx, dy) < 0.7) & (longitudinal < 0.15)
            fronteira[regiao_entrada] = 0
            desconhecido = desconhecido.copy()
            desconhecido[regiao_entrada] = 0
        janela = 2 * math.ceil(0.5 / self.resolucao) + 1
        ganho = cv2.boxFilter(desconhecido.astype(np.float32), -1, (janela, janela),
                             normalize=False, borderType=cv2.BORDER_CONSTANT) * self.resolucao ** 2
        quantidade, rotulos, areas, _ = cv2.connectedComponentsWithStats(fronteira)
        raio = math.ceil((self.raio_robo + 0.15) / self.resolucao)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * raio + 1, 2 * raio + 1))
        melhor, melhor_pontuacao = None, (False, -math.inf)
        for grupo in range(1, quantidade):
            if areas[grupo, cv2.CC_STAT_AREA] * self.resolucao < 0.15:
                continue
            proximos = cv2.dilate((rotulos == grupo).astype(np.uint8), kernel) > 0
            candidatos = np.argwhere(proximos & alcancavel)
            if not len(candidatos):
                continue
            ls, cs = candidatos[:, 0], candidatos[:, 1]
            afastamento = np.hypot(xs[ls, cs] - pose[0], ys[ls, cs] - pose[1])
            distantes = afastamento >= self.distancia_preferida
            prefere_avanco = bool(np.any(distantes))
            if prefere_avanco:
                candidatos = candidatos[distantes]
                ls, cs = candidatos[:, 0], candidatos[:, 1]
            # Combina área ainda desconhecida e distância de percurso no espaço livre.
            utilidades = ganho[ls, cs] / (0.5 + distancias[ls, cs] * self.resolucao)
            indice = int(np.argmax(utilidades))
            l, c = candidatos[indice]
            pontuacao = (prefere_avanco, float(utilidades[indice]))
            if pontuacao > melhor_pontuacao:
                x, y = self.celula_para_mundo(l, c)
                # Chega olhando na direção do deslocamento, sem um giro de retorno ao final.
                melhor = (float(x), float(y), math.atan2(y - pose[1], x - pose[0]))
                melhor_pontuacao = pontuacao
        if melhor is None:
            self.motivo_sem_alvo = 'Sem fronteira acessivel nesta atualizacao do mapa; aguardando novas observacoes.'
        return melhor

    def inicio_navegavel(self, navegavel, livre, inicio, folga_atual=None):
        """Permite sair da borda desconhecida por um trecho curto já observado.

        O corpo do robô pode sobrepor o desconhecido na posição inicial. Nesse
        caso, busca uma célula com folga em até 30 cm, ligada por espaço livre.
        A distância às paredes continua sendo respeitada em todo o trecho.
        """
        l, c = inicio
        if not (0 <= l < self.info.height and 0 <= c < self.info.width):
            return None
        if navegavel[inicio]:
            return inicio
        sem_parede = (self.grade < 50).astype(np.uint8)
        folga = cv2.distanceTransform(np.pad(sem_parede, 1), cv2.DIST_L2, 5)[1:-1, 1:-1]
        # A partida pode estar dentro da margem extra de rasterização. O corpo
        # ainda precisa caber em todo o trecho curto até uma célula com folga.
        margem = self.raio_robo
        if folga_atual is not None and folga_atual > self.raio_robo:
            # O laser confirma que o corpo cabe. Permite sair da inflação da
            # grade sem se aproximar mais da parede, sempre por centros livres.
            margem = min(margem, float(folga[l, c] * self.resolucao))
        longe_das_paredes = folga * self.resolucao >= margem
        candidatos = np.argwhere(navegavel)
        distancias = np.hypot(candidatos[:, 0] - l, candidatos[:, 1] - c)
        for indice in np.argsort(distancias):
            if distancias[indice] * self.resolucao > 0.30:
                break
            ll, cc = candidatos[indice]
            passos = max(abs(ll - l), abs(cc - c)) + 1
            linhas = np.rint(np.linspace(l, ll, passos)).astype(int)
            colunas = np.rint(np.linspace(c, cc, passos)).astype(int)
            if np.all(livre[linhas, colunas] & longe_das_paredes[linhas, colunas]):
                return int(ll), int(cc)
        return None
