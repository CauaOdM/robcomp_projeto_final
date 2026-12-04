"""Visão computacional (linha amarela, creepers HSV e associação com AprilTags)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Set, Tuple
import numpy as np

from projeto_final.core.config import VisionConfig

try:
    import cv2  # type: ignore
except ImportError:  # pragma: no cover - ambiente Windows sem OpenCV
    cv2 = None


@dataclass(frozen=True)
class TagObservation:
    tag_id: int
    cx: float
    cy: float
    distance: float


@dataclass(frozen=True)
class CreeperBlob:
    color: str
    cx: float
    cy: float
    area: float = 0.0


@dataclass(frozen=True)
class CreeperMatch:
    tag_id: int
    color: str
    cx: float
    cy: float
    tag_cx: float
    tag_cy: float
    distance: float


@dataclass(frozen=True)
class LineDetection:
    found: bool
    error: Optional[float] = None
    area: float = 0.0
    cx: Optional[float] = None
    cy: Optional[float] = None
    yellow_ratio: float = 0.0


def associate_tags_and_creepers(
    tags: Sequence[TagObservation],
    creepers: Sequence[CreeperBlob],
    image_width: int,
    max_dx_rel: float = 0.30,
    excluded_tag_ids: Iterable[int] = (100, 200),
) -> List[CreeperMatch]:
    """Associa AprilTags aos corpos coloridos de creepers logo abaixo da tag.

    Respeita a lógica validada nas APS 6 e APS 7:
    - O centro do corpo do creeper deve estar abaixo do centro da tag (cy > tag.cy).
    - Seleciona o corpo com menor distância horizontal |cx - tag.cx| <= max_dx_rel * largura.
    - Ignora tags de infraestrutura (ex.: entrada 200 e saída 100).
    """
    if image_width <= 0 or not tags or not creepers:
        return []

    excluded: Set[int] = set(int(tid) for tid in excluded_tag_ids)
    max_dx = max_dx_rel * float(image_width)

    # Gera pares válidos (tag, índice do creeper) e resolve associação 1-para-1
    # pela menor distância horizontal (evita que um AprilTag na parede reivindique
    # um creeper já associado a outra tag mais alinhada).
    candidate_pairs: List[Tuple[float, float, int, TagObservation, CreeperBlob]] = []
    for tag in tags:
        if tag.tag_id in excluded:
            continue
        for c_idx, creeper in enumerate(creepers):
            if creeper.cy <= tag.cy:
                continue
            dx = abs(creeper.cx - tag.cx)
            if dx > max_dx:
                continue
            dy = creeper.cy - tag.cy
            candidate_pairs.append((dx, dy, c_idx, tag, creeper))

    candidate_pairs.sort(key=lambda item: (item[0], item[1]))

    used_tags: Set[int] = set()
    used_creepers: Set[int] = set()
    matches: List[CreeperMatch] = []

    for _, _, c_idx, tag, creeper in candidate_pairs:
        if tag.tag_id in used_tags or c_idx in used_creepers:
            continue
        used_tags.add(tag.tag_id)
        used_creepers.add(c_idx)
        matches.append(
            CreeperMatch(
                tag_id=tag.tag_id,
                color=creeper.color,
                cx=creeper.cx,
                cy=creeper.cy,
                tag_cx=tag.cx,
                tag_cy=tag.cy,
                distance=float(tag.distance),
            )
        )

    return matches


def extract_hidden_tags(
    tags: Sequence[TagObservation],
    creeper_matches: Sequence[CreeperMatch],
    entry_tag_id: int = 200,
    exit_tag_id: int = 100,
    target_tag_id: Optional[int] = None,
    home_tag_id: int = 250,
) -> List[TagObservation]:
    """Filtra os AprilTags escondidos (Missões 7 e 9).

    Exclui explicitamente a tag de entrada (200), a tag de saída (100), a tag de
    entrega/início (250) e qualquer tag já associada a um creeper. Se `target_tag_id`
    for especificado, retorna apenas esse ID.
    """
    creeper_ids = {m.tag_id for m in creeper_matches}
    infra_ids = {entry_tag_id, exit_tag_id, home_tag_id}
    result: List[TagObservation] = []

    for tag in tags:
        if target_tag_id is not None:
            if tag.tag_id == target_tag_id:
                result.append(tag)
            continue
        if tag.tag_id in infra_ids or tag.tag_id in creeper_ids:
            continue
        result.append(tag)

    return result


def select_target_creeper(
    matches: Sequence[CreeperMatch],
    locked_id: Optional[int] = None,
    locked_color: Optional[str] = None,
    filter_id: Optional[int] = None,
    filter_color: Optional[str] = None,
) -> Optional[CreeperMatch]:
    """Seleciona o creeper alvo mantendo trava de ID/cor após aquisição."""
    filtered = list(matches)
    if filter_id is not None:
        filtered = [m for m in filtered if m.tag_id == filter_id]
    if filter_color is not None:
        filtered = [m for m in filtered if m.color == filter_color]

    if not filtered:
        return None

    if locked_id is not None:
        exact = [
            m for m in filtered
            if m.tag_id == locked_id and (locked_color is None or m.color == locked_color)
        ]
        if exact:
            return min(exact, key=lambda m: m.distance)
        return None

    return min(filtered, key=lambda m: m.distance)


def detect_yellow_line_bgr(
    bgr_image: np.ndarray,
    cfg: VisionConfig,
) -> Tuple[LineDetection, Optional[np.ndarray], Optional[np.ndarray]]:
    """Segmenta a linha amarela na porção inferior da imagem (baseado na APS 7)."""
    if cv2 is None:
        raise RuntimeError('OpenCV (cv2) não está instalado neste ambiente.')
    if bgr_image is None or bgr_image.size == 0:
        return (LineDetection(found=False), None, None)

    h, w = bgr_image.shape[:2]
    y0 = int(h * cfg.line_roi_y_start)
    roi = bgr_image[y0:, :]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

    mask = cv2.inRange(
        hsv,
        np.array(cfg.yellow_low, dtype=np.uint8),
        np.array(cfg.yellow_high, dtype=np.uint8),
    )
    if cfg.line_kernel > 1:
        kernel = np.ones((cfg.line_kernel, cfg.line_kernel), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    yellow_ratio = float(np.count_nonzero(mask)) / float(max(mask.size, 1))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return (LineDetection(found=False, yellow_ratio=yellow_ratio), roi, mask)

    largest = max(contours, key=cv2.contourArea)
    area = float(cv2.contourArea(largest))
    if area < cfg.line_min_area_px:
        return (LineDetection(found=False, area=area, yellow_ratio=yellow_ratio), roi, mask)

    moments = cv2.moments(largest)
    if moments['m00'] <= 0.0:
        return (LineDetection(found=False, area=area, yellow_ratio=yellow_ratio), roi, mask)

    cx = moments['m10'] / moments['m00']
    cy = moments['m01'] / moments['m00']
    half_w = w / 2.0
    error = (half_w - cx) / half_w

    return (
        LineDetection(
            found=True,
            error=float(error),
            area=area,
            cx=float(cx),
            cy=float(cy),
            yellow_ratio=yellow_ratio,
        ),
        roi,
        mask,
    )


def segment_creepers_bgr(bgr_image: np.ndarray, cfg: VisionConfig) -> List[CreeperBlob]:
    """Segmenta corpos coloridos de creepers (vermelho, verde, azul) conforme APS 6/7."""
    if cv2 is None:
        raise RuntimeError('OpenCV (cv2) não está instalado neste ambiente.')
    if bgr_image is None or bgr_image.size == 0:
        return []

    hsv = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2HSV)
    kernel = np.ones((cfg.creeper_kernel, cfg.creeper_kernel), np.uint8)
    min_area = cfg.creeper_min_area_rel * float(bgr_image.shape[0] * bgr_image.shape[1])
    blobs: List[CreeperBlob] = []

    for color, ranges in cfg.creeper_hsv.items():
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for low, high in ranges:
            mask |= cv2.inRange(
                hsv,
                np.array(low, dtype=np.uint8),
                np.array(high, dtype=np.uint8),
            )
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = float(cv2.contourArea(contour))
            if area < min_area:
                continue
            m = cv2.moments(contour)
            if m['m00'] <= 0.0:
                continue
            blobs.append(
                CreeperBlob(
                    color=color,
                    cx=float(m['m10'] / m['m00']),
                    cy=float(m['m01'] / m['m00']),
                    area=area,
                )
            )

    return blobs
