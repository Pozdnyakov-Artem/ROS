"""Выпрямление кадра: широкоугольный объектив -> камера без искажений, как в симуляторе."""

import cv2
import numpy as np


def rectify_maps(width, height, hfov, lens_f, lens_k):
    """Карты cv2.remap. Объектив: r = lens_f * (a + lens_k * a^3), a — угол от оси, рад."""
    # lens_f — в пикселях кадра шириной 640; центр объектива — в центре кадра
    focal = width / (2.0 * np.tan(hfov / 2.0))
    cx, cy = (width - 1) / 2.0, (height - 1) / 2.0
    u, v = np.meshgrid(np.arange(width), np.arange(height))
    x, y = (u - cx) / focal, (v - cy) / focal
    radius = np.hypot(x, y)
    angle = np.arctan(radius)
    scale = lens_f * width / 640.0 * (angle + lens_k * angle ** 3) / np.maximum(radius, 1e-9)
    return (x * scale + cx).astype(np.float32), (y * scale + cy).astype(np.float32)


def rectify(image, maps):
    # снизу у выпрямленного кадра есть строки, которых камера не видит: повторяем край
    return cv2.remap(image, maps[0], maps[1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
