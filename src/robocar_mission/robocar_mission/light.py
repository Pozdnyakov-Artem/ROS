"""Сигнал светофора по горящим пикселям выше горизонта."""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class LightConfig:
    top_fraction: float = 0.45
    min_saturation: int = 120
    min_value: int = 220
    min_pixels: int = 8
    red_hue: tuple = (0, 8, 170, 179)
    yellow_hue: tuple = (18, 35)
    green_hue: tuple = (55, 82)

    def validate(self):
        if not 0.05 <= self.top_fraction <= 1.0:
            raise ValueError('top_fraction вне [0.05, 1]')
        if self.min_pixels < 1:
            raise ValueError('min_pixels должен быть не меньше 1')
        for hue in (self.red_hue, self.yellow_hue, self.green_hue):
            if len(hue) % 2 or not all(0 <= h <= 179 for h in hue):
                raise ValueError('диапазоны тона задаются парами в 0..179')


def top_part(image, cfg):
    """Верхняя часть кадра, где ищется светофор."""
    return image[:max(1, int(cfg.top_fraction * image.shape[0]))]


def light_counts(top, cfg):
    """Число горящих пикселей каждого цвета в уже обрезанной верхней части кадра (BGR)."""
    hsv = cv2.cvtColor(top, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    lit = (s >= cfg.min_saturation) & (v >= cfg.min_value)
    counts = {}
    for name, hue in (('red', cfg.red_hue), ('yellow', cfg.yellow_hue),
                      ('green', cfg.green_hue)):
        mask = np.zeros_like(lit)
        for lo, hi in zip(hue[::2], hue[1::2]):
            mask |= (h >= lo) & (h <= hi)
        counts[name] = int(np.count_nonzero(lit & mask))
    return counts


def light_state(counts, cfg):
    """Зелёный только если его достаточно и он не слабее красного."""
    if counts['green'] >= cfg.min_pixels and counts['green'] > counts['red']:
        return 'green'
    if counts['red'] >= cfg.min_pixels:
        return 'red'
    if counts['yellow'] >= cfg.min_pixels:
        return 'yellow'
    return None
