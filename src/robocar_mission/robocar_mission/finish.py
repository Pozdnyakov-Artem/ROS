"""Финиш: после шлагбаума доехать по полосе до бирюзовой зоны за стартом и встать."""

from dataclasses import dataclass
import math

import cv2
import numpy as np
from robocar_mission.mission import Station


@dataclass(frozen=True)
class FinishConfig:
    # бирюзовая зона «Разгон» начинается сразу за стартовым створом
    teal_hue: tuple = (78, 98)
    teal_min_saturation: int = 100
    teal_min_value: int = 60
    # низ кадра посередине: пол в 6-9 см перед камерой
    roi_top: float = 0.83
    roi_left: float = 0.3
    roi_right: float = 0.7
    teal_fraction: float = 0.6
    teal_frames: int = 2
    # с начала станции (робот под стрелой): раньше бирюзу видно только сбоку
    min_path: float = 1.2
    # от кадра с бирюзой под камерой до команды стоп
    stop_after: float = 0.35
    # зону не увидели — стоп через max_path от начала станции (ещё до зоны торможения)
    max_path: float = 3.4

    def validate(self):
        if len(self.teal_hue) != 2 or not 0 <= self.teal_hue[0] <= self.teal_hue[1] <= 179:
            raise ValueError('teal_hue — пара в 0..179')
        if not (0 <= self.roi_top < 1 and 0 <= self.roi_left < self.roi_right <= 1):
            raise ValueError('окно бирюзы вне кадра')
        if not 0 < self.teal_fraction <= 1 or self.teal_frames < 1:
            raise ValueError('teal_fraction вне (0, 1] или teal_frames < 1')
        values = (self.min_path, self.stop_after, self.max_path)
        if not all(math.isfinite(v) and v >= 0 for v in values) \
                or self.min_path >= self.max_path:
            raise ValueError('нужно 0 <= min_path < max_path, stop_after >= 0')


def teal_fraction(image, cfg):
    """Доля бирюзовых пикселей в нижней середине кадра (BGR)."""
    height, width = image.shape[:2]
    roi = image[int(cfg.roi_top * height):, int(cfg.roi_left * width):int(cfg.roi_right * width)]
    if roi.size == 0:
        return 0.0
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    teal = (hsv[..., 0] >= cfg.teal_hue[0]) & (hsv[..., 0] <= cfg.teal_hue[1]) \
        & (hsv[..., 1] >= cfg.teal_min_saturation) & (hsv[..., 2] >= cfg.teal_min_value)
    return float(np.count_nonzero(teal)) / teal.size


class FinishStation(Station):
    """Последняя станция: по полосе до финиша, стоп за створом, дальше стоим."""

    name = 'FINISH'
    Config = FinishConfig
    final = True

    def __init__(self, cfg):
        self.cfg = cfg
        self.start_path = None
        self.stop_path = None
        self.stamp = None
        self.teal = 0
        self.note = ''

    def should_start(self, obs):
        # следующая после шлагбаума: начинается сразу
        if self.start_path is None:
            self.start_path = obs.path
        return True

    def step(self, obs):
        cfg = self.cfg
        travelled = obs.path - self.start_path
        if self.stop_path is None and obs.image is not None and obs.image_stamp != self.stamp:
            self.stamp = obs.image_stamp
            seen = travelled >= cfg.min_path and teal_fraction(obs.image, cfg) >= cfg.teal_fraction
            self.teal = self.teal + 1 if seen else 0
            if self.teal >= cfg.teal_frames:
                self.stop_path = obs.path + cfg.stop_after
                self.note = f'бирюзовая зона через {travelled:.2f} м'
        if self.stop_path is None and travelled >= cfg.max_path:
            self.stop_path = obs.path
            self.note = f'зону не увидел, стоп через {travelled:.2f} м'
        if self.stop_path is not None and obs.path >= self.stop_path:
            return None
        if obs.lane_linear <= 0.0:
            return 0.0, 0.0
        return obs.lane_linear, obs.lane_angular
