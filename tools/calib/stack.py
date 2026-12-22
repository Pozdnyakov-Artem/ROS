"""Параметры стека из robocar.yaml (и файла калибровки поверх) как dataclass-конфиги детекторов."""

from dataclasses import fields
import os
import sys

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, 'src', 'robocar_mission'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'lane_controller'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'robocar_platform'))
from lane_controller.detector import DetectorConfig  # noqa: E402, I100
from robocar_mission.brake import BrakeConfig  # noqa: E402
from robocar_mission.finish import FinishConfig  # noqa: E402
from robocar_mission.gate import GateConfig  # noqa: E402
from robocar_mission.light import LightConfig  # noqa: E402
from robocar_mission.parking import ParkingConfig  # noqa: E402

DEFAULT_CONFIG = os.path.join(ROOT, 'src', 'robocar_bringup', 'config', 'robocar.yaml')
# группа параметров узла mission -> класс конфига
MISSION_GROUPS = {'light': LightConfig, 'parking': ParkingConfig, 'gate': GateConfig,
                  'finish': FinishConfig, 'brake': BrakeConfig}


def flatten(tree, prefix=''):
    """{'a': {'b': 1}} -> {'a.b': 1}: так ROS 2 читает вложенные параметры."""
    flat = {}
    for key, value in tree.items():
        name = f'{prefix}{key}'
        if isinstance(value, dict):
            flat.update(flatten(value, name + '.'))
        else:
            flat[name] = value
    return flat


def load_params(paths):
    """Параметры узлов из файлов в порядке перечисления: {узел: {имя: значение}}."""
    params = {}
    for path in paths:
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
        for node, body in data.items():
            values = (body or {}).get('ros__parameters', {})
            params.setdefault(node, {}).update(flatten(values))
    return params


def make(cls, values, prefix=''):
    """Конфиг cls из плоского словаря; списки — в кортежи, лишние ключи пропускаются."""
    kwargs = {}
    for f in fields(cls):
        key = prefix + f.name
        if key in values:
            value = values[key]
            kwargs[f.name] = tuple(value) if isinstance(value, list) else value
    cfg = cls(**kwargs)
    cfg.validate()
    return cfg


def configs(paths=(DEFAULT_CONFIG,)):
    """Конфиги детекторов: lane, light, parking, gate, finish, brake."""
    params = load_params(paths)
    mission = params.get('mission', {})
    out = {'lane': make(DetectorConfig, params.get('lane_controller', {}))}
    for name, cls in MISSION_GROUPS.items():
        out[name] = make(cls, mission, name + '.')
    return out
