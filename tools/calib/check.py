"""Какие детекторы стека срабатывают на кадрах с данными порогами (robocar.yaml + calib.yaml).

    python3 tools/calib/check.py ~/calib/frames --calib ~/calib/fit/calib.yaml --out ~/calib/check
Кадры track_capture.sh сняты мимо узла камеры и не выпрямлены: для них --raw.
"""

import argparse
import csv
import math
import os
import re

import cv2
import stack

import frames as frames_module  # noqa: I100
import labels as labels_module
from lane_controller.detector import detect  # noqa: I100
import preview
from robocar_mission import brake, finish, gate, light, parking
from robocar_platform.lens import rectify, rectify_maps

COLUMNS = ('lane', 'lamps', 'parking', 'stop_line', 'boom', 'checker', 'zone', 'brake')


def place(name):
    """Место съёмки по имени кадра: всё до номера кадра и времени записи."""
    stem = os.path.splitext(name)[0]
    stem = re.sub(r'_\d+$', '', stem)
    return re.sub(r'^\d{6}_', '', stem) or stem


def run_frame(image, cfg):
    """Результаты детекторов на одном кадре (словарь коротких строк и значений)."""
    res = {}
    lane = detect(image, cfg['lane'])
    if lane.error is None:
        res['lane'] = 'none'
    else:
        res['lane'] = f'{lane.mode} {lane.error:+.2f}'
    lamps = light.find_lamps(image, cfg['light'])
    res['lamps'] = ' '.join(f'{lamp.color[0].upper()}({lamp.x:.0f},{lamp.y:.0f},{lamp.area})'
                            for lamp in lamps)
    pc = cfg['parking']
    edge = parking.near_edge(parking.blue_mask(image, pc), pc)
    if edge is None:
        res['parking'] = ''
    else:
        share = parking.gap_light(parking.light_mask(image, pc), edge, pc)
        start = pc.edge_distance[0] <= edge.distance <= pc.edge_distance[1] \
            and abs(edge.angle) <= pc.edge_angle and share is not None and share <= pc.gap_light
        light_text = 'нет' if share is None else f'{share:.2f}'
        res['parking'] = (f'край {edge.distance:.2f} м {math.degrees(edge.angle):+.0f} гр, '
                          f'светлый пол {light_text}' + (' СТАРТ' if start else ''))
    gc = cfg['gate']
    line = gate.stop_line_distance(image, gc)
    res['stop_line'] = '' if line is None else f'{line:.2f} м'
    view = gate.boom_pixels(image, gc)
    down, up = view.down, view.up
    state = gate.boom_state(view, gc)
    res['boom'] = f'{state or "-"} ({down}/{up})' if (down or up) else ''
    fc = cfg['finish']
    near = finish.checker_distance(image, fc)
    res['checker'] = '' if near is None else f'{near:.2f} м'
    share = finish.zone_fraction(image, fc)
    res['zone'] = f'{share:.2f}' + (' ДА' if share >= fc.zone_fraction else '') if share else ''
    near, far = brake.zone_edges(image, cfg['brake'])
    res['brake'] = '' if near is None and far is None else \
        ' '.join('-' if d is None else f'{d:.2f}' for d in (near, far)) + ' м'
    return res, lamps


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('frames', help='папка кадров (frames.py) или bag')
    parser.add_argument('--config', default=stack.DEFAULT_CONFIG, help='robocar.yaml')
    parser.add_argument('--calib', nargs='+', default=[], help='файлы параметров поверх config')
    parser.add_argument('--raw', action='store_true', help='выпрямить кадры (camera.lens_* из calib)')
    parser.add_argument('--labels', help='разметка: рамки на превью')
    parser.add_argument('--out', help='папка для таблицы и превью')
    parser.add_argument('--every', type=int, default=1, help='каждый N-й кадр')
    args = parser.parse_args()
    cfg = stack.configs([args.config] + args.calib)
    lens = stack.load_params(args.calib).get('camera', {}) if args.raw else None
    boxes = labels_module.load(args.labels)[0] if args.labels else {}
    if frames_module.is_bag(args.frames):
        bag = os.path.basename(os.path.normpath(args.frames))
        items = frames_module.bag_frames(args.frames, None, args.every)
        source = ((f'{bag}_{i:05d}.png', stamp, image) for i, stamp, image, _ in items)
    else:
        source = (item for k, item in enumerate(frames_module.folder_frames(args.frames))
                  if k % args.every == 0)
    if args.out:
        os.makedirs(os.path.join(args.out, 'frames'), exist_ok=True)
    rows, groups = [], {}
    # светофор по порядку кадров каждого места: где был бы старт (3 зелёных подряд)
    starts = {}
    for name, stamp, image in source:
        if lens:
            image = rectify(image, rectify_maps(image.shape[1], image.shape[0],
                                                cfg['lane'].camera_hfov, lens['lens_f'],
                                                lens['lens_k']))
        res, lamps = run_frame(image, cfg)
        rows.append(dict(name=name, **res))
        key = place(name)
        groups.setdefault(key, []).append(name)
        tracker = starts.setdefault(key, [light.LightTracker(cfg['light']), 0, None, False])
        state = tracker[0].update(lamps, stamp, image.shape[1])
        tracker[1] = tracker[1] + 1 if state == 'green' else 0
        tracker[3] = tracker[3] or bool(lamps)
        if tracker[1] >= 3 and tracker[2] is None:
            tracker[2] = name
        if args.out:
            notes = {1: [res['lane']], 2: [res['lamps']], 3: [res['parking']],
                     4: [f'line {res["stop_line"]}', f'boom {res["boom"]}'],
                     5: [f'checker {res["checker"]}', f'zone {res["zone"]}',
                         f'brake {res["brake"]}']}
            notes = {k: [v.replace('край', 'edge').replace('светлый пол', 'floor')
                         .replace('СТАРТ', 'START').replace('ДА', 'YES').replace('нет', '-')
                         .replace(' м', 'm').replace(' гр', 'deg') for v in vals]
                     for k, vals in notes.items()}
            tile = preview.mosaic(image, cfg, boxes.get(name), notes, lamps)
            cv2.imwrite(os.path.join(args.out, 'frames', os.path.splitext(name)[0] + '.jpg'),
                        tile, [cv2.IMWRITE_JPEG_QUALITY, 85])
    if not rows:
        raise SystemExit('нет кадров')
    if args.out:
        with open(os.path.join(args.out, 'check.csv'), 'w', encoding='utf-8', newline='') as f:
            writer = csv.DictWriter(f, ('name',) + COLUMNS)
            writer.writeheader()
            writer.writerows(rows)
    # сводка по местам: сколько кадров, на скольких сработал каждый детектор
    print(f'{"место":24s} {"кадров":>6s}  полоса(пара/одна/нет)  лампы(К/Ж/З)  '
          'парковка(край/старт)  стоп-линия  стрела(закр/откр)  клетки  зона  торможение')
    by_name = {row['name']: row for row in rows}
    for key, items in groups.items():
        part = [by_name[name] for name in items]
        lane = [sum(r['lane'].startswith(m) for r in part) for m in ('pair', 'left', 'none')]
        lane[1] += sum(r['lane'].startswith('right') for r in part)
        lamps = [sum(f'{c}(' in r['lamps'] for r in part) for c in 'RYG']
        park = (sum(bool(r['parking']) for r in part), sum('СТАРТ' in r['parking'] for r in part))
        boom = [sum(r['boom'].startswith(s) for r in part) for s in ('closed', 'open')]
        print(f'{key:24s} {len(part):6d}  {lane[0]:5d}/{lane[1]}/{lane[2]:<10d}'
              f'  {lamps[0]}/{lamps[1]}/{lamps[2]:<8d}  {park[0]}/{park[1]:<17d}'
              f'  {sum(bool(r["stop_line"]) for r in part):<10d}  {boom[0]}/{boom[1]:<14d}'
              f'  {sum(bool(r["checker"]) for r in part):<6d}  '
              f'{sum("ДА" in r["zone"] for r in part):<4d}  {sum(bool(r["brake"]) for r in part)}')
    for key, (_, _, start, seen) in starts.items():
        if seen:
            print(f'{key}: светофор — ' + (f'старт на кадре {start}' if start else 'старта нет'))
    if args.out:
        print(f'таблица: {os.path.join(args.out, "check.csv")}, превью: '
              f'{os.path.join(args.out, "frames")}')


if __name__ == '__main__':
    main()
