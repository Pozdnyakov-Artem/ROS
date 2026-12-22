"""Каждый мотор отдельно, ступенями ШИМ, с показаниями обоих энкодеров (MAVLink, мимо ROS и EKF).

    MAVPORT=/dev/cu.usbmodemXXXX python3 motor_steps.py            # только состояние, без моторов
    MAVPORT=... python3 motor_steps.py go 1400 1550 1700           # по 2 с на ступень
Колёса вывешены, Safety горит постоянно. 1000 — 0 %, 1900 — 90 % заполнения.
"""
import struct
import sys
import time

import mavlink_usb as mav

mav.EXTRA.update({1: 124, 9000: 113})
mav.LEN.update({1: 43, 9000: 137})


def state(fd, sec):
    """Прочитать sec секунд: расстояния колёс, выходы MAIN, сообщения, Safety."""
    wheels, outs, safety_off = [], [], None
    for m, p in mav.read_msgs(fd, sec):
        if m == 9000:
            wheels.append(struct.unpack('<2d', p[8:24]))
        elif m == 36:
            outs.append(struct.unpack('<I8HB', p[:21])[1:9])
        elif m == 1:
            safety_off = bool(struct.unpack('<III', p[:12])[1] & 0x8000)
        elif m in (77, 253):
            text = p[1:51].split(b'\0')[0].decode(errors='replace') if m == 253 else None
            if m == 77 and struct.unpack('<HB', p[:3])[0] == 209 and p[2]:
                print('  тест мотора отклонён, код', p[2])
            if text:
                print('  ', text)
    return wheels, outs, safety_off


def main():
    fd = mav.open_port()
    for msgid in (1, 36, 9000):
        mav.command(fd, 511, float(msgid), 100000.0)
    wheels, outs, safety_off = state(fd, 1.5)
    print('Safety:', {True: 'снята (горит)', False: 'включена (мигает)', None: '?'}[safety_off],
          '| энкодеры л/п:', wheels[-1] if wheels else 'нет данных',
          '| MAIN1..4:', outs[-1][:4] if outs else 'нет данных')
    if sys.argv[1:2] != ['go']:
        return
    if not safety_off:
        sys.exit('Safety не снята — моторы не запускаю')
    for pwm in [float(v) for v in sys.argv[2:]] or [1400.0]:
        for motor, name, out in ((3, 'левый ', 0), (4, 'правый', 2)):
            start = wheels[-1] if wheels else (0.0, 0.0)
            mav.command(fd, 209, float(motor), 1.0, min(pwm, 1900.0), 2.0, 1.0)
            w, o, _ = state(fd, 2.6)
            wheels = w or wheels
            end = wheels[-1] if wheels else (0.0, 0.0)
            peak = max((x[out] for x in o), default=0)
            print(f'{name} ШИМ {pwm:.0f} (выход {peak}): левый энкодер {end[0] - start[0]:+.3f} м, '
                  f'правый {end[1] - start[1]:+.3f} м', flush=True)
            time.sleep(0.4)
    mav.command(fd, 400, 0.0)
    state(fd, 0.5)


if __name__ == '__main__':
    main()
