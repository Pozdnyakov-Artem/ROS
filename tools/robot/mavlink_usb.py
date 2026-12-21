"""Сервисный MAVLink с Pixhawk по USB (кабель Micro-USB в USB Orange Pi), без pymavlink.

TELEM1 занят DDS, поэтому для диагностики привода — USB (/dev/ttyACM0).
    python3 mavlink_usb.py status                 # режим, Arm, STATUSTEXT за 3 с
    python3 mavlink_usb.py get NAME [NAME ...]    # прочитать параметры
    python3 mavlink_usb.py set NAME=VALUE ...     # записать (только Disarmed)
    python3 mavlink_usb.py outputs [секунд]       # SERVO_OUTPUT_RAW: что Pixhawk выдаёт на MAIN1..8
    python3 mavlink_usb.py motortest pct 30       # MAV_CMD_DO_MOTOR_TEST в процентах (с реле, MOT_THR_MAX)
    python3 mavlink_usb.py motortest pct -30      # то же назад (проверка реле направления)
    python3 mavlink_usb.py motortest pwm 1350     # прямой PWM на выход, мимо реле (если pct отклонён)
Колёса вывешены, Safety горит постоянно (для motortest).
"""
import glob
import os
import select
import struct
import sys
import termios
import time

EXTRA = {0: 50, 22: 220, 36: 222, 77: 143, 253: 83}
LEN = {0: 9, 22: 25, 36: 37, 77: 10, 253: 54}
buf = bytearray()
seq = 0


def open_port():
    ports = sorted(glob.glob('/dev/serial/by-id/*ArduPilot*') + glob.glob('/dev/ttyACM*'))
    if not ports:
        sys.exit('нет /dev/ttyACM*: кабель Micro-USB Pixhawk -> USB Orange Pi (с передачей данных)')
    fd = os.open(ports[0], os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    a[0] = 0
    a[1] = 0
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    a[3] = 0
    a[4] = a[5] = termios.B115200
    a[6][termios.VMIN] = 0
    a[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, a)
    termios.tcflush(fd, termios.TCIOFLUSH)
    print('порт', ports[0])
    return fd


def crc16(data, crc=0xFFFF):
    for b in data:
        t = (b ^ (crc & 0xFF)) & 0xFF
        t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc


def send(fd, msgid, payload, extra):
    global seq
    hdr = bytes([len(payload), seq & 0xFF, 255, 190, msgid])
    c = crc16(bytes([extra]), crc16(hdr + payload))
    os.write(fd, b'\xfe' + hdr + payload + struct.pack('<H', c))
    seq += 1


def command(fd, cmd, *params):
    p = list(params) + [0.0] * (7 - len(params))
    send(fd, 76, struct.pack('<7fHBBB', *p, cmd, 1, 1, 0), 152)


def read_msgs(fd, timeout):
    end = time.time() + timeout
    out = []
    while time.time() < end:
        r, _, _ = select.select([fd], [], [], 0.05)
        if r:
            try:
                buf.extend(os.read(fd, 4096))
            except (BlockingIOError, OSError):
                pass
        while buf:
            i = next((k for k, b in enumerate(buf) if b in (0xFD, 0xFE)), -1)
            if i < 0:
                buf.clear()
                break
            del buf[:i]
            v2 = buf[0] == 0xFD
            hl = 10 if v2 else 6
            if len(buf) < hl:
                break
            plen = buf[1]
            total = hl + plen + 2 + (13 if v2 and buf[2] & 1 else 0)
            if len(buf) < total:
                break
            msgid = (buf[7] | buf[8] << 8 | buf[9] << 16) if v2 else buf[5]
            if msgid in EXTRA:
                c = crc16(bytes([EXTRA[msgid]]), crc16(bytes(buf[1:hl + plen])))
                if c != struct.unpack('<H', bytes(buf[hl + plen:hl + plen + 2]))[0]:
                    del buf[:1]
                    continue
                out.append((msgid, bytes(buf[hl:hl + plen]).ljust(LEN[msgid], b'\0')))
            del buf[:total]
    return out


def show(msgs, outputs=False):
    for m, p in msgs:
        if m == 253:
            print('STATUSTEXT', p[1:51].split(b'\0')[0].decode(errors='replace'))
        elif m == 77:
            cmd, res = struct.unpack('<HB', p[:3])
            print(f'COMMAND_ACK {cmd}: {res} (0 — принято, 4 — отказ)')
        elif m == 36 and outputs:
            s = struct.unpack('<I8HB', p[:21])
            print('MAIN1..8:', ' '.join(str(v) for v in s[1:9]))


def param(fd, name):
    for _ in range(4):
        send(fd, 20, struct.pack('<hBB16s', -1, 1, 1, name.encode()), 214)
        for m, p in read_msgs(fd, 0.8):
            if m == 22:
                v, cnt, idx, pid, ptype = struct.unpack('<fHH16sB', p[:25])
                if pid.split(b'\0')[0].decode(errors='replace') == name:
                    return v, ptype
    return None


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    fd = open_port()
    msgs = read_msgs(fd, 2.0)
    hb = [p for m, p in msgs if m == 0]
    if hb:
        cm, typ, ap, bm, st, mv = struct.unpack('<IBBBBB', hb[-1][:9])
        print(f'HEARTBEAT: mode={cm} armed={bool(bm & 128)} status={st}')
    else:
        print('нет HEARTBEAT')
    what = sys.argv[1]
    if what == 'status':
        show(read_msgs(fd, 3.0))
    elif what == 'get':
        for name in sys.argv[2:]:
            r = param(fd, name)
            print(f'{name:18s} {"нет такого параметра" if r is None else r[0]}')
    elif what == 'set':
        for kv in sys.argv[2:]:
            name, value = kv.split('=')
            cur = param(fd, name)
            if cur is None:
                print(f'{name:18s} нет такого параметра')
                continue
            send(fd, 23, struct.pack('<fBB16sB', float(value), 1, 1, name.encode(), cur[1]), 168)
            new = param(fd, name)
            print(f'{name:18s} {cur[0]} -> {new[0] if new else "?"}')
    elif what == 'outputs':
        # SERVO_OUTPUT_RAW 5 раз в секунду
        command(fd, 511, 36.0, 200000.0)
        show(read_msgs(fd, float(sys.argv[2]) if len(sys.argv) > 2 else 10.0), outputs=True)
    elif what == 'motortest':
        # тип 0 — проценты (через реле направления и MOT_THR_MAX; Rover может потребовать
        # калибровку RC), тип 1 — прямой PWM без проверки RC: 1000 — 0 %, 1900 — 90 % заполнения
        kind = sys.argv[2] if len(sys.argv) > 2 else 'pct'
        if kind == 'pwm':
            ttype, value = 1.0, float(sys.argv[3]) if len(sys.argv) > 3 else 1350.0
        else:
            ttype, value = 0.0, float(sys.argv[3]) if len(sys.argv) > 3 else 30.0
        command(fd, 511, 36.0, 200000.0)
        # Rover: 3 — левый привод (ThrottleLeft), 4 — правый (ThrottleRight)
        for motor, name in ((3, 'левый'), (4, 'правый')):
            print(f'--- {name} мотор, {kind} {value:.0f} на 2 с')
            command(fd, 209, float(motor), ttype, value, 2.0, 1.0)
            show(read_msgs(fd, 3.0), outputs=True)
    else:
        sys.exit(__doc__)
    os.close(fd)


if __name__ == '__main__':
    main()
