#!/usr/bin/env python3
"""chorder.py: talk to a chorder S3 over its USB serial cable (for people and agents).

Everything a keyboard needs lives on the S3, so setting one up never needs a
firmware change: its profile (keymap, OSC target, sends) and its drawing for the
web page (layout). See AGENTS.md.

  python3 chorder.py list                    # keyboards and pages stored; 1 = plugged in now
  python3 chorder.py select <id>             # edit that profile (also: select default)
  python3 chorder.py dump                    # the edited profile: target, sends, keymap
  python3 chorder.py layout get              # its keyboard's drawing as layout JSON
  python3 chorder.py layout set file.json    # store a drawing (layout JSON, see AGENTS.md)
  python3 chorder.py keys [seconds]          # print the keys pressed on the plugged keyboard(s)
  python3 chorder.py cmd "<command>"         # any serial command, e.g. "name K585 - Choppa"

One program holds the serial port at a time: disconnect the web page (and stop
relay.py) first. Opening the port does not restart the S3.
"""
from __future__ import annotations

import glob
import json
import sys
import time

import serial  # pip install pyserial

BAUD = 115200
HID = {
    **{chr(ord('A') + i): 0x04 + i for i in range(26)},
    **{str((i + 1) % 10): 0x1e + i for i in range(10)},
    'ENTER': 0x28, 'ESC': 0x29, 'BSPC': 0x2a, 'TAB': 0x2b, 'SPACE': 0x2c, 'MINUS': 0x2d, 'EQUAL': 0x2e,
    'LBRC': 0x2f, 'RBRC': 0x30, 'BSLS': 0x31, 'SCLN': 0x33, 'QUOT': 0x34, 'GRV': 0x35, 'COMM': 0x36,
    'DOT': 0x37, 'SLSH': 0x38, 'CAPS': 0x39,
    **{f'F{i + 1}': 0x3a + i for i in range(12)},
    'INS': 0x49, 'HOME': 0x4a, 'PGUP': 0x4b, 'DEL': 0x4c, 'END': 0x4d, 'PGDN': 0x4e,
    'RIGHT': 0x4f, 'LEFT': 0x50, 'DOWN': 0x51, 'UP': 0x52,
    **{f'F{13 + i}': 0x68 + i for i in range(12)},
    'LCTL': 0xe0, 'LSFT': 0xe1, 'LALT': 0xe2, 'LGUI': 0xe3, 'RCTL': 0xe4, 'RSFT': 0xe5, 'RALT': 0xe6, 'RGUI': 0xe7,
}
NAME = {v: k for k, v in HID.items()}


def port_path() -> str:
    ports = sorted(glob.glob('/dev/cu.usbmodem*') + glob.glob('/dev/cu.wchusbserial*') + glob.glob('/dev/ttyACM*'))
    if not ports:
        sys.exit('no S3 serial port found (is the CH343 port plugged in?)')
    return ports[0]


def open_s3() -> serial.Serial:
    try:
        s = serial.Serial(port_path(), BAUD, timeout=0.05)
    except serial.SerialException as e:
        sys.exit(f'{e}\n(disconnect the web page or stop relay.py: one program holds the port)')
    time.sleep(0.2)
    s.reset_input_buffer()
    return s


def text_lines(raw: bytes) -> list[str]:
    """Log lines, with 0xA5 key frames and SLIP (wired OSC) packets taken out."""
    out, i, line = [], 0, bytearray()
    while i < len(raw):
        b = raw[i]
        if b == 0xA5 and i + 1 < len(raw) and 3 <= raw[i + 1] <= 64:
            i += 2 + raw[i + 1]
            continue
        if b == 0xC0:
            j = raw.find(b'\xc0', i + 1)
            i = len(raw) if j < 0 else j + 1
            continue
        if b == 0x0A:
            out.append(line.decode('ascii', 'replace').rstrip('\r'))
            line.clear()
        elif b >= 0x20 or b == 0x09:
            line.append(b)
        i += 1
    return out


def read_until(s: serial.Serial, done, timeout: float = 2.0) -> list[str]:
    buf, end = bytearray(), time.time() + timeout
    while time.time() < end:
        buf += s.read(4096)
        lines = text_lines(bytes(buf))
        if done(lines):
            return lines
    return text_lines(bytes(buf))


def command(s: serial.Serial, text: str) -> None:
    s.write(b'\xa8' + text.encode() + b'\n')


def run(s: serial.Serial, text: str, done=None, timeout: float = 1.5) -> list[str]:
    command(s, text)
    return read_until(s, done or (lambda ls: False), timeout)


def layout_get(s: serial.Serial) -> dict:
    lines = run(s, 'layout', lambda ls: 'layout end' in ls)
    head = next((l for l in lines if l.startswith('layout ') and l.count(' ') == 3), None)
    if not head:
        sys.exit('no layout reply (old firmware? flash it from the chorder page)')
    _, base, rot, _n = head.split()
    keys = []
    for l in lines:
        if not l.startswith('lk '):
            continue
        p = l.split(' ', 6)
        x, y, w, h = (float(v) for v in p[1:5])
        u = p[5]
        k = {'key': None if u == '-' else NAME.get(int(u, 16), f'0x{int(u, 16):02x}'), 'x': x, 'y': y}
        if w != 1: k['w'] = w
        if h != 1: k['h'] = h
        if len(p) > 6 and p[6]: k['label'] = p[6]
        keys.append(k)
    return {'keyboard': base, 'rotate': int(rot), 'keys': keys}


def layout_set(s: serial.Serial, doc: dict) -> None:
    keys = doc.get('keys') or []
    if not 1 <= len(keys) <= 128:
        sys.exit('a layout has 1 to 128 keys')
    rot = int(doc.get('rotate', 0))
    if rot not in (0, 90, 180, 270):
        sys.exit('rotate is 0, 90, 180 or 270 (counter-clockwise)')
    mx = min(float(k.get('x', 0)) for k in keys)
    my = min(float(k.get('y', 0)) for k in keys)
    lines = [f'layout begin {rot}']
    for i, k in enumerate(keys):
        name = k.get('key')
        if name in (None, ''):
            u = '-'
        else:
            n = str(name).strip().upper()
            code = int(n, 16) if n.startswith('0X') else HID.get(n)
            if code is None:
                sys.exit(f'key {i + 1}: unknown key name {name!r} (names: {", ".join(sorted(HID))}, or 0x.. for a raw usage)')
            u = f'{code:02x}'
        x, y = float(k.get('x', 0)) - mx, float(k.get('y', 0)) - my
        w, h = float(k.get('w', 1)), float(k.get('h', 1))
        label = str(k.get('label', ''))[:6].replace(' ', '')
        lines.append(f'layout key {x:g} {y:g} {w:g} {h:g} {u}{" " + label if label else ""}')
    lines.append('layout end')
    for i, line in enumerate(lines):
        command(s, line)
        if i % 6 == 5:
            time.sleep(0.02)  # let the S3's serial buffer drain
    reply = read_until(s, lambda ls: any(l.startswith('layout saved') for l in ls) and ls[-1:] == ['layout end'], 3)
    saved = next((l for l in reply if l.startswith('layout saved')), None)
    print(saved or '\n'.join(reply) or 'no reply from the S3')


def keys_watch(s: serial.Serial, seconds: float) -> None:
    print(f'press keys on the plugged keyboard ({seconds:g} s)…', flush=True)
    end, buf, prev = time.time() + seconds, bytearray(), {}
    while time.time() < end:
        buf += s.read(4096)
        while True:
            i = buf.find(b'\xa5')
            if i < 0:
                buf.clear()
                break
            if len(buf) < i + 2 or len(buf) < i + 2 + buf[i + 1]:
                del buf[:i]
                break
            n = buf[i + 1]
            frame = bytes(buf[i + 2:i + 2 + n])
            del buf[:i + 2 + n]
            if n < 10:
                continue
            src, r = (frame[0], frame[1]), frame[2:10]
            down = {0xe0 + b for b in range(8) if r[0] & (1 << b)} | {c for c in r[2:8] if c > 3}
            for u in sorted(down - prev.get(src, set())):
                print(f'{NAME.get(u, f"0x{u:02x}")}  (0x{u:02x}, keyboard {src[0]}.{src[1]})', flush=True)
            prev[src] = down


def main() -> None:
    a = sys.argv[1:]
    if not a or a[0] in ('-h', '--help'):
        print(__doc__)
        return
    s = open_s3()
    if a[0] == 'list':
        print('\n'.join(l for l in run(s, 'list', lambda ls: 'profiles end' in ls) if l.startswith(('prof', 'profiles'))))
    elif a[0] == 'select':
        print('\n'.join(l for l in run(s, f'select {a[1]}', timeout=1.0) if l.startswith(('profile', 'editing', 'no such'))))
    elif a[0] == 'dump':
        s.write(b'\xa7')
        print('\n'.join(l for l in read_until(s, lambda ls: any(l.startswith('keymap') for l in ls), 2)
                        if l.startswith(('profile', 'send', 'keymap'))))
    elif a[0] == 'layout' and a[1:2] == ['get']:
        print(json.dumps(layout_get(s), indent=1))
    elif a[0] == 'layout' and a[1:2] == ['set'] and len(a) > 2:
        layout_set(s, json.load(open(a[2])) if a[2] != '-' else json.load(sys.stdin))
    elif a[0] == 'keys':
        keys_watch(s, float(a[1]) if len(a) > 1 else 20)
    elif a[0] == 'cmd' and len(a) > 1:
        print('\n'.join(run(s, ' '.join(a[1:]), timeout=1.5)))
    else:
        print(__doc__)


if __name__ == '__main__':
    main()
