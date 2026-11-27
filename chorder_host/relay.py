#!/usr/bin/env python3
"""relay.py: OSC from chorder_host over the USB serial cable → UDP on this computer.

A profile whose target host is `usb` (127.0.0.1) sends its OSC down the S3's
serial (CH343) port as SLIP frames: 0xC0, [port hi, port lo, OSC packet], 0xC0.
This forwards each one to 127.0.0.1:<port>, so apps that only listen on this
computer (Tide ULTRA, Artifact ULTRA) work with no WiFi at all.

The serial port has one owner: stop this while the brototype page is connected.

  python3 relay.py                 # finds the S3's port
  python3 relay.py /dev/cu.usbmodemXXXX --log
"""
from __future__ import annotations

import glob
import socket
import sys
import time

import serial  # pip install pyserial

BAUD = 115200
FRAME_HEAD, SLIP_END, SLIP_ESC = 0xA5, 0xC0, 0xDB


def find_port() -> str | None:
    ports = sorted(glob.glob('/dev/cu.usbmodem*') + glob.glob('/dev/cu.wchusbserial*') + glob.glob('/dev/ttyACM*'))
    return ports[0] if ports else None


def osc_address(packet: bytes) -> str:
    end = packet.find(b'\0')
    return packet[:end if end >= 0 else len(packet)].decode('ascii', 'replace')


def run(port: str, log: bool) -> None:
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s = serial.Serial(port, BAUD, timeout=0.05)
    print(f'relay: {port} → 127.0.0.1', flush=True)
    frame_left = -1   # >= 0 while skipping a 0xA5 key frame (-2: waiting for its length)
    slip: bytearray | None = None
    esc = False
    text = bytearray()
    while True:
        for b in s.read(4096):
            if frame_left == -2:
                frame_left = b if 3 <= b <= 64 else -1
                continue
            if frame_left > 0:
                frame_left -= 1
                if frame_left == 0:
                    frame_left = -1
                continue
            if slip is not None:
                if b == SLIP_END:
                    if len(slip) > 2:
                        dest = (slip[0] << 8) | slip[1]
                        udp.sendto(bytes(slip[2:]), ('127.0.0.1', dest))
                        if log:
                            print(f'→ :{dest} {osc_address(slip[2:])}', flush=True)
                    slip = None
                elif esc:
                    slip.append(0xC0 if b == 0xDC else 0xDB if b == 0xDD else b)
                    esc = False
                elif b == SLIP_ESC:
                    esc = True
                else:
                    slip.append(b)
                continue
            if b == FRAME_HEAD:
                frame_left = -2
            elif b == SLIP_END:
                slip, esc = bytearray(), False
            elif b == 0x0A:
                line = text.decode('ascii', 'replace').rstrip('\r')
                text.clear()
                if log and line and not line.startswith('osc usb:'):
                    print(f'   {line}', flush=True)
            elif b >= 0x20 or b in (0x09, 0x0D):
                text.append(b)


def main() -> None:
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    log = '--log' in sys.argv
    while True:
        port = args[0] if args else find_port()
        if not port:
            print('relay: no S3 serial port yet', flush=True)
            time.sleep(2)
            continue
        try:
            run(port, log)
        except (serial.SerialException, OSError) as e:
            print(f'relay: {e}; retrying', flush=True)
            time.sleep(2)


if __name__ == '__main__':
    main()
