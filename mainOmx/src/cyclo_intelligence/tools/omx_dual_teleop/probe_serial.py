#!/usr/bin/env python3
"""Bounded DYNAMIXEL Protocol 2 PING only. Never WRITE, torque, reboot or reset.

Uses Linux termios at the baud rate in the existing OMX xacro (1 Mbps).
The only transmitted instruction is 0x01. Does not run a hardware plugin.
"""
import fcntl
import argparse
import glob
import json
import os
import select
import shutil
import subprocess
import termios
import time


def crc(data):
    value = 0
    for byte in data:
        value ^= byte << 8
        for _ in range(8):
            value = ((value << 1) ^ (0x8005 if value & 0x8000 else 0)) & 0xFFFF
    return value


def ping(fd, motor_id):
    packet = bytes([255, 255, 253, 0, motor_id, 3, 0, 1])
    packet += crc(packet).to_bytes(2, 'little')
    termios.tcflush(fd, termios.TCIFLUSH)
    os.write(fd, packet)
    data = b''
    until = time.monotonic() + 0.08
    while time.monotonic() < until:
        if select.select([fd], [], [], max(0, until - time.monotonic()))[0]:
            data += os.read(fd, 1024)
            start = data.find(b'\xff\xff\xfd\x00')
            if start >= 0 and len(data) >= start + 7:
                data = data[start:]
                size = 7 + int.from_bytes(data[5:7], 'little')
                if len(data) >= size:
                    p = data[:size]
                    if p[4] == motor_id and crc(p[:-2]) == int.from_bytes(p[-2:], 'little') and p[7] == 0x55:
                        return {'id': motor_id, 'model': int.from_bytes(p[9:11], 'little'),
                                'firmware': p[11], 'error': p[8]}
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--serial', action='append', default=[], help='Limit PING to these OpenRB serial IDs')
    args = parser.parse_args()
    result = []
    for path in sorted(glob.glob('/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_*-if00')):
        if args.serial and not any(f'_{s}-if00' in path for s in args.serial):
            continue
        item = {'device': path, 'resolved': os.path.realpath(path)}
        # Refuse any port already held by another process. Root execution is recommended.
        owners = []
        if shutil.which('fuser'):
            busy = subprocess.run(['fuser', path], capture_output=True)
            if busy.returncode == 0:
                owners = busy.stdout.decode().split()
        else:
            for procfd in glob.glob('/proc/[0-9]*/fd/*'):
                try:
                    if os.path.realpath(procfd) == item['resolved']:
                        owners.append(procfd.split('/')[2])
                except OSError:
                    pass
        if owners:
            item['error'] = 'PORT_BUSY: ' + ','.join(owners)
            result.append(item)
            continue
        fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        saved = termios.tcgetattr(fd)
        try:
            fcntl.ioctl(fd, termios.TIOCEXCL)
            attr = termios.tcgetattr(fd)
            attr[0] = attr[1] = attr[3] = 0
            attr[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attr[4] = attr[5] = termios.B1000000
            attr[6][termios.VMIN] = 0
            attr[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attr)
            motors = [reply for mid in [*range(1, 7), *range(11, 17)]
                      if (reply := ping(fd, mid)) is not None]
            ids = {m['id'] for m in motors}
            item['motors'] = motors
            item['role'] = ('leader' if ids == set(range(1, 7)) else
                            'follower' if ids == set(range(11, 17)) else 'UNCONFIRMED')
        finally:
            termios.tcsetattr(fd, termios.TCSANOW, saved)
            fcntl.ioctl(fd, termios.TIOCNXCL)
            os.close(fd)
        result.append(item)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
