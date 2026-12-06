#!/usr/bin/env python3
"""Host CLI. Hardware launch requires an explicit --armed flag and known IDs."""
import argparse
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import time
import hashlib

ROOT = Path(__file__).resolve().parent
TARGET = '/tmp/omx_dual_teleop'
CONTAINER = 'open_manipulator'
# 'all' acts in this order: the shared router must stay last.
UNITS = ['left', 'right', 'mock-left', 'mock-right',
         'left-follower', 'right-follower', 'mock-left-follower', 'mock-right-follower',
         'cameras', 'router']
ARM_UNITS = [u for u in UNITS if u not in ('cameras', 'router')]
HARDWARE_UNITS = [u for u in ARM_UNITS if not u.startswith('mock-')]
SOURCE = ('source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash; '
          'export ROS_DOMAIN_ID=30 RMW_IMPLEMENTATION=rmw_zenoh_cpp PYTHONDONTWRITEBYTECODE=1; ')


def arm_side(unit):
    return unit.removeprefix('mock-').removesuffix('-follower')


def roles_for(unit):
    return ['follower'] if unit.endswith('-follower') else ['leader', 'follower']


# Lists PIDs holding any given device open, read from /proc inside the robot container.
PORT_SCAN = (
    "import os,sys\n"
    "want={os.path.realpath(p) for p in sys.argv[1:]}\n"
    "for pid in filter(str.isdigit, os.listdir('/proc')):\n"
    "    try: fds=os.listdir(f'/proc/{pid}/fd')\n"
    "    except OSError: continue\n"
    "    for fd in fds:\n"
    "        try: target=os.readlink(f'/proc/{pid}/fd/{fd}')\n"
    "        except OSError: continue\n"
    "        if target in want: print(pid, target)\n"
)


def port_owners(ports):
    """Describe processes holding the serial ports open; empty when free.

    On the host, fuser sees every process. Inside a container (the Cyclo web
    control path) fuser is absent and /proc is per-container, so scan the robot
    container where every launch opens these ports. Host processes outside
    containers are then not visible.
    """
    if shutil.which('fuser'):
        busy = subprocess.run(['fuser', *ports], capture_output=True)
        return busy.stdout.decode().strip() if busy.returncode == 0 else ''
    scan = inside('python3', '-c', PORT_SCAN, *ports, capture=True)
    return scan.stdout.strip()


def run(*args, **kwargs):
    return subprocess.run(list(args), check=True, **kwargs)


def inside(*args, capture=False):
    return run('docker', 'exec', CONTAINER, *args, text=True, capture_output=capture)


def stage():
    # Unchanged sources are never recopied. Do not replace launch/config code
    # that is being used by an active robot or mock session.
    inside('mkdir', '-p', TARGET)
    for name in ['devices.json', 'dual.launch.py', 'cameras.launch.py', 'session.py',
                 'probe_serial.py', 'observe.py', 'camera_settings.py']:
        old = subprocess.run(['docker', 'exec', CONTAINER, 'sha256sum', f'{TARGET}/{name}'],
                             text=True, capture_output=True)
        digest = hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
        if old.returncode == 0 and old.stdout.split()[0] == digest:
            continue
        if name in ('devices.json', 'dual.launch.py', 'session.py'):
            camera_only = False
            if name == 'devices.json':
                old_cfg = subprocess.run(['docker', 'exec', CONTAINER, 'cat', f'{TARGET}/{name}'], text=True, capture_output=True)
                if old_cfg.returncode == 0:
                    previous = json.loads(old_cfg.stdout)
                    current = json.loads((ROOT / name).read_text())
                    camera_only = all(previous.get(k) == current.get(k) for k in ('pairs', 'mapping_confirmed'))
            for unit in ARM_UNITS:
                state = subprocess.run(['docker', 'exec', CONTAINER, 'python3', f'{TARGET}/session.py', 'status', unit],
                                       text=True, capture_output=True)
                if '"alive": true' in state.stdout and not camera_only:
                    raise SystemExit(f'Stop {unit} before replacing {name}')
        run('docker', 'cp', str(ROOT / name), f'{CONTAINER}:{TARGET}/{name}', stdout=subprocess.DEVNULL)


def session(action, unit):
    return inside('python3', f'{TARGET}/session.py', action, unit)


def router_ready():
    try:
        with socket.create_connection(('127.0.0.1', 7447), timeout=0.5):
            return True
    except OSError:
        return False


def start(unit):
    run('docker', 'exec', '-d', CONTAINER, 'bash', '-c', SOURCE +
        f'exec python3 -B {TARGET}/session.py run {unit}')
    time.sleep(0.6)
    session('status', unit)


def ensure_router():
    if not router_ready():
        start('router')
        for _ in range(30):
            if router_ready(): return
            time.sleep(0.2)
        raise SystemExit('Zenoh router failed. Inspect /tmp/omx_dual_teleop_state/router.log')


def device_check():
    cfg = json.loads((ROOT / 'devices.json').read_text())
    ports = []
    for side, pair in cfg['pairs'].items():
        for role, serial in pair.items():
            p = f'/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_{serial}-if00'
            ports.append(p)
            print(f'{side:5} {role:8} {p} -> {os.path.realpath(p)} exists={os.path.exists(p)}')
    if len(set(ports)) != 4:
        raise SystemExit('Duplicate robot serial mapping')
    for name, p in cfg['cameras'].items():
        print(f'{name} {p} -> {os.path.realpath(p)} exists={os.path.exists(p)}')
    print('ROS_DOMAIN_ID=30 RMW_IMPLEMENTATION=rmw_zenoh_cpp; router:', router_ready())
    subprocess.run(['fuser', '-v', *ports, *cfg['cameras'].values()])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['check', 'prepare', 'probe', 'start', 'stop', 'status', 'logs', 'observe', 'verify', 'collect'])
    parser.add_argument('unit', nargs='?',
                        choices=UNITS + ['both', 'mock-both', 'followers', 'mock-followers', 'all'])
    parser.add_argument('--armed', action='store_true', help='Physical safety preparation confirmed for this hardware start')
    parser.add_argument('--seconds', type=float, default=15)
    args = parser.parse_args()
    if args.action == 'check': device_check(); return
    if args.action == 'prepare': stage(); return
    if args.action == 'probe':
        stage()
        cfg = json.loads((ROOT / 'devices.json').read_text())
        paths = [f'/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_{s}-if00' for pair in cfg['pairs'].values() for s in pair.values()]
        busy = subprocess.run(['fuser', *paths], capture_output=True)
        if busy.returncode == 0:
            raise SystemExit('Serial ports busy: ' + busy.stdout.decode())
        output = inside('python3', '-B', f'{TARGET}/probe_serial.py', capture=True).stdout
        (ROOT / 'runtime').mkdir(exist_ok=True)
        (ROOT / 'runtime' / 'serial_probe.json').write_text(output)
        print(output); return
    if args.action == 'collect':
        (ROOT / 'runtime').mkdir(exist_ok=True)
        run('docker', 'cp', f'{CONTAINER}:/tmp/omx_dual_teleop_state', str(ROOT / 'runtime'))
        return
    if args.action in ('observe', 'verify'):
        result = inside('bash', '-c', SOURCE + f'python3 -B {TARGET}/observe.py --seconds {max(1, min(args.seconds, 120))}', capture=True)
        if args.action == 'observe':
            print(result.stdout); return
        from verify import validate
        report = json.loads(result.stdout)
        (ROOT / 'runtime').mkdir(exist_ok=True)
        path = ROOT / 'runtime' / f'verification_{time.time_ns()}.json'
        path.write_text(json.dumps(report, indent=2))
        errors = validate(report)
        print(path)
        for topic, row in report['topics'].items():
            print(f"{topic}: {row['fps']:.2f} Hz ({row['count']} messages)")
        print('\n'.join(errors) if errors else 'PASS: rates, cameras and command graph isolation; physical response still needs human confirmation')
        raise SystemExit(bool(errors))
    units = (['left', 'right'] if args.unit == 'both' else
             ['mock-left', 'mock-right'] if args.unit == 'mock-both' else
             ['left-follower', 'right-follower'] if args.unit == 'followers' else
             ['mock-left-follower', 'mock-right-follower'] if args.unit == 'mock-followers' else
             UNITS if args.unit in ('all', None) else [args.unit])
    if args.action == 'start':
        if args.unit in ('all', None): raise SystemExit('Choose a unit to start')
        for unit in units:
            state = inside('python3', f'{TARGET}/session.py', 'status', unit, capture=True).stdout
            if '"alive": true' in state: raise SystemExit(f'{unit} already running')
        if any(u in HARDWARE_UNITS for u in units):
            if not args.armed: raise SystemExit('Hardware start requires --armed after physical safety preparation')
            cfg = json.loads((ROOT / 'devices.json').read_text())
            if not cfg['mapping_confirmed']: raise SystemExit('L/R mapping is unconfirmed')
            for u in units:
                if u not in HARDWARE_UNITS: continue
                wanted = {role: cfg['pairs'][arm_side(u)][role] for role in roles_for(u)}
                ports = [f'/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_{s}-if00' for s in wanted.values()]
                if not all(os.path.exists(p) for p in ports): raise SystemExit('Missing serial device')
                owners = port_owners(ports)
                if owners: raise SystemExit('Serial ports busy: ' + owners)
                serial_args = [arg for s in wanted.values() for arg in ('--serial', s)]
                probe = inside('python3', '-B', f'{TARGET}/probe_serial.py', *serial_args, capture=True)
                found = json.loads(probe.stdout)
                for role, serial in wanted.items():
                    matches = [d for d in found if f'_{serial}-if00' in d['device']]
                    if len(matches) != 1 or matches[0].get('role') != role or any(m['error'] for m in matches[0].get('motors', [])):
                        raise SystemExit(f'PING role/health verification failed: {u} {role}')
        # One owner per arm side: refuse teleop/follower-only/mock overlap in a
        # namespace, even when hardware ports are free.
        for u in units:
            if u in ARM_UNITS:
                for other in ARM_UNITS:
                    if other == u or arm_side(other) != arm_side(u):
                        continue
                    state = inside('python3', f'{TARGET}/session.py', 'status', other, capture=True).stdout
                    if '"alive": true' in state: raise SystemExit(f'Stop {other} before starting {u}')
        ensure_router()
        if units == ['router']: return
        for unit in units: start(unit)
    elif args.action == 'stop':
        # Router is last; it is stopped only if this tool owns it.
        for unit in units: session('stop', unit)
    elif args.action == 'status':
        for unit in units: session('status', unit)
    elif args.action == 'logs':
        for unit in units:
            inside('tail', '-n', '45', f'/tmp/omx_dual_teleop_state/{unit}.log')


if __name__ == '__main__':
    main()
