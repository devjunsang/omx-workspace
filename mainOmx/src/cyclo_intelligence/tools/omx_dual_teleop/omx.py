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
# Per-PC camera assignment (git-ignored). It may only override camera keys:
# the robot serial pairs and L/R confirmation stay shared in devices.json.
LOCAL_CONFIG = ROOT / 'devices.local.json'
CAMERA_KEYS = ('cameras', 'camera_models', 'camera_profiles')
CAMERA_NAMES = [f'camera{i}' for i in range(1, 5)]


def load_config():
    """devices.json with the per-PC camera overrides from devices.local.json."""
    cfg = json.loads((ROOT / 'devices.json').read_text())
    if LOCAL_CONFIG.exists():
        override = json.loads(LOCAL_CONFIG.read_text())
        extra = sorted(set(override) - set(CAMERA_KEYS) - {'note'})
        if extra:
            raise SystemExit(f'devices.local.json may only set camera keys, not: {extra}')
        for key in CAMERA_KEYS:
            if key in override:
                cfg[key] = {**cfg.get(key, {}), **override[key]}
    return cfg


def config_bytes():
    if not LOCAL_CONFIG.exists():  # unchanged shared file, byte for byte
        return (ROOT / 'devices.json').read_bytes()
    return (json.dumps(load_config(), indent=2) + '\n').encode()


def detect_script(*args):
    """Run camera_detect.py inside the robot container without staging it."""
    result = subprocess.run(['docker', 'exec', '-i', CONTAINER, 'python3', '-', *args],
                            input=(ROOT / 'camera_detect.py').read_text(),
                            text=True, capture_output=True, timeout=60)
    if result.returncode:
        lines = [line for line in result.stderr.splitlines() if line.strip()]
        raise SystemExit(lines[-1] if lines else 'camera detection failed')
    return result.stdout


def supported_models():
    """Camera products this rig uses, from the shared devices.json (e.g. Innomaker, SNAP U2)."""
    shared = json.loads((ROOT / 'devices.json').read_text())
    return sorted(set(shared['camera_models'].values()))


def supported_cameras():
    """Connected cameras of a supported model, and the other cameras (e.g. a laptop webcam).

    A supported camera's model becomes the shared product name, which the
    camera launcher checks against `v4l2-ctl --info` like devices.json.
    """
    models = supported_models()
    supported, ignored = [], []
    for camera in json.loads(detect_script('list')):
        product = next((m for m in models if m in camera['model']), None)
        if product:
            supported.append({**camera, 'model': product, 'card': camera['model']})
        else:
            ignored.append(camera)
    return supported, ignored


def camera_report():
    """Supported cameras plus the camera number each one is assigned to."""
    cfg = load_config()
    detected, ignored = supported_cameras()
    by_path = {path: name for name, path in cfg['cameras'].items()}
    for camera in detected:
        camera['assigned_as'] = by_path.get(camera['path'])
    present = {camera['path'] for camera in detected}
    return {
        'detected': detected,
        'ignored': [camera['model'] for camera in ignored],
        'supported_models': supported_models(),
        'assignment': cfg['cameras'],
        'missing': [name for name, path in cfg['cameras'].items() if path not in present],
        'source': 'local' if LOCAL_CONFIG.exists() else 'shared',
    }


def camera_snapshot(path):
    if path not in {camera['path'] for camera in supported_cameras()[0]}:
        raise SystemExit('Not a connected camera of a supported model')
    return detect_script('snapshot', path)


def assign_cameras(mapping):
    """Save camera1..camera4 -> USB port for this PC, then stage it."""
    if sorted(mapping) != CAMERA_NAMES:
        raise SystemExit('Assign exactly camera1, camera2, camera3 and camera4')
    paths = list(mapping.values())
    if len(set(paths)) != len(paths):
        raise SystemExit('Each camera number needs a different camera')
    state = inside('python3', f'{TARGET}/session.py', 'status', 'cameras', capture=True).stdout
    if '"alive": true' in state:
        raise SystemExit('Turn cameras off before changing the camera assignment')
    models = {camera['path']: camera['model'] for camera in supported_cameras()[0]}
    unknown = [name for name, path in mapping.items() if path not in models]
    if unknown:
        raise SystemExit('Not a connected camera of a supported model ('
                         + ', '.join(supported_models()) + '): ' + ', '.join(unknown))
    LOCAL_CONFIG.write_text(json.dumps({
        'note': 'Per-PC camera assignment written by the Cyclo Home panel; not committed.',
        'cameras': {name: mapping[name] for name in CAMERA_NAMES},
        'camera_models': {name: models[mapping[name]] for name in CAMERA_NAMES},
    }, indent=2) + '\n')
    LOCAL_CONFIG.chmod(0o666)  # written as root by the web path; keep it editable on the host
    stage()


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
    for name in ['devices.json', 'dual.launch.py', 'gripper_guard.py', 'trigger_ramp.py', 'smoother.py', 'track_limits.py', 'cameras.launch.py', 'session.py',
                 'probe_serial.py', 'observe.py', 'camera_settings.py', 'park.py', 'assist.py']:
        old = subprocess.run(['docker', 'exec', CONTAINER, 'sha256sum', f'{TARGET}/{name}'],
                             text=True, capture_output=True)
        # devices.json is staged with this PC's camera overrides merged in.
        content = config_bytes() if name == 'devices.json' else (ROOT / name).read_bytes()
        digest = hashlib.sha256(content).hexdigest()
        if old.returncode == 0 and old.stdout.split()[0] == digest:
            continue
        if name in ('devices.json', 'dual.launch.py', 'gripper_guard.py', 'trigger_ramp.py', 'smoother.py', 'track_limits.py', 'session.py', 'assist.py'):
            camera_only = False
            if name == 'devices.json':
                old_cfg = subprocess.run(['docker', 'exec', CONTAINER, 'cat', f'{TARGET}/{name}'], text=True, capture_output=True)
                if old_cfg.returncode == 0:
                    previous = json.loads(old_cfg.stdout)
                    current = json.loads(content)
                    camera_only = all(previous.get(k) == current.get(k) for k in ('pairs', 'mapping_confirmed', 'gripper_limits_rad'))
            for unit in ARM_UNITS:
                state = subprocess.run(['docker', 'exec', CONTAINER, 'python3', f'{TARGET}/session.py', 'status', unit],
                                       text=True, capture_output=True)
                if '"alive": true' in state.stdout and not camera_only:
                    raise SystemExit(f'Stop {unit} before replacing {name}')
        run('docker', 'exec', '-i', CONTAINER, 'sh', '-c', f'cat > {TARGET}/{name}', input=content)


def session(action, unit):
    return inside('python3', f'{TARGET}/session.py', action, unit)


def router_ready():
    try:
        with socket.create_connection(('127.0.0.1', 7447), timeout=0.5):
            return True
    except OSError:
        return False


def start(unit, smooth=False, assist=False):
    extra = ' --smooth' if smooth and unit.endswith('-follower') else ''
    extra += ' --assist' if assist and unit.endswith('-follower') else ''
    run('docker', 'exec', '-d', CONTAINER, 'bash', '-c', SOURCE +
        f'exec python3 -B {TARGET}/session.py run {unit}{extra}')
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
    cfg = load_config()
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
    parser.add_argument('action', choices=['check', 'prepare', 'probe', 'start', 'stop', 'status', 'logs', 'observe', 'verify', 'collect',
                                           'cameras', 'camera-snapshot', 'assign-cameras'])
    parser.add_argument('unit', nargs='?',
                        choices=UNITS + ['both', 'mock-both', 'followers', 'mock-followers', 'all'])
    parser.add_argument('--armed', action='store_true', help='Physical safety preparation confirmed for this hardware start')
    parser.add_argument('--smooth', action='store_true', help='followers: smooth policy commands (velocity/acceleration limits, slow sync)')
    parser.add_argument('--assist', action='store_true',
                        help='followers + --smooth: keep grasped parts until the release zone, allow retry (assist.py)')
    parser.add_argument('--release-on-clear', action='store_true',
                        help='followers + --smooth: after Cyclo Clear, park the arms slowly and cut torque')
    parser.add_argument('--seconds', type=float, default=15)
    parser.add_argument('--path', help='camera-snapshot: /dev/v4l/by-path/... capture node')
    parser.add_argument('--mapping', help='assign-cameras: JSON {"camera1": "/dev/v4l/by-path/...", ...}')
    args = parser.parse_args()
    if args.action == 'check': device_check(); return
    if args.action == 'cameras': print(json.dumps(camera_report())); return
    if args.action == 'camera-snapshot':
        if not args.path: raise SystemExit('--path is required')
        sys.stdout.write(camera_snapshot(args.path)); return
    if args.action == 'assign-cameras':
        if not args.mapping: raise SystemExit('--mapping is required')
        assign_cameras(json.loads(args.mapping)); print('camera assignment saved'); return
    if args.action == 'prepare': stage(); return
    if args.action == 'probe':
        stage()
        cfg = load_config()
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
            cfg = load_config()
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
        if args.release_on_clear and (units != ['left-follower', 'right-follower'] or not args.smooth):
            raise SystemExit('--release-on-clear needs: start followers --armed --smooth')
        if args.assist and (not args.smooth or args.release_on_clear or
                            not all(u.endswith('-follower') for u in units)):
            raise SystemExit('--assist needs follower units with --smooth and without --release-on-clear')
        for unit in units: start(unit, smooth=args.smooth, assist=args.assist)
        if args.release_on_clear:
            log = open(ROOT / 'runtime_release_on_clear.log', 'a')
            subprocess.Popen([sys.executable, '-B', str(ROOT / 'release_on_clear.py')],
                             stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            print('release-on-clear watcher started (log: runtime_release_on_clear.log)')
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
