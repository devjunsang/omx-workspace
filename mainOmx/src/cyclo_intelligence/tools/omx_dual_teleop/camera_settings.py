"""Query UVC camera controls and persist presets for the OMX camera launcher."""
import argparse
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent
STORE = Path('/workspace/camera_settings')
CONTROLS = (
    'auto_exposure', 'white_balance_automatic', 'exposure_time_absolute',
    'white_balance_temperature', 'brightness', 'contrast', 'saturation',
    'gain', 'sharpness', 'gamma', 'hue', 'exposure_dynamic_framerate',
)
MANUAL = {
    'exposure_time_absolute': ('auto_exposure', 1),
    'white_balance_temperature': ('white_balance_automatic', 0),
}
CONTROL_RE = re.compile(r'^\s*(\w+) 0x[\da-f]+ \((int|bool|menu)\)\s*:\s*(.+)$')
MENU_RE = re.compile(r'^\s+(-?\d+):\s+(.+)$')


def v4l(device, *args):
    result = subprocess.run(
        ['v4l2-ctl', '-d', device, *args], text=True,
        capture_output=True, timeout=4, env={**os.environ, 'LC_ALL': 'C'},
    )
    if result.returncode:
        raise ValueError(result.stderr.strip() or 'Camera rejected the operation')
    return result.stdout


def parse_controls(output):
    controls = {}
    menu = None
    for line in output.splitlines():
        match = CONTROL_RE.match(line)
        if match:
            key, kind, options = match.groups()
            menu = None
            if key not in CONTROLS or 'read-only' in options or 'disabled' in options:
                continue
            fields = dict(re.findall(r'(min|max|step|default|value)=(-?\d+)', options))
            if 'value' not in fields:
                continue
            entry = {name: int(value) for name, value in fields.items()}
            entry.update(kind=kind, inactive='inactive' in options)
            controls[key] = entry
            if kind == 'menu':
                menu = entry['options'] = []
        elif menu is not None:
            item = MENU_RE.match(line)
            if item:
                menu.append({'value': int(item[1]), 'label': item[2]})
            else:
                menu = None
    return controls


def camera_device(name):
    if not re.fullmatch(r'camera[1-4]', name):
        raise ValueError('Unknown camera')
    config = json.loads((ROOT / 'devices.json').read_text())
    alias = Path(config['cameras'][name])
    if alias.parent not in (Path('/dev/v4l/by-path'), Path('/dev/v4l/by-id')):
        raise ValueError('Camera must use a stable USB device alias')
    device = str(alias.resolve(strict=True))
    if not re.fullmatch(r'/dev/video\d+', device):
        raise ValueError('Configured device is not a V4L2 camera')
    model = config['camera_models'][name]
    if model not in v4l(device, '--info'):
        raise ValueError('Camera model differs from the configured model')
    return device, {'usb_alias': str(alias), 'model': model}


@contextmanager
def lock_camera(name):
    STORE.mkdir(parents=True, exist_ok=True)
    with (STORE / f'{name}.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        yield STORE / f'{name}.json'


def read_preset(path, identity):
    if not path.exists():
        return {}
    preset = json.loads(path.read_text())
    if preset.get('schema_version') == 1 and preset.get('device') == identity:
        return preset['values']
    return {}


def save_preset(path, identity, values):
    with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as temp:
        try:
            json.dump({'schema_version': 1, 'device': identity, 'values': values}, temp, indent=2)
            temp.write('\n')
            temp.flush()
            os.fsync(temp.fileno())
            os.replace(temp.name, path)
        finally:
            Path(temp.name).unlink(missing_ok=True)


def validate(controls, values):
    if not isinstance(values, dict) or len(values) > len(CONTROLS):
        raise ValueError('Invalid camera controls')
    for key, value in values.items():
        control = controls.get(key)
        if control is None or type(value) is not int:
            raise ValueError(f'Unsupported camera control: {key}')
        kind = control['kind']
        if kind == 'menu':
            valid = value in {option['value'] for option in control['options']}
        elif kind == 'bool':
            valid = value in (0, 1)
        else:
            valid = control['min'] <= value <= control['max'] and (
                value - control['min']
            ) % control['step'] == 0
        if not valid:
            raise ValueError(f'Value outside the supported range: {key}')
        if key in MANUAL:
            switch, required = MANUAL[key]
            if switch in controls and values.get(switch, controls[switch]['value']) != required:
                raise ValueError(f'Select manual mode before changing {key}')
        elif control['inactive'] and key not in MANUAL:
            raise ValueError(f'Camera control is inactive: {key}')


def set_values(device, values):
    for key in CONTROLS:
        if key in values:
            v4l(device, '--set-ctrl', f'{key}={values[key]}')


def snapshot(controls):
    return {key: entry['value'] for key, entry in controls.items() if not entry['inactive']}


def update(device, controls, values, persist=None):
    validate(controls, values)
    original = snapshot(controls)
    try:
        set_values(device, values)
        current = parse_controls(v4l(device, '--list-ctrls-menus'))
        for key, value in values.items():
            if current.get(key, {}).get('value') != value:
                raise ValueError(f'Device did not retain the requested value: {key}')
        if persist is not None:
            persist(snapshot(current))
        return current
    except Exception:
        # Restore the controls touched by this request, including auto mode
        # when it was changed. A previously inactive measurement stays unused.
        try:
            set_values(device, {key: value for key, value in original.items() if key in values})
        except (ValueError, OSError, subprocess.TimeoutExpired) as exc:
            raise ValueError(f'Camera update failed and rollback did not finish: {exc}') from exc
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['get', 'save', 'restore'])
    parser.add_argument('camera', choices=[f'camera{i}' for i in range(1, 5)])
    parser.add_argument('values', nargs='?')
    args = parser.parse_args()
    device, identity = camera_device(args.camera)
    with lock_camera(args.camera) as path:
        saved = read_preset(path, identity)
        controls = parse_controls(v4l(device, '--list-ctrls-menus'))
        if args.action == 'save':
            values = json.loads(args.values)
            controls = update(device, controls, values, lambda current: save_preset(path, identity, current))
            saved = read_preset(path, identity)
        elif args.action == 'restore' and saved:
            controls = update(device, controls, saved)
        print(json.dumps({'controls': controls, 'saved': saved}))


if __name__ == '__main__':
    try:
        main()
    except (ValueError, KeyError, OSError, subprocess.TimeoutExpired) as exc:
        raise SystemExit(str(exc)) from exc
