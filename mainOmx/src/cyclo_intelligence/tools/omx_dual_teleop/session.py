#!/usr/bin/env python3
"""Container-side process ownership. Never signal unrelated processes."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import time

STATE = Path('/tmp/omx_dual_teleop_state')
ROOT = Path(__file__).resolve().parent


# Policy inference smoothing (omx.py start followers --smooth). UNVERIFIED test
# values: tracking at 0.7 x the motor position profile (about 0.84 rad/s,
# 6.6 rad/s^2), 0.08 s input low-pass against jitter, 0.3 rad/s slow sync from
# the measured pose at every run start.
FOLLOWER_SMOOTH = {'smooth': 'true', 'smooth_track_ratio': '0.7',
                   'smooth_filter_tau': '0.08', 'smooth_sync_vel': '0.3'}


def birth(pid):
    return Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()[19]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=['run', 'stop', 'status'])
    parser.add_argument('unit', choices=['left', 'right', 'mock-left', 'mock-right', 'cameras', 'router',
                                         'left-follower', 'right-follower',
                                         'mock-left-follower', 'mock-right-follower'])
    parser.add_argument('--smooth', action='store_true',
                        help='follower units: policy -> smoother.py -> Follower (FOLLOWER_SMOOTH limits)')
    parser.add_argument('--assist', action='store_true',
                        help='with --smooth: policy -> assist.py -> smoother.py (grasp hold and retry)')
    args = parser.parse_args()
    STATE.mkdir(exist_ok=True)
    record = STATE / f'{args.unit}.json'
    if args.action != 'run':
        if not record.exists():
            print(f'{args.unit}: not started'); return
        data = json.loads(record.read_text())
        try:
            alive = birth(data['pid']) == data['birth']
            command = Path(f"/proc/{data['pid']}/cmdline").read_bytes()
            alive = alive and b'session.py' in command and args.unit.encode() in command
        except (OSError, KeyError):
            alive = False
        print(json.dumps({**data, 'alive': alive}))
        if args.action == 'stop' and alive:
            os.kill(data['pid'], signal.SIGTERM)
            for _ in range(160):
                try:
                    if birth(data['pid']) != data['birth']: break
                except OSError:
                    break
                time.sleep(0.1)
        return
    lock = (STATE / f'{args.unit}.lock').open('w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit(f'{args.unit} already running')
    if args.unit == 'router':
        command = ['ros2', 'run', 'rmw_zenoh_cpp', 'rmw_zenohd']
    elif args.unit == 'cameras':
        command = ['ros2', 'launch', str(ROOT / 'cameras.launch.py')]
    else:
        side = args.unit.removeprefix('mock-').removesuffix('-follower')
        command = ['ros2', 'launch', str(ROOT / 'dual.launch.py'), f'side:={side}',
                   'mock:=' + ('true' if args.unit.startswith('mock-') else 'false'),
                   'leader:=' + ('false' if args.unit.endswith('-follower') else 'true')]
        if args.smooth:
            if not args.unit.endswith('-follower'):
                raise SystemExit('--smooth here is for follower units; teleop uses dual.launch.py smooth:=true')
            command += [f'{k}:={v}' for k, v in FOLLOWER_SMOOTH.items()]
        if args.assist:
            if not args.smooth:
                raise SystemExit('--assist needs --smooth')
            command += ['assist:=true']
    stopped = False

    def stop(_sig, _frame):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    env = dict(os.environ, ROS_DOMAIN_ID='30', RMW_IMPLEMENTATION='rmw_zenoh_cpp',
               PYTHONDONTWRITEBYTECODE='1', ROS_LOG_DIR=str(STATE / 'ros_logs'))
    with (STATE / f'{args.unit}.log').open('a') as log:
        child = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        data = {'unit': args.unit, 'pid': os.getpid(), 'birth': birth(os.getpid()),
                'child': child.pid, 'command': command, 'started': time.time()}
        record.write_text(json.dumps(data, indent=2))
        while child.poll() is None and not stopped:
            time.sleep(0.2)
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGTERM)
                child.wait(timeout=5)
        data['exit_code'] = child.returncode
        record.write_text(json.dumps(data, indent=2))


if __name__ == '__main__':
    main()
