#!/usr/bin/env python3
"""Host watcher: after Cyclo inference is cleared, park the followers and cut torque.

Started by `omx.py start followers --armed --smooth --release-on-clear`. It reads
Cyclo's /task/inference_status (the message type lives only in the Cyclo
container) and, once a session that reached INFERENCING returns to READY
(the Clear button, or a finished/errored session), runs park.py so the smoother
folds both arms slowly to the park pose, then stops the follower units, which
disables torque. Stop/Pause (PAUSED) keeps torque. Exits when the followers stop.
"""
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
import omx  # noqa: E402

READY, INFERENCING = 0, 2
CYCLO = 'cyclo_intelligence'
ECHO = ['docker', 'exec', CYCLO, 'bash', '-c',
        'source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash; '
        'export ROS_DOMAIN_ID=30 RMW_IMPLEMENTATION=rmw_zenoh_cpp; '
        'exec ros2 topic echo /task/inference_status --field inference_phase']
FOLLOWERS = ['left-follower', 'right-follower']


def log(text):
    print(time.strftime('%H:%M:%S'), text, flush=True)


def followers_alive():
    return any('"alive": true' in omx.inside('python3', f'{omx.TARGET}/session.py', 'status', u,
                                             capture=True).stdout for u in FOLLOWERS)


def cleared(phases):
    """True once a phase stream that reached INFERENCING comes back to READY."""
    active = False
    for phase in phases:
        if phase == INFERENCING:
            active = True
        elif phase == READY and active:
            return True
    return False


def phases(proc):
    for line in proc.stdout:
        line = line.strip()
        if line.isdigit():
            yield int(line)


def release():
    log('Clear detected: parking followers')
    park = subprocess.run(['docker', 'exec', omx.CONTAINER, 'bash', '-c',
                           omx.SOURCE + f'exec python3 -B {omx.TARGET}/park.py'],
                          text=True, capture_output=True, timeout=60)
    log((park.stdout or park.stderr).strip().splitlines()[-1] if (park.stdout or park.stderr).strip()
        else f'park exit {park.returncode}')
    log('stopping followers (torque off)')
    for unit in FOLLOWERS:
        omx.session('stop', unit)


def main():
    while True:
        if not followers_alive():
            log('followers stopped; watcher exits')
            return 0
        proc = subprocess.Popen(ECHO, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        try:
            stream = phases(proc)
            last_check = time.monotonic()

            def watched():
                nonlocal last_check
                for phase in stream:
                    yield phase
                    if time.monotonic() - last_check > 5:
                        last_check = time.monotonic()
                        if not followers_alive():
                            return
            if cleared(watched()):
                release()
                return 0
        finally:
            proc.kill()
        time.sleep(2)  # echo ended (Cyclo restart): reconnect


if __name__ == '__main__':
    sys.exit(main())
