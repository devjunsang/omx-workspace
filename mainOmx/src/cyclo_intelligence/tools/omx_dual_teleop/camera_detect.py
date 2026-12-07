"""List USB cameras by physical port, or grab one small JPEG preview.

omx.py pipes this file into the open_manipulator container (python3 - ...).
Read-only: it never changes camera controls or the saved camera mapping.

    python3 - list                 # JSON list of cameras
    python3 - snapshot <by-path>   # base64 JPEG on stdout

The Innomaker cameras share one USB serial and the SNAP U2 cameras have none,
so the physical USB port (/dev/v4l/by-path) is the only stable identity.
"""
import base64
import json
import os
from pathlib import Path
import re
import sys

BY_PATH = Path('/dev/v4l/by-path')
# One capture node per camera: skips the usbv2-* duplicates and metadata nodes.
ALIAS = re.compile(r'pci-[0-9a-f:.]+-usb-\d+:([0-9.]+):[0-9.]+-video-index0')
PREVIEW_WIDTH = 320
WARMUP_FRAMES = 5


def cameras():
    found = []
    if not BY_PATH.is_dir():
        return found
    for alias in sorted(BY_PATH.iterdir()):
        match = ALIAS.fullmatch(alias.name)
        if not match:
            continue
        device = os.path.realpath(alias)
        name = Path('/sys/class/video4linux', Path(device).name, 'name')
        model = name.read_text().strip() if name.exists() else 'unknown'
        found.append({'path': str(alias), 'device': device, 'model': model, 'port': match.group(1)})
    return found


def snapshot(path):
    if path not in {camera['path'] for camera in cameras()}:
        raise SystemExit('Unknown camera path')
    import cv2

    capture = cv2.VideoCapture(os.path.realpath(path), cv2.CAP_V4L2)
    try:
        if not capture.isOpened():
            raise SystemExit('Camera unavailable; turn Cameras off before previewing')
        ok, frame = False, None
        for _ in range(WARMUP_FRAMES):  # let auto exposure settle
            ok, frame = capture.read()
        if not ok:
            raise SystemExit('No frame from camera; turn Cameras off before previewing')
    finally:
        capture.release()
    height = int(frame.shape[0] * PREVIEW_WIDTH / frame.shape[1])
    frame = cv2.resize(frame, (PREVIEW_WIDTH, height))
    ok, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
    if not ok:
        raise SystemExit('JPEG encoding failed')
    sys.stdout.write(base64.b64encode(jpeg.tobytes()).decode())


if __name__ == '__main__':
    if sys.argv[1:2] == ['list']:
        print(json.dumps(cameras()))
    elif sys.argv[1:2] == ['snapshot'] and len(sys.argv) == 3:
        snapshot(sys.argv[2])
    else:
        raise SystemExit('usage: camera_detect.py list | snapshot <by-path>')
