"""Four USB cameras with stable physical USB paths; no robot nodes."""
import json
import os
import subprocess
import sys
from pathlib import Path
from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessIO
from launch_ros.actions import Node


def generate_launch_description():
    cfg = json.loads((Path(__file__).resolve().parent / 'devices.json').read_text())
    for name, device in cfg['cameras'].items():
        if not os.path.exists(device):
            raise ValueError(f'{name}: stable USB path missing: {device}')
        info = subprocess.run(['v4l2-ctl', '-d', os.path.realpath(device), '--info'],
                              check=True, capture_output=True, text=True).stdout
        if cfg['camera_models'][name] not in info:
            raise ValueError(f'{name}: unexpected camera model at {device}; inspect USB wiring')
    actions = []
    for name, device in cfg['cameras'].items():
        node = Node(package='usb_cam', executable='usb_cam_node_exe', name='usb_cam',
             namespace=f'/omx/cameras/{name}', output='screen',
             # usb_cam's symlink handling mishandles nested relative links;
             # resolve the stable by-path alias on EVERY launch, never cache videoN.
             parameters=[{'video_device': os.path.realpath(device),
                          'framerate': float(cfg['camera_profiles'][name]['fps']),
                          'io_method': 'mmap', 'pixel_format': 'mjpeg2rgb',
                          'image_width': cfg['camera_profiles'][name]['width'],
                          'image_height': cfg['camera_profiles'][name]['height'],
                          'frame_id': f'omx_{name}_optical_frame', 'camera_name': f'omx_{name}',
                          'camera_info_url': '', 'brightness': -1, 'contrast': -1,
                          'saturation': -1, 'sharpness': -1, 'gain': -1, 'auto_white_balance': True,
                          'autofocus': False, 'focus': -1}])
        preset = Path('/workspace/camera_settings') / f'{name}.json'
        if preset.is_file():
            # usb_cam can set controls during startup. Restore once it
            # announces its streaming timer, after those writes have finished.
            def restore_after_start(camera):
                pending = True
                recent = b''

                def on_output(event):
                    nonlocal pending, recent
                    if not pending:
                        return None
                    recent = (recent + event.text)[-512:]
                    if b'Timer triggering' not in recent:
                        return None
                    pending = False
                    return ExecuteProcess(
                        cmd=[sys.executable, '-B', str(Path(__file__).with_name('camera_settings.py')),
                             'restore', camera], output='screen',
                    )

                return on_output

            handler = restore_after_start(name)
            actions.append(RegisterEventHandler(OnProcessIO(
                target_action=node, on_stdout=handler, on_stderr=handler,
            )))
        actions.append(node)
    return LaunchDescription(actions)
