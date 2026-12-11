"""Drive Cyclo Intelligence's recorder (/data/recording) for a hardware assembly run.

Runs INSIDE the cyclo_intelligence container (it needs the `interfaces` package), one
command per call, streamed through `docker exec -i` like real_bridge.py:

    check                                                     -> service available?
    start  --task-num N --task-name NAME --topics T1,T2,...   -> prints JSON {ok, message}
    finish --task-num N --task-name NAME                      -> prints JSON {ok, message, episode_dir}

The episode is a normal Cyclo recording (format robotis_v2): MCAP of the given topics,
per-camera MP4 + timestamps (the recorder's own video pipeline for the omx_dual cameras),
camera_info, robot.urdf, metadata.yaml, episode_info.json.
"""
import argparse
import json
import os
from pathlib import Path
import sys
import time

ROOT = Path('/workspace/rosbag2')
URDF = '/root/ros2_ws/install/shared/share/shared/robot_configs/urdf/omx_f.urdf'


def episode_dirs(folder):
    if not folder.is_dir():
        return []
    return sorted((p for p in folder.iterdir() if p.is_dir() and p.name.isdigit()),
                  key=lambda p: int(p.name))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('command', choices=('check', 'start', 'finish'))
    parser.add_argument('--task-num', required=True)
    parser.add_argument('--task-name', required=True)
    parser.add_argument('--instruction', default='')
    parser.add_argument('--topics', default='')
    args = parser.parse_args()

    import rclpy
    from interfaces.msg import TaskInfo
    from interfaces.srv import RecordingCommand

    rclpy.init()
    node = rclpy.create_node('omx_assembly_recording')
    client = node.create_client(RecordingCommand, '/data/recording')
    out = {'ok': False}
    try:
        if not client.wait_for_service(timeout_sec=5.0):
            out['message'] = '/data/recording is not available (is Cyclo running?)'
            return out
        if args.command == 'check':
            out.update(ok=True, message='/data/recording available')
            return out
        request = RecordingCommand.Request()
        info = TaskInfo()
        info.task_num, info.task_name = args.task_num, args.task_name
        info.task_instruction = [args.instruction or args.task_name]
        info.subtask_instruction = [args.instruction or args.task_name]
        info.tags = ['omx_assembly', 'scripted_controller']
        request.task_info = info
        request.robot_type = 'omx_dual'
        request.urdf_path = URDF if os.path.isfile(URDF) else ''
        folder = ROOT / f'Task_{args.task_num}_{args.task_name}_MCAP'
        before = [p.name for p in episode_dirs(folder)]
        if args.command == 'start':
            request.command = RecordingCommand.Request.START
            request.topics = [t for t in args.topics.split(',') if t]
        else:
            request.command = RecordingCommand.Request.FINISH
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=60.0)
        if future.result() is None:
            out['message'] = 'no reply from /data/recording within 60 s'
            return out
        out['ok'] = bool(future.result().success)
        out['message'] = future.result().message
        if args.command == 'finish' and out['ok']:
            # The episode directory is the newest numbered folder of this task.
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                dirs = episode_dirs(folder)
                if dirs:
                    out['episode_dir'] = str(dirs[-1])
                    break
                time.sleep(0.5)
        out['episodes_before'] = before
        return out
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    result = main()
    print('RESULT ' + json.dumps(result), flush=True)
    sys.exit(0 if result.get('ok') else 1)
