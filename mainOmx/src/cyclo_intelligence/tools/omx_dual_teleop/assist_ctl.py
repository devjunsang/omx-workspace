#!/usr/bin/env python3
"""Host tool for the grasp assistant (a person or an LLM agent). See README.

  status                     grasp state of both arms, instruction and phase
  snapshot OUT.jpg           camera1-4 in one picture
  send {left,right} {release,retry,pass}
  instruct {left_U,right_T}  change the running policy's instruction
  auto                       left_U, check, right_T, check, pause (assist_auto.py)

It never starts the robot, the torque or the inference. Only auto pauses the policy.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys

CYCLO = 'cyclo_intelligence'
ENV = ('source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash; '
       'export ROS_DOMAIN_ID=30 RMW_IMPLEMENTATION=rmw_zenoh_cpp; ')
REMOTE = r'''
import json, sys, time
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String
from interfaces.msg import InferenceStatus
from interfaces.srv import SendCommand
from sensor_msgs.msg import CompressedImage
args = json.loads(sys.argv[1])
rclpy.init(); node = rclpy.create_node('assist_ctl'); got = {}
qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
def spin(done, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end and not done():
        rclpy.spin_once(node, timeout_sec=0.05)
    return done()
for side in ('left', 'right'):
    node.create_subscription(String, f'/omx/{side}/assist/status', lambda m, s=side: got.__setitem__(s, json.loads(m.data)), qos)
node.create_subscription(InferenceStatus, '/task/inference_status', lambda m: got.__setitem__('inference', m), 10)
out = {}
if args['action'] == 'snapshot':
    for i in range(1, 5):
        node.create_subscription(CompressedImage, f'/omx/cameras/camera{i}/image_raw/compressed',
                                 lambda m, i=i: got.__setitem__(i, bytes(m.data)), qos_profile_sensor_data)
    spin(lambda: all(i in got for i in range(1, 5)), 6)
    import cv2, numpy as np
    tiles = []
    for i in range(1, 5):
        tile = (cv2.resize(cv2.imdecode(np.frombuffer(got[i], np.uint8), 1), (640, 480)) if i in got
                else np.zeros((480, 640, 3), np.uint8))
        cv2.putText(tile, f'camera{i}' + ('' if i in got else ' NO IMAGE'), (8, 24), 0, 0.8, (0, 0, 255), 2)
        tiles.append(tile)
    cv2.imwrite('/tmp/assist_snapshot.jpg', np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:])]))
    out['missing'] = [i for i in range(1, 5) if i not in got]
elif args['action'] == 'send':
    side = args['side']
    pub = node.create_publisher(String, f'/omx/{side}/assist/command', qos)
    if not spin(lambda: side in got and pub.get_subscription_count() > 0, 5):
        sys.exit(f'no assistant running on the {side} arm')
    pub.publish(String(data=args['command'])); got.pop(side)
    spin(lambda: False, 0.6); out[side] = got.get(side)
else:
    spin(lambda: 'inference' in got, 4); spin(lambda: 'left' in got and 'right' in got, 2)
    status = got.get('inference')
    if args['action'] == 'instruct':
        if status is None or status.inference_phase != InferenceStatus.INFERENCING:
            sys.exit('the policy is not running; nothing changed')
        client = node.create_client(SendCommand, '/task/command')
        if not client.wait_for_service(timeout_sec=5): sys.exit('/task/command is not available')
        req = SendCommand.Request(); req.command = SendCommand.Request.UPDATE_INSTRUCTION
        req.task_info = status.task_info; req.task_info.task_instruction = [args['instruction']]
        future = client.call_async(req); rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        res = future.result(); out['instruct'] = {'success': bool(res and res.success), 'message': res.message if res else 'timeout'}
    for side in ('left', 'right'): out[side] = got.get(side)
    if status is not None:
        out['inference'] = {'phase': status.inference_phase, 'error': status.error,
                            'instruction': list(status.task_info.task_instruction)}
print('RESULT' + json.dumps(out, ensure_ascii=False))
'''


def remote(payload):
    done = subprocess.run(['docker', 'exec', '-i', CYCLO, 'bash', '-c', ENV + 'exec timeout -s KILL 40 python3 - "$1"',
                           'assist_ctl', json.dumps(payload)], input=REMOTE, text=True, capture_output=True)
    rows = [line for line in done.stdout.splitlines() if line.startswith('RESULT')]
    if done.returncode or not rows:
        raise SystemExit((done.stderr.strip().splitlines() or ['failed'])[-1])
    return json.loads(rows[-1][6:])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='action', required=True)
    sub.add_parser('status')
    sub.add_parser('snapshot').add_argument('out', type=Path)
    send = sub.add_parser('send')
    send.add_argument('side', choices=['left', 'right'])
    send.add_argument('command', choices=['release', 'retry', 'pass'])
    sub.add_parser('instruct').add_argument('instruction', choices=['left_U', 'right_T'])
    sub.add_parser('auto')
    args = vars(parser.parse_args())
    if args['action'] == 'auto':
        code = (Path(__file__).resolve().parent / 'assist_auto.py').read_text(encoding='utf-8')
        return subprocess.run(['docker', 'exec', '-i', CYCLO, 'bash', '-c', ENV + 'exec python3 -u -'],
                              input=code, text=True).returncode
    out = args.pop('out', None)
    result = remote(args)
    if out:
        subprocess.run(['docker', 'cp', '-q', f'{CYCLO}:/tmp/assist_snapshot.jpg', str(out)], check=True)
        result['file'] = str(out)
    print(json.dumps(result, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    sys.exit(main())
