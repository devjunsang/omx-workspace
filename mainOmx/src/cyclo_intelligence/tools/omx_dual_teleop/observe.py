#!/usr/bin/env python3
"""Passive ROS graph/rate observer. No publishers, services or hardware writes."""
import argparse
import json
from pathlib import Path
import time
import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from trajectory_msgs.msg import JointTrajectory


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=15)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('omx_dual_passive_observer', namespace='/omx/diagnostics')
    rows = {}
    subscriptions = []
    output = Path('/tmp/omx_dual_teleop_state')
    output.mkdir(exist_ok=True)
    for side in ('left', 'right'):
        for role in ('leader', 'follower'):
            rows[f'/omx/{side}/{role}/joint_states'] = {'type': JointState}
        rows[f'/omx/{side}/leader/joint_trajectory'] = {'type': JointTrajectory}
        rows[f'/omx/{side}/follower/guarded_joint_trajectory'] = {'type': JointTrajectory}
        rows[f'/omx/{side}/smoother/joint_trajectory'] = {'type': JointTrajectory}
    for index in range(1, 5):
        rows[f'/omx/cameras/camera{index}/image_raw'] = {'type': Image}
    for topic, row in rows.items():
        row.update(count=0, arrivals=[], bad_frames=0)

        def callback(msg, topic=topic, row=row):
            row['count'] += 1
            now = time.monotonic()
            row['arrivals'].append(now)
            if isinstance(msg, Image):
                row['shape'] = [msg.width, msg.height]
                row['encoding'] = msg.encoding
                if len(msg.data) != msg.step * msg.height:
                    row['bad_frames'] += 1
                    return
                if row['count'] == 1:
                    try:
                        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
                        frame = raw[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
                        if msg.encoding == 'rgb8': frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                        elif msg.encoding != 'bgr8': raise ValueError(msg.encoding)
                        cv2.imwrite(str(output / (topic.split('/')[3] + '.jpg')), frame)
                    except Exception:
                        row['bad_frames'] += 1
            else:
                row['joint_names'] = list(msg.name if isinstance(msg, JointState) else msg.joint_names)
                positions = (list(msg.position) if isinstance(msg, JointState) else
                             list(msg.points[-1].positions) if msg.points else [])
                if len(positions) == len(row['joint_names']):
                    bounds = row.setdefault('position_range', {})
                    for name, value in zip(row['joint_names'], positions):
                        previous = bounds.get(name, [value, value])
                        bounds[name] = [min(previous[0], value), max(previous[1], value)]

        subscriptions.append(node.create_subscription(row['type'], topic, callback, qos_profile_sensor_data))
    start = time.monotonic()
    while time.monotonic() - start < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
    results = {}
    for topic, row in rows.items():
        arrivals = row.pop('arrivals')
        row.pop('type')
        row['fps'] = (len(arrivals) - 1) / (arrivals[-1] - arrivals[0]) if len(arrivals) > 1 else 0
        gaps = np.diff(arrivals)
        row['max_gap_s'] = float(gaps.max()) if len(gaps) else None
        row['publishers'] = [{'name': p.node_name, 'namespace': p.node_namespace}
                             for p in node.get_publishers_info_by_topic(topic)]
        row['subscribers'] = [{'name': p.node_name, 'namespace': p.node_namespace}
                              for p in node.get_subscriptions_info_by_topic(topic)]
        results[topic] = row
    output_file = output / f'observation_{time.time_ns()}.json'
    output_file.write_text(json.dumps(results, indent=2))
    print(json.dumps({'file': str(output_file), 'topics': results}, indent=2))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
