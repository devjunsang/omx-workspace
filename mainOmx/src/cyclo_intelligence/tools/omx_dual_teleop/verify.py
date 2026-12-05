#!/usr/bin/env python3
"""Validate passive observations; a passing graph check is not a motion test."""
import json
import sys


def validate(report):
    topics = report['topics']
    errors = []
    for side in ('left', 'right'):
        for suffix in ('leader/joint_states', 'follower/joint_states', 'leader/joint_trajectory'):
            topic = f'/omx/{side}/{suffix}'
            row = topics.get(topic, {})
            if row.get('fps', 0) < 80:
                errors.append(f'{topic}: below 80 Hz')
            if len(row.get('publishers', [])) != 1:
                errors.append(f'{topic}: expected exactly one publisher')
        topic = f'/omx/{side}/leader/joint_trajectory'
        endpoints = topics.get(topic, {}).get('subscribers', [])
        controllers = [p for p in endpoints if p['name'] != 'omx_dual_passive_observer']
        if controllers != [{'name': 'arm_controller', 'namespace': f'/omx/{side}/follower'}]:
            errors.append(f'{topic}: unexpected command subscribers {controllers}')
    for index in range(1, 5):
        topic = f'/omx/cameras/camera{index}/image_raw'
        row = topics.get(topic, {})
        if row.get('fps', 0) < 10 or row.get('bad_frames', 0):
            errors.append(f'{topic}: missing/slow/invalid images')
        if row.get('publishers') != [{'name': 'usb_cam', 'namespace': f'/omx/cameras/camera{index}'}]:
            errors.append(f'{topic}: unexpected camera publisher')
    return errors


if __name__ == '__main__':
    errors = validate(json.load(open(sys.argv[1])))
    print('\n'.join(errors) if errors else 'PASS: rates, cameras and command graph isolation')
    raise SystemExit(bool(errors))
