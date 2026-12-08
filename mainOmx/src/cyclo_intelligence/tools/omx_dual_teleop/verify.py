#!/usr/bin/env python3
"""Validate passive observations; a passing graph check is not a motion test."""
import json
import sys


SMOOTHER = 'omx_motion_smoother_test'


def subscribers(topics, topic):
    return [p for p in topics.get(topic, {}).get('subscribers', []) if p['name'] != 'omx_dual_passive_observer']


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
        # Direct: Leader -> gripper_guard -> arm_controller. Smoothed (dual.launch.py
        # smooth:=true): Leader -> smoother -> /omx/<side>/smoother/joint_trajectory
        # -> gripper_guard -> arm_controller. Nothing else on any hop.
        follower = f'/omx/{side}/follower'
        arm = {'name': 'arm_controller', 'namespace': follower}
        guard = {'name': 'gripper_guard', 'namespace': follower}
        smoother = {'name': SMOOTHER, 'namespace': f'/omx/{side}'}
        topic = f'/omx/{side}/leader/joint_trajectory'
        leader_subs = subscribers(topics, topic)
        if leader_subs == [smoother]:
            smoothed = f'/omx/{side}/smoother/joint_trajectory'
            row = topics.get(smoothed, {})
            if row.get('fps', 0) < 80:
                errors.append(f'{smoothed}: below 80 Hz')
            if row.get('publishers') != [smoother]:
                errors.append(f'{smoothed}: expected only the {side} smoother as publisher')
            if subscribers(topics, smoothed) != [guard]:
                errors.append(f'{smoothed}: unexpected command subscribers {subscribers(topics, smoothed)}')
        elif leader_subs != [guard]:
            errors.append(f'{topic}: unexpected command subscribers {leader_subs}')
        guarded_topic = f'{follower}/guarded_joint_trajectory'
        guarded = topics.get(guarded_topic, {})
        if guarded.get('publishers') != [guard]:
            errors.append(f'{guarded_topic}: expected gripper_guard as the only publisher')
        if subscribers(topics, guarded_topic) != [arm]:
            errors.append(f'{guarded_topic}: unexpected command subscribers {subscribers(topics, guarded_topic)}')
        if guarded.get('fps', 0) < 80:
            errors.append(f'{guarded_topic}: below 80 Hz')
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
