"""Offline regression checks: no Docker access and no command publication."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
import omx
from probe_serial import crc
from verify import validate


def good_report():
    topics = {}
    for side in ('left', 'right'):
        for suffix in ('leader/joint_states', 'follower/joint_states', 'leader/joint_trajectory'):
            topics[f'/omx/{side}/{suffix}'] = {'fps': 100, 'publishers': [{}]}
        topics[f'/omx/{side}/leader/joint_trajectory']['subscribers'] = [
            {'name': 'arm_controller', 'namespace': f'/omx/{side}/follower'}]
    for i in range(1, 5):
        topics[f'/omx/cameras/camera{i}/image_raw'] = {
            'fps': 30, 'bad_frames': 0,
            'publishers': [{'name': 'usb_cam', 'namespace': f'/omx/cameras/camera{i}'}]}
    return {'topics': topics}


class SafetyTests(unittest.TestCase):
    def test_unarmed_start_never_launches(self):
        with patch.object(sys, 'argv', ['omx.py', 'start', 'both']), \
             patch.object(omx, 'inside') as inside, patch.object(omx, 'start') as start:
            inside.return_value.stdout = 'not started'
            with self.assertRaisesRegex(SystemExit, '--armed'):
                omx.main()
            start.assert_not_called()

    def test_cross_subscription_rejected(self):
        report = good_report()
        report['topics']['/omx/left/leader/joint_trajectory']['subscribers'].append(
            {'name': 'arm_controller', 'namespace': '/omx/right/follower'})
        self.assertTrue(validate(report))

    def test_missing_fourth_camera_rejected(self):
        report = good_report()
        report['topics']['/omx/cameras/camera4/image_raw']['fps'] = 0
        self.assertTrue(validate(report))

    def test_valid_graph(self):
        self.assertEqual(validate(good_report()), [])

    def test_ping_crc_known_protocol_example(self):
        # DYNAMIXEL Protocol 2 ID=1 PING example ends in CRC 19 4e.
        self.assertEqual(crc(bytes.fromhex('ff ff fd 00 01 03 00 01')), 0x4e19)


if __name__ == '__main__':
    unittest.main()
