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

    def test_unarmed_follower_only_start_never_launches(self):
        with patch.object(sys, 'argv', ['omx.py', 'start', 'followers']), \
             patch.object(omx, 'inside') as inside, patch.object(omx, 'start') as start:
            inside.return_value.stdout = 'not started'
            with self.assertRaisesRegex(SystemExit, '--armed'):
                omx.main()
            start.assert_not_called()

    def test_follower_only_refused_while_same_side_teleop_runs(self):
        def status(*args, capture=False):
            alive = args[-1] == 'mock-left'
            return type('R', (), {'stdout': '{"alive": true}' if alive else 'not started'})()
        with patch.object(sys, 'argv', ['omx.py', 'start', 'mock-left-follower']), \
             patch.object(omx, 'inside', side_effect=status), patch.object(omx, 'start') as start, \
             patch.object(omx, 'ensure_router'):
            with self.assertRaisesRegex(SystemExit, 'Stop mock-left'):
                omx.main()
            start.assert_not_called()

    def test_follower_only_units_use_follower_serial_only(self):
        self.assertEqual(omx.roles_for('left-follower'), ['follower'])
        self.assertEqual(omx.roles_for('right'), ['leader', 'follower'])
        self.assertEqual(omx.arm_side('mock-right-follower'), 'right')
        self.assertNotIn('mock-left-follower', omx.HARDWARE_UNITS)

    def test_stop_all_stops_router_last(self):
        with patch.object(sys, 'argv', ['omx.py', 'stop', 'all']), \
             patch.object(omx, 'session') as session:
            omx.main()
        stopped = [c.args[1] for c in session.call_args_list]
        self.assertEqual(stopped[-1], 'router')
        self.assertEqual(sorted(stopped), sorted(omx.UNITS))

    def test_port_scan_reports_open_holder(self):
        import os, subprocess, tempfile
        with tempfile.NamedTemporaryFile() as held:
            out = subprocess.run([sys.executable, '-c', omx.PORT_SCAN, held.name],
                                 capture_output=True, text=True, check=True).stdout
            self.assertIn(str(os.getpid()), out.split())
        free = subprocess.run([sys.executable, '-c', omx.PORT_SCAN, '/nonexistent/port'],
                              capture_output=True, text=True, check=True).stdout
        self.assertEqual(free.strip(), '')

    def test_port_owners_scans_robot_container_without_fuser(self):
        with patch.object(omx.shutil, 'which', return_value=None), \
             patch.object(omx, 'inside') as inside:
            inside.return_value.stdout = '42 /dev/ttyACM1\n'
            self.assertEqual(omx.port_owners(['/dev/x']), '42 /dev/ttyACM1')
            self.assertEqual(inside.call_args.args[:2], ('python3', '-c'))

    def test_port_owners_uses_fuser_on_host(self):
        busy = type('R', (), {'returncode': 0, 'stdout': b' 7'})()
        with patch.object(omx.shutil, 'which', return_value='/usr/bin/fuser'), \
             patch.object(omx.subprocess, 'run', return_value=busy) as run, \
             patch.object(omx, 'inside') as inside:
            self.assertEqual(omx.port_owners(['/dev/x']), '7')
            self.assertEqual(run.call_args.args[0][0], 'fuser')
            inside.assert_not_called()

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
