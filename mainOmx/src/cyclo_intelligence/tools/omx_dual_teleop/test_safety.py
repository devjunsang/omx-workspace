"""Offline regression checks: no Docker access and no command publication."""
import json
from pathlib import Path
import sys
import tempfile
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
        follower = f'/omx/{side}/follower'
        topics[f'/omx/{side}/leader/joint_trajectory']['subscribers'] = [
            {'name': 'gripper_guard', 'namespace': follower}]
        topics[f'{follower}/guarded_joint_trajectory'] = {
            'fps': 100, 'publishers': [{'name': 'gripper_guard', 'namespace': follower}],
            'subscribers': [{'name': 'arm_controller', 'namespace': follower}]}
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

    def test_leader_bypassing_gripper_guard_rejected(self):
        report = good_report()
        report['topics']['/omx/left/leader/joint_trajectory']['subscribers'] = [
            {'name': 'arm_controller', 'namespace': '/omx/left/follower'}]
        self.assertTrue(validate(report))

    def test_second_publisher_on_guarded_topic_rejected(self):
        report = good_report()
        report['topics']['/omx/right/follower/guarded_joint_trajectory']['publishers'].append(
            {'name': 'policy', 'namespace': '/'})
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


PORT = '/dev/v4l/by-path/pci-0000:00:14.0-usb-0:{}:1.0-video-index0'
DETECTED = json.dumps([{'path': PORT.format(p), 'model': m}
                       for p, m in (('1', 'Innomaker-U20CAM'), ('2', 'Innomaker-U20CAM'), ('3', 'SNAP U2: SNAP U2'),
                                    ('4', 'SNAP U2: SNAP U2'), ('6', 'HD Webcam: HD Webcam'))])


class CameraAssignmentTests(unittest.TestCase):
    """Per-PC camera mapping: no Docker, no camera, no robot."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.local = Path(self.tmp.name) / 'devices.local.json'
        self.patches = [patch.object(omx, 'LOCAL_CONFIG', self.local),
                        patch.object(omx, 'detect_script', return_value=DETECTED),
                        patch.object(omx, 'stage')]
        for p in self.patches: p.start()
        self.inside = patch.object(omx, 'inside').start()
        self.inside.return_value.stdout = '{"alive": false}'

    def tearDown(self):
        patch.stopall()
        self.tmp.cleanup()

    def mapping(self, order=(1, 2, 3, 4)):
        return {f'camera{i + 1}': PORT.format(p) for i, p in enumerate(order)}

    def test_without_local_file_shared_config_is_unchanged(self):
        self.assertEqual(omx.config_bytes(), (ROOT / 'devices.json').read_bytes())

    def test_local_file_overrides_cameras_but_keeps_robot_pairs(self):
        shared = json.loads((ROOT / 'devices.json').read_text())
        omx.assign_cameras(self.mapping((3, 1, 4, 2)))
        merged = omx.load_config()
        self.assertEqual(merged['pairs'], shared['pairs'])
        self.assertEqual(merged['cameras']['camera1'], PORT.format(3))
        self.assertEqual(merged['camera_models']['camera1'], 'SNAP U2')
        self.assertEqual(merged['camera_profiles'], shared['camera_profiles'])
        omx.stage.assert_called_once()

    def test_local_file_cannot_change_robot_pairs(self):
        self.local.write_text(json.dumps({'pairs': {}}))
        with self.assertRaisesRegex(SystemExit, 'only set camera keys'):
            omx.load_config()

    def test_assignment_rejects_duplicates_and_missing_numbers(self):
        dup = self.mapping()
        dup['camera2'] = dup['camera1']
        with self.assertRaisesRegex(SystemExit, 'different camera'):
            omx.assign_cameras(dup)
        partial = self.mapping()
        del partial['camera4']
        with self.assertRaisesRegex(SystemExit, 'exactly camera1'):
            omx.assign_cameras(partial)
        self.assertFalse(self.local.exists())

    def test_assignment_refused_while_cameras_run(self):
        self.inside.return_value.stdout = '{"alive": true}'
        with self.assertRaisesRegex(SystemExit, 'Turn cameras off'):
            omx.assign_cameras(self.mapping())
        self.assertFalse(self.local.exists())

    def test_assignment_rejects_unplugged_camera(self):
        mapping = self.mapping()
        mapping['camera4'] = PORT.format('9')
        with self.assertRaisesRegex(SystemExit, 'camera4'):
            omx.assign_cameras(mapping)
        self.assertFalse(self.local.exists())

    def test_report_marks_assigned_and_missing_cameras(self):
        omx.assign_cameras(self.mapping())
        with patch.object(omx, 'detect_script', return_value=DETECTED.replace('usb-0:4:', 'usb-0:7:')):
            report = omx.camera_report()
        self.assertEqual(report['source'], 'local')
        self.assertEqual(report['missing'], ['camera4'])
        self.assertEqual(report['detected'][0]['assigned_as'], 'camera1')

    def test_unsupported_camera_is_ignored_and_cannot_be_assigned(self):
        report = omx.camera_report()
        self.assertEqual(len(report['detected']), 4)
        self.assertEqual(report['ignored'], ['HD Webcam: HD Webcam'])
        mapping = self.mapping()
        mapping['camera4'] = PORT.format('6')
        with self.assertRaisesRegex(SystemExit, 'supported model'):
            omx.assign_cameras(mapping)
        with self.assertRaisesRegex(SystemExit, 'supported model'):
            omx.camera_snapshot(PORT.format('6'))
        self.assertFalse(self.local.exists())

    def test_saved_model_is_the_shared_product_name(self):
        omx.assign_cameras(self.mapping())
        models = json.loads(self.local.read_text())['camera_models']
        self.assertEqual(models, {'camera1': 'Innomaker', 'camera2': 'Innomaker',
                                  'camera3': 'SNAP U2', 'camera4': 'SNAP U2'})


if __name__ == '__main__':
    unittest.main()
