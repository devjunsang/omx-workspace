"""Offline checks for gripper_guard.py: pure functions only, no ROS graph or hardware."""
import json
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
from gripper_guard import clamp_positions, side_limits, validate_limits  # noqa: E402

NAMES = ['joint2', 'joint3', 'joint1', 'joint4', 'joint5', 'gripper_joint_1']  # Leader broadcaster order


class GripperGuardTests(unittest.TestCase):
    def test_rest_trigger_is_raised_to_closed_limit(self):
        # Measured 2026-12-07: left Leader at rest commanded -0.183 rad.
        out = clamp_positions(NAMES, [-1.98, 1.74, -0.20, 1.19, 0.11, -0.183], 0.022, 1.105)
        self.assertEqual(out[5], 0.022)

    def test_open_command_is_capped(self):
        self.assertEqual(clamp_positions(NAMES, [0, 0, 0, 0, 0, 1.5], 0.022, 1.105)[5], 1.105)

    def test_in_range_and_other_joints_unchanged(self):
        command = [-1.98, 1.74, -0.20, 1.19, 0.11, 0.5]
        self.assertEqual(clamp_positions(NAMES, command, 0.022, 1.105), command)
        wild = [-9.0, 9.0, -9.0, 9.0, 9.0, 0.5]
        self.assertEqual(clamp_positions(NAMES, wild, 0.022, 1.105), wild)

    def test_without_gripper_joint_passes_through(self):
        self.assertEqual(clamp_positions(NAMES[:5], [1, 2, 3, 4, 5], 0.0, 0.1), [1, 2, 3, 4, 5])

    def test_nan_is_not_replaced_by_a_limit(self):
        out = clamp_positions(NAMES, [0, 0, 0, 0, 0, float('nan')], 0.0, 1.0)
        self.assertNotEqual(out[5], out[5])

    def test_invalid_limits_refused(self):
        for low, high in ((0.5, 0.5), (1.0, 0.0), (float('nan'), 1.0), (0.0, float('inf'))):
            with self.assertRaises(ValueError):
                validate_limits(low, high)

    def test_missing_side_limits_refused(self):
        with self.assertRaises(ValueError):
            side_limits({'gripper_limits_rad': {'left': {'min': 0.0, 'max': 1.0}}}, 'right')
        with self.assertRaises(ValueError):
            side_limits({}, 'left')

    def test_shared_config_limits_are_valid_and_inside_measured_stops(self):
        cfg = json.loads((ROOT / 'devices.json').read_text())
        stops = {'left': (0.002, 1.155), 'right': (-0.086, 0.907)}  # hand-measured, UNVERIFIED
        for side, (closed, opened) in stops.items():
            low, high = side_limits(cfg, side)
            self.assertGreater(low, closed)
            self.assertLess(high, opened)


if __name__ == '__main__':
    unittest.main()
