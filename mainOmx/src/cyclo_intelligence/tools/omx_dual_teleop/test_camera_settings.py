import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from camera_settings import parse_controls, read_preset, save_preset, update, validate


REPORT = """brightness 0x00980900 (int) : min=-64 max=64 step=1 default=0 value=0
private_control 0x00980901 (int) : min=0 max=64 step=1 default=0 value=0
auto_exposure 0x009a0901 (menu) : min=0 max=3 default=3 value=3
    1: Manual Mode
    3: Aperture Priority Mode
exposure_time_absolute 0x009a0902 (int) : min=1 max=5000 step=1 default=156 value=156 flags=inactive
"""


class CameraSettingsTests(unittest.TestCase):
    def test_menu_limits_and_manual_dependency(self):
        controls = parse_controls(REPORT)
        self.assertNotIn('private_control', controls)
        with self.assertRaises(ValueError):
            validate(controls, {'auto_exposure': 2})
        with self.assertRaises(ValueError):
            validate(controls, {'exposure_time_absolute': 200})
        validate(controls, {'auto_exposure': 1, 'exposure_time_absolute': 200})

    def test_failed_readback_rolls_back_before_persist(self):
        store_attempts = []
        with patch('camera_settings.v4l', return_value=REPORT), patch('camera_settings.set_values') as apply:
            with self.assertRaisesRegex(ValueError, 'did not retain'):
                update('/dev/video2', parse_controls(REPORT), {'brightness': 1}, store_attempts.append)
        self.assertEqual(apply.call_args_list[-1].args[1], {'brightness': 0})
        self.assertEqual(store_attempts, [])

    def test_replaced_usb_mapping_does_not_load_previous_preset(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'camera1.json'
            identity = {'usb_alias': '/dev/v4l/by-path/test', 'model': 'USB Camera'}
            values = {'brightness': 1}
            save_preset(path, identity, values)
            self.assertEqual(json.loads(path.read_text())['schema_version'], 1)
            self.assertEqual(read_preset(path, identity), values)
            self.assertEqual(read_preset(path, {**identity, 'usb_alias': '/dev/v4l/by-path/other'}), {})


if __name__ == '__main__':
    unittest.main()
