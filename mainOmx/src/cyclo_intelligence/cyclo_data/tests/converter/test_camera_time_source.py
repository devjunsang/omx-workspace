"""ConversionConfig.camera_time_source selects the clock for camera alignment."""
import numpy as np

from cyclo_data.converter.base_converter import ConversionConfig
from cyclo_data.reader.frame_timestamps import FrameTimestamps


def test_default_is_header(monkeypatch):
    monkeypatch.delenv('CYCLO_CAMERA_TIME_SOURCE', raising=False)
    assert ConversionConfig(repo_id='r', output_dir='o').camera_time_source == 'header'


def test_environment_overrides_default(monkeypatch):
    monkeypatch.setenv('CYCLO_CAMERA_TIME_SOURCE', 'recv')
    assert ConversionConfig(repo_id='r', output_dir='o').camera_time_source == 'recv'


def test_recv_alignment_ignores_offset_header_clock():
    # Header clock runs 450 ms behind the receive clock, as in the sobin recordings.
    recv = np.arange(10, dtype=np.int64) * 33_000_000 + 1_000_000_000
    ft = FrameTimestamps(camera='camera3', frame_index=np.arange(10, dtype=np.int32),
                         header_stamp_ns=recv - 450_000_000, recv_ns=recv)
    grid = np.array([recv[3] + 1], dtype=np.int64)
    assert ft.map_to_grid(grid, time_source='recv')[0] == 3
    assert ft.map_to_grid(grid, time_source='header')[0] == 9  # header picks a later frame
