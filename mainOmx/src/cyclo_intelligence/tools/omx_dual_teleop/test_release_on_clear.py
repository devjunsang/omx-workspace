"""Clear detection for release_on_clear.py (no ROS, no hardware)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from release_on_clear import cleared  # noqa: E402


def test_clear_after_inference_releases():
    assert cleared(iter([0, 1, 2, 2, 3, 2, 0]))


def test_pause_keeps_torque():
    assert not cleared(iter([0, 1, 2, 3, 3, 3]))


def test_failed_load_does_not_release():
    # LOADING -> READY (load error) never reached INFERENCING.
    assert not cleared(iter([0, 1, 0, 0]))


def test_idle_ready_does_not_release():
    assert not cleared(iter([0, 0, 0]))
