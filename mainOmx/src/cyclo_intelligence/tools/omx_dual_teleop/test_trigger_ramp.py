"""Unit tests for the Leader trigger start ramp (no ROS needed)."""
import pytest

from trigger_ramp import RATE_HZ, TARGET_RAD, main, ramp


def test_target_is_official_start_command():
    assert TARGET_RAD == -0.7


def test_ramp_ends_on_target_with_small_steps():
    points = ramp(0.18, TARGET_RAD, 3.0)
    assert len(points) == round(3.0 * RATE_HZ)
    assert points[-1] == pytest.approx(TARGET_RAD)
    steps = [abs(b - a) for a, b in zip([0.18] + points, points)]
    assert max(steps) == pytest.approx((0.18 - TARGET_RAD) / len(points))
    assert max(steps) < 0.02


def test_ramp_is_monotonic_toward_target():
    points = ramp(-1.2, TARGET_RAD, 1.0)
    assert all(b > a for a, b in zip(points, points[1:]))


def test_ramp_from_target_stays_on_target():
    assert set(ramp(TARGET_RAD, TARGET_RAD, 2.0)) == {TARGET_RAD}


def test_short_duration_still_reaches_target():
    assert ramp(0.0, TARGET_RAD, 0.001) == [TARGET_RAD]


def test_non_positive_duration_rejected():
    with pytest.raises(SystemExit):
        main(['--ns', '/omx/left/leader', '--duration', '0'])
