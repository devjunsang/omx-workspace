"""Fixed-camera pairing: a low pair near a view edge falls back to one view (hardware)."""
from types import SimpleNamespace

import numpy as np
import pytest

from omx_assembly import perception


def _camera(resolution=(640, 480)):
    return SimpleNamespace(resolution=resolution,
                           pixel_on_plane=lambda px, z: np.array([0.15, 0.0, z]),
                           project=lambda pts: np.array([[1e6, 1e6]]))  # outside the other view


def _blob(x, y, area=1500):
    return {'center_px': np.array([x, y], float), 'area': area, 'touches_border': False}


@pytest.mark.parametrize('height,fallback,paired,singles', [
    (0.0051, False, 0, 0),   # strict: dropped as flat
    (0.0051, True, 0, 1),    # hardware: the better view is tried alone
    (-0.0012, True, 0, 0),   # tape-like height stays rejected
    (0.0130, True, 1, 0),    # a normal pair is unchanged
])
def test_low_pair_falls_back_to_the_view_farther_from_its_border(monkeypatch, height, fallback,
                                                                  paired, singles):
    cams = {'camera3': _camera(), 'camera4': _camera()}
    found = {'camera3': [_blob(129, 350)], 'camera4': [_blob(59, 219)]}
    monkeypatch.setattr(perception, 'triangulate',
                        lambda *a: (np.array([0.154, 0.003, height]), 0.0068))
    pairs, rejected = perception.pair_blobs(found, cams, 0.0, None, fallback)
    assert sum(1 for p in pairs if p['gap_m'] is not None) == paired
    single = [p for p in pairs if p['gap_m'] is None]
    assert len(single) == singles
    if singles:
        assert 'camera3' in single[0]  # 129 px from its border vs 59 px in camera4


def test_a_chance_high_crossing_does_not_use_up_the_socket(monkeypatch):
    """Real 081724Z: the socket ray (camera3) met the tape ray (camera4) 93 mm up at a
    0.4 mm gap; the socket's own pair (9.7 mm gap, 14.6 mm high) must still form."""
    cams = {'camera3': _camera(), 'camera4': _camera()}
    socket3, tape4, socket4 = _blob(318, 246), _blob(268, 70), _blob(259, 141)
    found = {'camera3': [socket3], 'camera4': [tape4, socket4]}

    def crossing(cam_a, pixel_a, cam_b, pixel_b):
        if pixel_b[1] == 70:
            return np.array([-0.005, -0.065, 0.0932]), 0.0004
        return np.array([0.007, -0.085, 0.0146]), 0.0097
    monkeypatch.setattr(perception, 'triangulate', crossing)
    pairs, rejected = perception.pair_blobs(found, cams, 0.0, None, True)
    paired = [p for p in pairs if p['gap_m'] is not None]
    assert len(paired) == 1 and paired[0]['camera3'] is socket3 and paired[0]['camera4'] is socket4
    assert any(r['reason'].startswith('flat or out-of-range') for r in rejected)


def test_a_flat_tape_pair_still_uses_up_both_views(monkeypatch):
    cams = {'camera3': _camera(), 'camera4': _camera()}
    found = {'camera3': [_blob(337, 99)], 'camera4': [_blob(297, 68)]}
    monkeypatch.setattr(perception, 'triangulate',
                        lambda *a: (np.array([-0.008, -0.228, -0.004]), 0.0026))
    pairs, _ = perception.pair_blobs(found, cams, 0.0, None, True)
    assert pairs == []  # neither tape view comes back as a one-camera block
