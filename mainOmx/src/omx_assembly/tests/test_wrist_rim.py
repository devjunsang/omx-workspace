"""Wrist look-down: mat segmentation under low mat saturation and the pose-free rim check."""
from types import SimpleNamespace

import cv2
import numpy as np

from omx_assembly import wrist


def _scene(rim):
    """Teal mat at low saturation (H 88, S 35, V 115) with a white socket top, dark rim."""
    hsv = np.zeros((480, 640, 3), np.uint8)
    hsv[...] = (88, 35, 115)
    cv2.rectangle(hsv, (250, 170), (390, 310), (171, 35, 250), -1)  # white walls
    if rim:
        cv2.rectangle(hsv, (270, 190), (370, 290), (0, 0, 30), 6)     # dark rim
    return cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)


def test_low_saturation_mat_is_not_block():
    block, _, mat = wrist.segment(_scene(rim=False))
    assert block.mean() < 0.08          # only the socket (~6 % of the view)
    assert mat.mean() > 0.85


def _camera():
    return SimpleNamespace(project=lambda p: np.array([[320.0, 240.0]]))


def test_enclosed_dark_rim_tells_up_from_a_closed_face():
    up = wrist.enclosed_dark_fraction(_scene(rim=True), _camera(), np.zeros(3))
    closed = wrist.enclosed_dark_fraction(_scene(rim=False), _camera(), np.zeros(3))
    assert up > 0.05
    assert closed < 0.02
