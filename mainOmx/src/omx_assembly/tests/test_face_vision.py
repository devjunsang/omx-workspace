"""Image geometry tests for observed and inferred aperture edges."""

import cv2
import numpy as np
import pytest

from omx_assembly.face_vision import Projection, fit_socket_faces


@pytest.mark.parametrize('occlusion, expected', [
    ('none', 'observed'), ('half', 'partial'), ('full', 'inferred'),
])
def test_socket_opening_uses_visible_edges_and_refuses_a_covered_center(occlusion, expected):
    face = np.array([[175., 80.], [447., 112.], [419., 360.], [155., 333.]])
    aperture = np.array([[258., 155.], [360., 171.], [349., 271.], [246., 256.]])
    shift = np.array([9., -7.])
    # Teal mat with low enough saturation to pass a plain white-mask threshold.
    image = np.full((480, 640, 3), (118, 116, 99), dtype=np.uint8)
    cv2.fillConvexPoly(image, np.int32(face + shift), (232, 225, 215))
    cv2.fillConvexPoly(image, np.int32(aperture + shift), (34, 32, 30))
    if occlusion == 'half':
        image[140:300, 318:400] = (18, 18, 18)
    elif occlusion == 'full':
        image[120:300, 225:400] = (18, 18, 18)
    fit = fit_socket_faces(image, Projection({'+z': face}, aperture))
    assert len(fit.white_outline) == 4
    assert not fit.outline_clipped
    assert fit.aperture_status == expected
    assert fit.projection.aperture is not None
    if occlusion == 'full':
        assert fit.aperture_center_px is None
    else:
        np.testing.assert_allclose(fit.projection.aperture, aperture + shift, atol=3)


def test_three_visible_faces_form_a_six_vertex_silhouette():
    faces = {
        '+z': np.array([[140, 110], [380, 90], [465, 180], [225, 200]]),
        '-x': np.array([[140, 110], [225, 200], [225, 380], [140, 290]]),
        '-y': np.array([[225, 200], [465, 180], [465, 360], [225, 380]]),
    }
    image = np.full((480, 640, 3), (120, 115, 32), dtype=np.uint8)
    for vertices, shade in zip(faces.values(), (245, 200, 224)):
        cv2.fillConvexPoly(image, vertices, (shade, shade, shade))
    fit = fit_socket_faces(image, Projection(faces, aperture=None))
    assert len(fit.white_outline) == 6
    assert not fit.outline_clipped
    assert fit.aperture_status == 'hidden'
    assert all(sum(fit.support[name]) >= 2 for name in faces)
