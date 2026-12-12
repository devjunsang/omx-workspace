"""Image geometry tests for observed and inferred aperture edges."""

from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from omx_assembly.cameras import Camera
from omx_assembly import wrist
from omx_assembly.face_vision import (Projection, TopFaceTracker, fit_socket_faces,
                                      project_socket_top, top_face_status, top_outline_delta_xy)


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


def test_ransac_fits_cropped_outline_without_using_frame_edge():
    face = np.array([[-65, 35], [155, 70], [142, 190], [-46, 166]])
    image = np.full((240, 320, 3), (118, 116, 99), dtype=np.uint8)
    cv2.fillConvexPoly(image, face, (230, 230, 230))
    # A small irregular contour fragment should not drag the fitted line.
    cv2.circle(image, (154, 102), 7, (230, 230, 230), -1)
    fit = fit_socket_faces(image, Projection({'+z': face}, aperture=None))
    assert fit.frame_cut_sides == ('left',)
    assert not fit.search_cut
    assert len(fit.outer_segments) == 3
    assert all(np.min(segment[:, 0]) >= 5 for segment in fit.outer_segments)
    longest = max(fit.outer_segments, key=lambda s: min(s[:, 0]))
    delta = face[2] - face[1]
    dx, dy = (longest - face[1]).T
    assert max(abs(dx * delta[1] - dy * delta[0])) / np.linalg.norm(delta) < 2


def test_project_socket_top_excludes_a_side_opening():
    class OverheadCamera:
        def faces_camera(self, center, normal, min_cos):
            return normal[2] > min_cos

        def project(self, points):
            return points[:, :2] * 3000

    camera = OverheadCamera()
    up = project_socket_top(camera, Rotation.identity(), np.zeros(3))
    side = project_socket_top(camera, Rotation.from_euler('x', np.pi / 2), np.zeros(3))
    assert set(up.faces) == {'+z'}
    assert up.aperture is not None
    assert set(side.faces) == {'+y'}
    assert side.aperture is None


def test_top_face_tracker_uses_motion_but_requires_current_frame_evidence():
    face = np.array([[70, 55], [222, 55], [222, 195], [70, 195]])
    aperture = np.array([[98, 80], [196, 80], [196, 173], [98, 173]])
    prior = Projection({'+z': face}, aperture)
    background = (116, 114, 98)
    tracker = TopFaceTracker()

    for x, y in ((0, 0), (11, 5), (24, 11), (37, 18)):
        shift = np.array([x, y])
        image = np.full((280, 360, 3), background, dtype=np.uint8)
        cv2.fillConvexPoly(image, face + shift, (231, 231, 231))
        cv2.fillConvexPoly(image, aperture + shift, (38, 38, 38))
        # Add stable, distinct texture inside the top plane for optical flow.
        for cx, cy in ((81, 69), (134, 66), (211, 70), (81, 147), (213, 143), (125, 184)):
            cv2.circle(image, (cx + x, cy + y), 3, (155, 155, 155), -1)
        fit, inliers = tracker.update(image, prior)
        assert top_face_status(fit) == 'observed'
        if x:
            assert inliers >= 6
        np.testing.assert_allclose(fit.projection.faces['+z'], face + shift, atol=3)

    blank = np.full_like(image, background)
    for _ in range(4):
        fit, inliers = tracker.update(blank, prior)
        assert inliers == 0
        assert top_face_status(fit) == 'inferred'
        assert fit.aperture_center_px is None

    fit, inliers = tracker.update(image, prior)
    assert inliers == 0
    assert top_face_status(fit) == 'observed'


def test_top_outline_ignores_parallel_edges_on_mat_and_aperture():
    face = np.array([[110, 70], [266, 70], [266, 200], [110, 200]])
    image = np.full((280, 380, 3), (126, 122, 43), dtype=np.uint8)
    cv2.rectangle(image, (81, 45), (293, 225), (50, 83, 15), 6)
    cv2.fillConvexPoly(image, face, (218, 218, 218))
    rim = np.array([[135, 89], [241, 89], [241, 181], [135, 181]])
    cv2.polylines(image, [rim], True, (20, 20, 20), 5)
    shifted_prior = Projection({'+z': face - [20, 17]}, rim - [20, 17])
    fit, _ = TopFaceTracker().update(image, shifted_prior)
    assert top_face_status(fit) == 'observed'
    np.testing.assert_allclose(fit.projection.faces['+z'], face, atol=3)

    mat_only = np.full_like(image, (126, 122, 43))
    cv2.polylines(mat_only, [face], True, (50, 83, 15), 6)
    fit, _ = TopFaceTracker().update(mat_only, Projection({'+z': face}, None))
    assert top_face_status(fit) == 'inferred'
    assert not fit.outer_segments


def test_top_outline_delta_projects_observed_corners_to_the_horizontal_plane():
    camera = Camera('left_wrist', np.array([0., 0., .2]), np.diag([1., -1., -1.]),
                    np.array([[500., 0., 320.], [0., 500., 240.], [0., 0., 1.]]), (640, 480))
    rotation = Rotation.identity()
    nominal = np.zeros(3)
    displaced = np.array([.004, -.003, 0.])
    observed = project_socket_top(camera, rotation, displaced)
    fit = SimpleNamespace(projection=observed, support={'+z': (True, True, True, True)})
    np.testing.assert_allclose(top_outline_delta_xy(camera, rotation, nominal, fit),
                               displaced[:2], atol=1e-9)
    fit.support['+z'] = (True, False, False, False)
    assert top_outline_delta_xy(camera, rotation, nominal, fit) is None


def test_saved_gripper_row_does_not_enter_the_lateral_correction(monkeypatch):
    camera = Camera('wrist', np.array([0., 0., .2]), np.diag([1., -1., -1.]),
                    np.array([[500., 0., 320.], [0., 500., 240.], [0., 0., 1.]]), (640, 480))
    rotation = Rotation.identity()
    origin = np.zeros(3)
    point = np.array([0., 0., .025])
    fitted = np.array([.006, -.009, 0.])
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    monkeypatch.setattr(wrist, '_fit_grasp_silhouette', lambda *args: (rotation, fitted, .9))

    def correction(row, closing):
        return wrist.grasp_midpoint_error('female', rotation, origin, point, closing, image, camera,
                                          {'image_size_px': [640, 480], 'pad_midpoint_px': [320, row]})

    for row in (164, 321):
        fit = correction(row, np.array([1., 0., 0.]))
        np.testing.assert_allclose(fit['error_xy_m'], [.006, 0.], atol=1e-9)
    assert correction(164, np.array([0., 1., 0.])) is None
