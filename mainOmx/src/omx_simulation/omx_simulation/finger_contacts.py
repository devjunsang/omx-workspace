"""CAD-based compound collision shapes for the OMX finger links."""
from functools import lru_cache

import mujoco
import numpy as np
from scipy.spatial import ConvexHull

from .scene import stl_vertices


@lru_cache(maxsize=2)
def finger_segments(path):
    """Build separate convex envelopes along the root, curve and distal pad."""
    triangles = stl_vertices(path).reshape(-1, 3, 3)
    start = triangles.reshape(-1, 3)
    end = np.roll(triangles, -1, axis=1).reshape(-1, 3)
    candidates = []
    for plane in (28.0, 47.0, 57.0):
        mask = (start[:, 0] - plane) * (end[:, 0] - plane) < 0
        a, b = start[mask], end[mask]
        scale = (plane - a[:, 0]) / (b[:, 0] - a[:, 0])
        candidates.append(a + scale[:, None] * (b - a))
        candidates[-1][:, 0] = plane
    points = np.concatenate([start, *candidates])
    result = []
    for low, high in ((-np.inf, 28), (28, 47), (47, 57), (57, np.inf)):
        vertices = np.unique(points[(points[:, 0] >= low) & (points[:, 0] <= high)]
                             .round(6), axis=0)
        envelope = ConvexHull(vertices)
        faces = envelope.simplices.copy()
        p, q, r = (vertices[faces[:, k]] for k in range(3))
        facing_in = np.einsum('ij,ij->i', np.cross(q - p, r - p),
                              envelope.equations[:, :3]) < 0
        faces[facing_in] = faces[facing_in, ::-1]
        result.append(((vertices * .001).ravel(), faces.ravel()))
    return tuple(result)


PAD_KEYS = {'segments', 'friction', 'condim', 'solref', 'solimp', 'source', 'status'}


def pad_contact(pad):
    """Validate the optional fingertip pad material and return its contact overrides."""
    if pad is None:
        return set(), {}
    if not isinstance(pad, dict) or not set(pad) <= PAD_KEYS:
        raise ValueError(f'Finger pad accepts only {sorted(PAD_KEYS)}')
    segments = set(pad.get('segments', ()))
    if not segments or not segments <= {0, 1, 2, 3}:
        raise ValueError('Finger pad segments must be a non-empty subset of 0-3')
    friction = np.asarray(pad.get('friction', ()), float)
    if friction.shape != (3,) or not np.isfinite(friction).all() or (friction < 0).any() \
            or friction[0] <= 0:
        raise ValueError('Finger pad friction needs sliding, torsional and rolling values')
    condim = pad.get('condim', 3)
    if condim not in (1, 3, 4, 6):
        raise ValueError('Finger pad contact dimension must be 1, 3, 4 or 6')
    overrides = {'friction': friction, 'condim': condim, 'priority': 1}
    if 'solref' in pad or 'solimp' in pad:
        from .scene import part_collision
        _, stiffness = part_collision({k: pad[k] for k in ('solref', 'solimp') if k in pad})
        overrides.update({k: v for k, v in stiffness.items() if k != 'solmix'})
    # Priority makes the pad's parameters, not a mix with the block's, define the contact.
    return segments, overrides


def add_finger_contacts(spec, side, meshes, pad=None):
    """Replace each full-finger convex collision hull with its CAD sections."""
    pad_segments, pad_overrides = pad_contact(pad)
    for link, file in ((6, 'follower_07_gripper_motorized.stl'),
                       (7, 'follower_08_gripper_gear.stl')):
        body = spec.body(f'{side}/link{link}')
        original = next(geom for geom in body.geoms if geom.group == 3)
        contact = {key: getattr(original, key) for key in (
            'contype', 'conaffinity', 'condim', 'friction', 'solref', 'solimp')}
        original.contype = original.conaffinity = 0
        for index, (vertices, faces) in enumerate(finger_segments(meshes / file)):
            name = f'{side}/finger_{link}_segment_{index}'
            spec.add_mesh(name=name, uservert=vertices, userface=faces)
            options = {**contact, **(pad_overrides if index in pad_segments else {})}
            body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_MESH, group=3,
                          meshname=name, mass=0, **options)
