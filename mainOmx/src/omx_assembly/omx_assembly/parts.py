"""CAD geometry of the two blocks and their resting states on the mat.

Part frames follow the STL files used by omx_simulation: origin at the centre of the
bottom face, millimetres, +z up.
- female (U, socket): outer box 28 x 24 x 27 mm, square opening 14.5 mm on the +z face.
- male (T): head plate 28 x 24 x 9 mm (z 0-9) and leg 14 x 14 mm (z 9-26).
"""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from omx_simulation.scene import PACKAGE, stl_vertices

FEMALE_SIZE_MM = (28.0, 24.0, 27.0)
SOCKET_HALF_MM = 7.25
HEAD_SIZE_MM = (28.0, 24.0, 9.0)
LEG_HALF_MM = 7.0
LEG_TOP_MM = 26.0


@dataclass(frozen=True)
class Face:
    """One flat face of a part in its local frame (mm)."""

    name: str
    center: tuple
    normal: tuple
    size: tuple  # extents along the two in-plane axes


def _box_faces(prefix, half, z0, z1):
    hx, hy = half
    zc, hz = (z0 + z1) / 2, z1 - z0
    return [
        Face(f'{prefix}+x', (hx, 0, zc), (1, 0, 0), (2 * hy, hz)),
        Face(f'{prefix}-x', (-hx, 0, zc), (-1, 0, 0), (2 * hy, hz)),
        Face(f'{prefix}+y', (0, hy, zc), (0, 1, 0), (2 * hx, hz)),
        Face(f'{prefix}-y', (0, -hy, zc), (0, -1, 0), (2 * hx, hz)),
        Face(f'{prefix}+z', (0, 0, z1), (0, 0, 1), (2 * hx, 2 * hy)),
        Face(f'{prefix}-z', (0, 0, z0), (0, 0, -1), (2 * hx, 2 * hy)),
    ]


FACES = {
    'female': _box_faces('', (14.0, 12.0), 0.0, 27.0),
    'male': _box_faces('head', (14.0, 12.0), 0.0, 9.0)
    + [f for f in _box_faces('leg', (LEG_HALF_MM, LEG_HALF_MM), 9.0, LEG_TOP_MM)
       if f.name != 'leg-z'],
}
OPENING_FACE = '+z'  # female socket opening


def _vertex_groups():
    female = np.unique(stl_vertices(PACKAGE / 'assets/square_female_c025.stl'), axis=0)
    male = np.unique(stl_vertices(PACKAGE / 'assets/square_male.stl'), axis=0)
    in_leg = (np.abs(male[:, :2]) <= LEG_HALF_MM + 1e-3).all(axis=1) & (male[:, 2] >= 9)
    return {'female': [female], 'male': [male[~in_leg], male[in_leg]]}


# Convex groups used for silhouettes: female box; male head and leg.
GROUPS = _vertex_groups()


def _side_supports(tilt=None):
    states = []
    for name, axis, angle in (('+x', 'y', 90), ('-x', 'y', -90),
                              ('+y', 'x', -90), ('-y', 'x', 90)):
        support = Rotation.from_euler(axis, angle, degrees=True)
        if tilt is not None:
            # The T rests on its head edge and leg end: tip the leg down until both touch.
            leg = support.apply([0, 0, 1])
            hinge = np.cross(leg, [0, 0, -1])
            spare = 14.0 - LEG_HALF_MM if name[1] == 'x' else 12.0 - LEG_HALF_MM
            support = Rotation.from_rotvec(
                hinge / np.linalg.norm(hinge) * np.arctan2(spare, LEG_TOP_MM - 9.0)) * support
        states.append((name, support))
    return states


# Discrete resting states (rotation applied before the yaw about world z).
STATES = {
    'female': [('opening_up', Rotation.identity()),
               ('opening_down', Rotation.from_euler('x', 180, degrees=True))]
    + [(f'opening_side{n}', r) for n, r in _side_supports()],
    'male': [('leg_up', Rotation.identity()),
             ('leg_down', Rotation.from_euler('x', 180, degrees=True))]
    + [(f'lying{n}', r) for n, r in _side_supports(tilt=True)],
}


def resting_rotation(part, state, yaw_rad):
    """World rotation of a part in a resting state with a yaw about world z."""
    support = dict(STATES[part])[state]
    return Rotation.from_euler('z', yaw_rad) * support


def resting_height_m(part, rotation):
    """Origin height above the mat for the lowest vertex to touch it."""
    low = min(rotation.apply(group)[:, 2].min() for group in GROUPS[part])
    return -low / 1000.0
