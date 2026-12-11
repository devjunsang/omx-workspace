"""Compare ROS URDF kinematics against the locally compiled MuJoCo model."""
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from .joints import CHANNELS, SIDES


def _numbers(text, default='0 0 0'):
    return np.fromstring(text or default, sep=' ')


def load_kinematics(path):
    """Extract transforms directly from the expanded URDF."""
    root = ET.parse(path).getroot()
    result = {}
    for joint in root.findall('joint'):
        origin, axis, mimic = (joint.find(name) for name in ('origin', 'axis', 'mimic'))
        joint_type = joint.get('type')
        result[joint.find('child').get('link')] = {
            'name': joint.get('name'), 'parent': joint.find('parent').get('link'),
            'type': joint_type, 'xyz': _numbers(origin.get('xyz') if origin is not None else None),
            'rpy': _numbers(origin.get('rpy') if origin is not None else None),
            'axis': _numbers(axis.get('xyz') if axis is not None else None, '1 0 0'),
            'mimic': dict(mimic.attrib) if mimic is not None else None,
        }
    return result


def forward(kinematics, q, link):
    """Compute base-relative homogeneous transforms with URDF RPY semantics."""
    if link == 'link0':
        return np.eye(4)
    joint = kinematics[link]
    matrix = np.eye(4)
    matrix[:3, 3] = joint['xyz']
    rotation = Rotation.from_euler('xyz', joint['rpy'])
    joint_type = joint['type']
    if joint_type in {'continuous', 'revolute'}:
        mimic = joint['mimic']
        angle = q[joint['name']] if mimic is None else (
            q[mimic['joint']] * float(mimic.get('multiplier', 1)) + float(mimic.get('offset', 0)))
        rotation *= Rotation.from_rotvec(joint['axis'] * angle)
    elif joint_type != 'fixed':
        raise ValueError(f'Unsupported URDF joint type: {joint_type}')
    matrix[:3, :3] = rotation.as_matrix()
    return forward(kinematics, q, joint['parent']) @ matrix


def verify_fk(sim, urdf, positions):
    """Compare all articulated link transforms over a sequence of matched samples."""
    ros = load_kinematics(urdf)
    links = [f'link{i}' for i in range(1, 8)] + ['end_effector_link']
    errors = {name: [0.0, 0.0] for name in links}
    for q in positions:
        sim.set_state(q)
        for side in SIDES:
            angles = {name.split('.')[1]: value for name, value in zip(CHANNELS, q)
                      if name.startswith(f'{side}.')}
            base = sim.data.body(f'{side}/link0')
            base_rot = base.xmat.reshape(3, 3)
            for name in links:
                target = forward(ros, angles, name)
                got = sim.data.body(f'{side}/{name}')
                pos = base_rot.T @ (got.xpos - base.xpos)
                rot = base_rot.T @ got.xmat.reshape(3, 3)
                p_error = np.linalg.norm(target[:3, 3] - pos)
                r_error = Rotation.from_matrix(target[:3, :3].T @ rot).magnitude()
                errors[name] = [max(errors[name][0], float(p_error)),
                                max(errors[name][1], float(r_error))]
    return {'urdf': Path(urdf).name, 'mujoco_version': mujoco.__version__,
            'samples_per_arm': len(positions), 'max_link_errors_m_rad': errors}
