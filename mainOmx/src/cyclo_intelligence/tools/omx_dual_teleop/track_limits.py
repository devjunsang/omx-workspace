"""Follower tracking limits as a fraction of the motors' own position profile.

Without smoother.py the official Follower still moves under the DYNAMIXEL
position profile that omx_f.ros2_control.xacro writes to every motor
(Profile Velocity / Profile Acceleration). That profile is the "unlimited"
speed of the direct Leader -> Follower path; smoother.py tracks at --ratio of it.

Units from the ROBOTIS e-manual control tables of XL430-W250 and XL330-M288
(both used in OMX-F): Profile Velocity 0.229 rev/min, Profile Acceleration
214.577 rev/min^2. The slowest profile over all motors is used.
"""
import math
import re

VELOCITY_UNIT_RAD_S = 0.229 * 2 * math.pi / 60
ACCELERATION_UNIT_RAD_S2 = 214.577 * 2 * math.pi / 3600
_PARAM = re.compile(r'<param name="Profile (Velocity|Acceleration)">\s*(\d+)\s*</param>')


def profile_limits(urdf_xml):
    """(velocity rad/s, acceleration rad/s^2): slowest profile in the description."""
    values = {'Velocity': [], 'Acceleration': []}
    for name, raw in _PARAM.findall(urdf_xml):
        values[name].append(int(raw))
    for name, found in values.items():
        if not found:
            raise ValueError(f'No Profile {name} in the Follower description')
        if min(found) <= 0:
            # 0 means "no profile limit" on DYNAMIXEL: there is no finite reference speed.
            raise ValueError(f'Profile {name} 0 (unlimited): cannot derive a tracking limit')
    return (min(values['Velocity']) * VELOCITY_UNIT_RAD_S,
            min(values['Acceleration']) * ACCELERATION_UNIT_RAD_S2)


def track_limits(urdf_xml, ratio):
    if not 0 < ratio <= 1:
        raise ValueError('track ratio must be in (0, 1]')
    velocity, acceleration = profile_limits(urdf_xml)
    return velocity * ratio, acceleration * ratio
