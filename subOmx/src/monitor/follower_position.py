"""OMX-F end_effector_link position in the link0 frame, in millimeters."""
from math import cos, sin


def tool_xyz(positions):
    # Joint origins and tool offset in the OMX-F URDF, in meters.
    yaw, shoulder, elbow, wrist, roll = positions
    pitch = shoulder + elbow
    forearm = pitch + wrist
    lateral = -0.0016 * cos(roll)
    tool_z = -0.0016 * sin(roll)
    reach = (
        0.0415 * cos(shoulder) + 0.11315 * sin(shoulder)
        + 0.162 * cos(pitch) + (0.0287 + 0.09193) * cos(forearm)
        + tool_z * sin(forearm)
    )
    height = (
        0.034 + 0.0635 - 0.0415 * sin(shoulder) + 0.11315 * cos(shoulder)
        - 0.162 * sin(pitch) - (0.0287 + 0.09193) * sin(forearm)
        + tool_z * cos(forearm)
    )
    return (
        1000 * (-0.01125 + reach * cos(yaw) - lateral * sin(yaw)),
        1000 * (reach * sin(yaw) + lateral * cos(yaw)),
        1000 * height,
    )
