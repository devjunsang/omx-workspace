"""Named channels shared by the local Cyclo recordings and the twin."""

SIDES = ('left', 'right')
JOINTS = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1')
CHANNELS = tuple(f'{side}.{joint}' for side in SIDES for joint in JOINTS)
