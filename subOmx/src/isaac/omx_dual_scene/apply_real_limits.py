"""Set OMX Follower joint limits in the Isaac scene and URDF from real-robot sources.

Run with Isaac Sim's Python (it rewrites omx_dual_table.usdc and omx_f.urdf in place):
    ~/isaacsim/python.sh subOmx/src/isaac/omx_dual_scene/apply_real_limits.py

Sources (2026-12-08):
- Dynamixel Min/Max Position Limit in the official
  open_manipulator_description/ros2_control/omx_f.ros2_control.xacro (IDs 12-15), converted with the
  dynamixel_hardware_interface model rule rad = tick * 0.0015339807878856412 - pi.
- joint1 (ID 11) runs in extended position mode and has no position limit there; the scene keeps +-2 pi.
- gripper_joint_1: right Follower stops hand-measured 2026-12-07 (closed -0.086, open +0.907 rad,
  torque off). The current left Follower (4FE67225) is not measured yet, so both arms use these stops.
- The sobin recordings (Task 1-3, 2026-12-07) go slightly past some of these values, so each limit is
  widened to cover the recorded follower range plus MARGIN. Simulated replays of those demos must not
  hit a limit the real arm did not hit.
"""
import math
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
TICK = 0.0015339807878856412
MARGIN = 0.02  # rad


def tick(t):
    return t * TICK - math.pi


OFFICIAL = {  # rad
    'joint1': (-2 * math.pi, 2 * math.pi),
    'joint2': (tick(830), tick(3129)),
    'joint3': (tick(1024), tick(3140)),
    'joint4': (tick(0), tick(4095)),
    'joint5': (tick(0), tick(4095)),
    'gripper_joint_1': (-0.086, 0.907),
}
RECORDED = {  # min/max over both follower arms in all sobin episodes, rad
    'joint1': (-1.686, 1.695),
    'joint2': (-1.896, 0.884),
    'joint3': (-1.511, 1.707),
    'joint4': (-1.546, 1.821),
    'joint5': (-1.852, 1.532),
    'gripper_joint_1': (-0.192, 0.793),
}
LIMITS = {}
for name, (lo, hi) in OFFICIAL.items():
    rlo, rhi = RECORDED[name]
    LIMITS[name] = (min(lo, rlo - MARGIN), max(hi, rhi + MARGIN))
LIMITS['gripper_joint_2'] = (-LIMITS['gripper_joint_1'][1], -LIMITS['gripper_joint_1'][0])  # mimic, multiplier -1


def patch_urdf(path):
    text = path.read_text()
    for name, (lo, hi) in LIMITS.items():
        pat = re.compile(r'(<joint name="%s" type="revolute">.*?<limit [^>]*?lower=")[^"]*(" upper=")[^"]*(")' % name, re.S)
        text, n = pat.subn(lambda m: f'{m.group(1)}{lo:.6f}{m.group(2)}{hi:.6f}{m.group(3)}', text)
        assert n == 1, name
    path.write_text(text)


def patch_usd(path):
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True})
    from pxr import Usd, UsdPhysics
    stage = Usd.Stage.Open(str(path))
    done = []
    for arm in ('LeftFollower', 'RightFollower'):
        for name, (lo, hi) in LIMITS.items():
            prim = stage.GetPrimAtPath(f'/World/{arm}/Joints/{name}')
            joint = UsdPhysics.RevoluteJoint(prim)
            assert joint, prim.GetPath()
            joint.GetLowerLimitAttr().Set(math.degrees(lo))
            joint.GetUpperLimitAttr().Set(math.degrees(hi))
            done.append(str(prim.GetPath()))
    stage.GetRootLayer().Save()
    app.close()
    return done


if __name__ == '__main__':
    for name, (lo, hi) in LIMITS.items():
        print(f'{name:16s} {lo:+.4f} .. {hi:+.4f} rad  ({math.degrees(lo):+.2f} .. {math.degrees(hi):+.2f} deg)')
    patch_urdf(HERE / 'omx_f.urdf')
    print('patched joints:', len(patch_usd(HERE / 'omx_dual_table.usdc')))
