"""
OMX-F 해석적 IK (5축: yaw + 평면 3링크 + roll).

치수는 open_manipulator_description/urdf/omx_f/omx_f_arm.urdf.xacro 기준.
좌표계: 팔 베이스(link0 = <ns>/world) 기준, 단위 m / rad.
pitch: 그리퍼 방향 (0 = 수평 전방, -pi/2 = 수직 아래).
"""
import math

J1_X = -0.01125          # joint1 축 x 위치
J2_Z = 0.034 + 0.0635    # joint2 높이
L2X, L2Z = 0.0415, 0.11315
L2 = math.hypot(L2X, L2Z)
PHI2_0 = math.atan2(L2Z, L2X)   # q2=0 일 때 link2 방향각
L3 = 0.162
L4 = 0.0287 + 0.09193           # joint4 -> end_effector_link


class IKError(ValueError):
    pass


def ik(x, y, z, pitch=0.0, roll=0.0, elbow_up=True):
    """end_effector_link 위치 (x,y,z) + pitch -> [q1..q5]."""
    dx = x - J1_X
    q1 = math.atan2(y, dx)
    r = math.hypot(dx, y)
    wr = r - L4 * math.cos(pitch)
    wz = z - J2_Z - L4 * math.sin(pitch)
    d = math.hypot(wr, wz)
    if d > L2 + L3 - 1e-6 or d < abs(L2 - L3) + 1e-6:
        raise IKError(f'도달 불가: r={r:.3f} z={z:.3f} pitch={pitch:.2f} (d={d:.3f})')
    beta = math.acos((L2 * L2 + d * d - L3 * L3) / (2 * L2 * d))
    gamma = math.atan2(wz, wr)
    phi2 = gamma + beta if elbow_up else gamma - beta
    er, ez = L2 * math.cos(phi2), L2 * math.sin(phi2)
    phi3 = math.atan2(wz - ez, wr - er)
    q2 = PHI2_0 - phi2
    q3 = -phi3 - q2
    q4 = -pitch - q2 - q3
    return [q1, q2, q3, q4, roll]


def fk(q):
    """[q1..q5] -> (x, y, z, pitch). 검증용."""
    q1, q2, q3, q4, _ = q
    phi2 = PHI2_0 - q2
    phi3 = -(q2 + q3)
    phi4 = -(q2 + q3 + q4)
    r = L2 * math.cos(phi2) + L3 * math.cos(phi3) + L4 * math.cos(phi4)
    z = J2_Z + L2 * math.sin(phi2) + L3 * math.sin(phi3) + L4 * math.sin(phi4)
    return (J1_X + r * math.cos(q1), r * math.sin(q1), z, phi4)


# 그리퍼: 조(jaw)가 z축으로 회전, 피벗에서 EE 점까지 약 62mm
JAW_LEN = 0.0919 - 0.0295


def gripper_for_width(w, squeeze=0.002):
    """물체 폭 w(m)를 잡는 gripper_joint_1 값 (0=닫힘, 1=열림)."""
    half = max(w / 2 - squeeze, 0.0)
    return math.asin(min(half / JAW_LEN, 1.0))


GRIPPER_OPEN = 0.9
