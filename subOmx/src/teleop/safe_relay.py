"""Leader -> follower relay: starts paused, ramps slowly to match, limits speed."""
import math, subprocess, sys, threading, time
import xml.etree.ElementTree as ET
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from ament_index_python.packages import get_package_share_directory

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
RATE, SYNC_V, TRACK_V, SYNC_EPS, STALE, MARGIN = 100.0, 0.3, 5.0, 0.05, 0.3, 0.03
TICK = 2 * math.pi / 4096
MOTOR = {'joint2': ((830-2048)*TICK, (3129-2048)*TICK), 'joint3': ((1024-2048)*TICK, (3140-2048)*TICK),
         'joint4': (-math.pi, math.pi), 'joint5': (-math.pi, math.pi)}

# Trigger measured 0.104 (fully pulled) .. 0.70 (released); official closed = 0.
G_PULLED, G_OPEN, G_CLOSED = 0.11, 0.70, -0.10  # below 0 = squeeze
def grip(v):
    return max(G_CLOSED, G_CLOSED + (v - G_PULLED) * (G_OPEN - G_CLOSED) / (G_OPEN - G_PULLED))

def limits():
    x = get_package_share_directory('open_manipulator_description') + '/urdf/omx_f/omx_f.urdf.xacro'
    root = ET.fromstring(subprocess.check_output(['xacro', x]))
    out = {}
    for j in root.findall('joint'):
        l = j.find('limit')
        if j.get('name') in JOINTS and l is not None:
            lo, hi = float(l.get('lower')), float(l.get('upper'))
            if j.get('name') in MOTOR:
                lo, hi = max(lo, MOTOR[j.get('name')][0]), min(hi, MOTOR[j.get('name')][1])
            out[j.get('name')] = (lo + MARGIN, hi - MARGIN)
    assert set(out) == set(JOINTS), 'missing joint limits'
    return out

class Relay(Node):
    def __init__(self):
        super().__init__('omx_safe_relay')
        self.lim = limits()
        for j in JOINTS: print(f'  limit {j}: {self.lim[j][0]:.2f} .. {self.lim[j][1]:.2f}')
        self.leader = self.follower = self.cmd = None
        self.tl = self.tf = 0.0
        self.lag = 0
        self.state = 'PAUSED'
        self.pub = self.create_publisher(JointTrajectory, '/leader/joint_trajectory', 10)
        self.create_subscription(JointTrajectory, '/leader/raw_joint_trajectory', self.on_l, 10)
        self.create_subscription(JointState, '/joint_states', self.on_f, 10)
        self.create_timer(1 / RATE, self.tick)
    def grab(self, names, pos):
        m = dict(zip(names, pos))
        v = [m.get(j, math.nan) for j in JOINTS]
        return v if all(math.isfinite(x) for x in v) else None
    def on_l(self, m):
        v = self.grab(m.joint_names, m.points[0].positions) if m.points else None
        if v: self.leader, self.tl = v, time.monotonic()
    def on_f(self, m):
        v = self.grab(m.name, m.position)
        if v: self.follower, self.tf = v, time.monotonic()
    def fresh(self):
        n = time.monotonic()
        return self.leader and self.follower and n - self.tl < STALE and n - self.tf < STALE
    def pause(self, why):
        if self.state != 'PAUSED':
            self.state = 'PAUSED'; print(f'[일시정지] {why}', flush=True)
    def show(self):
        if not self.fresh(): print('리더/팔로워 데이터 대기 중', flush=True); return
        for j, a, b in zip(JOINTS, self.leader, self.follower):
            print(f'  {j:16s} 리더 {math.degrees(a):7.1f}  팔로워 {math.degrees(b):7.1f}  차이 {math.degrees(a-b):7.1f} deg', flush=True)
    def toggle(self):
        if self.state != 'PAUSED': self.pause('사용자 요청'); return
        if not self.fresh(): print('시작 불가: 데이터가 없거나 끊겼습니다', flush=True); return
        n = self.count_publishers('/leader/joint_trajectory')
        if n != 1: print(f'시작 불가: 다른 명령 노드가 있습니다 ({n})', flush=True); return
        self.show(); self.cmd = list(self.follower); self.lag = 0; self.state = 'SYNC'
        print('[맞추는 중] 팔로워가 리더 자세로 천천히 이동합니다', flush=True)
    def tick(self):
        if self.state == 'PAUSED': return
        if not self.fresh(): self.pause('데이터 끊김'); return
        step = (SYNC_V if self.state == 'SYNC' else TRACK_V) / RATE
        want = self.leader[:5] + [grip(self.leader[5])]
        tgt = [min(max(v, self.lim[j][0]), self.lim[j][1]) for j, v in zip(JOINTS, want)]
        if self.state == 'SYNC' and all(abs(t - c) < SYNC_EPS for t, c in zip(tgt, self.cmd)):
            self.state = 'TRACK'; print('[추종 중] 리더를 따라갑니다', flush=True)
        # Fast motion lags briefly; a real jam persists (or is very large).
        err = max(abs(c - f) for c, f in zip(self.cmd[:5], self.follower[:5]))
        self.lag = self.lag + 1 if err > 0.6 else 0
        if err > 1.0 or self.lag > 0.25 * RATE:
            self.pause('팔로워가 명령을 따라가지 못함(걸림/과부하 확인)'); return
        self.cmd = [c + min(max(t - c, -step), step) for c, t in zip(self.cmd, tgt)]
        m = JointTrajectory(); m.joint_names = JOINTS
        p = JointTrajectoryPoint(); p.positions = self.cmd; m.points = [p]
        self.pub.publish(m)

def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO); n = Relay()
    run = threading.Event(); run.set()
    def loop():
        while run.is_set() and rclpy.ok(): rclpy.spin_once(n, timeout_sec=0.1)
    th = threading.Thread(target=loop); th.start()
    print('Enter=시작/일시정지  s=자세 비교  q=종료', flush=True)
    try:
        for line in sys.stdin:
            k = line.strip().lower()
            if k == 'q': break
            n.show() if k == 's' else n.toggle()
    except KeyboardInterrupt: pass
    finally:
        n.pause('종료'); run.clear(); th.join(2); n.destroy_node(); rclpy.try_shutdown()
main()
