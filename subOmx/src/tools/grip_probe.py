# Read only: waits until the leader trigger moves, then records 20 s.
import rclpy,time
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory
rclpy.init(); n=rclpy.create_node('omx_grip_probe'); G='gripper_joint_1'; s={}; rows=[]
def js(k): return lambda m: s.__setitem__(k, m.position[m.name.index(G)]) if G in m.name else None
def jt(m):
    if G in m.joint_names and m.points: s['cmd']=m.points[0].positions[m.joint_names.index(G)]
n.create_subscription(JointState,'/leader/joint_states',js('lead'),10)
n.create_subscription(JointState,'/joint_states',js('fol'),10)
n.create_subscription(JointTrajectory,'/leader/joint_trajectory',jt,10)
t0=time.time(); base=None; trig=None
while time.time()-t0<900:
    rclpy.spin_once(n,timeout_sec=.02)
    if 'lead' not in s or 'fol' not in s: continue
    if base is None: base=s['lead']
    if trig is None and abs(s['lead']-base)>.1: trig=time.time()
    if trig:
        rows.append((time.time()-trig,-s['lead'],s.get('cmd',float('nan')),s['fol']))
        if time.time()-trig>20: break
if not rows: print('no trigger movement'); raise SystemExit
last=-1
for r in rows:
    if r[0]-last>=.25: last=r[0]; print('t%5.2f  leader->%6.3f  cmd %6.3f  follower %6.3f'%r)
print('closest to closed (0): leader %.3f cmd %.3f follower %.3f'%tuple(min(r[i] for r in rows) for i in (1,2,3)))
