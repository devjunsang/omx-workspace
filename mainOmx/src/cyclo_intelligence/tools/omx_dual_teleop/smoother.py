#!/usr/bin/env python3
"""TEST ONLY: motion smoothing between the OMX Leader and Follower.

  /leader/raw_joint_trajectory   official Leader broadcaster (via leader_raw.launch.py)
    -> input low-pass filter + velocity/acceleration-limited tracker
       + output low-pass filter (rounds off acceleration steps: lower jerk), 100 Hz
  /leader/joint_trajectory       official Follower arm_controller

Behaviour
  * Starts from the Follower's measured position with zero velocity and moves
    to the Leader pose at a low sync speed, instead of jumping.
  * Stops publishing when Leader or Follower data is stale, or when the
    Follower stops following the command (jam/overload). The Follower then
    holds its last command. Restart the node to resume.
    With resume_on_stale:=true (policy inference: the source pauses between
    runs) stale input instead returns to WAIT; the next fresh input starts a
    new slow SYNC from the Follower's measured position. Jam still latches.
  * Refuses to start, or stops, when another node publishes the command topic
    (official Leader broadcaster or Cyclo inference); checked every second.

All limits below are TEST values: UNVERIFIED on the real robot (AGENTS.md
section 3). Override them with --ros-args -p name:=value.
This is not an E-Stop and adds no joint position limits.
"""
import csv
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
GRIPPER = 'gripper_joint_1'
RAW_TOPIC = '/leader/raw_joint_trajectory'
CMD_TOPIC = '/leader/joint_trajectory'
STATE_TOPIC = '/joint_states'


def clamp(value, limit):
    return max(-limit, min(limit, value))


class Smoother(Node):
    def __init__(self):
        super().__init__('omx_motion_smoother_test')
        param = lambda name, default: self.declare_parameter(name, default).value
        self.rate_hz = param('rate_hz', 100.0)
        self.filter_tau_s = param('filter_tau_s', 0.05)
        self.output_tau_s = param('output_tau_s', 0.05)
        self.max_vel = param('max_vel_rad_s', 1.5)
        self.max_acc = param('max_acc_rad_s2', 6.0)
        self.gripper_max_vel = param('gripper_max_vel_rad_s', 3.0)
        self.gripper_max_acc = param('gripper_max_acc_rad_s2', 20.0)
        self.sync_vel = param('sync_vel_rad_s', 0.3)
        self.sync_eps = param('sync_eps_rad', 0.05)
        self.stale_s = param('stale_s', 0.3)
        self.jam_err_rad = param('jam_err_rad', 0.6)
        self.jam_time_s = param('jam_time_s', 0.25)
        self.csv_path = param('csv_path', '')
        self.resume_on_stale = bool(param('resume_on_stale', False))
        for name in ('rate_hz', 'max_vel_rad_s', 'max_acc_rad_s2', 'gripper_max_vel_rad_s',
                     'gripper_max_acc_rad_s2', 'sync_vel_rad_s', 'stale_s'):
            if not self.get_parameter(name).value > 0:
                raise ValueError(f'{name} must be > 0')
        if self.filter_tau_s < 0 or self.output_tau_s < 0:
            raise ValueError('filter_tau_s and output_tau_s must be >= 0')

        self.leader = self.follower = None
        self.t_leader = self.t_follower = 0.0
        self.pos = self.vel = self.filtered = self.out = None
        self.state = 'WAIT'
        self.jam_since = None
        self.last_tick = None
        self.pub = None
        self.next_pub_check = 0.0

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(JointTrajectory, RAW_TOPIC, self.on_leader, qos)
        self.create_subscription(JointState, STATE_TOPIC, self.on_follower, 10)
        self.csv_file = self.csv = None
        if self.csv_path:
            self.csv_file = open(self.csv_path, 'w', newline='')
            self.csv = csv.writer(self.csv_file)
            self.csv.writerow(['t_monotonic_s', 'state']
                              + [f'raw_{j}' for j in JOINTS]
                              + [f'cmd_{j}' for j in JOINTS]
                              + [f'follower_{j}' for j in JOINTS])
        self.create_timer(1.0 / self.rate_hz, self.tick)
        self.log(f'resume_on_stale {self.resume_on_stale}; '
                 f'limits: vel {self.max_vel} rad/s, acc {self.max_acc} rad/s2, '
                 f'gripper vel {self.gripper_max_vel}, acc {self.gripper_max_acc}, '
                 f'filter tau {self.filter_tau_s} s, output tau {self.output_tau_s} s, sync {self.sync_vel} rad/s (UNVERIFIED test values)')

    def log(self, text):
        print(f'[smoother] {text}', flush=True)

    @staticmethod
    def pick(names, values):
        by_name = dict(zip(names, values))
        out = [by_name.get(j, math.nan) for j in JOINTS]
        return out if all(math.isfinite(v) for v in out) else None

    def on_leader(self, msg):
        if msg.points:
            v = self.pick(msg.joint_names, msg.points[0].positions)
            if v:
                self.leader, self.t_leader = v, time.monotonic()

    def on_follower(self, msg):
        v = self.pick(msg.name, msg.position)
        if v:
            self.follower, self.t_follower = v, time.monotonic()

    def fresh(self, now):
        return (self.leader is not None and self.follower is not None
                and now - self.t_leader < self.stale_s and now - self.t_follower < self.stale_s)

    def stop(self, why):
        if self.state != 'STOPPED':
            self.state = 'STOPPED'
            self.log(f'STOPPED: {why}. Follower holds its last command; restart to resume.')

    def start(self):
        # Count only foreign publishers: graph discovery can lag behind our own
        # publisher (zenoh), so subtracting 1 could yield -1 and stop by mistake.
        me = (self.get_name(), self.get_namespace())
        others = sum(1 for info in self.get_publishers_info_by_topic(CMD_TOPIC)
                     if (info.node_name, info.node_namespace) != me)
        if others:
            self.stop(f'{others} other publisher(s) on {CMD_TOPIC} '
                      '(official Leader launch or Cyclo inference still running)')
            return
        if self.pub is None:
            self.pub = self.create_publisher(
                JointTrajectory, CMD_TOPIC, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.jam_since = None
        self.pos = list(self.follower)
        self.out = list(self.follower)
        self.vel = [0.0] * len(JOINTS)
        self.filtered = list(self.leader)
        self.state = 'SYNC'
        self.log(f'SYNC: moving to the Leader pose at {self.sync_vel} rad/s')

    def tick(self):
        now = time.monotonic()
        dt = 0.0 if self.last_tick is None else min(now - self.last_tick, 2.0 / self.rate_hz)
        self.last_tick = now
        if self.state == 'STOPPED':
            return
        if not self.fresh(now):
            if self.state == 'WAIT':
                return
            if self.resume_on_stale:
                self.state = 'WAIT'
                self.log('WAIT: input stale; holding the last command until fresh input')
                return
            self.stop('Leader or Follower data is stale')
            return
        if self.state == 'WAIT':
            self.start()
            return
        if now >= self.next_pub_check:
            self.next_pub_check = now + 1.0
            if self.csv_file:
                self.csv_file.flush()
            others = self.count_publishers(CMD_TOPIC) - 1
            if others > 0:
                self.stop(f'{others} other publisher(s) appeared on {CMD_TOPIC}')
                return

        # 1. Low-pass filter on the raw Leader target (removes small jitter).
        alpha = 1.0 if self.filter_tau_s == 0 else 1.0 - math.exp(-dt / self.filter_tau_s)
        self.filtered = [f + alpha * (t - f) for f, t in zip(self.filtered, self.leader)]

        # 2. Velocity/acceleration-limited tracking without overshoot: the
        #    desired speed never exceeds what can still be braked in time.
        for i, joint in enumerate(JOINTS):
            v_max = self.gripper_max_vel if joint == GRIPPER else self.max_vel
            a_max = self.gripper_max_acc if joint == GRIPPER else self.max_acc
            if self.state == 'SYNC':
                v_max = min(v_max, self.sync_vel)
            err = self.filtered[i] - self.pos[i]
            # Largest speed that can still stop on the target when braking by
            # a_max*dt per tick (discrete form of sqrt(2*a*|err|)).
            a_dt = a_max * dt
            v_brake = a_dt * (math.sqrt(0.25 + 2.0 * abs(err) / (a_dt * dt)) - 0.5) if dt > 0 else 0.0
            v_des = math.copysign(min(v_max, v_brake), err)
            if abs(err) <= a_dt * dt and abs(self.vel[i]) <= a_dt and err * self.vel[i] >= 0:
                # Settled: snapping in the direction of motion changes speed
                # by at most a_max*dt.
                self.pos[i], self.vel[i] = self.filtered[i], 0.0
            else:
                self.vel[i] += clamp(v_des - self.vel[i], a_dt)
                self.pos[i] += self.vel[i] * dt

        # 3. Output low-pass filter. A filter with a positive impulse response
        #    keeps speed and acceleration within the limits above and adds no
        #    overshoot, while turning acceleration steps into ramps.
        beta = 1.0 if self.output_tau_s == 0 else 1.0 - math.exp(-dt / self.output_tau_s)
        self.out = [o + beta * (p - o) for o, p in zip(self.out, self.pos)]

        if self.state == 'SYNC' and all(
                abs(t - p) < self.sync_eps for t, p in zip(self.leader, self.pos)):
            self.state = 'TRACK'
            self.log('TRACK: following the Leader with smoothing')

        # 4. Jam/overload: the Follower stays far from the command for too long.
        err = max(abs(c - f) for c, f in zip(self.out[:5], self.follower[:5]))
        if err > self.jam_err_rad:
            self.jam_since = self.jam_since or now
            if now - self.jam_since > self.jam_time_s:
                self.stop(f'Follower is {err:.2f} rad away from the command (jam/overload?)')
                return
        else:
            self.jam_since = None

        msg = JointTrajectory()
        msg.joint_names = JOINTS
        point = JointTrajectoryPoint()
        point.positions = list(self.out)
        msg.points = [point]
        self.pub.publish(msg)
        if self.csv:
            self.csv.writerow([f'{now:.4f}', self.state]
                              + [f'{v:.5f}' for v in self.leader + self.out + self.follower])

    def close(self):
        if self.csv_file:
            self.csv_file.close()


def main():
    rclpy.init()
    node = Smoother()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.log('exit (Follower holds its last command)')
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
