#!/usr/bin/env python3
"""Summarise a smoother CSV: command speed/acceleration vs limits, jitter, lag.

  python3 analyze_csv.py <csv> [max_vel] [max_acc] [gripper_max_vel] [gripper_max_acc]

Exit 1 if the command exceeded a limit by more than 5 % (numerical slack).
Uses only the TRACK and SYNC rows; derivatives from consecutive samples.
"""
import csv
import math
import statistics
import sys

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']


def derivative(t, x):
    return [(x[i + 1] - x[i]) / (t[i + 1] - t[i]) for i in range(len(x) - 1) if t[i + 1] > t[i]]


def main():
    path = sys.argv[1]
    lim = [float(a) for a in sys.argv[2:6]] or [1.5, 6.0, 3.0, 20.0]
    rows = [r for r in csv.DictReader(open(path)) if r['state'] in ('SYNC', 'TRACK')]
    if len(rows) < 10:
        print(f'too few rows: {len(rows)}')
        return 1
    t = [float(r['t_monotonic_s']) for r in rows]
    dt = [b - a for a, b in zip(t, t[1:])]
    print(f'rows {len(rows)}, duration {t[-1] - t[0]:.2f} s, '
          f'dt mean {statistics.mean(dt) * 1000:.1f} ms, max {max(dt) * 1000:.1f} ms')
    print(f'{"joint":16s} {"max|v| cmd":>10s} {"max|v| raw":>10s} {"max|a| cmd":>10s} '
          f'{"p99|j| cmd":>10s} {"raw jitter":>10s} {"cmd jitter":>10s} {"max|cmd-fol|":>12s}')
    ok = True
    for j in JOINTS:
        raw = [float(r[f'raw_{j}']) for r in rows]
        cmd = [float(r[f'cmd_{j}']) for r in rows]
        fol = [float(r[f'follower_{j}']) for r in rows]
        v_cmd, v_raw = derivative(t, cmd), derivative(t, raw)
        # Smooth over 5 samples before the second derivative (10 ms timer jitter).
        k = 5
        a_cmd = [(v_cmd[i + k] - v_cmd[i]) / (t[i + k] - t[i]) for i in range(len(v_cmd) - k)]
        j_cmd = [(a_cmd[i + k] - a_cmd[i]) / (t[i + k] - t[i]) for i in range(len(a_cmd) - k)]
        p99 = sorted(map(abs, j_cmd))[int(0.99 * (len(j_cmd) - 1))]
        jit = lambda x: statistics.pstdev([x[i + 1] - 2 * x[i] + x[i - 1] for i in range(1, len(x) - 1)])
        vmax, amax = (lim[2], lim[3]) if j == 'gripper_joint_1' else (lim[0], lim[1])
        mv, ma = max(map(abs, v_cmd)), max(map(abs, a_cmd))
        flag = ''
        if mv > vmax * 1.05:
            flag += ' V-LIMIT'
        if ma > amax * 1.05:
            flag += ' A-LIMIT'
        ok = ok and not flag
        print(f'{j:16s} {mv:10.3f} {max(map(abs, v_raw)):10.3f} {ma:10.3f} {p99:10.1f} '
              f'{jit(raw):10.5f} {jit(cmd):10.5f} {max(abs(c - f) for c, f in zip(cmd, fol)):12.4f}{flag}')
    print('limits OK' if ok else 'LIMIT EXCEEDED')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
