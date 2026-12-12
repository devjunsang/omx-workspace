"""학습 중 저장본(5k마다)을 바로 시험하고, 점수가 더 오르지 않으면 그 학습을 멈춰 다음 학습으로 넘김.

시험: evalone.sh (학습에 안 쓴 강의장 녹화 24개, v5 카메라 보정)
  점수 = (고른 색으로 감 % + 두 블럭 색 바꿨을 때 색을 따라감 %) / 2
멈춤: 최소 스텝을 넘었고, 최고 점수 뒤로 저장본 PATIENCE개 동안 최고를 넘지 못하면 lerobot-train을 끝냄
  → run_1211.sh가 다음 학습(v5+v4)으로, 그 뒤 run_smolvla_1211.sh가 SmolVLA로 넘어감.
결과: models/eval_v5_checkpoints.txt (사람이 읽는 기록), models/eval_checkpoints.csv
"""
import csv
import glob
import os
import re
import signal
import subprocess
import time
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from omx_block_sort.paths import WS  # noqa: E402

M = os.path.join(WS, 'models')
EVAL = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'eval_holdout.sh')
TXT = os.path.join(M, 'eval_v5_checkpoints.txt')
CSV = os.path.join(M, 'eval_checkpoints.csv')
PATIENCE = 3
RUNS = [   # (실행 폴더 패턴, 시험 이름 패턴, 최소 스텝, 끝 스텝)
    ('lerobot_act_*_block_sort_real_v5_color_hl_aug', 'v5_color_hl_aug', 30000, 80000),
    ('lerobot_act_*_block_sort_real_v5_v4_color_hl_aug', 'v5_v4_color_hl_aug', 50000, 100000),
    ('lerobot_smolvla_*_block_sort_real_v5_v4', 'block_sort_real_v5_v4', 60000, 60000),   # 멈추지 않고 점수만: 15k까지 무작위 수준이라 '최고'가 의미 없음 (ISSUES #12)
]


def log(msg):
    line = f'[{time.strftime("%m-%d %H:%M")}] {msg}'
    print(line, flush=True)
    with open(TXT, 'a') as f:
        f.write(line + '\n')


def done_steps():
    out = {}
    if os.path.exists(CSV):
        with open(CSV) as f:
            for r in csv.DictReader(f):
                out[(r['run'], int(r['step']))] = r
    return out


def evaluate(pat, step):
    res = subprocess.run(['bash', EVAL, f'{pat}@{step}'], capture_output=True, text=True).stdout
    c = re.search(r'지시한 색 블럭으로 감: (\d+)/(\d+) = (\d+)%', res)
    s = re.search(r'색을 따라감 (\d+) \((\d+)%\)', res)
    if not c:
        return None, res
    color = int(c.group(3))
    swap = int(s.group(2)) if s else 0
    return {'color': color, 'swap': swap, 'score': (color + swap) / 2}, res


def trainer_pid(run_dir):
    """이 실행 폴더로 학습 중인 lerobot-train 프로세스."""
    name = os.path.basename(run_dir)
    for p in glob.glob('/proc/[0-9]*/cmdline'):
        try:
            cmd = open(p, 'rb').read().replace(b'\0', b' ').decode(errors='ignore')
        except OSError:
            continue
        if 'lerobot-train' in cmd and name in cmd and 'early_stop' not in cmd:
            return int(p.split('/')[2])
    return None


def watch(run_glob, pat, min_step, end_step):
    while True:                                   # 실행 폴더가 생길 때까지
        dirs = sorted(glob.glob(os.path.join(M, run_glob)), key=os.path.getmtime)
        if dirs:
            break
        time.sleep(60)
    run = dirs[-1]
    name = os.path.basename(run)
    log(f'== 감시 시작: {name} (최소 {min_step}, 끝 {end_step}, 참을성 {PATIENCE})')
    best, best_step, since = -1.0, 0, 0
    seen = done_steps()
    while True:
        steps = sorted(int(os.path.basename(os.path.dirname(os.path.dirname(d))))
                       for d in glob.glob(os.path.join(run, 'checkpoints', '[0-9]*', 'pretrained_model', 'model.safetensors')))
        new = [s for s in steps if (name, s) not in seen]
        for s in new:
            time.sleep(20)                        # 저장이 끝날 시간
            r, raw = evaluate(pat, s)
            if r is None:
                log(f'{name}@{s} 시험 실패: {raw[-300:]}')
                seen[(name, s)] = {}
                continue
            seen[(name, s)] = r
            new_file = not os.path.exists(CSV)
            with open(CSV, 'a', newline='') as f:
                w = csv.DictWriter(f, ['run', 'step', 'color', 'swap', 'score', 'time'])
                if new_file:
                    w.writeheader()
                w.writerow({'run': name, 'step': s, **r, 'time': time.strftime('%m-%d %H:%M')})
            if r['score'] > best:
                best, best_step, since = r['score'], s, 0
                tag = ' ★ 최고'
            else:
                since += 1
                tag = f' (최고 {best_step} 뒤 {since}번째)'
            log(f'{name}@{s}: 고른 색 {r["color"]}% · 색 따라감 {r["swap"]}% · 점수 {r["score"]:.1f}{tag}')
            if s >= min_step and since >= PATIENCE:
                pid = trainer_pid(run)
                log(f'→ 멈춤: {PATIENCE}개 저장본 동안 최고({best_step}, {best:.1f})를 못 넘음. 학습 프로세스 {pid} 종료')
                if pid:
                    os.kill(pid, signal.SIGTERM)
                return
            if s >= end_step:
                log(f'→ 끝까지 학습함. 최고 {best_step} ({best:.1f})')
                return
        if trainer_pid(run) is None and not new:
            time.sleep(120)                       # 마지막 저장본 시험까지 기다림
            if trainer_pid(run) is None and all((name, s) in seen for s in steps):
                log(f'→ 학습이 끝남 (최고 {best_step}, {best:.1f})')
                return
        time.sleep(60)


if __name__ == '__main__':
    import sys
    only = sys.argv[1:]                           # 예: early_stop_watch.py smolvla → 그 실행만 감시
    for args in RUNS:
        if not only or any(o in args[0] for o in only):
            watch(*args)
    log('EVAL_DONE')
