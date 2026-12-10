"""Black-box (CEM) search over mimic_replay.py options for the top's grasp, stand-up and insertion.

SIMULATION ONLY. Runs mimic_replay.py headless as a subprocess and reads its report.json; it never
touches mimic_replay.py itself or any real robot path.

Usage (from the repo root, with Isaac's Python):
    C:\\isaacsim\\python.bat mainOmx\\isaac_sim\\tune_search.py NPZ POSES [--out tune_out]

Score of a candidate: success rate over a fixed variant set (--episode 0 --variants 10 --seed 1);
ties are broken by the smaller mean end_dxy_m of the successful runs.
CEM: 8 candidates per generation, the best 3 update mean and std, at most 6 generations.
Generation 0 always contains the current settings. Stops at a success rate >= 0.8 and re-checks
that setting on another variant set (--seed 2).

Output: OUT/log.jsonl (one line per candidate), OUT/gen.jsonl (one line per generation),
OUT/verify.json, and each candidate's replay output in OUT/g{gen}_c{idx}/.
Per-demo mode (--demos 2,3,5,8 --out tune_ep --gens 4): CEM on each demo alone at its original
positions (--variants 0); score = success*10 + min(box_lift,3cm)/3cm + min(top_lift,8cm)/8cm
- min(end_dxy,10cm)*10 (missing/NaN dxy counts as 10 cm). Stops a demo at the end of the first
generation with a success. Output OUT/ep{N}/{log,gen}.jsonl, summary.json.
The search ranges and the current values are the ones requested for this tuning task; none of them
is a measured hardware value (UNVERIFIED).
"""
import argparse
import datetime
import json
import math
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPLAY = HERE / 'mimic_replay.py'

# name, low, high, is_int, current value
PARAMS = [
    ('top-grasp-dz', -0.014, 0.0, False, -0.008),
    ('top-grip-axial', 0.005, 0.035, False, 0.0125),
    ('grip-effort', 0.4, 1.5, False, 0.6),
    ('move-frames', 120, 360, True, 150),
    ('roll-frames', 0, 90, True, 0),
]
# Extra options of the per-demo search (need mimic_replay.py from b3f3d7c1 or later).
# Continuous: name, low, high, is_int, current value (APPROACH_S = 3.0 s in mimic_replay.py).
EXT_CONT = [
    ('approach-s', 3.0, 10.0, False, 3.0),
    ('box-approach-s', 3.0, 10.0, False, 3.0),
]
# Categorical: name, choices, current choice. Booleans are store_true flags.
EXT_CAT = [
    ('top-center', (False, True), False),
    ('latch-approach', ('none', 'top', 'both'), 'none'),
    ('pad-stiffness', (0.0, 3000.0), 0.0),
    ('friction', (1.0, 0.4), 1.0),
]
UBUNTU_EP0 = {'top-center': True, 'latch-approach': 'both', 'approach-s': 8.0, 'box-approach-s': 8.0}
FIXED = ['--episode', '0', '--variants', '10']
NO_GRASP_LIFT_M = 0.03  # top_max_lift below this counts as "not grasped"


def clip_round(x):
    out = {}
    for (name, lo, hi, is_int, _), v in zip(PARAMS, x):
        v = float(np.clip(v, lo, hi))
        out[name] = int(round(v)) if is_int else round(v, 4)
    return out


def classify(run):
    if run.get('success'):
        return 'ok'
    if (run.get('top_max_lift_m') or 0.0) < NO_GRASP_LIFT_M:
        return 'no_grasp'
    if run.get('top_dropped_s') is not None:
        return 'dropped'
    return 'missed'


def kill_tree(proc):
    """Stop python.bat and the Isaac (kit) process it started."""
    if os.name == 'nt':
        subprocess.run(['taskkill', '/T', '/F', '/PID', str(proc.pid)],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    else:
        proc.kill()
    try:
        proc.wait(timeout=30)
    except subprocess.TimeoutExpired:
        pass


def git_head(path=HERE):
    try:
        return subprocess.run(['git', 'rev-parse', 'HEAD'], capture_output=True, text=True,
                              cwd=Path(path).parent if Path(path).is_file() else path).stdout.strip() or None
    except OSError:
        return None


def parse_deadline(s):
    if not s:
        return None
    hh, mm = (int(x) for x in s.split(':'))
    now = datetime.datetime.now()
    t = now.replace(hour=hh, minute=mm, second=0, microsecond=0)
    if t <= now:
        t += datetime.timedelta(days=1)
    return t.timestamp()


def demo_score(run):
    """Per-demo score: success*10 + box lift (<=1) + top lift (<=1) - placement error (<=1)."""
    def num(v, default):
        try:
            v = float(v)
        except (TypeError, ValueError):
            return default
        return v if math.isfinite(v) else default
    dxy = num(run.get('end_dxy_m'), 0.1)
    dz = max(num(run.get('end_dz_above_seat_m'), 0.0), 0.0)  # missing/NaN dz adds nothing (dxy rule as before)
    miss = math.hypot(dxy, dz)
    return round((10.0 if run.get('success') else 0.0)
                 + min(max(num(run.get('box_max_lift_m'), 0.0), 0.0), 0.03) / 0.03
                 + min(max(num(run.get('top_max_lift_m'), 0.0), 0.0), 0.08) / 0.08
                 - min(miss, 0.1) * 10.0, 4)


def evaluate_demo(a, values, episode, out_dir, timeout_s):
    """One run (--variants 0) of one demo at its original part positions."""
    cmd = [a.python, str(a.replay), a.npz, a.poses, str(out_dir), '--episode', str(episode), '--variants', '0']
    for k, v in values.items():
        if isinstance(v, bool):
            if v:
                cmd.append(f'--{k}')
        else:
            cmd += [f'--{k}', str(v)]
    cmd += a.extra  # fixed --extra-args, appended last (so they win over a searched flag of the same name)
    t0 = time.time()
    rec = {'episode': episode, 'values': values, 'out': str(out_dir), 'cmd': cmd}
    proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        rec['exit'] = proc.wait(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        kill_tree(proc)
        rec['exit'] = 'timeout'
    rec['wall_s'] = round(time.time() - t0, 1)
    rep_path = Path(out_dir) / 'report.json'
    runs = json.loads(rep_path.read_text()).get('runs', []) if rep_path.exists() else []
    if not runs:
        rec.update(score=-1.0, success=False, error='no report.json / no runs')
        return rec
    r = dict(runs[0])
    drop_mm = top_drop_before_grasp_mm(out_dir)
    rec['drop_mm'] = drop_mm
    rec['sim_success'] = r.get('success')
    knocked = drop_mm is not None and drop_mm > KNOCK_MM
    if knocked:
        r['success'] = False  # the top was knocked over before its grasp: never a success
        r['end_dxy_m'] = 0.1  # Ubuntu: score a knocked run as a full 0.1 m miss so it can't rank best
        r['end_dz_above_seat_m'] = 0.0
    rec['score'] = demo_score(r)
    for k in ('success', 'box_max_lift_m', 'top_max_lift_m', 'end_dxy_m', 'end_dz_above_seat_m', 'top_dropped_s'):
        rec[k] = r.get(k)
    rec['kind'] = 'knocked' if knocked else classify(r)
    return rec


KNOCK_MM = 10.0  # t1_top z drop (mm) before the top grasp above which a run counts as "knocked"


def top_drop_before_grasp_mm(out_dir):
    """(t1_top z at frame 0 - min z before the top grasp) in mm, from run000.npz + report.json; None if missing."""
    try:
        rep = json.loads((Path(out_dir) / 'report.json').read_text())
        tg = max(int(rep['segments_s']['top_grasp'] * 30), 1)
        z = np.load(Path(out_dir) / 'run000.npz')['t1_top'][:, 2]
        return round(float(z[0] - z[:tg].min()) * 1000.0, 2)
    except (OSError, KeyError, TypeError, ValueError, IndexError):
        return None


def save_nominal(rec, dest):
    """Copy the successful candidate's run000.npz and report.json, plus options.json (command, commit)."""
    dest.mkdir(parents=True, exist_ok=True)
    src = Path(rec['out'])
    for name in ('run000.npz', 'report.json'):
        shutil.copyfile(src / name, dest / name)
    commit = rec.get('commit') or git_head(rec['cmd'][1])
    (dest / 'options.json').write_text(json.dumps({
        'episode': rec['episode'], 'values': rec['values'], 'cmd': rec['cmd'], 'commit': commit,
        'source_dir': str(src), 'score': rec['score'], 'mode': 'headless, --variants 0'}, indent=1))


def sample_demo(rng, mean, std, probs, lo, hi):
    """One candidate: Gaussian for the continuous params, categorical for the discrete ones."""
    vals = clip_round(rng.normal(mean[:len(PARAMS)], std[:len(PARAMS)]))
    for j, (name, l, h, _, _) in enumerate(EXT_CONT):
        k = len(PARAMS) + j
        vals[name] = round(float(np.clip(rng.normal(mean[k], std[k]), l, h)), 2)
    for (name, choices, _), p in zip(EXT_CAT, probs):
        vals[name] = choices[int(rng.choice(len(choices), p=p))]
    return vals


GEN0_SET = {}  # --gen0-set overrides of the "current" values (gen 0 and the CEM start mean)


def demo_current(overrides=None):
    vals = {p[0]: p[4] for p in PARAMS}
    vals.update({p[0]: p[4] for p in EXT_CONT})
    vals.update({c[0]: c[2] for c in EXT_CAT})
    vals.update(GEN0_SET)
    vals.update(overrides or {})
    return vals


def parse_gen0_set(s):
    """'top-grasp-dz=0.0,friction=1.0' -> typed dict, matching the PARAMS/EXT types."""
    kinds = {p[0]: (int if p[3] else float) for p in PARAMS + EXT_CONT}
    cats = {c[0]: c[1] for c in EXT_CAT}
    out = {}
    for item in [x for x in s.split(',') if x.strip()]:
        k, v = (t.strip() for t in item.split('=', 1))
        if k in kinds:
            out[k] = kinds[k](v)
        elif k in cats:
            match = [c for c in cats[k] if str(c).lower() == v.lower() or
                     (not isinstance(c, (bool, str)) and float(c) == float(v))]
            if not match:
                raise SystemExit(f'--gen0-set: {k}={v} is not one of {cats[k]}')
            out[k] = match[0]
        else:
            raise SystemExit(f'--gen0-set: unknown name {k}')
    return out


def flags_of(rec):
    """The mimic_replay flags of a candidate (everything after NPZ POSES OUT)."""
    return ' '.join(str(x) for x in rec['cmd'][5:])


def num_or(v, default):
    try:
        v = float(v)
    except (TypeError, ValueError):
        return default
    return v if math.isfinite(v) else default


def run_demo_search(a, episode, deadline):
    """CEM on one demo over PARAMS + EXT_CONT (Gaussian) and EXT_CAT (category probabilities).
    Stops at the end of the first generation with a success, after --gens, or before the deadline."""
    out = Path(a.out) / f'ep{episode}'
    out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(a.rng_seed + episode)
    cont = PARAMS + EXT_CONT
    lo = np.array([p[1] for p in cont], float)
    hi = np.array([p[2] for p in cont], float)
    cur = demo_current()
    mean = np.array([cur[p[0]] for p in cont], float)
    std = (hi - lo) / 4.0
    probs = [np.full(len(c[1]), 1.0 / len(c[1])) for c in EXT_CAT]
    commit = git_head(a.replay)
    best, t0, last_wall = None, time.time(), 60.0
    stopped = None
    gen0_dxy, best_dxy = None, math.inf  # smallest end_dxy of gen 0 / of all gens so far (stall rule)
    gen0_dz, best_dz = None, math.inf    # the same for end_dz_above_seat_m
    for g in range(a.gens):
        cands = [sample_demo(rng, mean, std, probs, lo, hi) for _ in range(a.pop)]
        if g == 0 and a.init_from:                    # round 2: start from the previous best of this demo
            prev = json.loads((Path(a.init_from) / f'ep{episode}' / 'summary.json').read_text())['best']['values']
            prev = {**demo_current(), **prev}
            cands[0] = demo_current()                 # the demo's base settings (A or B)
            cands[1] = prev
            cands[2] = {**prev, 'friction': 0.4}
        elif g == 0:
            cands[0] = demo_current()                 # old current settings
            cands[1] = demo_current(UBUNTU_EP0)       # Ubuntu's best ep0 combination
        recs = []
        for i, vals in enumerate(cands):
            if deadline and time.time() + 1.5 * last_wall > deadline:
                stopped = 'deadline'
                break
            tmo = a.timeout_s if not deadline else max(10.0, min(a.timeout_s, deadline - time.time()))
            rec = evaluate_demo(a, vals, episode, out / f'g{g}_c{i}', tmo)
            rec.update(gen=g, idx=i, commit=commit)
            last_wall = max(rec.get('wall_s') or 60.0, 30.0)
            with (out / 'log.jsonl').open('a') as f:
                f.write(json.dumps(rec) + '\n')
            print(json.dumps(rec), flush=True)
            recs.append(rec)
        if recs:
            recs.sort(key=lambda r: r['score'], reverse=True)
            elite = recs[:a.elite]
            ex = np.array([[e['values'][p[0]] for p in cont] for e in elite], float)
            mean = ex.mean(axis=0)
            std = np.maximum(ex.std(axis=0), (hi - lo) * 0.02)
            for j, (name, choices, _) in enumerate(EXT_CAT):
                freq = np.array([sum(e['values'][name] == c for e in elite) for c in choices], float) / len(elite)
                p = 0.3 * probs[j] + 0.7 * freq
                p = np.maximum(p, 0.05)
                probs[j] = p / p.sum()
            if best is None or recs[0]['score'] > best['score']:
                best = recs[0]
            summary = {'episode': episode, 'gen': g, 'n': len(recs), 'gen_best': recs[0], 'overall_best': best,
                       'kinds': {k: sum(r.get('kind') == k for r in recs) for k in ('ok', 'no_grasp', 'dropped', 'missed', 'knocked')},
                       'next_probs': {c[0]: [round(float(x), 3) for x in p] for c, p in zip(EXT_CAT, probs)},
                       'elapsed_s': round(time.time() - t0), 'stopped': stopped}
            with (out / 'gen.jsonl').open('a') as f:
                f.write(json.dumps(summary) + '\n')
            print('EPGEN ' + json.dumps(summary), flush=True)
            if a.log_dir:  # keep the shared copy of the log current after every generation
                Path(a.log_dir).mkdir(parents=True, exist_ok=True)
                shutil.copyfile(out / 'log.jsonl', Path(a.log_dir) / f'ep{episode}{a.log_suffix}_log.jsonl')
            gmin = min(num_or(r.get('end_dxy_m'), math.inf) for r in recs)
            best_dxy = min(best_dxy, gmin)
            gmin_dz = min(max(num_or(r.get('end_dz_above_seat_m'), math.inf), 0.0) for r in recs)  # below seat = 0
            best_dz = min(best_dz, gmin_dz)
            if g == 0:
                gen0_dxy, gen0_dz = gmin, gmin_dz
            print('GEN ' + json.dumps({
                'demo': episode, 'gen': g, 'success': bool(best.get('success')),
                'end_dxy_m': best.get('end_dxy_m'), 'end_dz_above_seat_m': best.get('end_dz_above_seat_m'),
                'top_max_lift_m': best.get('top_max_lift_m'), 'drop_mm': best.get('drop_mm'), 'score': best.get('score'),
                'min_dxy_so_far_m': None if math.isinf(best_dxy) else round(best_dxy, 4),
                'flags': flags_of(best), 'out': best.get('out')}), flush=True)
        if stopped or any(r.get('success') for r in recs):
            break
        if (a.stall_gen and recs and g >= a.stall_gen and gen0_dxy is not None
                and not (gen0_dxy - best_dxy > a.stall_mm / 1000.0)
                and not (gen0_dz - best_dz > a.stall_mm / 1000.0)):
            stopped = (f'stall: after gen {g} neither min end_dxy ({gen0_dxy:.4f} -> {best_dxy:.4f} m) nor min '
                       f'end_dz_above_seat ({gen0_dz:.4f} -> {best_dz:.4f} m) improved by more than {a.stall_mm} mm')
            print('STALL ' + stopped, flush=True)
            break
    if best and best.get('success') and a.nominal_dir:
        save_nominal(best, Path(a.nominal_dir) / f'ep{episode}')
    (out / 'summary.json').write_text(json.dumps({'episode': episode, 'best': best, 'commit': commit,
                                                  'stopped': stopped}, indent=1))
    print('EPDONE ' + json.dumps({'episode': episode, 'best': best, 'stopped': stopped}), flush=True)
    return best, stopped


def evaluate(a, values, seed, out_dir, timeout_s):
    cmd = [a.python, str(getattr(a, 'replay', REPLAY)), a.npz, a.poses, str(out_dir), *FIXED, '--seed', str(seed)]
    for k, v in values.items():
        cmd += [f'--{k}', str(v)]
    t0 = time.time()
    rec = {'values': values, 'seed': seed, 'out': str(out_dir)}
    try:
        proc = subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=timeout_s)
        rec['exit'] = proc.returncode
    except subprocess.TimeoutExpired:
        rec['exit'] = 'timeout'
    rec['wall_s'] = round(time.time() - t0, 1)
    rep_path = Path(out_dir) / 'report.json'
    if not rep_path.exists():
        rec.update(success_rate=0.0, mean_ok_dxy_m=None, fails={}, error='no report.json')
        return rec
    rep = json.loads(rep_path.read_text())
    runs = rep.get('runs', [])
    kinds = [classify(r) for r in runs]
    ok_dxy = [r['end_dxy_m'] for r in runs if r.get('success') and r.get('end_dxy_m') is not None]
    rec['n_runs'] = len(runs)
    rec['success_rate'] = round(sum(k == 'ok' for k in kinds) / len(runs), 3) if runs else 0.0
    rec['mean_ok_dxy_m'] = round(float(np.mean(ok_dxy)), 4) if ok_dxy else None
    rec['fails'] = {k: kinds.count(k) for k in ('no_grasp', 'dropped', 'missed')}
    if len(runs) != 11:
        rec['error'] = f'expected 11 runs, got {len(runs)}'
    return rec


def score_key(rec):
    dxy = rec['mean_ok_dxy_m']
    return (rec['success_rate'], -(dxy if dxy is not None else 1e9))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('npz')
    ap.add_argument('poses')
    ap.add_argument('--out', default='tune_out')
    ap.add_argument('--python', default=r'C:\isaacsim\python.bat', help='Isaac Sim Python launcher')
    ap.add_argument('--pop', type=int, default=8)
    ap.add_argument('--elite', type=int, default=3)
    ap.add_argument('--gens', type=int, default=6)
    ap.add_argument('--seed', type=int, default=1, help='variant set used for the score')
    ap.add_argument('--verify-seed', type=int, default=2)
    ap.add_argument('--target', type=float, default=0.8)
    ap.add_argument('--rng-seed', type=int, default=0, help='seed of the CEM sampler')
    ap.add_argument('--timeout-s', type=float, default=3600)
    ap.add_argument('--demos', default='', help='per-demo mode: comma list of episodes, e.g. 2,3,5,8; each is '
                    'searched on its own at its original positions (--variants 0). Output OUT/ep{N}/')
    ap.add_argument('--replay', default=str(REPLAY), help='mimic_replay.py to run (e.g. in a git worktree of '
                    'another commit); its commit is recorded in the logs and options.json')
    ap.add_argument('--init-from', default='', help='per-demo mode: earlier OUT dir; gen 0 starts from its best')
    ap.add_argument('--log-suffix', default='', help='per-demo mode: LOG_DIR/ep{N}{SUFFIX}_log.jsonl')
    ap.add_argument('--deadline', default='', help='per-demo mode: local wall-clock time HH:MM (today, or tomorrow '
                    'if already past); no candidate is started that cannot finish before it, a running one is killed')
    ap.add_argument('--log-dir', default='', help='per-demo mode: also copy each log to LOG_DIR/ep{N}_log.jsonl')
    ap.add_argument('--nominal-dir', default='', help='per-demo mode: on success copy run000.npz, report.json '
                    'and options.json to NOMINAL_DIR/ep{N}/')
    ap.add_argument('--extra-args', default='', help='per-demo mode: fixed mimic_replay flags appended to every '
                    'candidate command (shlex-split), e.g. "--plan-approach 6 --pregrasp-open 0.6 --part-friction 0.4"')
    ap.add_argument('--gen0-set', default='', help='per-demo mode: NAME=VALUE,... overrides of the "current" values '
                    '(gen 0 candidate and CEM start mean), e.g. top-grasp-dz=0.0')
    ap.add_argument('--stall-gen', type=int, default=0, help='per-demo mode: from this generation on (0-based), stop a '
                    'demo with no success when neither its smallest end_dxy nor its smallest end_dz_above_seat (clipped at 0) is more than --stall-mm below gen 0\'s; 0 = off')
    ap.add_argument('--stall-mm', type=float, default=2.0)
    a = ap.parse_args()
    import shlex
    a.extra = shlex.split(a.extra_args, posix=True)
    GEN0_SET.update(parse_gen0_set(a.gen0_set))

    if a.demos:
        deadline = parse_deadline(a.deadline)
        for ep in [int(s) for s in a.demos.split(',') if s.strip()]:
            _, stopped = run_demo_search(a, ep, deadline)
            if stopped == 'deadline':
                print(f'STOPPED before deadline at episode {ep}', flush=True)
                break
        print('ALLDONE', flush=True)
        return 0

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    log = out / 'log.jsonl'
    gen_log = out / 'gen.jsonl'
    rng = np.random.default_rng(a.rng_seed)
    lo = np.array([p[1] for p in PARAMS], float)
    hi = np.array([p[2] for p in PARAMS], float)
    mean = np.array([p[4] for p in PARAMS], float)
    std = (hi - lo) / 4.0
    best = None
    t_start = time.time()

    for g in range(a.gens):
        xs = [rng.normal(mean, std) for _ in range(a.pop)]
        if g == 0:
            xs[0] = mean.copy()  # current settings
        recs = []
        for i, x in enumerate(xs):
            values = clip_round(x)
            rec = evaluate(a, values, a.seed, out / f'g{g}_c{i}', a.timeout_s)
            rec.update(gen=g, idx=i)
            with log.open('a') as f:
                f.write(json.dumps(rec) + '\n')
            print(json.dumps(rec), flush=True)
            recs.append(rec)
        recs.sort(key=score_key, reverse=True)
        elite = recs[:a.elite]
        ex = np.array([[e['values'][p[0]] for p in PARAMS] for e in elite], float)
        mean = ex.mean(axis=0)
        std = np.maximum(ex.std(axis=0), (hi - lo) * 0.02)  # floor keeps some exploration
        if best is None or score_key(recs[0]) > score_key(best):
            best = recs[0]
        fails = {k: sum(r['fails'].get(k, 0) for r in recs) for k in ('no_grasp', 'dropped', 'missed')}
        elapsed = time.time() - t_start
        summary = {
            'gen': g, 'gen_best': recs[0], 'overall_best': best, 'fails_total': fails,
            'elapsed_s': round(elapsed), 'eta_s_if_all_gens': round(elapsed / (g + 1) * (a.gens - g - 1)),
            'next_mean': {p[0]: round(float(m), 4) for p, m in zip(PARAMS, mean)},
            'next_std': {p[0]: round(float(s), 4) for p, s in zip(PARAMS, std)},
        }
        with gen_log.open('a') as f:
            f.write(json.dumps(summary) + '\n')
        print('GEN ' + json.dumps(summary), flush=True)
        if best['success_rate'] >= a.target:
            break

    verify = None
    if best['success_rate'] >= a.target:
        verify = evaluate(a, best['values'], a.verify_seed, out / 'verify', a.timeout_s)
    (out / 'verify.json').write_text(json.dumps({'best': best, 'verify': verify}, indent=1))
    print('DONE ' + json.dumps({'best': best, 'verify': verify}), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
