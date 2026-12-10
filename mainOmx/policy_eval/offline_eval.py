"""Offline eval of a SmolVLA checkpoint on held-out real episodes (no sim, no robot).
At every STRIDE-th frame: feed recorded images + state, predict a 50-step action chunk, compare to the
recorded next 50 actions. Baselines: hold (action = current state) and repeat-last (action = previous action).
Reports mean |error| (rad) per arm joints, per gripper, and by phase (from validate60 report segments)."""
import json, sys, glob, os, numpy as np, torch
from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
from lerobot.policies.factory import make_pre_post_processors
from lerobot.datasets.lerobot_dataset import LeRobotDataset

CKPT, OUT = sys.argv[1], sys.argv[2]
EPS = [0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55]; STRIDE = 15; H = 50; FPS = 30
SEG = '/workspace/../sim_aug_validate60'  # mounted read-only
policy = SmolVLAPolicy.from_pretrained(CKPT).to('cuda').eval()
pre, post = make_pre_post_processors(policy.config, pretrained_path=CKPT)
ds = LeRobotDataset('local/omx_dual_sobin3_all60', root='/workspace/lerobot/omx_dual_sobin3_all60', episodes=EPS,
                    delta_timestamps={'action': [i / FPS for i in range(H)]})
task = None
L = list(range(0, 5)); LG = [5]; R = list(range(6, 11)); RG = [11]
def phase(ep, t):
    p = f'{SEG}/{ep}_A/report.json'
    if not os.path.exists(p): return 'unknown'
    s = json.load(open(p))['segments_s']
    if t < s['box_grasp']: return 'reach_box'
    if t < s['top_grasp']: return 'box_to_top'
    if t < s['top_release']: return 'insert'
    return 'retreat'
rows = []; prev_act = {}
idx_by_ep = {}
for i in range(len(ds)):
    pass
fi = ds.hf_dataset['frame_index']; ei = ds.hf_dataset['episode_index']
for i in range(len(ds)):
    e = int(ei[i]); f = int(fi[i])
    if f % STRIDE: continue
    it = ds[i]
    gt = it['action'].numpy(); pad = it.get('action_is_pad')
    valid = (~pad.numpy()) if pad is not None else np.ones(H, bool)
    state = it['observation.state'].numpy()
    batch = {k: (v.unsqueeze(0) if torch.is_tensor(v) else v) for k, v in it.items() if k.startswith('observation')}
    batch['task'] = [it.get('task', '')]
    with torch.no_grad():
        b = pre(batch); chunk = policy.predict_action_chunk(b)
        pred = post(chunk).squeeze(0).float().cpu().numpy()[:H]
    j = i - 1
    last = ds.hf_dataset[j]['action'] if f > 0 else state
    last = np.asarray(last, dtype=np.float32)
    for name, guess in (('policy', pred), ('hold', np.repeat(state[None], H, 0)), ('repeat_last', np.repeat(last[None], H, 0))):
        err = np.abs(guess - gt)[valid]
        rows.append(dict(ep=e, frame=f, phase=phase(e, f / FPS), model=name,
                         left_arm=float(err[:, L].mean()), left_grip=float(err[:, LG].mean()),
                         right_arm=float(err[:, R].mean()), right_grip=float(err[:, RG].mean()),
                         first10_arm=float(np.abs(guess - gt)[:10][valid[:10]][:, L + R].mean())))
    print(e, f, flush=True)
json.dump(rows, open(OUT, 'w'))
import collections
def summ(key):
    g = collections.defaultdict(list)
    for r in rows: g[(r['model'], r[key]) if key else r['model']].append(r)
    for k in sorted(g): v = g[k]; print(k, len(v), *('%s=%.4f' % (m, np.mean([r[m] for r in v])) for m in ['left_arm', 'left_grip', 'right_arm', 'right_grip', 'first10_arm']))
print('== overall'); summ(None); print('== by phase'); summ('phase')
