"""경량 ACT (Action Chunking Transformer) — CPU에서 학습할 수 있는 작은 버전.

입력: 카메라 영상(상단·손목 RGB) + 팔로워 관절 qpos(6)
출력: 앞으로 K 프레임의 관절 목표(action) 덩어리 (K, 6)

원본 ACT(ResNet18 + CVAE + 트랜스포머)와 다른 점:
  - 백본: 작은 CNN 5층 (96x128 → 3x4 특징맵, 카메라당 토큰 12개 — CPU에서 트랜스포머가 병목이라 토큰을 줄임)
  - CVAE 없음 (L1 회귀만) → 학습이 빠르고 안정적, 대신 여러 가지 방식이 섞인 시연에는 약함
  - d_model 128, 인코더 3층 · 디코더 2층

학습 데이터: dataset.py 형식 HDF5 (시뮬·실제 공통). 깊이 영상은 쓰지 않음 (실제 카메라에 없음).
"""
import glob
import json
import math
import os
import time

import cv2
import h5py
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

CAMERAS = ('top', 'wrist')
DEFAULT_CFG = {
    'img_h': 96, 'img_w': 128,
    'chunk': 30,              # 1초 (30 Hz)
    'd_model': 128, 'heads': 4, 'enc_layers': 3, 'dec_layers': 2, 'ff': 512, 'dropout': 0.1,
    'batch': 32, 'steps': 3000, 'lr': 3e-4, 'weight_decay': 1e-4, 'warmup': 200,
    'val_every': 250, 'save_every': 500, 'threads': 4, 'seed': 0,   # 4코어 노트북: 4스레드가 가장 빠름
}


# ───────────────────────── 모델 ─────────────────────────

def _conv(cin, cout, k, s):
    return nn.Sequential(nn.Conv2d(cin, cout, k, s, k // 2, bias=False), nn.GroupNorm(8, cout), nn.ReLU(inplace=True))


class ACTLite(nn.Module):
    def __init__(self, cfg, n_cams=len(CAMERAS), dof=6):
        super().__init__()
        d = cfg['d_model']
        self.cfg, self.dof, self.n_cams = cfg, dof, n_cams
        self.backbone = nn.Sequential(_conv(3, 32, 5, 2), _conv(32, 64, 3, 2), _conv(64, 128, 3, 2),
                                      _conv(128, 128, 3, 2), _conv(128, 128, 3, 2), nn.Conv2d(128, d, 1))
        fh, fw = math.ceil(cfg['img_h'] / 32), math.ceil(cfg['img_w'] / 32)
        self.n_tok = fh * fw
        self.pos = nn.Parameter(torch.randn(1, self.n_tok, d) * 0.02)
        self.cam_emb = nn.Parameter(torch.randn(n_cams, 1, d) * 0.02)
        self.qpos_proj = nn.Linear(dof, d)
        self.qpos_emb = nn.Parameter(torch.randn(1, 1, d) * 0.02)
        enc = nn.TransformerEncoderLayer(d, cfg['heads'], cfg['ff'], cfg['dropout'], batch_first=True, norm_first=True)
        dec = nn.TransformerDecoderLayer(d, cfg['heads'], cfg['ff'], cfg['dropout'], batch_first=True, norm_first=True)
        self.encoder = nn.TransformerEncoder(enc, cfg['enc_layers'], enable_nested_tensor=False)
        self.decoder = nn.TransformerDecoder(dec, cfg['dec_layers'])
        self.queries = nn.Parameter(torch.randn(1, cfg['chunk'], d) * 0.02)
        self.head = nn.Linear(d, dof)

    def forward(self, images, qpos):
        """images: (B, n_cams, 3, H, W) float [0,1], qpos: (B, dof) 정규화된 값 → (B, chunk, dof) 정규화된 action."""
        B = images.shape[0]
        x = (images.flatten(0, 1) - 0.5) / 0.25
        f = self.backbone(x).flatten(2).transpose(1, 2)               # (B*n, tok, d)
        f = f.view(B, self.n_cams, self.n_tok, -1) + self.pos.unsqueeze(1) + self.cam_emb.unsqueeze(0)
        tokens = torch.cat([f.flatten(1, 2), self.qpos_proj(qpos).unsqueeze(1) + self.qpos_emb], 1)
        mem = self.encoder(tokens)
        out = self.decoder(self.queries.expand(B, -1, -1), mem)
        return self.head(out)


# ───────────────────────── 데이터 ─────────────────────────

def find_episodes(dirs):
    paths = []
    for d in dirs:
        paths += sorted(glob.glob(os.path.join(os.path.expanduser(d), 'episode_*.hdf5')))
    return paths


def split_episodes(paths, val_frac=0.1):
    """10개마다 1개를 검증용 (최소 1개). 정해진 규칙이라 다시 학습해도 같은 분할."""
    if len(paths) < 2:
        return list(paths), []
    k = max(2, round(1 / val_frac))
    val = [p for i, p in enumerate(paths) if i % k == k - 1] or [paths[-1]]
    return [p for p in paths if p not in val], val


def load_episode(path, img_h, img_w):
    with h5py.File(path, 'r') as f:
        qpos = f['observations/qpos'][:].astype(np.float32)
        action = f['action'][:].astype(np.float32)
        imgs = []
        for c in CAMERAS:
            raw = f[f'observations/images/{c}'][:]
            imgs.append(np.stack([cv2.resize(im, (img_w, img_h), interpolation=cv2.INTER_AREA) for im in raw]))
    return {'qpos': qpos, 'action': action, 'images': np.stack(imgs, 1), 'path': path}   # images (T, n, H, W, 3)


def compute_stats(episodes):
    q = np.concatenate([e['qpos'] for e in episodes])
    a = np.concatenate([e['action'] for e in episodes])
    return {'qpos_mean': q.mean(0), 'qpos_std': np.maximum(q.std(0), 1e-2),
            'action_mean': a.mean(0), 'action_std': np.maximum(a.std(0), 1e-2),
            # 실행 때 안전 범위: 시연에서 나온 명령 범위 밖으로는 보내지 않음
            'action_min': a.min(0), 'action_max': a.max(0),
            # 시작 자세: 에피소드 첫 프레임 평균 (시연은 홈에서 시작)
            'start_qpos': np.mean([e['qpos'][0] for e in episodes], 0)}


def random_shift(x, pad):
    """DrQ 방식 무작위 평행이동 (가장자리 복제 후 무작위 자르기)."""
    B, n, C, H, W = x.shape
    y = F.pad(x.flatten(0, 1), (pad, pad, pad, pad), mode='replicate')
    out = torch.empty_like(x.flatten(0, 1))
    ox = np.random.randint(0, 2 * pad + 1, B * n)
    oy = np.random.randint(0, 2 * pad + 1, B * n)
    for i in range(B * n):
        out[i] = y[i, :, oy[i]:oy[i] + H, ox[i]:ox[i] + W]
    return out.view(B, n, C, H, W)


def sample_batch(episodes, stats, B, K, rng, augment=True):
    lens = np.array([len(e['action']) for e in episodes], np.float64)
    ei = rng.choice(len(episodes), B, p=lens / lens.sum())
    imgs, qpos, act, pad = [], [], [], []
    for e in ei:
        ep = episodes[e]
        T = len(ep['action'])
        t = rng.integers(T)
        idx = np.arange(t, t + K)
        pad.append(idx >= T)
        act.append(ep['action'][np.minimum(idx, T - 1)])
        qpos.append(ep['qpos'][t])
        imgs.append(ep['images'][t])
    imgs = torch.from_numpy(np.stack(imgs)).permute(0, 1, 4, 2, 3).float() / 255   # (B, n, 3, H, W)
    if augment:
        imgs = random_shift(imgs, 4)
        imgs = (imgs * torch.empty(B, 1, 1, 1, 1).uniform_(0.8, 1.2)).clamp(0, 1)   # 밝기
    qpos = (np.stack(qpos) - stats['qpos_mean']) / stats['qpos_std']
    act = (np.stack(act) - stats['action_mean']) / stats['action_std']
    return (imgs, torch.from_numpy(qpos.astype(np.float32)), torch.from_numpy(act.astype(np.float32)),
            torch.from_numpy(np.stack(pad)))


def masked_l1(pred, target, pad):
    err = (pred - target).abs().mean(-1)
    keep = (~pad).float()
    return (err * keep).sum() / keep.sum().clamp(min=1)


# ───────────────────────── 학습 (별도 프로세스) ─────────────────────────

def train(cfg, dataset_dirs, out_dir, progress=None, stop=None):
    """progress(dict) 콜백으로 진행 상황 전달. stop.is_set()이면 저장 후 중단."""
    def report(**kw):
        if progress:
            progress(kw)

    cfg = {**DEFAULT_CFG, **cfg}
    torch.set_num_threads(cfg['threads'])
    torch.manual_seed(cfg['seed'])
    np.random.seed(cfg['seed'])
    rng = np.random.default_rng(cfg['seed'])
    os.makedirs(out_dir, exist_ok=True)

    paths = find_episodes(dataset_dirs)
    if not paths:
        report(kind='error', msg='에피소드가 없음')
        return
    train_p, val_p = split_episodes(paths)
    episodes = []
    for i, p in enumerate(paths):
        episodes.append(load_episode(p, cfg['img_h'], cfg['img_w']))
        report(kind='loading', i=i + 1, n=len(paths))
        if stop is not None and stop.is_set():
            report(kind='stopped', step=0)
            return
    by_path = {e['path']: e for e in episodes}
    train_eps = [by_path[p] for p in train_p]
    val_eps = [by_path[p] for p in val_p]
    stats = compute_stats(train_eps)
    n_frames = sum(len(e['action']) for e in train_eps)

    model = ACTLite(cfg)
    n_params = sum(p.numel() for p in model.parameters())
    opt = torch.optim.AdamW(model.parameters(), lr=cfg['lr'], weight_decay=cfg['weight_decay'])
    steps = cfg['steps']

    def lr_at(s):
        if s < cfg['warmup']:
            return cfg['lr'] * (s + 1) / cfg['warmup']
        return cfg['lr'] * 0.5 * (1 + math.cos(math.pi * (s - cfg['warmup']) / max(1, steps - cfg['warmup'])))

    # 검증 배치는 고정 (곡선이 흔들리지 않게)
    vrng = np.random.default_rng(1234)
    val_batches = [sample_batch(val_eps, stats, cfg['batch'], cfg['chunk'], vrng, augment=False)
                   for _ in range(4)] if val_eps else []

    meta = {'cfg': cfg, 'datasets': list(dataset_dirs), 'train_episodes': train_p, 'val_episodes': val_p,
            'n_frames': n_frames, 'n_params': n_params, 'cameras': list(CAMERAS),
            'created': time.strftime('%Y-%m-%d %H:%M:%S')}
    with open(os.path.join(out_dir, 'meta.json'), 'w') as f:
        json.dump(meta, f, ensure_ascii=False, indent=1)
    report(kind='start', n_train=len(train_eps), n_val=len(val_eps), n_frames=n_frames, n_params=n_params,
           steps=steps)

    history = {'step': [], 'loss': [], 'val_step': [], 'val_loss': []}
    best, step = float('inf'), 0

    def save(name):
        torch.save({'cfg': cfg, 'stats': {k: v.tolist() for k, v in stats.items()},
                    'model': model.state_dict(), 'meta': meta, 'history': history, 'step': step},
                   os.path.join(out_dir, name))

    def validate():
        model.eval()
        with torch.no_grad():
            v = float(np.mean([masked_l1(model(im, q), a, p).item() for im, q, a, p in val_batches]))
        model.train()
        return v

    model.train()
    t0, run_loss = time.time(), []
    for step in range(1, steps + 1):
        for g in opt.param_groups:
            g['lr'] = lr_at(step - 1)
        im, q, a, p = sample_batch(train_eps, stats, cfg['batch'], cfg['chunk'], rng)
        loss = masked_l1(model(im, q), a, p)
        opt.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(model.parameters(), 10.0)
        opt.step()
        run_loss.append(loss.item())

        if step % 25 == 0 or step == steps:
            history['step'].append(step)
            history['loss'].append(float(np.mean(run_loss)))
            run_loss = []
            sps = step / (time.time() - t0)
            report(kind='train', step=step, loss=history['loss'][-1], sps=sps, lr=lr_at(step - 1),
                   eta=(steps - step) / max(sps, 1e-6))
        if val_batches and (step % cfg['val_every'] == 0 or step == steps):
            v = validate()
            history['val_step'].append(step)
            history['val_loss'].append(v)
            if v < best:
                best = v
                save('best.pt')
            report(kind='val', step=step, val_loss=v, best=best)
        if step % cfg['save_every'] == 0:
            save('last.pt')
        if stop is not None and stop.is_set():
            break
    # 중간에 멈추면 마지막 검증 이후 진행분이 빠지므로 한 번 더 검증 (첫 검증 전에 멈춰도 best.pt가 생김)
    if val_batches and (not history['val_step'] or history['val_step'][-1] != step):
        v = validate()
        history['val_step'].append(step)
        history['val_loss'].append(v)
        if v < best:
            best = v
            save('best.pt')
        report(kind='val', step=step, val_loss=v, best=best)
    save('last.pt')
    if not val_batches:
        save('best.pt')
    with open(os.path.join(out_dir, 'history.json'), 'w') as f:
        json.dump(history, f)
    report(kind='done' if step == steps else 'stopped', step=step, sec=time.time() - t0, best=best)


def train_process(cfg, dataset_dirs, out_dir, queue, stop):
    """multiprocessing 진입점: 진행 상황을 queue로 보냄."""
    try:
        train(cfg, dataset_dirs, out_dir, progress=queue.put, stop=stop)
    except Exception as e:  # noqa: BLE001 — UI에 오류를 보여주기 위해
        import traceback
        queue.put({'kind': 'error', 'msg': f'{type(e).__name__}: {e}', 'trace': traceback.format_exc()})


# ───────────────────────── 추론 ─────────────────────────

class Policy:
    """학습된 모델로 action 덩어리 예측. 실제 로봇·시뮬·미리보기 공통."""

    def __init__(self, ckpt_path, threads=2):
        torch.set_num_threads(threads)
        ck = torch.load(ckpt_path, map_location='cpu', weights_only=False)
        self.cfg, self.meta, self.history = ck['cfg'], ck.get('meta', {}), ck.get('history', {})
        self.step = ck.get('step', 0)
        self.stats = {k: np.asarray(v, np.float32) for k, v in ck['stats'].items()}
        self.model = ACTLite(self.cfg)
        self.model.load_state_dict(ck['model'])
        self.model.eval()

    def prep(self, images):
        """images: {cam: (H, W, 3) uint8 RGB} 아무 크기 → (n, h, w, 3) 모델 입력 크기."""
        h, w = self.cfg['img_h'], self.cfg['img_w']
        return np.stack([images[c] if images[c].shape[:2] == (h, w)
                         else cv2.resize(images[c], (w, h), interpolation=cv2.INTER_AREA) for c in CAMERAS])

    @torch.no_grad()
    def predict_batch(self, imgs, qpos):
        """imgs: (B, n, h, w, 3) uint8 (prep 결과), qpos: (B, 6) → (B, chunk, 6) rad."""
        im = torch.from_numpy(np.ascontiguousarray(imgs)).permute(0, 1, 4, 2, 3).float() / 255
        q = torch.from_numpy(((qpos - self.stats['qpos_mean']) / self.stats['qpos_std']).astype(np.float32))
        a = self.model(im, q).numpy()
        return a * self.stats['action_std'] + self.stats['action_mean']

    def predict(self, images, qpos):
        return self.predict_batch(self.prep(images)[None], np.asarray(qpos, np.float32)[None])[0]


class TemporalEnsemble:
    """ACT의 시간 앙상블: 매 프레임 예측한 덩어리들이 겹치는 부분을 지수 가중 평균 (오래된 예측일수록 가중치 큼)."""

    def __init__(self, chunk, k=0.01):
        self.chunk, self.k = chunk, k
        self.reset()

    def reset(self):
        self.buf, self.t = [], 0     # [(시작 프레임, (chunk, dof))]

    def __call__(self, chunk_pred):
        self.buf.append((self.t, chunk_pred))
        self.buf = [(s, c) for s, c in self.buf if self.t - s < self.chunk]
        acts = np.stack([c[self.t - s] for s, c in self.buf])
        w = np.exp(-self.k * np.arange(len(acts)))
        self.t += 1
        return (acts * w[:, None]).sum(0) / w.sum()
