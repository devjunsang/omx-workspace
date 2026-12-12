"""배치 모드 녹화(real_view.py --layout-mode)를 배치 번호(attrs layout_id)별로 묶기.

같은 배치에서 4색이 모두 있어야 "같은 장면, 다른 색 → 다른 블럭"을 배울 수 있다 (docs/ISSUES.md #1, #2).
check_dataset.py(배치별 요약)와 to_lerobot.py(--full-layouts)가 같이 씀. h5py·numpy만 사용.
"""
import os
from collections import OrderedDict

import h5py
import numpy as np

COLORS = ('red', 'yellow', 'blue', 'green')
MIN_MOTION = 0.2      # to_lerobot.py 기본값과 같음: 팔 관절 움직임이 이보다 작으면 학습에서 빠짐


def episode_ok(attrs):
    """성공으로 저장됐는가. 블럭 1개 모드는 attrs success가 항상 False라 success_mask[대상 색]으로 판단."""
    mask = np.asarray(attrs.get('success_mask', []), bool)
    target = attrs.get('target_color', '')
    if attrs.get('mode', '') == 'block' and target in COLORS and mask.size == 4:
        return bool(mask[COLORS.index(target)])
    return bool(attrs.get('success', False))


def read(paths, min_motion=MIN_MOTION):
    """→ OrderedDict {layout_id: [{'path', 'color', 'usable', 'why'}]}. layout_id 없는 녹화는 키 None."""
    out = OrderedDict()
    for p in paths:
        with h5py.File(p, 'r') as f:
            a = dict(f.attrs)
            q = f['observations/qpos'][:, :5]
        lid = int(a['layout_id']) if 'layout_id' in a else None
        why = []
        if not episode_ok(a):
            why.append('실패 저장')
        if min_motion > 0 and float(np.ptp(q, 0).max()) < min_motion:
            why.append('움직임 없음')
        out.setdefault(lid, []).append({'path': p, 'color': str(a.get('target_color', '')),
                                        'usable': not why, 'why': why})
    return out


def colors_of(eps):
    return {e['color'] for e in eps if e['usable']}


def is_full(eps):
    return colors_of(eps) >= set(COLORS)


def full_layout_paths(paths, min_motion=MIN_MOTION):
    """4색이 모두 (학습에 쓸 수 있게) 있는 배치의 녹화 경로만. layout_id 없는 녹화는 뺌."""
    groups = read(paths, min_motion)
    return [e['path'] for lid, eps in groups.items() if lid is not None and is_full(eps) for e in eps]


def summary_lines(groups):
    """배치별 한 줄씩 + 합계."""
    lines = []
    full = 0
    for lid, eps in groups.items():
        if lid is None:
            lines.append(f'  (배치 번호 없음) {len(eps)}개 — 배치 모드 전 녹화, --full-layouts면 빠짐')
            continue
        have = colors_of(eps)
        ok = have >= set(COLORS)
        full += ok
        tags = ''.join(c[0].upper() if c in have else '·' for c in COLORS)
        extra = []
        missing = [c for c in COLORS if c not in have]
        if missing:
            extra.append('없음: ' + ', '.join(missing))
        dup = [c for c in COLORS if sum(e['color'] == c and e['usable'] for e in eps) > 1]
        if dup:
            extra.append('같은 색 여러 번: ' + ', '.join(dup))
        bad = [f'{os.path.basename(e["path"])}({"·".join(e["why"])})' for e in eps if not e['usable']]
        if bad:
            extra.append('못 씀: ' + ' '.join(bad))
        lines.append(f'  배치 {lid:3d}: {tags} {"✓" if ok else "✗"}  {len(eps)}개' + ('  ' + ' / '.join(extra) if extra else ''))
    n = sum(1 for k in groups if k is not None)
    if n:
        lines.append(f'  4색 다 있는 배치 {full}/{n}개 → --full-layouts로 변환하면 녹화 '
                     f'{sum(len(v) for k, v in groups.items() if k is not None and is_full(v))}개 사용')
    return lines
