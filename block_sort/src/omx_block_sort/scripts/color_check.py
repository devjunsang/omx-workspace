"""색 입력 시험: 같은 장면에 대상 색만 바꿔 넣었을 때 모델이 그 색 블럭 쪽으로 가는가 (로봇 없이, 녹화 파일로).

  ~/omx_color_sort_ws/.venv/bin/python scripts/color_check.py --model v4_color_hl@40000
  ~/omx_color_sort_ws/.venv/bin/python scripts/color_check.py --model v4_color@40000 --data <HDF5 폴더>

방법 (docs/ISSUES.md #1):
  각 녹화의 첫 프레임(상단·손목 영상 + 관절)에 작업대에 남은 블럭 색을 하나씩 대상으로 넣고 예측 덩어리(100프레임 ≈ 3.3초)를 받음
  → 덩어리 끝 관절값의 그리퍼 끝 위치(정기구학)가 어느 블럭에 가장 가까운지로 "간 블럭"을 정함.
  블럭 위치는 첫 프레임 상단 영상에서 찾음 (real_layout의 영상→작업대 보정, config/real_layout_<데이터셋>.json).
  블럭이 2개 이상 있는 녹화만 셈. 무작위로 고르면 맞는 비율 = 평균 1/블럭 수.

판정 기준 (내 기준값):
  - 맞음 비율이 무작위보다 확실히 높고(예: 80% 이상), 색을 바꿨을 때 도착 지점이 블럭 간격(5 cm 이상)만큼 벌어져야 색을 쓰는 모델
  - v4_color@40000 (색 원-핫만): 맞음 35% (무작위 32%), 색 바꿔도 도착 지점 차이 0.9 cm → 색을 무시함
"""
import argparse
import glob
import json
import os
import sys

import h5py
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from omx_block_sort.paths import WS  # noqa: E402
from omx_block_sort import lerobot_policy as L  # noqa: E402
from omx_block_sort import real_layout as RL  # noqa: E402



def find_model(pat):
    dirs = sorted(L.lerobot_dirs(os.path.join(WS, 'models')), key=os.path.getmtime, reverse=True)
    hit = [d for d in dirs if pat in L.display_name(d)]
    if '@' in pat:                       # @5000이 @50000에도 걸리지 않게 스텝은 정확히 맞춤
        hit = [d for d in hit if L.display_name(d).endswith('@' + pat.rsplit('@', 1)[1])]
    if not hit:
        sys.exit(f'모델 없음: {pat}\n있는 것: ' + ', '.join(L.display_name(d) for d in dirs))
    return hit[0]


def blocks_on_table(img, layout):
    """첫 프레임 상단 영상 → {색: 작업대 xy} (상자 안 블럭 제외)."""
    H = np.asarray(layout['H'], np.float64)
    bins = [np.asarray(v) for v in layout['bins'].values()]
    out = {}
    for c in RL.COLORS:
        for cen, _ in RL.find_blocks(img, c):
            xy = RL.img_to_xy(H, cen)[0]
            if min(np.linalg.norm(xy - b) for b in bins) > 0.045:
                out[c] = xy
                break
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--model', required=True, help='모델 이름 일부, 예: v4_color_hl@40000')
    ap.add_argument('--data', default=os.path.join(WS, 'datasets', 'block_sort_real_v4'), help='HDF5 녹화 폴더')
    ap.add_argument('--layout', default=None,
                    help='영상→작업대 보정 json. 기본: 녹화가 40개 이상이면 그 데이터로 계산(config/에 저장), 아니면 v4 것')
    ap.add_argument('--every', type=int, default=1, help='N개마다 하나만 (빨리 보기)')
    args = ap.parse_args()

    fk = RL.FK()
    data = os.path.expanduser(args.data)
    if args.layout:
        layout = json.load(open(args.layout))
    elif len(glob.glob(os.path.join(data, 'episode_*.hdf5'))) >= 40:
        layout = RL.load_layout(data, fk=fk)
    else:
        layout = json.load(open(os.path.join(WS, 'config', 'real_layout_block_sort_real_v4.json')))
    j2 = layout.get('j2_offset', 0.0)
    md = find_model(args.model)
    pol = L.LeRobotPolicy(md)
    if not pol.needs_target:
        sys.exit('이 모델은 색 입력이 없음')
    print(f'모델 {L.display_name(md)} (색 강조 {"켬" if pol.highlight else "끔"}, {pol.device})')

    hit = tot = 0
    chance, spread = [], []
    for p in sorted(glob.glob(os.path.join(data, 'episode_*.hdf5')))[::args.every]:
        with h5py.File(p, 'r') as f:
            imgs = {c: f[f'observations/images/{c}'][0] for c in ('top', 'wrist')}
            q = f['observations/qpos'][0].astype(np.float32)
            rec = str(f.attrs.get('target_color', ''))
        on = blocks_on_table(imgs['top'], layout)
        if len(on) < 2:
            continue
        ends, line = {}, []
        for c in on:
            pol.set_target(c)
            chunk = pol.predict(imgs, q)
            ends[c] = fk.xy(RL.to_sim_q(chunk[-1, :5], j2))
            went = min(on, key=lambda b: np.linalg.norm(on[b] - ends[c]))
            tot += 1
            hit += went == c
            line.append(f'{c[0].upper()}→{went[0].upper()}{"" if went == c else "✗"}')
        e = np.array(list(ends.values()))
        spread.append(np.linalg.norm(e - e.mean(0), axis=1).mean() * 100)
        chance += [1 / len(on)] * len(on)
        print(f'  {os.path.basename(p)} 블럭 {len(on)}개 (녹화 대상 {rec or "?"}): ' + ' '.join(line), flush=True)
    pol.close()
    if not tot:
        sys.exit('블럭이 2개 이상 보이는 녹화가 없음')
    print(f'\n지시한 색 블럭으로 감: {hit}/{tot} = {100 * hit / tot:.0f}%  (무작위 {100 * np.mean(chance):.0f}%)')
    print(f'색만 바꿨을 때 도착 지점 차이: 평균 {np.mean(spread):.1f} cm  (블럭 간격 5 cm 이상이면 색에 따라 갈라짐)')


if __name__ == '__main__':
    main()
