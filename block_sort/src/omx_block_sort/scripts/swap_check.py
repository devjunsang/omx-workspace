"""색-위치 시험: 모델이 블럭을 "색"으로 고르는가, "위치(장면)"로 고르는가 (로봇 없이, 녹화 파일로).

  ~/omx_color_sort_ws/.venv/bin/python scripts/swap_check.py --model v4_color@40000

방법:
  각 녹화 첫 프레임에서 대상 색 블럭 A와 다른 블럭 B를 골라, 상단 영상에서 두 블럭의 색(색상값)만 서로 바꿈
  (위치·모양·밝기는 그대로, 상자는 그대로). 대상 색 입력은 녹화 그대로.
  → 원래 영상에서 A로 간 경우만 세고, 바꾼 영상에서
     B 자리로 가면 "색을 따라감"(이제 대상 색은 B 자리에 있음), A 자리로 가면 "위치를 따라감".
  손목 영상은 바꾸지 않음 (첫 프레임은 접힌 자세라 블럭이 거의 안 보임).
"""
import argparse
import glob
import itertools
import json
import os
import sys

import cv2
import h5py
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from omx_block_sort import real_layout as RL  # noqa: E402
from color_check import WS, find_model, L  # noqa: E402

HUE = {'red': 177, 'yellow': 26, 'green': 62, 'blue': 106}   # OpenCV 색상값(0–180) 대표값


def block_masks(img, H, bins):
    """상자 밖 블럭 → {색: (작업대 xy, 픽셀 마스크)}."""
    out = {}
    for c in RL.COLORS:
        cm = RL.color_mask(img, c)
        for cen, box in RL.find_blocks(img, c):
            xy = RL.img_to_xy(H, cen)[0]
            if min(np.linalg.norm(xy - b) for b in bins) <= 0.045:
                continue
            poly = np.zeros(img.shape[:2], np.uint8)
            cv2.fillConvexPoly(poly, box.astype(np.int32), 1)
            poly = cv2.dilate(poly, np.ones((5, 5), np.uint8))
            out[c] = (xy, (poly > 0) & (cv2.dilate(cm, np.ones((3, 3), np.uint8)) > 0))
            break
    return out


def swap(img, ma, mb, ca, cb):
    hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)
    h = hsv[..., 0]
    h[ma] = HUE[cb]
    h[mb] = HUE[ca]
    if 'yellow' in (ca, cb):                      # 노랑은 원래 더 밝음 → 밝기도 맞춰 바꿈
        va, vb = np.median(hsv[..., 2][ma]), np.median(hsv[..., 2][mb])
        v = hsv[..., 2].astype(np.float32)
        v[ma] *= vb / max(va, 1)
        v[mb] *= va / max(vb, 1)
        hsv[..., 2] = np.clip(v, 0, 255).astype(np.uint8)
    return cv2.cvtColor(hsv, cv2.COLOR_HSV2RGB)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--model', required=True)
    ap.add_argument('--data', default=os.path.join(WS, 'datasets', 'block_sort_real_v4'))
    ap.add_argument('--save', default='', help='바꾼 영상 예시를 저장할 폴더')
    ap.add_argument('--layout', default=os.path.join(WS, 'config', 'real_layout_block_sort_real_v4.json'),
                    help='영상→작업대 보정 json (강의장 v5는 config/real_layout_block_sort_real_v5.json)')
    args = ap.parse_args()
    fk = RL.FK()
    layout = json.load(open(args.layout))
    H, j2 = np.asarray(layout['H'], np.float64), layout.get('j2_offset', 0.0)
    bins = [np.asarray(v) for v in layout['bins'].values()]
    md = find_model(args.model)
    pol = L.LeRobotPolicy(md)
    print(f'모델 {L.display_name(md)} (색 강조 {"켬" if pol.highlight else "끔"})')

    def goes(imgs, q, on):
        end = fk.xy(RL.to_sim_q(pol.predict(imgs, q)[-1, :5], j2))
        return min(on, key=lambda b: np.linalg.norm(on[b] - end))

    base_ok = n = col = pos = other = 0
    saved = 0
    for p in sorted(glob.glob(os.path.join(args.data, 'episode_*.hdf5'))):
        with h5py.File(p, 'r') as f:
            imgs = {c: f[f'observations/images/{c}'][0] for c in ('top', 'wrist')}
            q = f['observations/qpos'][0].astype(np.float32)
            tgt = str(f.attrs.get('target_color', ''))
        bm = block_masks(imgs['top'], H, bins)
        if tgt not in bm or len(bm) < 2:
            continue
        on = {c: v[0] for c, v in bm.items()}
        pol.set_target(tgt)
        n += 1
        if goes(imgs, q, on) != tgt:
            continue
        base_ok += 1
        res = []
        for other_c in [c for c in bm if c != tgt]:
            sw = dict(imgs, top=swap(imgs['top'], bm[tgt][1], bm[other_c][1], tgt, other_c))
            went = goes(sw, q, on)                 # on은 원래 색 이름 기준 자리
            if went == other_c:
                col += 1; res.append(f'{other_c[0].upper()}:색')
            elif went == tgt:
                pos += 1; res.append(f'{other_c[0].upper()}:위치')
            else:
                other += 1; res.append(f'{other_c[0].upper()}:딴데')
            if args.save and saved < 6:
                os.makedirs(args.save, exist_ok=True)
                cv2.imwrite(os.path.join(args.save, f'{os.path.basename(p)[:-5]}_{tgt}_{other_c}.jpg'),
                            cv2.cvtColor(np.hstack([imgs['top'], sw['top']]), cv2.COLOR_RGB2BGR))
                saved += 1
        print(f'  {os.path.basename(p)} 대상 {tgt}, 바꿔 본 블럭 → ' + ' '.join(res), flush=True)
    pol.close()
    t = col + pos + other
    print(f'\n원래 영상에서 대상 블럭으로 감: {base_ok}/{n}')
    print(f'두 블럭 색만 바꿨을 때 ({t}번): 색을 따라감 {col} ({100 * col / max(t, 1):.0f}%) · '
          f'위치를 따라감 {pos} ({100 * pos / max(t, 1):.0f}%) · 다른 블럭 {other}')


if __name__ == '__main__':
    main()
