#!/usr/bin/env bash
# 강의장 시험 세트(datasets/block_sort_lab_holdout: 학습에 안 쓴 강의장 녹화 24개)로 모델 하나 채점: color_check + swap_check (v5 카메라 보정)
# 사용: scripts/eval_holdout.sh v5_color_hl_aug@30000
PKG="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="${OMX_BLOCK_SORT_WS:-$(cd "$PKG/../.." && pwd)}"   # 작업 폴더: 스크립트 위치에서 찾음
cd "$PKG"
PY=$WS/.venv/bin/python
LAY=$WS/config/real_layout_block_sort_real_v5.json
H=$WS/datasets/block_sort_lab_holdout
c=$($PY scripts/color_check.py --model "$1" --data $H --layout $LAY 2>&1 | grep -E "지시한 색|도착 지점 차이")
s=$($PY scripts/swap_check.py --model "$1" --data $H --layout $LAY 2>&1 | grep -E "원래 영상|색만 바꿨을")
echo "== $1"; echo "$c"; echo "$s"
