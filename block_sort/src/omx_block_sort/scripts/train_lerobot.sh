#!/usr/bin/env bash
# 블럭 정리: LeRobot ACT 학습 (GPU). 데이터는 scripts/to_lerobot.py로 먼저 변환.
#
#   scripts/train_lerobot.sh                         # 기본: block_sort_real_v2, 40000 스텝
#   STEPS=2000 scripts/train_lerobot.sh              # 짧게 시험
#   DATASET=block_sort_real_v3 scripts/train_lerobot.sh
#   AUG=1 DATASET=block_sort_real_v4_color_hl scripts/train_lerobot.sh   # 밝기·대비 보강 (강의장 조명 대비)
#
# AUG=1: 학습 영상마다 밝기 0.6–1.7배, 대비·채도 ±30%, 작은 이동·회전(±5%, ±3°)을 무작위로 섞음.
#   색상(hue) 변화는 넣지 않음 — 색으로 블럭을 고르는 과제라 색이 바뀌면 안 됨.
#   강의장 영상은 내 녹화보다 평균 밝기 1.6배, 상자가 약 2 cm 밀려 있었음 (docs/ISSUES.md #3).
#
# POLICY=smolvla: 미리 학습된 SmolVLA(lerobot/smolvla_base, 약 4.5억 파라미터)를 이어 학습 (문장 task 입력).
#   예측 길이는 ACT와 같은 100프레임으로 바꿈 (base는 50).
#   카메라 이름을 base 모델 것으로 바꿔 넣음: top→camera1, wrist→camera2 (camera3은 빈 영상으로 채워짐).
#   데이터는 색 원-핫·색 강조 없는 변환본을 권장 (말로만 색을 알려 줘야 VLA 비교가 됨): 예) block_sort_real_v5_v4
#   처음 실행 때 인터넷 필요 (base 모델·SmolVLM2 토크나이저 내려받음, ~/.cache/huggingface). docs/SMOLVLA.md
#   POLICY=smolvla DATASET=block_sort_real_v5_v4 STEPS=30000 BATCH=8 scripts/train_lerobot.sh
#
# 결과: ~/omx_color_sort_ws/models/lerobot_<act|smolvla>_<날짜>_<데이터셋>/checkpoints/<스텝>/pretrained_model
# 학습 설정(배치·스텝)은 RTX 4050 Laptop(6 GB) 기준 시작값 — 실측 후 조정 (UNVERIFIED).
set -euo pipefail
WS="${OMX_BLOCK_SORT_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)}"   # 작업 폴더: 스크립트 위치에서 찾음
PY="$WS/.venv_lerobot/bin"
DATASET="${DATASET:-block_sort_real_v2}"
STEPS="${STEPS:-40000}"
BATCH="${BATCH:-8}"
DEVICE="${DEVICE:-cuda}"
AUG="${AUG:-0}"
POLICY="${POLICY:-act}"
SUFFIX=""; [ "$AUG" = 1 ] && SUFFIX=_aug   # if문 대신 &&만 쓰면 AUG=0일 때 set -e로 조용히 종료됨 (ISSUES #10)
OUT="$WS/models/lerobot_${POLICY}_$(date +%m%d_%H%M)_${DATASET}${SUFFIX}"
EXTRA=()
if [ "$POLICY" = smolvla ]; then
    # 예측 길이 100프레임(3.3초) = ACT와 같게 (기본 50은 잡기 전(평균 4.6초)에 끝나서 color_check로 비교가 안 됨)
    EXTRA+=(--policy.path=lerobot/smolvla_base --policy.chunk_size=100 --policy.n_action_steps=100
            '--rename_map={"observation.images.top": "observation.images.camera1", "observation.images.wrist": "observation.images.camera2"}')
else
    EXTRA+=(--policy.type="$POLICY")
fi
if [ "$AUG" = 1 ]; then
    EXTRA+=(--dataset.image_transforms.enable=true
            --dataset.image_transforms.max_num_transforms=3
            '--dataset.image_transforms.tfs={"brightness": {"weight": 2.0, "type": "ColorJitter", "kwargs": {"brightness": [0.6, 1.7]}}, "contrast": {"weight": 1.0, "type": "ColorJitter", "kwargs": {"contrast": [0.7, 1.3]}}, "saturation": {"weight": 1.0, "type": "ColorJitter", "kwargs": {"saturation": [0.7, 1.3]}}, "affine": {"weight": 1.0, "type": "RandomAffine", "kwargs": {"degrees": [-3.0, 3.0], "translate": [0.05, 0.05]}}}')
fi

if [ "$DEVICE" = cuda ] && ! "$PY/python" -c 'import torch,sys; sys.exit(0 if torch.cuda.is_available() else 1)'; then
    echo "CUDA를 쓸 수 없음 (nvidia-smi 확인). CPU로 하려면 DEVICE=cpu" >&2
    exit 1
fi

exec "$PY/lerobot-train" \
    --dataset.repo_id="local/${DATASET}" \
    --dataset.root="$WS/datasets/lerobot/${DATASET}" \
    --policy.device="$DEVICE" \
    --policy.push_to_hub=false \
    --batch_size="$BATCH" \
    --steps="$STEPS" \
    --save_freq=5000 \
    --log_freq=100 \
    --num_workers=4 \
    --job_name="${POLICY}_${DATASET}" \
    --output_dir="$OUT" \
    "${EXTRA[@]}" "$@"
