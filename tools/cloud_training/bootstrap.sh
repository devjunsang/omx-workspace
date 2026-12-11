#!/usr/bin/env bash
set -euo pipefail
umask 077
cd "$(dirname "$0")"
export HF_HOME="$PWD/cache/hf" TORCH_HOME="$PWD/cache/torch"
export UV_PROJECT_ENVIRONMENT="$PWD/venv" UV_CACHE_DIR="$PWD/cache/uv"
export UV_PYTHON_DOWNLOADS=never
test "$(uname -m)" = x86_64
if [[ ${1:-} != --install-only ]]; then
    lscpu
    free -h
    df -h "$PWD" /
    nvidia-smi
fi
python3 -c 'import sys; assert sys.version_info[:2] == (3, 12)'
printf '%s  %s\n' \
  28310c7b8c6d8f5cb4ab859de22f965f64135c4cb337a33cfd7afdb5b4d26d7f lerobot/uv.lock \
  69e55146640e932c5f3594fafc1943bd423e1ccbce806dc9b7271694c0ea1139 lerobot/src/lerobot/scripts/lerobot_train.py | sha256sum -c -
if [[ ${1:-} != --check-only ]]; then
    if ! command -v ffmpeg >/dev/null; then
        apt-get update
        apt-get install -y --no-install-recommends ffmpeg
    fi
    python3 -m venv bootstrap-venv
    bootstrap-venv/bin/pip install --disable-pip-version-check 'uv==0.13.12'
    bootstrap-venv/bin/uv sync --project lerobot --locked --no-dev --extra training --python "$(command -v python3)" --link-mode copy
fi
if [[ ${1:-} == --install-only ]]; then
    exit 0
fi
if [[ ${1:-} == --check-only ]]; then
    shift
fi
venv/bin/python - <<'PY'
import importlib.metadata as metadata
import os
import re
import torch
from torchcodec.decoders import VideoDecoder
expected = {'lerobot':'0.6.1', 'torch':'2.11.0+cu128', 'torchvision':'0.26.0+cu128',
            'torchcodec':'0.11.1', 'accelerate':'1.14.0', 'huggingface_hub':'1.22.0'}
for package, version in expected.items():
    found = metadata.version(package)
    if found != version:
        raise RuntimeError(f'{package}: expected {version}, got {found}')
if torch.version.cuda != '12.8' or torch.cuda.device_count() != 1:
    raise RuntimeError('Expected a single CUDA 12.8 runtime GPU')
expected_gpu = os.environ['OMX_GPU_ID']
def gpu_name(label):
    label = label.removeprefix('NVIDIA ').removeprefix('GeForce ')
    return re.sub(r'[^a-zA-Z0-9]', '', label).lower()

if gpu_name(expected_gpu) != gpu_name(torch.cuda.get_device_name()) or not torch.cuda.is_bf16_supported():
    raise RuntimeError(f"Expected {expected_gpu} with BF16 support; found {torch.cuda.get_device_name()}")
print(torch.cuda.get_device_properties(0))
PY
venv/bin/python worker.py dataset "$@"
