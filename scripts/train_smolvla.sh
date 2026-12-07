#!/usr/bin/env bash
# Train SmolVLA on an OMX Dual LeRobot dataset inside the lerobot_server worker.
#
#   scripts/train_smolvla.sh [dataset_folder] [--steps N] [--batch N] [--name NAME] [--foreground]
#
# dataset_folder is a LeRobot v3.0 dataset under <workspace>/lerobot/ (Cyclo Data Tools
# output, default omx_dual_task3_bimanual). The checkpoint goes to
# <workspace>/model/lerobot/<NAME>, where Cyclo's inference model list looks.
#
# Why not the Cyclo training panel with policy "smolvla": --policy.type=smolvla alone keeps
# LeRobot 0.6.1's default load_vlm_weights=false, so the frozen VLM backbone stays randomly
# initialised. This script passes --policy.load_vlm_weights=true (pretrained SmolVLM2 backbone,
# action expert trained for this dataset's 12-D state/action and 4 cameras). lerobot/smolvla_base
# is not used: its features (6-D state, 3 cameras) do not match OMX Dual.
#
# Defaults (batch 16, 20000 steps) are starting points, UNVERIFIED for task success.
# Smoke run 2026-12-07 (RTX 5070 Ti Laptop 12 GB): batch 8 -> 4.16 GB, ~2.3 step/s.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONTAINER=lerobot_server
DATASET=omx_dual_task3_bimanual
STEPS=20000
BATCH=16
NAME=""
FOREGROUND=0

usage() { sed -n '2,8p' "$0" | sed 's/^# \{0,1\}//'; }
while [ $# -gt 0 ]; do
    case "$1" in
        --steps) STEPS="$2"; shift 2 ;;
        --batch) BATCH="$2"; shift 2 ;;
        --name) NAME="$2"; shift 2 ;;
        --foreground) FOREGROUND=1; shift ;;
        -h|--help) usage; exit 0 ;;
        -*) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
        *) DATASET="$1"; shift ;;
    esac
done
[[ "$STEPS" =~ ^[1-9][0-9]*$ && "$BATCH" =~ ^[1-9][0-9]*$ ]] || { echo "steps and batch must be positive integers" >&2; exit 2; }
[[ "$DATASET" =~ ^[A-Za-z0-9._-]+$ ]] || { echo "dataset folder name only (no path)" >&2; exit 2; }
NAME="${NAME:-smolvla_${DATASET}_$(date -u +%Y%m%dT%H%M%SZ)}"
[[ "$NAME" =~ ^[A-Za-z0-9._-]+$ ]] || { echo "invalid --name" >&2; exit 2; }

docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null | grep -q true \
    || { echo "$CONTAINER is not running: docker start $CONTAINER" >&2; exit 1; }
WS_HOST="$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/workspace"}}{{.Source}}{{end}}{{end}}' "$CONTAINER")"
[ -f "$WS_HOST/lerobot/$DATASET/meta/info.json" ] || { echo "no LeRobot dataset: $WS_HOST/lerobot/$DATASET" >&2; exit 1; }
OUT="/workspace/model/lerobot/$NAME"
[ ! -e "$WS_HOST/model/lerobot/$NAME" ] || { echo "output exists, choose another --name: $OUT" >&2; exit 1; }
if docker exec "$CONTAINER" pgrep -f lerobot-train >/dev/null; then
    echo "a lerobot-train run is already active in $CONTAINER" >&2; exit 1
fi

# Provenance next to the checkpoint folder (AGENTS.md section 9).
mkdir -p "$WS_HOST/model/lerobot"
PROV="$WS_HOST/model/lerobot/$NAME.provenance.json"
python3 - "$PROV" "$ROOT" "$WS_HOST/lerobot/$DATASET" "$DATASET" "$STEPS" "$BATCH" \
    "$(docker inspect -f '{{.Image}}' "$CONTAINER")" "$(docker inspect -f '{{.Config.Image}}' "$CONTAINER")" <<'EOF'
import hashlib, json, subprocess, sys, datetime, pathlib
prov, root, ds, name, steps, batch, image_id, image = sys.argv[1:]
git = lambda *a: subprocess.run(['git', '-C', root, *a], capture_output=True, text=True).stdout.strip()
meta = pathlib.Path(ds, 'meta')
digest = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(meta.glob('*.json'))}
json.dump({
    'created_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
    'policy': 'smolvla', 'load_vlm_weights': True, 'steps': int(steps), 'batch_size': int(batch),
    'dataset': name, 'dataset_meta_sha256': digest,
    'git_commit': git('rev-parse', 'HEAD'), 'git_dirty': bool(git('status', '--porcelain')),
    'worker_image': image, 'worker_image_id': image_id,
}, open(prov, 'w'), indent=2)
EOF

CMD=(lerobot-train --policy.type=smolvla --policy.load_vlm_weights=true --policy.device=cuda
     --policy.push_to_hub=false --dataset.repo_id="local/$DATASET" --dataset.root="/workspace/lerobot/$DATASET"
     --batch_size="$BATCH" --steps="$STEPS" --save_freq=2000 --log_freq=100 --wandb.enable=false
     --output_dir="$OUT")
LOG="/workspace/model/lerobot/$NAME.log"
echo "dataset    /workspace/lerobot/$DATASET"
echo "checkpoint $OUT"
echo "log        $WS_HOST/model/lerobot/$NAME.log"
echo "provenance $PROV"
if [ "$FOREGROUND" = 1 ]; then
    docker exec "$CONTAINER" bash -c 'cd /workspace && "$@" 2>&1 | tee "$0"' "$LOG" "${CMD[@]}"
else
    docker exec -d "$CONTAINER" bash -c 'cd /workspace && exec "$@" >"$0" 2>&1' "$LOG" "${CMD[@]}"
    echo "started in background. progress: tail -f '$WS_HOST/model/lerobot/$NAME.log'"
    echo "stop: docker exec $CONTAINER pkill -INT -f lerobot-train"
fi
