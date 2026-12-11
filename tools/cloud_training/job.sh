#!/usr/bin/env bash
set -euo pipefail
umask 077
cd "$(dirname "$0")"
export HF_HOME="$PWD/cache/hf" TORCH_HOME="$PWD/cache/torch" PYTHONUNBUFFERED=1
export HF_TOKEN_PATH="${HF_TOKEN_PATH:-/dev/shm/omx-act-hf-token}"
if [[ ${1:-} != --detached ]]; then
    run=$1
    [[ $run =~ ^omx-act-(bench|train)-task[37]-[0-9a-f]{12}$ ]]
    mkdir -p runs
    mkdir "runs/$run"
    nohup setsid bash "$0" --detached "$@" </dev/null >"runs/$run/worker.log" 2>&1 &
    exit 0
fi
shift
run=$1 mode=$2 task=$3
shift 3
target="$PWD/runs/$run"
command -v nvidia-smi >/dev/null
venv/bin/python worker.py hardware "$target/hardware.csv" &
sampler=$!
trap 'kill "$sampler" 2>/dev/null || true; rm -f "$HF_TOKEN_PATH"' EXIT

result=0
venv/bin/python worker.py "$mode" "$task" "$target" "$@" || result=$?
kill "$sampler" 2>/dev/null || true
wait "$sampler" 2>/dev/null || true
printf 'Worker exit status: %s\n' "$result"
sync "$target/worker.log"
backup_args=("$@")
backup_repo=
for (( idx=0; idx<${#backup_args[@]}; idx++ )); do
    if [[ ${backup_args[idx]} = --backup-repo ]]; then
        backup_repo=${backup_args[idx+1]}
    fi
done
if ! venv/bin/python worker.py finalize "$backup_repo" "$target" "$result" >"$target/finalize.log" 2>&1; then
    result=1
fi
printf '%s\n' "$result" >"$target/.exit-status"
mv "$target/.exit-status" "$target/exit-status"
exit "$result"
