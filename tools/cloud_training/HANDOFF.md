# OMX ACT 클라우드 학습 인수인계

2026-12-11 02:59 KST 기준. Task 7이 우선이다. 현재 Secure A6000은 Task 7에, 추가 승인받은 별도 A6000은 Task 3에 사용한다. 각 태스크는 새 ACT 모델 1개를 60,000 optimizer steps까지 학습한다. 5,000 step마다 전체 체크포인트를 새 비공개 Hugging Face 모델 저장소에 백업한다. $30 프로젝트 상한, 최소 선불 잔액 $3, 자동 결제 및 자동 충전 금지가 적용된다.

## 활성 환경

- RunPod ID `7b65r3ckjsnsp3`. Secure RTX A6000 48 GB, 9 vCPU, RAM 50 GB, EU-SE-1, GPU $0.69/h, 디스크 포함 약 $0.7011/h. 컨테이너 30 GB, 볼륨 50 GB.
- 현재 서버 예약 정지 `2026-12-11T08:33:21Z` (12월 11일 17:33:21 KST). 기존 Pod와 볼륨을 그대로 사용한다. 서버에서 새 기한을 검증했다.
- 추가 $10 충전을 확인했다. 본학습 배정 시 선불 잔액 $18.9939, Task 7 비용 상한 $10.45, 전액 사용 후 예상 잔액 $8.5439. 최소 안전 잔액 $3을 뺀 추가 가용액은 약 $5.54다.
- Python 3.12.3, PyTorch 2.11.0+cu128, LeRobot 0.6.1, 호스트 CUDA 13.2. [전체 패키지 버전](evidence/a6000_environment.json)과 [DataLoader 실측](evidence/a6000_dataloader.json) 참조.
- 재현용 [Dockerfile](Dockerfile)과 [빌드 및 배포 절차](README.md#재사용-이미지)를 보존했다. 이미지 빌드·배포는 NOT RUN.

```bash
ssh -o IdentitiesOnly=yes -i ~/.ssh/id_ed25519_runpod -p 22103 root@194.68.245.83
cd /workspace/omx-act-cloud
```

## 진행과 판단

- 요청한 batch 16·32 × AMP ON/OFF × Task 3·7 총 8개 조건이 모두 PASS. [전체 실측 결과](evidence/a6000_batch_benchmark.json) 참조. 벤치마크 백업 검증 완료. Hugging Face 검증 커밋은 `c39a51e0c7da50650183822ca6db79a754bfb8a8`.

- 벤치마크 세션은 Pod의 분리 실행 `job.sh`, 실행명 `omx-act-bench-task3-25af5ae14a50`. Task 7 본학습을 동일 Pod에서 분리 실행했다. 실행명 `omx-act-train-task7-feb8773ee131`. 공개 저장소 `omx-workspace/omx-act-cloud-task7-feb8773ee131`. 시작 시각 약 02:45 KST. 02:46 KST 기준 step 12에서 유한한 loss와 gradient norm을 확인했다. 첫 5,000 step 예상 03:55 KST 전후, 60,000 step 예상 16:36 KST 전후. 업로드 검증에는 별도 시간이 든다.
- Task 7 batch 32 AMP OFF, TF32 ON, 100/100 step PASS. 38.52 samples/s, 0.8306 s/step, peak reserved 33.82 GiB, nvidia-smi 34,974 MiB, NaN/Inf 없음. 첫 5,000 약 69분/$0.81, 60,000 약 13시간 51분/$9.71. 시작/백업 여유는 별도. CUDA autocast OFF, CUDA matmul과 cuDNN TF32 ON 확인. 서버에 14시간 48분을 예약했으며 예상 완료 이후 약 57분의 검증 여유가 있다. 추가 본학습이나 Pod를 시작하기 전에 Task 7의 남은 비용과 최소 잔액을 함께 반영한다.
- Task 7 batch 32 BF16도 41.98 samples/s, peak reserved 30.82 GiB로 통과했다. 사용자 우선순위에 따라 AMP OFF를 선정한다.
- Task 3 batch 32 AMP OFF와 BF16, batch 16 두 모드는 PASS. Task 3 batch 32 AMP OFF는 로더 최적화 전 결과다. 별도 A6000에서 worker 4 적용 시 처리량은 독립 실측 전 UNVERIFIED.
- 워커 4, prefetch 2, persistent workers 및 CUDA pin memory를 검증했다. Task 3 BF16 batch 32에서 9.14에서 35.13 samples/s로 개선했다. 초기 탐색 스크립트는 worker 0 시간 초과 후 KeyError가 났고 후속 스크립트가 결과를 복구해 100-step 재검증했다.
- Task 3/7 benchmark step 100 체크포인트는 SHA-256 확인, 기존 Cyclo 워커 이미지에서 4카메라 디코딩·전후처리·ACT 추론과 유한한 `[1,12]` 액션 출력 PASS. 클라우드 재개 101·102 step PASS. 로봇 구동은 실행하지 않았다.
- 직전 Community와 Secure A6000 추가 재고 없음. 요금은 각각 GPU $0.33/h 및 $0.69/h. 기존 Pod의 재시작을 피한다. 초기 호스트에서 정지 후 GPU 재할당 실패가 있었고, 아카이브 소유자 복원 오류는 `tar --no-same-owner`로 해결했다.

## 운영 명령

컨트롤러 REST 인증은 기존 `~/.runpod/config.toml`을 프로세스 안에서 읽는 기존 방식을 사용한다. SSH 개인키와 토큰 원문을 출력하지 않는다.

```bash
# 로컬에서 현재 RunPod Pod 목록 확인
runpodctl pod list

# SSH로 들어간 뒤
run=runs/omx-act-bench-task3-25af5ae14a50
tail -n 20 "$run/worker.log"
tail -n 1 "$run/task_7/batch_32_fp32_tf32_on/steps.jsonl"
ls "$run"/task_*/batch_32_bf16/model/checkpoints/000100
cat "$run/verified.json"                         # 백업 검증 뒤 생성
```

본학습은 실제 선불 잔액과 연장된 서버 stopAt을 검증한 뒤 시작했다. 현재 Pod에서 워커 파일을 배치했으며 기존 venv·데이터·벤치마크 산출물을 유지했다. 벤치마크 `exit-status`가 생긴 뒤 HF 토큰을 새로 주입해야 한다. 벤치마크 분리 실행의 종료 처리에서 임시 토큰을 삭제하기 때문이다. 기존 예약 정지는 승인 없이 변경하지 않는다.

```bash
# 승인 뒤 원격에서 실행할 Task 7 명령의 형식
bash job.sh "$TRAIN_RUN" train 7 --hourly 0.7011111111 \
  --backup-repo "$NEW_HF_REPO" --batch 32 --mode fp32_tf32_on --workers 4 --prefetch 2
# 재개할 때 위 명령에 추가. STEP은 검증된 5,000 배수.
# --resume-revision "$SOURCE_HF_REPO@$VERIFIED_COMMIT" --step "$STEP"
tail -n 20 "runs/$TRAIN_RUN/worker.log"
tail -n 1 "runs/$TRAIN_RUN/steps.jsonl"
ls "runs/$TRAIN_RUN/checkpoint-backups/"*.verified.json
# 작업 중단이 승인되면 검증 영수증과 비용 확인 후 로컬 컨트롤러에서 실행
# python3 tools/cloud_training/cloud.py stop 7b65r3ckjsnsp3
```

벤치마크 비공개 저장소 `cse2718/omx-act-cloud-bench-task3-25af5ae14a50`. 본학습은 `omx-workspace/omx-act-cloud-task7-feb8773ee131`와 Task 3 전용 새 저장소를 사용한다. 검증한 개별 경로와 커밋은 본학습 `checkpoint-backups/<step>.verified.json`에서 확인한다.

```bash
python3 tools/cloud_training/worker.py download "$HF_REPO" "$VERIFIED_COMMIT" \
  checkpoints/005000 "$NEW_LOCAL_DIR"
# 벤치마크 prefix 예시
# benchmark_checkpoints/task_7/batch_32_bf16/model/checkpoints/000100
```

원격 분리 실행과 백그라운드 업로더는 로컬 SSH가 끊겨도 이어진다. RunPod 서버의 stopAt은 독립적으로 적용된다. 로컬 읽기 전용 과금 감시 세션은 별도 프로세스다. 안전 잔액은 승인 시 최대 실행 시간과 예상 비용으로도 검증해야 한다. 기존 stopAt으로 실행하려던 첫 시도는 자동 검토가 차단했다. 추가 충전과 새 stopAt 검증 후 Task 7을 시작했다. 읽기 전용 독립 모니터 `watch-task7.py`의 상태는 `/tmp/omx-runpod-live.nFXz3wrK/task7-status.json`에 기록한다. 추가 Pod는 실제 재고와 안전 잔액 기준으로 검토한다.



## Task 3 Secure A6000 실행

- 사용자의 추가 $10 충전 및 Secure 전용 비용 승인을 확인했다. 생성 전 선불 잔액 $28.94, 예상 합산 잔여 비용 상한 $23.01, 비용 차감 후 잔액 약 $5.92. 로컬 프로젝트 누적 배정 상한 $26.20.
- Pod `g4pz7odtq96fct`, 실행명 `omx-act-train-task3-1d1c0643ed68`. 12-11 02:53:55 KST 생성. GPU $0.69/h, 디스크 포함 약 $0.7011/h. RTX A6000 48 GB. GPU 카탈로그 기준 9 vCPU, RAM 50 GB, 호스트 CUDA 13.2.
- 서버 `stopAt` `2026-12-11T11:53:54Z` (12-11 20:53:54 KST), 최대 18시간, 상한 $12.66. GPU 1대 추가 생성 및 고정 환경 구축 완료. 약 02:59 KST에 Task 3 첫 학습 스텝을 시작했다.
- Task 3도 batch 32, AMP OFF·TF32 ON, workers 4, prefetch 2로 60,000 optimizer step을 실행한다. 5,000 step마다 전체 상태를 공개 Hugging Face 저장소 `omx-workspace/omx-act-cloud-task3-1d1c0643ed68`에 백업한다. 02:59 KST에 step 53까지 유한함을 확인했고 CUDA autocast OFF, matmul·cuDNN TF32 ON을 기록했다. 관측 초기 0.83초/step 기준 첫 5,000은 04:08 KST 전후, 60,000은 16:52 KST 전후로 예상한다. 업로드 검증 시간은 별도다.
- Task 7은 `7b65r3ckjsnsp3`에서 독립 실행 중. 이 작업으로 Task 7 Pod의 설정 또는 예약 정지를 변경하지 않았다.
- Task 3 SSH 접속은 `ssh -o IdentitiesOnly=yes -i ~/.ssh/id_ed25519_runpod -p 15047 root@38.147.83.24`이며, 작업 디렉터리는 `/workspace/omx-act-cloud`다. 호스트는 US-TX-1, 보고된 CUDA는 13.2다.
- Task 3 실시간 상태는 `/tmp/omx-runpod-live.nFXz3wrK/task3-status.json`, 생성·시작 정보는 `/tmp/omx-runpod-live.nFXz3wrK/task3-deployment.json`에서 확인한다.


## 학습 완료 후 자동 종료

- 두 Pod 전용 종료 감시를 로컬 호스트에서 분리 실행했다. 시작 전 읽기 전용 점검에서 두 Pod 모두 RUNNING이고 서버 stopAt이 기존 예약과 일치함을 확인했다.
- 각 실행의 종료 코드 0, 체크포인트 학습 상태 60,000 step, 5,000~60,000의 검증 영수증 12개 및 최종 로그·환경 백업 영수증이 모두 일치해야 Pod를 정지하고 정지 확인 후 삭제한다. 검증에 실패하거나 영수증이 없으면 Pod 및 볼륨을 보존한다.
- 두 Pod 모두 현재 Network Volume 없이 50 GB Pod 볼륨만 연결했다. 삭제 뒤 리소스가 사라졌는지 확인하고 디스크·GPU 청구 내역을 10분 뒤 다시 조회한다. 공급사 집계 지연으로 최종 확정 청구와 차이가 있을 수 있다.
- 안전 잔액은 기존 비용 배정과 서버 stopAt으로 관리한다. 잔액이 $3.15 이하인 경우 검증 전이라도 안전 정지 경로를 사용하며 볼륨을 보존한다. 서버 stopAt은 감시와 독립적으로 유지한다.
- 실행 로그는 `/tmp/omx-runpod-live.nFXz3wrK/finalize-training.log`, 종료·청구 결과는 로컬 RunPod 작업 상태 디렉터리의 `finalization/<pod-id>.json`에 기록한다. Codex 세션을 닫아도 감시 프로세스는 유지되며, 로컬 호스트 종료 시 서버 stopAt이 적용된다.

## 최신 학습 상태

- 12-11 03:04:58 KST · Task 3 · 세션 상태 `RUNNING` · 현재 step 442 · 검증 완료 0개.
- 12-11 03:05:29 KST · Task 7 · 세션 상태 `RUNNING` · 현재 step 1357 · 검증 완료 0개.

각 Pod의 `checkpoint-backups/<step>.verified.json`은 실제 검증이 완료된 저장소·경로·커밋을 기록한다. 경로는 학습 로그에도 남고, 최종 종료 감시가 모든 검증 영수증을 로컬 종료 기록에 보존한다. 이후에는 독립 학습·업로더·종료 감시가 계속 작동한다.

## PC 재부팅 후 감시 복구

로컬 Bash에서 실행한다. 기존 `~/.runpod/config.toml`, SSH 키, Hugging Face
로그인 및 `${XDG_STATE_HOME:-$HOME/.local/state}/omx-cloud-training`을 유지한다.
`/tmp`의 이전 PID나 상태 파일 없이도 아래 명령을 사용할 수 있다.

```bash
cd ~/omx-workspace
umask 077
monitor_dir="${XDG_STATE_HOME:-$HOME/.local/state}/omx-cloud-training/finalization"
mkdir -p "$monitor_dir"
targets=(
  --target 7b65r3ckjsnsp3 omx-act-train-task7-feb8773ee131 omx-workspace/omx-act-cloud-task7-feb8773ee131
  --target g4pz7odtq96fct omx-act-train-task3-1d1c0643ed68 omx-workspace/omx-act-cloud-task3-1d1c0643ed68
)

# 실행 여부 확인. 이미 실행 중이면 시작을 건너뛴다.
pgrep -af '[f]inalize_training\.py'
if ! pgrep -f '[f]inalize_training\.py' >/dev/null; then
  nohup setsid flock -n -F "$monitor_dir/restart.lock" \
    python3 -u "$PWD/tools/cloud_training/finalize_training.py" "${targets[@]}" \
    </dev/null >>"$monitor_dir/monitor.log" 2>&1 &
fi

# 재시작 후 실행 여부와 종료·과금 로그 확인
pgrep -af '[f]inalize_training\.py'
tail -n 20 "$monitor_dir/monitor.log"
```

### 진행률과 업로드 확인

아래는 현재 등록된 SSH 주소다. 주소가 달라졌으면 다음 절의 `status` 출력에서
`ssh.direct`를 확인한다. Pod가 정지된 상태에서는 SSH 대신 저장된 로컬 종료
기록 또는 Hugging Face의 검증 커밋을 확인한다.

```bash
task_ssh() (
  case "$1" in
    3) host=38.147.83.24; port=15047; run=omx-act-train-task3-1d1c0643ed68 ;;
    7) host=194.68.245.83; port=22103; run=omx-act-train-task7-feb8773ee131 ;;
    *) return 2 ;;
  esac
  case "$2" in
    progress) check="tail -n 1 runs/$run/steps.jsonl" ;;
    live)     check="tail -n 60 -F runs/$run/worker.log" ;;
    logs)     check="cat runs/$run/worker.log" ;;
    gpu)      check="nvidia-smi --query-gpu=name,utilization.gpu,memory.used,memory.total --format=csv,noheader" ;;
    samples)  check="tail -n 101 runs/$run/steps.jsonl" ;;
    uploads)  check="find runs/$run/checkpoint-backups -maxdepth 1 -name '*.verified.json' -exec cat {} +" ;;
    final)    check="cat runs/$run/exit-status runs/$run/verified.json runs/$run/model/checkpoints/060000/training_state/training_step.json" ;;
    *) return 2 ;;
  esac
  ssh -o BatchMode=yes -o IdentitiesOnly=yes -i ~/.ssh/id_ed25519_runpod \
    -p "$port" "root@$host" "cd /workspace/omx-act-cloud && $check"
)

task_ssh 3 progress
task_ssh 7 progress
task_ssh 3 uploads
task_ssh 7 uploads
```

### 잔액과 Pod 상태 확인

```bash
runpodctl pod list

omx_cloud() {
  python3 -c 'import os, pathlib, runpy, sys, tomllib
p = pathlib.Path.home() / ".runpod/config.toml"
if p.stat().st_mode & 0o077:
    sys.exit("RunPod configuration must be private")
os.environ["RUNPOD_API_KEY"] = tomllib.loads(p.read_text())["apikey"]
sys.argv[0] = "tools/cloud_training/cloud.py"
runpy.run_path(sys.argv[0], run_name="__main__")' "$@"
}

omx_cloud status g4pz7odtq96fct
omx_cloud status 7b65r3ckjsnsp3
```

### 최종 백업 재검증과 수동 정지

자동 종료 감시가 이미 처리 중이면 수동 정지를 기다린다. 아래 값은 **같은 Pod**
의 기록에서 가져온다. `task_ssh 3 final` 또는 `task_ssh 7 final`의 종료 코드
`0`, 로컬 체크포인트 `step=60000`, 최종 로그 검증 커밋을 확인한다.
`task_ssh 3 uploads` 또는 `task_ssh 7 uploads`에서 해당 저장소의 5,000~60,000
검증 영수증 12개와 `checkpoints/060000`의 커밋을 확인한다. 종료 감시가 이미
기록했다면 `$monitor_dir/<pod-id>.json`의 `proof.final`과
`proof.receipts`에 같은 정보가 있다.

```bash
# 위의 영수증에서 복사한 값을 사용한다.
: "${POD:?set Pod ID}" "${HF_REPO:?set model repository}"
: "${FINAL_CHECKPOINT_COMMIT:?set 060000 verified commit}"
: "${FINAL_LOG_COMMIT:?set final logs verified commit}"

verify_dir=$(mktemp -d)
uv run --no-project --with huggingface-hub==1.22.0 \
  tools/cloud_training/worker.py download "$HF_REPO" "$FINAL_CHECKPOINT_COMMIT" \
  checkpoints/060000 "$verify_dir/checkpoint" &&
uv run --no-project --with huggingface-hub==1.22.0 \
  tools/cloud_training/worker.py download "$HF_REPO" "$FINAL_LOG_COMMIT" \
  logs "$verify_dir/logs" &&
python3 - "$verify_dir" <<'PY'
import json
import sys
from pathlib import Path

root = Path(sys.argv[1])
step = json.loads((root / "checkpoint/checkpoints/060000/training_state/training_step.json").read_text())
status = json.loads((root / "logs/logs/status.json").read_text())
if step.get("step") != 60000 or status.get("exit_status") != 0:
    raise SystemExit("Training completion is unverified")
print("Final 60,000-step checkpoint and logs verified")
PY
```

위 검증을 모두 통과했으며 해당 Pod가 여전히 `RUNNING`일 때만 수동 정지한다.
정지 명령은 Pod 볼륨을 보존하므로 잔여 디스크 과금은 별도로 확인한다.
영수증이 없거나 검증에 실패하면 Pod와 볼륨을 보존한다.

```bash
omx_cloud status "$POD"
omx_cloud stop "$POD"
omx_cloud status "$POD"
```

## Task 3·7 학습 로그 다운로드와 상태 조회

12월 11일 03:12:12 KST까지의 누적 워커 로그를 각각
[Task 3](logs/task3-20261211T031212+0900.log),
[Task 7](logs/task7-20261211T031212+0900.log)에 내려받았다.
아래 명령은 위 절의 `task_ssh` 함수를 정의한 Bash에서 실행한다.
실시간 로그는 Ctrl+C로 조회만 끝낼 수 있다.

```bash
# 각 Pod의 실시간 워커 로그
task_ssh 3 live
task_ssh 7 live

# 두 GPU의 이름, 사용률, 사용 VRAM, 전체 VRAM을 한 번 조회
task_ssh 3 gpu
task_ssh 7 gpu

# 각 Pod의 마지막 스텝 및 Hugging Face 검증 영수증
task_ssh 3 progress
task_ssh 7 progress
task_ssh 3 uploads
task_ssh 7 uploads
```

```bash
# 실행 시작부터 현재까지의 전체 워커 로그를 각각 새 파일로 다운로드
download_task_logs() (
  umask 077
  log_dir=tools/cloud_training/logs
  mkdir -p "$log_dir"
  stamp=$(TZ=Asia/Seoul date +%Y%m%dT%H%M%S%z)
  for task in 3 7; do
    output="$log_dir/task${task}-$stamp.log"
    partial=$(mktemp "$log_dir/.task${task}.XXXXXX") || break
    if task_ssh "$task" logs >"$partial" && test -s "$partial"; then
      mv --no-clobber -- "$partial" "$output"
    fi
    rm -f -- "$partial"
  done
)
download_task_logs
```

```bash
# 최근 최대 101개 기록의 스텝 시간 중앙값으로 60,000 step 완료 시각 추정
task_eta() {
  task_ssh "$1" samples | python3 -c '
import json
import statistics
import sys
from datetime import datetime, timedelta
from zoneinfo import ZoneInfo

rows = []
for line in sys.stdin:
    try:
        rows.append(json.loads(line))
    except json.JSONDecodeError:
        continue
if not rows:
    sys.exit("학습 스텝 기록을 읽지 못했습니다.")
last = rows[-1]
times = [r["seconds_per_step"] for r in rows
         if r.get("step", 0) > 10 and r.get("finite") and r.get("seconds_per_step", 0) > 0]
if not times:
    sys.exit("예상 시각을 계산할 정상 상태 기록이 부족합니다.")
step = last["step"]
pace = statistics.median(times)
measured = datetime.fromtimestamp(last["timestamp"], ZoneInfo("Asia/Seoul"))
eta = measured + timedelta(seconds=max(0, 60000 - step) * pace)
print(f"Task {sys.argv[1]} · {step:,}/60,000 · {pace:.2f}초/step · 예상 {eta:%m-%d %H:%M:%S} KST")
' "$1"
}
task_eta 3
task_eta 7
```

예상 시각은 조회 시점의 처리량을 기준으로 하며 최종 업로드·검증 시간은 별도다.
업로드 조회의 영수증에는 SHA-256 검증을 통과한 저장소, 경로, 고정 커밋이
기록된다. Pod 정지 후에는 Hugging Face 최종 로그 또는 위 절의 로컬 종료 기록을
확인한다.


## Hugging Face 공개 전환

2026-12-11 03:41 KST, 아래 두 모델 저장소를 공개로 전환했다.
전환 전후 초기 커밋이 동일하며 비인증 조회를 확인했다.

- [Task 3](https://huggingface.co/omx-workspace/omx-act-cloud-task3-1d1c0643ed68) · `78b1d5cbf8f9862795849e826698e64c97525f3b`
- [Task 7](https://huggingface.co/omx-workspace/omx-act-cloud-task7-feb8773ee131) · `c875d9255f55ba36e088d83cfcf106f0b62b6f10`

공개 전 두 저장소의 Git 기록과 각 Pod의 현재 학습·설치 로그 및 설정을 검사했다.
자격 증명 일치나 토큰 형식은 발견되지 않았다. 다른 저장소의 공개 설정은 유지했다.

현재 두 학습과 5,000 step 단위 업로더는 재시작 없이 계속 실행 중이다.
최종 백업 워커의 비공개 예외는 위 두 저장소에만 적용되며, 저장소 소유 확인과
SHA-256 검증, 자동 종료 감시 조건은 그대로 적용된다. 최근 감시값은 Task 3
3,017 step, Task 7 3,897 step이며, 첫 실업로드와 검증은
아직 진행 전이다. 검증된 경로는 `task_ssh 3 uploads` 및
`task_ssh 7 uploads`로 확인한다.
