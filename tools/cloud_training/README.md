# RunPod OMX ACT 학습

## 검증한 로컬 기준

| 항목 | Task 3 양팔 사각형 조립 | Task 7 T·U 순차 조립 |
|---|---|---|
| 데이터 | `omx-workspace/Task_3_task_sobin_03_MCAP_lerobot_v30_20fps` | `omx-workspace/Task_7_sequential_TU_assembly_MCAP_lerobot_v30` |
| HF 리비전 | `f7e416d9352aa3a505d08d9863421462a2d67169` | `526948cfe0d2de164f3ef16a0a5c94090fbfd7b9` |
| 파일 크기 합계 | 429,776,526 bytes | 283,492,146 bytes |
| 포맷 | v3.0, 20 fps, 60 episodes, 40,967 frames | v3.0, 15 fps, 105 episodes, 36,425 frames |
| 기존 로그 | 60,000 체크포인트, loss 0.091, gradient norm 5.572 | 조사 시점 55,000 체크포인트, 마지막 57K 부근 로그 |
| 기존 업데이트 + 데이터 시간 중앙값 | 약 0.664초/step | 약 0.67초/step |

`lerobot_server`는 `robotis/lerobot-zenoh:1.4.2-amd64`, `cyclo_intelligence`는
`robotis/cyclo-intelligence:1.5.1`이다. AMD64 LeRobot Dockerfile은 NVIDIA
`nvcr.io/nvidia/pytorch:24.12-py3`에서 시작한 뒤 잠금 파일로 런타임을 맞춘다.
실행 중인 LeRobot 환경은 Python 3.12.3, PyTorch 2.11.0+cu128, CUDA 런타임
12.8, torchvision 0.26.0+cu128, TorchCodec 0.11.1, Accelerate 1.14.0,
LeRobot 0.6.1이다. 로컬 컨테이너와 저장소에서 트레이너 SHA-256이 같았다.
클라우드는 ROBOTIS의 `lerobot-cyclo` 커밋 `83405ab5059297d34faff105bd95690c75953a1a`와 기존
`uv.lock`을 사용한다. Cyclo 엔진, Zenoh, ROS, GUI 및 시뮬레이션용 extras를
학습 환경에 별도로 설치하지 않는다.

두 태스크의 observation은 12차원 양팔 상태와 RGB 카메라 4개
(`camera1`~`camera4`, 각각 `[3,480,640]`)다. action은 12차원이며
각 팔은 `joint1`~`joint5`, `gripper_joint_1` 순으로 왼팔 다음 오른팔이
온다. 기존 체크포인트에서 디코딩, 전처리, ACT 추론, 후처리를 거쳐
유한한 `[1,12]` CPU 출력을 확인했다. A6000의 Task 3과 Task 7 100-step
체크포인트도 각각 SHA-256 검증 후 기존 Cyclo 워커 이미지의 실제
`LoadingMixin`으로 로딩했다. 카메라 영상 4개를 디코딩하고, 기록된
전후처리와 ACT 추론을 거쳐 유한한 `[1,12]` 출력을 확인했다. 두 체크포인트
모두 클라우드에서 101·102 optimizer step 재개를 통과했다.

ACT는 ResNet-18, chunk/action steps 50, 모델 차원 512, 인코더 4/디코더
1층, VAE latent 32, seed 1000, AdamW 및 backbone LR 1e-5, grad clip 10,
스케줄러 없음으로 유지한다. 60,000 step 새 학습은 기존 가중치를 로드하지
않으며 기존과 같이 ResNet-18 ImageNet 초기 가중치는 사용한다. 기존 설정의
`policy.use_amp=true`와 별개로 이 리비전의 트레이너는 Accelerate 혼합 정밀도
설정을 사용한다. 로컬 실행 이력에는 `--policy.use_amp=true`만 남아 있어
과거 런타임의 autocast는 UNVERIFIED다. RTX 4050과 로컬 이미지에서 발견된
직접 실행 기본값을 재현한 작은 연산은 autocast OFF, FP32 텐서와 TF32
설정이었다. 컨테이너에 `TORCH_ALLOW_TF32_CUBLAS_OVERRIDE=1`이 있었고,
트레이너는 CUDA matmul TF32를 켠다. 클라우드 벤치마크는 BF16과
FP32 TF32 ON/OFF를 분리한다. 워커는 FP32를 `mixed_precision="no"`로
실행하며, 각 프로세스에서 첫 forward 전에 CUDA matmul과 cuDNN TF32
설정을 적용하고 읽어 확인한다. FP32 TF32 OFF는 NVIDIA 실행 환경의
TF32 override도 비활성화한다. `precision.json`에 CUDA autocast 상태,
dtype, PyTorch 연산 정밀도 설정과 관련 환경 변수 값을 저장한다.
BF16에는 dynamic loss scaler가 없다. 이번 설정에는 스케줄러가 없고,
설정이 스케줄러를 쓰는 경우 백업 검증은 scheduler state 파일도 요구한다.

## 승인과 예산

- Community On-Demand RTX 4090 24 GB와 RTX A6000 48 GB를 공동 우선 후보로
  둔다. 개별 승인된 GPU를 `--gpu`로 지정한다. 디스크는 컨테이너 30 GB,
  Pod volume 50 GB다. Volume disk는 정지 후에도 과금되며 Pod 삭제 시
  함께 삭제된다. 배치 전에는 CUDA 12.8 최소 조건을 적용한 재고만 사용한다.
- [RunPod 비용 문서](https://docs.runpod.io/pods/pricing)의 스토리지 단가로
  실행 중 약 $0.0111/h를 더한다. GPU 단가가 각각 승인 한도인 $0.34/h,
  $0.33/h일 때 GPU별 240분 예약 정지, 정지 지연 2분, 정지 디스크 1시간을
  반영한 초기 검증 예상액은 RTX 4090 약 $1.43, RTX A6000 약 $1.39이다.
  사용자가 승인한 두 Community GPU만 각 1대 생성할 수 있다. 생성 전
  현재 재고, CPU·RAM·호스트 CUDA, 단가와 자동 결제 OFF를 확인한다.
  다른 모델이나 Secure Cloud, 실행 시간 연장은 별도 승인을 받는다.
- 전체 프로젝트는 $30, 초기 구축 및 벤치마크는 합계 $5, 선불 유지
  잔액은 최소 $3이다. 승인된 실행별 상한을 보수적으로 차감하여 누적 한도를
  검사한다. 실제 선불 잔액은 별도로 조회한다. 추가 충전과 결제는 금지한다.
  백업 실패로 디스크를 더 오래 보존하면 정지 디스크 비용은 계속 발생한다.
  호스트 부팅·환경 구축 15~40분, 배치 16/32 우선 비교 20~50분,
  백업·정리 5~10분은 초기 추정이다. 전체 정밀도·배치 조합의 소요 시간은
  실측 전 UNVERIFIED다. 예약 정지 10분 전부터 새 측정을 차단할 수 있도록
  워커에 마감 시각을 전달해 백업 시간을 남긴다.
- 자동 결제가 꺼졌음을 콘솔에서 확인하고 승인된 실행 조건을 적용한다.
  실행기는 실제 선불 잔액, 최신 단가, 가용성 및 최소 $3 잔액을 확인한다.
  두 번째 Pod는 승인된 다른 GPU인 경우에만 실행하며 기존 Pod에 배정된 비용도 반영한다.
  생성 요청에 RunPod의 `stopAt`과 재시작 금지 정책을 포함한다.
- 실제 60,000 step 비용은 태스크별 seconds/step × 60,000 × 시간당 단가에
  세팅·백업 시간을 더한 값이다. 로컬 로그를 단순 환산하면 두 실행 합계 약
  22.2 GPU시간, 위 단가로 약 $7.80이며 이 값은 클라우드 예측치가 아니다.
  벤치마크까지 포함하면 현 잔액 $10에서 $3을 남기는 가용액을 넘을 수 있다.

## 실행

컨트롤러 환경에 RunPod API 키를 비밀 관리 방식으로 주입한다. 로그인된
Codex MCP는 재고, 잔액, Pod와 SSH 공개 키 상태를 확인하는 데 사용한다.
호스트에서 `cloud.py`를 실행할 때는 REST 호출용 `RUNPOD_API_KEY`가 필요하다.
RunPod 계정에 사용할 SSH **공개 키**를 등록한다. 컨트롤러에서
`OMX_SSH_IDENTITY`를 지정하면 그 키를 사용하고, 생략하면 기존
`~/.ssh/id_ed25519_runpod`를 우선 사용한다. Community에서 직접
SSH가 제공되지 않는 호스트면 설치를 중단하고 GPU를 정지한다. Pod의 CPU
모델, 실제 RAM, 네트워크 속도, 직접 SSH와 이미지 기동은 배치 전 미확인이다.

아래는 사용자 승인을 받은 뒤의 실행 예시다. 주석의 값은 실제 승인·조회 값으로
대체한다. `hf-auth`는 별도 터미널 입력으로 토큰을 받아 Pod의 메모리 파일에
보관한다. 토큰을 명령 인자, 채팅, Pod 생성 환경 변수, 로그나 Git에 남기지 않는다.

```bash
python3 tools/cloud_training/cloud.py plan --gpu rtx-4090 --minutes 240
python3 tools/cloud_training/cloud.py create --task 3 --purpose bench --gpu rtx-4090 --minutes 240 \
  --max-usd 1.50 --max-gpu-hourly 0.34 --approve --autopay-off
python3 tools/cloud_training/cloud.py setup "$POD_ID"
python3 tools/cloud_training/cloud.py hf-auth "$POD_ID"
python3 tools/cloud_training/cloud.py launch "$POD_ID" \
  --backup-repo "$HF_OWNER/omx-act-cloud-benchmark-UNIQUE"
python3 tools/cloud_training/cloud.py watch "$POD_ID" --cleanup-after-verified
```

`launch`는 Pod에서 학습을 분리 실행한다. `logs`나 `hardware`의 SSH
세션을 닫아도 학습은 계속된다. `watch`는 별도 컨트롤러 프로세스로 유지하며
30초마다 선불 잔액, 누적 청구액 및 실행 시간 추정액을 저장한다. 프로세스가
끊겨도 RunPod 예약 정지는 적용된다. 본학습은 독립 Pod마다 `--purpose train`으로
새로 승인받고, `launch --training-approved --batch N --mode MODE --workers N`에
태스크별 실측 설정을 사용한다. 두 번째 Pod에는 별도로
`--additional-pod-approved`를 전달한다.

본학습에는 `omx-workspace/omx-act-cloud-*` 형식의 새 비공개 모델 저장소를
태스크마다 하나씩 사용한다. 매 5,000 step마다 모델 및 재개 상태 전체와 현재
학습 로그, 하드웨어, 환경 및 정밀도 기록을 업로드 대기열에 넣는다. 백그라운드
작업이 각 체크포인트를 즉시 업로드하고 고정된 커밋에서 다시 내려받아 SHA-256을
검증한다. 검증 후에만 `checkpoint-backups/005000.verified.json`과 같은 영수증이
생긴다. 실패하면 재시도하고, 종료 시 미검증 체크포인트를 다시 검사한다.
백업 실패 시 로컬 체크포인트와 Pod 볼륨을 보존한다.

```bash
python3 tools/cloud_training/worker.py download "$HF_REPO" "$VERIFIED_COMMIT" \
  checkpoints/005000 "$NEW_LOCAL_DIR"
```

## 재사용 이미지

[A6000 실측 환경](evidence/a6000_environment.json)에 기반 이미지 digest,
Python 3.12.3과 전체 Python 및 시스템 패키지 버전, FFmpeg 및 GPU 드라이버를
보존했다. Dockerfile은 기존 LeRobot 소스 리비전
`83405ab5059297d34faff105bd95690c75953a1a`의 `uv.lock`으로 고정 설치하고
실측 Python 패키지 목록과 버전이 정확히 일치하는지 검사한다. 기반 이미지의
RunPod SSH 시작 경로를 그대로 사용한다. ACT 워커, 태스크 설정, 분리 실행
스크립트 및 SHA-256 백업 코드가 들어간다. 빌드 컨텍스트는 Git 리비전의
승인된 소스와 명시적으로 나열한 파일로 구성된다. 레지스트리 인증은 빌드
호스트에서, RunPod와 Hugging Face 인증은 각각 실행 시 처리한다.

```bash
bash tools/cloud_training/build_image.sh ghcr.io/ORG/omx-act:TAG
# 레지스트리에 로그인한 뒤 배포를 승인받아 실행한다.
bash tools/cloud_training/build_image.sh ghcr.io/ORG/omx-act:TAG --push
# Docker Hub는 docker.io/ORG/omx-act:TAG 형식을 사용한다.
```

배포된 이미지의 digest를 `cloud.py plan --image IMAGE@sha256:DIGEST`와
승인된 `create --image IMAGE@sha256:DIGEST`에 동일하게 사용한다. 이후
`setup`은 이미지에 들어 있는 가상환경을 사용해 GPU, BF16, CUDA와 버전을
검사하고 지정 데이터셋을 받는다. 이미지 빌드·배포·RunPod 부팅 검증은
`NOT RUN`이다. 비공개 이미지의 레지스트리 접근 설정은 Pod 생성 전에
준비한다. 빌드 시 고정 버전의 Ubuntu 패키지가 기본 이미지에 없고
배포판 저장소에서 폐기됐으면 동일 버전을 제공하는 저장소 스냅샷이 필요하다.

A6000에서는 호스트 CUDA 13.2 및 PyTorch CUDA 런타임 12.8, BF16 AMP,
`num_workers=4`, `prefetch_factor=2`, `persistent_workers=true`,
CUDA pin memory를 검증했다. [DataLoader 실측 자료](evidence/a6000_dataloader.json)에
속도, VRAM 및 전처리 일치 검사 결과를 보존했다. RTX 4090은 동일 CUDA·BF16 호환성 검사 후
24 GB에 맞는 물리 배치를 다시 선정한다. RTX 5090, RTX 6000 Ada, L40S, A100의
실행 및 처리량은 `UNVERIFIED`다.

## 실험과 비교 기준

1. GPU마다 Task 3과 Task 7을 독립 실행한다. 타 태스크의 가중치를
   이어받지 않는다. 태스크마다 고정된 데이터 리비전, ACT 구성, optimizer,
   seed와 데이터 로더 설정을 재사용하고 물리 배치와 정밀도만 바꾼다.
2. BF16, FP32 TF32 ON, FP32 TF32 OFF에서 각각 8/16/24/32/48/64 물리
   배치를 시도한다. RTX 4090은 태스크별 배치 16/32를, RTX A6000은
   배치 32/48/64를 우선한다. 48/64는 같은 정밀도의 이전 배치에서
   VRAM 여유가 있고 보수적인 메모리 추정이 허용할 때 실행한다. VRAM
   한계에서 같은 태스크·정밀도의 더 큰 배치를 생략한다. OOM·NaN·Inf가
   발생한 후보는 자체 프로세스를 종료하고 상태와 관측값을 저장한다.
3. 동일 업데이트 기준은 100 optimizer steps다. 처음 768샘플의 loss,
   gradient norm, NaN/Inf는 `matched_samples.json`에 기록하여 수치
   동작을 비교한다. 이 결과의 용도는 수치 검증이며 최종 모델 성능은
   본학습 후 별도로 평가한다.
4. 처음 10 step을 제외한 실측 처리량으로 60,000 optimizer steps와
   동일 누적 960,000샘플 각각의 예상 시간·비용을 계산한다.
   960,000샘플은 배치 16에서 60,000 step에 해당하며 모든 후보 배치로
   정확히 나뉜다. `amp_comparison.json`에 Peak VRAM, samples/sec,
   optimizer steps/sec, loss·gradient norm·NaN/Inf, TF32 설정,
   데이터 로딩·디코딩 시간, GPU·CPU·RAM과 100만 샘플당 예상 비용도
   기록한다. 초기 구축비와 정지 후 디스크 비용은 별도로 계산한다.
5. `selection.json`은 100 step이 유한하고 VRAM 여유가 15% 이상인
   후보의 최대 물리 배치, 최고 처리량과 고정 스텝 기준 최단 시간 후보를
   정밀도별로 표시한다. 각 GPU 로그를 검증해 다운로드한 뒤
   `python3 tools/cloud_training/worker.py compare DIR_4090/logs DIR_A6000/logs`
   로 같은 태스크·배치·정밀도에서 완료된 GPU 결과를 맞춰 비교한다.

## 복구와 정리

- 벤치마크 체크포인트와 재개 로그를 같은 비공개 저장소에 백업한다.
  다운받은 `pretrained_model`은 로컬 Cyclo에서 로딩, 영상 디코딩,
  전처리, 추론, 후처리와 유한한 12차원 출력으로 검증한다.
- 각 실행은 신규 **비공개** `omx-act-cloud-*` HF 모델 저장소를 만든다.
  이미 존재하면 실패한다. 매 5,000 step의 전체 체크포인트를 SHA-256 목록과
  커밋으로 저장하고 파일을 다시 읽어 확인한다. 가중치, 프로세서, optimizer,
  RNG, 샘플러 진행 메타데이터와 설정을 포함한다.
- 다른 Pod에서 재개할 때 신규 백업 저장소를 지정하고
  `launch --resume-revision OWNER/OLD_REPO@COMMIT --step 25000`를 사용한다.
  원칙적으로 동일 태스크, 데이터 리비전, 배치 및 모델 설정으로 재개한다.
  동시 작업은 각각의 비공개 저장소를 사용한다.
- 다운로드는 HF 로그인된 별도 환경에서
  `uv run --no-project --with huggingface-hub==1.22.0 tools/cloud_training/worker.py download REPO COMMIT checkpoints/060000 NEW_DIR`
  로 실행한다. 동일 커밋의 원격 해시를 대조한다. Cyclo 모델 경로는
  `NEW_DIR/checkpoints/060000/pretrained_model`이다.
- 검증된 체크포인트와 최종 로그 영수증을 확보하면 `watch`가 GPU를
  정지한다. 정지 확인 후 `--cleanup-after-verified` 또는
  `cleanup POD_ID --confirm-delete`가 Pod와 디스크를 정리한다. 백업에
  실패하거나 예약 정지가 백업보다 먼저 적용되면 삭제를 차단하고 볼륨을
  보존한다. 디스크 복구 및 재시작에는 새 비용 승인과 재고 확인이 필요하다.
- 배포 전 로컬 롤백은 `tools/cloud_training/`만 제거하는 것이다. 운영 중이면
  먼저 `stop`으로 GPU를 정지하고 영수증 검증 후 정리한다.

## 검증과 남은 작업

`python3 -m unittest discover -s tools/cloud_training -v`, Python 컴파일,
`bash -n`, 잠금 파일 export, 고정된 HF `meta/info.json` 대조, 기존
체크포인트 CPU 추론, Docker amd64 manifest 확인을 수행했다. RunPod 제공
이미지 기동·SSH·실제 GPU 벤치마크·HF 쓰기/재개·배포 후 검증은 승인 전
NOT RUN이다. 프로젝트 빌드, 실물 제어, 기존 컨테이너 설정 변경은 범위에
포함되지 않는다. 의존성은 잠금 파일에 있는 훈련용 패키지를 재사용하며
부트스트랩은 로컬 컨테이너 버전과 같은 uv 0.13.12(Apache-2.0/MIT)를
별도 가상환경에 설치한다.
