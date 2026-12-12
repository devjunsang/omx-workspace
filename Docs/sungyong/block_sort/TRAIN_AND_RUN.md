# 모방학습 → 로봇 적용 순서 (명령어 모음)

녹화한 시연으로 모델을 학습하고 실물 OMX에서 실행하기까지의 순서입니다.
기준: 이 노트북(Ubuntu 24.04, ROS 2 Jazzy, RTX 4050), 작업 폴더 `~/omx_color_sort_ws`.
녹화 자체는 [DATA_COLLECTION.md](DATA_COLLECTION.md), 다른 노트북에서 실행만 할 때는 [RUN_ON_LAB_PC.md](RUN_ON_LAB_PC.md)를 보세요.

```
① 녹화(real_view.py) → ② 검사(check_dataset.py) → ③ 학습 ─┬─ A. LeRobot ACT (GPU, 권장)
                                                          └─ B. 모방학습 UI (train_ui.py, 경량 ACT, CPU)
                     → ④ 실물 실행(policy_run.py) → ⑤ 결과 보고 다음 단계
```

모든 명령은 이 폴더에서 실행한다고 가정합니다. **로봇·ROS를 쓰는 터미널(①, ④)은 먼저 `ros_env.sh`** 를 불러야
리더·팔로워·화면이 같은 도메인(37)·같은 통신 방식(CycloneDDS, 이 PC 안에서만)으로 서로 보입니다
(`source /opt/ros/jazzy/setup.bash`만 하면 `~/cyclonedds.xml` 설정 때문에 "error creating node"로 종료될 수 있음):
```bash
cd ~/omx_color_sort_ws/src/omx_block_sort
source scripts/ros_env.sh       # ①·④ 터미널마다
```

## ① 녹화 (데이터 추가할 때)
```bash
# 터미널 1: 리더
ros2 launch open_manipulator_bringup omx_l_leader_ai.launch.py port_name:=/dev/ttyACM0
# 터미널 2: 팔로워 (리더 명령을 real_view가 속도 제한해서 중계)
ros2 launch ~/omx_color_sort_ws/src/omx_block_sort/launch/follower.launch.py port_name:=/dev/ttyACM1
# 터미널 3: 녹화 화면 — 기존 v4에 이어서 모으려면 --out을 v4로 (터미널 1–3 모두 source scripts/ros_env.sh 먼저)
~/omx_color_sort_ws/.venv/bin/python scripts/real_view.py --out ~/omx_color_sort_ws/datasets/block_sort_real_v4
```
- 포트는 `ls -l /dev/serial/by-id/`로 확인 (리더 모터 ID 1–6, 팔로워 11–16)
- 팔을 접힌 자세에 두고 `r` → 시연 → `r`(성공 저장) / `f`(실패) / `d`(버리기). 대상 색은 자동으로 무작위
- **카메라·상자 위치를 이전 녹화와 똑같이** 둘 것 (바뀌면 따로 모아 따로 학습)

## ② 검사
```bash
~/omx_color_sort_ws/.venv/bin/python scripts/check_dataset.py ~/omx_color_sort_ws/datasets/block_sort_real_v4
```
- 끊김, 시작·끝 자세, **잡은 블럭 색(손목 영상)**, **놓은 상자(정기구학)** 를 확인해서 문제 있는 에피소드만 출력
- 잘못된 에피소드는 녹화 확인 도구에서 휴지통으로:
  `~/omx_color_sort_ws/.venv/bin/python scripts/dataset_viewer.py ~/omx_color_sort_ws/datasets/block_sort_real_v4` (`x` 두 번)
- 선택: 녹화한 동작을 시뮬에서 재생해 보기 —
  `~/omx_color_sort_ws/.venv/bin/python scripts/replay_real_in_sim.py ~/omx_color_sort_ws/datasets/block_sort_real_v4`

## ③-A. LeRobot ACT 학습 (GPU, 권장)
> 2026-12-08부터 **대상 색 강조(`--highlight`) + 밝기 보강(`AUG=1`)** 으로 학습합니다.
> 색 입력만 붙인 예전 방식(`--color-cond`만)은 모델이 색을 무시했습니다 → [ISSUES.md](ISSUES.md) #1.
```bash
# 1) HDF5 → LeRobot 형식 (대상 색 입력 + 대상 색만 컬러로 남긴 영상). 데이터를 추가했으면 --overwrite로 전체 다시 변환
#    (160개 약 1시간 30분) → datasets/lerobot/block_sort_real_v4_color_hl
~/omx_color_sort_ws/.venv_lerobot/bin/python scripts/to_lerobot.py \
    --src ~/omx_color_sort_ws/datasets/block_sort_real_v4 --color-cond --highlight --overwrite

# 2) 학습 (40k 스텝, 5k마다 저장, RTX 4050 약 1시간 40분). AUG=1 = 밝기 0.6–1.7배·대비·채도·작은 이동 보강
nohup env AUG=1 DATASET=block_sort_real_v4_color_hl scripts/train_lerobot.sh \
    > ~/omx_color_sort_ws/models/train_v4_color_hl_aug.log 2>&1 &

# 3) 진행 확인
tail -c 300 ~/omx_color_sort_ws/models/train_v4_color_hl_aug.log; echo
nvidia-smi                       # GPU 사용 중인지

# 4) 색 입력 시험 (로봇 없이, 녹화 첫 장면에 색만 바꿔 넣기) — 실물에 가기 전에 꼭
~/omx_color_sort_ws/.venv/bin/python scripts/color_check.py --model v4_color_hl_aug@40000
#    합격: 지시한 색 블럭으로 감 80% 이상, 색 바꿨을 때 도착 지점 차이 5 cm 이상
#    (예전 v4_color@40000: 35% / 무작위 32%, 0.9 cm → 색 무시)
```
- 여러 폴더 합치기: `--src <첫 폴더> <다음 폴더> …` → 이름은 `block_sort_real_v4_v3_…`처럼 이어 붙음.
  안전장치의 시작 자세 기준은 **첫 폴더만** 씀(출력 폴더의 `sources.json`). `--full-layouts`는 배치 번호가 있는 폴더에만 적용.
- 강의장 배치 모드 데이터(`block_sort_lab_v1` 등): ②에서 `check_dataset.py`의 **배치별 요약**을 보고 문제 녹화를 버린 뒤,
  변환에 `--full-layouts`를 붙이면 4색이 모두 있는 배치만 씀 (v4처럼 배치 번호가 없는 데이터에는 쓰지 않음)
- 결과: `~/omx_color_sort_ws/models/lerobot_act_<날짜_시각>_block_sort_real_v4_color_hl_aug/checkpoints/<스텝>/`
- 실행할 때 색 강조는 자동 적용 (모델 데이터셋 이름의 `_hl`을 보고). 실행 화면에 **모델이 보는 영상**(대상 색만 컬러)이 나옴
- 짧게 시험만: `STEPS=2000 DATASET=block_sort_real_v4_color scripts/train_lerobot.sh`
- 데이터를 더 모았으면 **전체를 다시 변환하고 처음부터 학습** (새 데이터만으로 이어 학습하면 예전 것을 잊음)
- GPU가 없으면 `DEVICE=cpu`도 되지만 매우 느림 → B 방법 권장

## ③-B. 모방학습 UI (train_ui.py, 경량 ACT, CPU)
GPU 없이 노트북에서 학습 과정을 눈으로 보며 돌려 보는 용도입니다. 대상 색 입력이 없어서 **색 지정 실행에는 A 모델을 쓰세요.**
```bash
~/omx_color_sort_ws/.venv/bin/python scripts/train_ui.py
```
1. 왼쪽에서 데이터셋 체크 (예: `block_sort_real_v4`)
2. 학습 스텝·배치·액션 덩어리 확인 (기본 3000스텝 ≈ 30분, 4코어 CPU)
3. **학습 시작** → 오른쪽 위 손실 곡선 (파랑 학습, 주황 검증)
4. 끝나거나 **중지**를 누르면 `~/omx_color_sort_ws/models/act_<날짜>_<데이터셋>/best.pt` 저장
5. 오른쪽 아래에서 검증 에피소드 재생: 회색 = 녹화된 명령, 파랑 = 예측 (`space` 재생, `[ ]` 에피소드, `q` 종료)

## ④ 실물 로봇에서 실행
```bash
# 터미널 1: 팔로워 (리더는 꺼도 되고 켜 둬도 됨)
ros2 launch ~/omx_color_sort_ws/src/omx_block_sort/launch/follower.launch.py port_name:=/dev/ttyACM1
# 터미널 2: 정책 실행 화면 (터미널 1·2 모두 source scripts/ros_env.sh 먼저)
~/omx_color_sort_ws/.venv/bin/python scripts/policy_run.py --model v4_color_hl_aug@30000 --record
```
- `--model`은 모델 이름 일부로 처음 불러올 모델을 고름. `@40000`만 쓰면 v3의 40k도 걸리므로 `v4_color_hl_aug@40000`처럼 구체적으로
  (색 강조 모델: `…_block_sort_real_v4_color_hl_aug@30000` 권장 — color_check 82%/95%, 40k는 79%/86%. 예전 `lerobot_act_1208_1003_block_sort_real_v4_color@40000`은 색을 무시함)
| 키 | 동작 |
|---|---|
| `[` `]` | 모델 바꾸기 (`<실행 이름>@<스텝>`, 최근 학습 순) |
| `1`–`4` | 대상 색: 빨 · 노 · 파 · 초 (색 입력 모델은 고르지 않으면 실행 안 됨) |
| `h` | 시작 자세(시연 첫 자세 평균 = 접힌 자세)로 이동 |
| `r` | 실행 · `space` **정지** |
| `y` / `f` / `x` | 성공 / 실패 / 판정 안 함 기록 → `models/<모델>/…/eval.csv` |
| `q` | 종료 |

- 순서: 모델 선택 → 색 선택 → `h` → `r` → 끝나면 `y`/`f`
- 안전장치: 속도 제한(`--max-vel`, 기본 1.0 rad/s), 학습 범위 밖 명령 차단, 추종 오차 0.4 rad 1초 → 멈춤, 신호 끊김 → 멈춤
- 실행 방식: GPU면 시간 앙상블(매 프레임 추론, 약 14 ms), GPU가 없으면 **덩어리** (CPU 추론 약 80 ms)
- `--record`: 실행 영상 `~/omx_color_sort_ws/rollouts/<모델>/real/`

### 다른 노트북으로 옮겨 실행
```bash
~/omx_color_sort_ws/.venv/bin/python scripts/export_model.py <실행 이름> --steps 20000 40000
# → ~/omx_color_sort_ws/export/<실행 이름>.tar.gz 를 전달, 받는 쪽은 RUN_ON_LAB_PC.md 순서대로
```

## ⑤ 결과 보고 다음 단계
체크포인트 2–3개(예: 20k, 40k)를 **색별 5회씩** 실행하고 실패 유형을 기록합니다.

| 실패 유형 | 다음 할 일 |
|---|---|
| 다른 색 블럭으로 감 | 색 입력 강화 또는 색별 모델 따로 학습해 비교 |
| 맞는 블럭인데 1–2 cm 빗나감 | 실패한 위치 근처를 집중 추가 녹화, 속도 낮추기 |
| 잡았다 떨어뜨림 | 해당 색 데이터 추가 |
| 시작부터 머뭇거림·떨림 | `h`로 시작 자세 맞추기, 다른 체크포인트 |
| 20k가 40k보다 나음 | 과적합 → 이른 체크포인트 사용 |

데이터를 추가했다면 ① → ② → ③-A(전체 다시 변환 + 처음부터 학습) → ④ 반복.

## ⑥ 강의장 데이터(v5) 학습 · 자동 멈춤 · SmolVLA (12-11)
```bash
cd ~/omx_color_sort_ws/src/omx_block_sort
PY=~/omx_color_sort_ws/.venv_lerobot/bin/python
SEL="--episodes v5=27-144 --exclude v5=86,95,108"        # v5 앞 27개는 예전 방식 (ISSUES #7)
# ACT용 (색 입력 + 색 강조)
$PY scripts/to_lerobot.py --src ~/omx_color_sort_ws/datasets/block_sort_real_v5 $SEL --color-cond --highlight
$PY scripts/to_lerobot.py --src ~/omx_color_sort_ws/datasets/block_sort_real_v5 ~/omx_color_sort_ws/datasets/block_sort_real_v4 $SEL --color-cond --highlight
AUG=1 STEPS=80000  DATASET=block_sort_real_v5_color_hl    scripts/train_lerobot.sh
AUG=1 STEPS=100000 DATASET=block_sort_real_v5_v4_color_hl scripts/train_lerobot.sh
# SmolVLA용 (원본 영상, 색은 문장으로만)
$PY scripts/to_lerobot.py --src ~/omx_color_sort_ws/datasets/block_sort_real_v5 ~/omx_color_sort_ws/datasets/block_sort_real_v4 $SEL
POLICY=smolvla STEPS=60000 BATCH=8 DATASET=block_sort_real_v5_v4 scripts/train_lerobot.sh --policy.scheduler_decay_steps=60000
```
- 오래 걸리는 학습은 `setsid nohup <명령> > 로그 2>&1 < /dev/null &`로 (작업 세션이 꺼져도 계속)
- 끊기면 이어서: `lerobot-train --resume=true --config_path=<실행>/checkpoints/last/pretrained_model/train_config.json --steps=<목표>`
- 스텝 수: "데이터를 몇 번 반복해서 보나" = 스텝 × 배치 8 ÷ 프레임 수. 색 강조 v4 모델은 약 4.5번(30k)이 최고, 6번(40k)은 떨어짐
- **자동 멈춤**: `~/omx_color_sort_ws/.venv/bin/python scripts/early_stop_watch.py` — 저장본마다 `eval_holdout.sh`로 채점,
  최고 점수 뒤 3개 동안 못 넘으면 학습을 끝내고 다음 학습으로 (ISSUES #7)
- 실행: `policy_run.py --model v5_v4_color_hl_aug@<스텝>` 또는 `--model smolvla_@<스텝>`. SmolVLA는 실행 방식 **덩어리**
- 말로 실행: policy_run.py 터미널에 "빨간 블럭 넣어줘" + Enter (README "말로 실행")
