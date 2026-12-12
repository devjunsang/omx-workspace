# 실물 데이터 모으기 따라하기 (블럭 정리)

OMX-L 리더로 OMX-F 팔로워를 움직여 "지정한 색 블럭 1개를 같은 색 상자에 넣는" 시연을 녹화한다.
녹화 1개 = 접힌 자세에서 출발 → 블럭 집기 → 상자에 넣기 → 접힌 자세로 복귀 (약 10초).

## 1. 필요한 것

| 항목 | 이 저장소에서 쓴 것 | 비고 |
|---|---|---|
| 팔로워 | ROBOTIS OMX-F (모터 ID 11–16, OpenRB-150) | |
| 리더 | ROBOTIS OMX-L (모터 ID 1–6, OpenRB-150) | |
| 상단 카메라 | USB `SNAP U2` | 작업대 전체가 보이게 위에 고정 |
| 손목 카메라 | USB `Innomaker U20CAM 720P` | 팔로워 손목에 고정 |
| 블럭·상자 | 색 블럭 4개(빨·노·파·초), 상자 7×7×3 cm 4개 | 전개도 [`box_net_A4_4boxes.pdf`](box_net_A4_4boxes.pdf) |
| PC | Ubuntu 24.04, ROS 2 Jazzy | 학습(LeRobot)은 NVIDIA GPU 권장 |

> **중요**: 학습한 모델은 녹화 때와 같은 카메라 위치·작업대·상자 배치에서만 잘 동작한다.
> 카메라·상자 위치는 테이프나 지그로 고정하고, 다 모을 때까지 움직이지 않는다.
> 다른 사람 데이터와 합치려면 위치까지 같아야 한다 (다르면 따로 학습).

## 2. 설치 (처음 한 번)

```bash
# (1) ROBOTIS 패키지: open_manipulator 를 ~/omx_ws 에 빌드 (ROBOTIS 안내대로, 수정하지 않음)
# (2) 이 저장소
git clone https://github.com/ddoyo88/omx_color_sort_ws.git ~/omx_color_sort_ws
sudo apt install ros-jazzy-rmw-cyclonedds-cpp v4l-utils
python3 -m venv ~/omx_color_sort_ws/.venv
~/omx_color_sort_ws/.venv/bin/pip install -r ~/omx_color_sort_ws/src/omx_block_sort/requirements.txt
# (3) Excel 보고서: 팀 모니터 보고서 코드가 tools/team_monitor 에 들어 있음 (출처 SOURCE.txt)
#     필요한 패키지는 (2)의 requirements.txt 에 포함 (xlsxwriter). 따로 할 일 없음
#     → real_view.py 가 저장할 때마다 report/<데이터셋>/<에피소드>/report.xlsx 를 만든다 (끄려면 --no-excel)
```

## 3. 장치 연결 확인

```bash
ls -l /dev/serial/by-id/        # usb-ROBOTIS_OpenRB-150_<보드번호>-if00 2개 → 어느 쪽이 리더/팔로워인지 메모
ls -l /dev/v4l/by-id/           # 상단(SNAP_U2)·손목(Innomaker) 카메라
```
- `/dev/ttyACM0` 같은 번호는 꽂는 순서에 따라 바뀐다 → **by-id 경로**를 쓴다.
- 어느 보드가 리더인지 모르면 하나만 꽂고 확인한다 (리더 모터 ID 1–6, 팔로워 11–16).
- 상단 카메라가 너무 밝으면: `v4l2-ctl -d /dev/videoN --set-ctrl=brightness=-40` (다시 꽂으면 초기화됨).

## 4. 실행 (터미널 3개, 모두 같은 환경)

```bash
cd ~/omx_color_sort_ws/src/omx_block_sort
source scripts/ros_env.sh       # 터미널마다. ROS_DOMAIN_ID=37, CycloneDDS, 로컬 전용
```

```bash
# 터미널 1: 리더
ros2 launch open_manipulator_bringup omx_l_leader_ai.launch.py \
    port_name:=/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_<리더보드>-if00

# 터미널 2: 팔로워 (팔을 손으로 받친 상태에서 켠다 — 켜는 순간 토크가 들어감)
ros2 launch launch/follower.launch.py \
    port_name:=/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_<팔로워보드>-if00
#   팔로워는 리더를 직접 따라가지 않고, real_view.py 가 속도 제한해서 중계할 때만 움직인다.
#   telemetry:=true(기본) → 모터 부하·전류도 받아서 Excel 에 넣음

# 터미널 3: 녹화 화면
~/omx_color_sort_ws/.venv/bin/python scripts/real_view.py \
    --out ~/omx_color_sort_ws/datasets/<데이터셋 이름>
```
- 리더 그리퍼(트리거)가 반응하지 않으면:
  `ros2 topic pub --once /leader/trigger_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.206]}"`
- `--out` 은 사람·날짜·장소별로 새 이름을 쓰면 나중에 고르기 쉽다 (예: `block_sort_real_kim_1208`).

## 5. 녹화하는 방법

> **색 지정 모델용으로 새로 모을 때는 아래 "5-1. 배치 모드"로 녹화한다** (2026-12-08부터).
> 예전 방식(넣은 블럭을 상자에 둔 채 다음 색)으로 모은 v4 데이터는 모델이 색 입력을 무시했다 → [ISSUES.md](ISSUES.md) #1, #2.

### 5-0. 기본 방식 (예전)

화면 위 배지 `대상: ○○ 블럭` 의 색을 집는다. 대상 색은 **무작위**로 정해진다 (4색을 섞어 하나씩, 성공하면 다음 색).

1. 팔을 **접힌 자세**로 둔다 (팔로워가 접힌 자세에서 멀면 녹화가 시작되지 않고 안내가 뜸).
2. 블럭 4개를 작업대에 놓는다 (매번 위치·방향을 조금씩 바꿔서 — 다양할수록 좋음).
3. `r` → 바로 녹화 시작 (카운트다운 없음).
4. 리더로 대상 색 블럭을 집어 같은 색 상자에 넣고, 팔을 접힌 자세로 되돌린다.
5. `r` → **성공**으로 저장 / `f` → 실패로 저장 / `d` → 버리기.

| 키 | 동작 |
|---|---|
| `r` | 녹화 시작 / 성공 저장 |
| `f` | 실패로 저장 (대상 색 유지) |
| `d` | 버리기 |
| `1`–`4` | 대상 색 직접 고르기 (빨·노·파·초) |
| `p` | 팔로워 따라가기 켬/끔 |
| 속도 ◀ ▶ | 팔로워 속도 제한 0.3–3.0 rad/s (기본 1.0) |
| `q` | 종료 (녹화 중이면 버림) |

좋은 데이터를 위한 규칙:
- 시작과 끝은 항상 접힌 자세. 동작은 한 번에 매끄럽게 (망설임·다시 집기는 `d` 로 버리고 다시).
- 색별 개수를 비슷하게 (화면 색 버튼에 색별 개수가 나옴). 1차 목표 색별 25개, 총 100개 이상.
- 블럭 위치·방향을 넓게 바꿔 가며. 사람 손·다른 물건이 카메라에 들어오지 않게.
- 2초 미만 녹화는 저장되지 않는다. 실수로 아무 동작 없이 저장했다면 그 에피소드 번호를 메모 (학습 변환 때 움직임이 작은 에피소드는 자동으로 빠짐).

### 5-1. 배치 모드 (색 지정 모델용, 권장)

**한 배치에서 4색을 하나씩 옮기고, 옮길 때마다 블럭을 원래 자리로 되돌린다.**
같은 장면에 정답이 4개가 되어야 모델이 영상을 외우지 않고 색 입력을 쓴다.

터미널 3을 `--layout-mode`로 켠다 (데이터셋 이름은 새로, 예: 강의장이면 `block_sort_lab_v1`):
```bash
~/omx_color_sort_ws/.venv/bin/python scripts/real_view.py --layout-mode \
    --out ~/omx_color_sort_ws/datasets/block_sort_lab_v1
```
화면 왼쪽 아래에 `배치 3 · 2/4색`과 `대상: 노랑 블럭`이 나온다.

1. **블럭 4개를 작업대에 놓고 자리를 표시한다** (블럭 모서리에 작은 테이프, 또는 휴대폰으로 사진).
2. 팔을 **접힌 자세, 그리퍼 닫힘**으로 둔다.
3. `r` → 리더로 **대상 색 블럭**을 집어 같은 색 상자에 넣고 → 접힌 자세로 복귀 → `r` (성공 저장)
4. 상자에서 그 블럭을 꺼내 **표시한 원래 자리에 되돌린다** (1 cm 안쪽, 방향도 비슷하게).
5. 화면의 다음 색으로 3–4 반복. 4색이 끝나면 화면에 "배치 끝! 블럭 4개를 새 자리에 놓으세요"가 뜬다.
6. 테이프를 떼고 **새 배치**로 1번부터.

| 상황 | 할 일 |
|---|---|
| 집다가 놓침, 다른 블럭을 건드림 | `d`(버리기) → 블럭을 모두 표시한 자리로 → 같은 색 다시 |
| 다른 블럭이 밀렸는데 성공 | `d`로 버리고 되돌린 뒤 다시 (장면이 달라지면 안 됨) |
| 프로그램을 껐다 켬 | 다음 배치 번호부터 이어짐. 하던 배치는 처음 색부터 다시 해도 됨 |

목표와 규칙:
- **배치 40개 × 4색 = 160개** (최소 25–30 배치). 한 번에 약 15초 + 되돌리기 → 160개에 2–3시간.
- 배치마다 블럭 위치를 작업대 전체에 넓게, **색끼리 자리를 자주 바꿔서** (빨강이 늘 왼쪽 같은 것 없이).
- 카메라·상자 위치·**조명**은 다 모을 때까지 고정 (커튼·형광등 상태도 같게).
- 시작은 항상 **접힌 자세 + 그리퍼 닫힘**. 리더 그리퍼를 쉬는 동안 벌려 두는 습관이 있으면 녹화 전에 닫는다.
- 강의장 데이터는 내 노트북 데이터(v4)와 **섞지 말고 따로 학습**한다 (조명·상자 위치가 다름, ISSUES.md #3).
- 다 모으면 검사: `~/omx_color_sort_ws/.venv/bin/python scripts/check_dataset.py ~/omx_color_sort_ws/datasets/block_sort_lab_v1`
  → 맨 아래 **배치별 요약**: `배치 12: RYBG ✓` (4색 다 있음) / `배치 13: RYB· ✗  없음: green` / 못 쓰는 녹화(실패 저장·움직임 없음)
- 조명·카메라·상자 위치가 중간에 바뀌었으면 **그때 배치 번호를 메모** (나눠서 학습할 수 있게)
- 보낼 것: `~/omx_color_sort_ws/datasets/block_sort_lab_v1` 폴더 통째로 (용량이 커서 외장 디스크·클라우드로)

## 6. 저장 위치

| 경로 | 내용 |
|---|---|
| `datasets/<데이터셋>/episode_XXXX.hdf5` | 학습 원본: 상단·손목 영상(320×240) + 팔로워 관절(qpos·qvel) + 명령(action), 30 Hz. attrs `target_color`, `success` |
| `report/<데이터셋>/episode_XXXX/report.xlsx` | 팀 모니터 양식 Excel (관절 상태·조작 명령·부하·전류·모터 원본) |
| `report/<데이터셋>/episode_XXXX/` | `telemetry.jsonl`, `frames.jsonl`, `hand.mp4`(손목), `top.mp4`(상단) |

Excel 시트: 요약 · 시간 탐색 · 관절 상태 · 조작 명령 · 부하 데이터(ID11–13 %) · 모터 요약 · 모터 원본 · 전류 데이터(ID14–16 mA) · 시간축 데이터.
부하·전류가 비어 있으면: 팔로워를 `telemetry:=true`(기본)로 켰는지, `ros2 topic hz /dynamic_joint_states` 가 약 100 Hz인지 확인.
그래도 비면 예전 팔로워 launch 의 `robot_state_publisher` 가 남아 있는 것 → 팔로워 launch 를 모두 끄고 다시 켬.
녹화 화면 터미널에 `[real_view] 보고서: …report.xlsx (모터 기록 N개)` 가 찍히면 정상.

- 녹화 확인: `~/omx_color_sort_ws/.venv/bin/python scripts/dataset_viewer.py ~/omx_color_sort_ws/datasets/<데이터셋>`
- 데이터·보고서는 용량이 커서 이 저장소에 올리지 않는다 (`.gitignore`). 공유는 외장 디스크·클라우드로.
- 원본 HDF5 는 저장 후 고치지 않는다. 잘못된 에피소드는 지우거나 번호를 메모해 둔다.

## 7. 학습 (LeRobot ACT, 색 지정)

```bash
# 처음 한 번: 학습용 venv (GPU torch)
python3 -m venv ~/omx_color_sort_ws/.venv_lerobot
~/omx_color_sort_ws/.venv_lerobot/bin/pip install lerobot==0.7.0
# HDF5 → LeRobot 데이터셋 (대상 색 입력 + 대상 색 강조 → datasets/lerobot/<데이터셋>_color_hl)
#   배치 모드 데이터면 --full-layouts: 4색이 모두 성공으로 있는 배치만 (check_dataset.py 배치별 요약과 같은 기준)
~/omx_color_sort_ws/.venv_lerobot/bin/python scripts/to_lerobot.py \
    --src ~/omx_color_sort_ws/datasets/<데이터셋> --color-cond --highlight --full-layouts
# 학습 (RTX 4050 6 GB: 40k 스텝 약 1시간 40분, 5k마다 저장), AUG=1 밝기 보강
AUG=1 DATASET=<데이터셋>_color_hl scripts/train_lerobot.sh
# 색 입력 시험 (로봇 없이): 지시한 색 블럭으로 가는 비율이 80% 이상이어야
~/omx_color_sort_ws/.venv/bin/python scripts/color_check.py --model <데이터셋>_color_hl_aug@40000 \
    --data ~/omx_color_sort_ws/datasets/<데이터셋>
```
실행은 `scripts/policy_run.py` (README의 "정책 실행" 참고): 색 버튼 `1`–`4` 로 대상 색을 고르고 `h` → `r`.
