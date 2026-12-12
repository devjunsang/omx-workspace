# 블럭 정리 (omx_block_sort)

OMX-F로 빨강·노랑·파랑·초록 블럭을 집어 **같은 색 상자**에 넣는 작업.
MuJoCo 시뮬레이션에서 작업 배치·카메라·데이터 형식을 검증하고, 모방학습(ACT/LeRobot)용 시연 데이터셋을 만든다.

## 진행 단계
1. **시뮬레이션 + 자동 시연** — 스크립트 전문가(IK)가 자동 시연 → 데이터 형식·학습 파이프라인 검증
2. **시뮬레이션 + 리더 시연 (현재)** — 사람이 OMX-L 리더를 손으로 움직여 시뮬 팔로워를 조종·녹화
3. **실제 로봇** — OMX-L 리더로 사람이 반복 시연 → 같은 형식으로 저장 → 실제 데이터로 정책 학습
   (조명·마찰·그리퍼·카메라 색감 등 sim↔real 차이 때문에 실제 정책은 실제 데이터로 학습)

액션은 **관절 위치 목표 6개** (joint1–5, gripper_joint_1) — 리더 팔 관절값과 같은 의미라 sim/real 데이터 형식이 같다.

## 구성
| 항목 | 값 |
|---|---|
| 로봇 | ROBOTIS OMX-F MJCF (`~/omx_ws` 원본, 수정 없이 `MjSpec`으로 로드) |
| 블럭 | 듀플로 2×2형: 3.1 × 3.1 cm, 몸체 1.9 cm + 돌기 4개(5 mm) = 높이 2.4 cm, 12 g |
| 상자 | 색별 4개, 바깥 7 × 7 cm, 높이 3 cm (벽 4 mm → 안쪽 6.2 cm). **로봇 오른쪽 공간에 2×2** (간격 1 cm): 로봇 쪽 줄 빨강·노랑, 바깥 줄 파랑·초록 |
| 블럭 배치 | **로봇 왼쪽 공간** x 9–24 cm, y 5–20 cm (팔 도달 반경 12–26 cm), 무작위 위치·회전, 서로 6.5 cm 이상 |
| 그리퍼 | 0 = 닫힘, 0.4 = 벌림(시연용, 간격 약 4.8 cm) |
| 카메라 | `top` 상부 RGB-D (높이 45 cm, D435급 수직 FOV 58°, 깊이 uint16 mm), `wrist` 손목 RGB — 실제 장비와 같은 3화면 (`front`는 모델에만 있고 UI·데이터에는 안 씀) |
| 제어 | 30 Hz, 물리 600 Hz |

## 파일
```
omx_block_sort/
  paths.py    작업 폴더(WS) 위치: 코드 위치에서 찾음 (<WS>/src/omx_block_sort/…), 환경 변수 OMX_BLOCK_SORT_WS로 바꿀 수 있음
  scene.py    씬 생성 (블럭·상자·카메라·치수 파라미터)
  ik.py       grasp site 수치 IK (위에서 수직 집기 + 손목 yaw)
  env.py      BlockSortEnv: reset/step/observe/success
  expert.py   ScriptedExpert: 집기→들기→상자 위→놓기 (빨→노→파→초)
  ui.py             UI 그리기: 상단 RGB / 상단 깊이 / 손목 + 오른쪽 아래 패널 + 상태줄 (한글: Pillow+Noto CJK)
  control_panel.py  조작 패널: 리더/수동 모드, 관절·직교 조그, 홈·열기·닫기 + 캘리브레이션 탭
  calib.py          리더 보정값 (관절 영점 오프셋, 그리퍼 범위) 로드/저장/적용
  dataset.py        에피소드 HDF5 저장·목록·휴지통 + Recorder(카운트다운·녹화·자동 저장, 블럭 4개/1개 단위)
  coverage.py       커버리지: 블럭 시작 위치 격자(1.5 cm)·회전 분포, 빈 곳 우선 배치 점수, 상단 화면 겹치기
  layouts.py        배치 모드 녹화를 배치 번호별로 묶기: 배치별 요약, 4색 다 있는 배치만 고르기
  real_layout.py    실제 녹화 → 시뮬 장면 복원: 정기구학, 잡기/놓기 시점, 상단 영상 블럭 검출·호모그래피, 관절2 보정
  highlight.py      대상 색 강조: 고른 색만 컬러, 나머지 흑백 (to_lerobot --highlight, 실행 때 자동)
  act_lite.py       경량 ACT (CPU 학습용): 모델·데이터 로드·학습 루프·Policy(추론)·TemporalEnsemble
  voice.py           말하기(v): 마이크 녹음 → faster-whisper 글자 → command.parse
  command.py        말로 실행: "빨간 블럭 넣어줘" → 대상 색·동작(실행/정지/시작 자세/성공·실패)
  lerobot_policy.py LeRobot 모델(ACT·SmolVLA) 어댑터: 추론 서버 자식 프로세스, 안전장치 통계, SmolVLA 문장
scripts/
  sim_ui.py          자동 시연 보기: 3D 뷰어 + 카메라 상태 UI
  teleop_leader.py   리더(OMX-L)로 시뮬 팔로워 조종 + 녹화 (카메라 상태 UI 포함)
  mock_leader.py     가짜 리더 (실제 리더 없이 teleop 시험용, 같은 토픽 발행)
  real_view.py       실제 로봇 보기 + 녹화: 상단·손목 USB 카메라 + 리더/팔로워 관절값 → HDF5 (--layout-mode 배치 모드)
  dataset_viewer.py  녹화 확인: 영상 3개 + 관절 각도 그래프 재생, 잘못된 에피소드 휴지통
  replay_real_in_sim.py  실제 녹화를 시뮬에서 재생 (블럭·상자 위치 복원, 실제·시뮬 나란히, 시뮬 성공 판정)
  export_model.py    학습한 LeRobot 모델을 다른 PC로 옮길 묶음(tar.gz, 추론에 필요한 것만)
  color_check.py     색 입력 시험: 같은 장면에 대상 색만 바꿔 넣어 지시한 블럭으로 가는지 (로봇 없이)
  swap_check.py      색-위치 시험: 두 블럭 색만 바꾼 가상 영상 → 색을 따라가는지 위치를 따라가는지
  eval_holdout.sh    강의장 시험 세트(학습에 안 쓴 24개)로 color_check + swap_check
  early_stop_watch.py 학습 중 저장본마다 eval_holdout으로 채점, 점수가 안 오르면 학습을 멈추고 다음으로
  to_lerobot.py      HDF5 → LeRobot 데이터셋 (색 입력·색 강조·여러 폴더 합치기·번호 고르기)
  train_lerobot.sh   LeRobot 학습 (POLICY=act|smolvla, AUG=1 밝기 보강)
  lerobot_infer_server.py  추론 서버 (.venv_lerobot, ACT·SmolVLA, 문장 전달)
  check_dataset.py   실제 녹화 일괄 검사: 끊김·시작/끝 자세·잡은 블럭 색(손목 영상)·놓은 상자(정기구학)
  policy_run.py      정책 실행 UI: 실제 OMX(또는 --sim)에서 학습한 모델 실행·성공/실패 기록
  train_ui.py        모방학습 UI: 데이터셋 선택 → 경량 ACT 학습(손실 곡선) → 검증 에피소드에서 예측 확인
  view_sim.py        MuJoCo 뷰어만
  collect_demos.py   시연 수집 → HDF5
  replay_episode.py  HDF5 → mp4
  make_box_net.py    상자 전개도 PDF 생성 (scene.py 치수 사용)
docs/
  STRUCTURE.md              워크스페이스 구성: 데이터·모델·녹화·코드가 어디에 있고 최종 시연이 무엇으로 도는지
  ISSUES.md                 문제·해결 기록 (강의장 시험: 색 입력 무시, 환경 차이 등)
  DATA_COLLECTION.md        실물 데이터 모으기 (배치 모드 포함)
  TRAIN_AND_RUN.md          학습 → 실물 실행 명령어
  RUN_ON_LAB_PC.md          강의장 노트북에서 실행
  SMOLVLA.md                SmolVLA(문장으로 지시받는 VLA) 설명·학습·실행·ACT와 비교·결과
  PPT_RESULTS.md            발표용 정리 (ACT 색 강조 → v5+v4 → SmolVLA 비교 → 말하기)
  LAB_TEST_1212.md          12-12 강의장 시험 목록
  box_net_A4_4boxes.pdf     전개도 A4 가로 1장에 4개 (한 조각 + 옆벽 2장)
  box_net_cross_2pages.pdf  십자 전개도(한 조각 + 풀칠 날개), A4 2장
```

## 실물 상자 만들기
`docs/box_net_A4_4boxes.pdf`를 **실제 크기(100%, 페이지 맞춤 끄기)** 로 인쇄 → 색칠 → 실선 자르기 → 점선 접기 → 옆벽을 테이프로 붙이기.
바닥 면에 적힌 70 mm를 자로 재서 인쇄 배율을 확인.
7×7×3 cm 상자의 십자 전개도는 13×13 cm라 A4 한 장에 4개가 들어가지 않는다(면 넓이만 인쇄 영역의 93%).
그래서 1장 버전은 [뒷벽–바닥–앞벽] 한 조각 + 옆벽 2장으로 나눴고, 한 조각 십자형은 2장 버전을 쓴다.
치수를 바꾸면 `scene.py`의 `BIN_OUTER`, `BIN_HEIGHT` 수정 후 `scripts/make_box_net.py` 다시 실행.

## 실행
```bash
cd ~/omx_color_sort_ws/src/omx_block_sort
PY=~/omx_color_sort_ws/.venv/bin/python      # mujoco, h5py, opencv, imageio

$PY scripts/sim_ui.py                                # 3D 뷰어 + 카메라 UI (space/n/s/q)
$PY scripts/collect_demos.py --episodes 50           # → ~/omx_color_sort_ws/datasets/block_sort_sim
$PY scripts/collect_demos.py --episodes 200 --per-block   # 블럭 1개 단위 (배치 1번 → 에피소드 4개, 블럭마다 홈 복귀)
$PY scripts/replay_episode.py ~/omx_color_sort_ws/datasets/block_sort_sim/episode_0000.hdf5
```
venv 처음 만들 때: `python3 -m venv ~/omx_color_sort_ws/.venv && ~/omx_color_sort_ws/.venv/bin/pip install mujoco h5py imageio imageio-ffmpeg opencv-python pyyaml reportlab fonttools`
(UI 창이 필요하므로 `opencv-python-headless`가 아닌 `opencv-python`)

## 리더로 직접 시연하기 (teleop)
리더 팔을 손으로 움직이면 시뮬 팔로워가 따라 움직이고, 그 동작을 녹화한다.
```bash
# 터미널 1: 리더 연결 (포트는 ls /dev/ttyACM* 로 확인)
ros2 launch open_manipulator_bringup omx_l_leader_ai.launch.py port_name:=/dev/ttyACM0

# 터미널 2: 시뮬 + 카메라 UI
source /opt/ros/jazzy/setup.bash
cd ~/omx_color_sort_ws/src/omx_block_sort
~/omx_color_sort_ws/.venv/bin/python scripts/teleop_leader.py        # → ~/omx_color_sort_ws/datasets/block_sort_teleop
```
| 키 | 동작 |
|---|---|
| `r` | 녹화 시작 / 한 번 더 누르면 저장 |
| `d` | 지금 녹화 버리기 |
| `n` | 새 블럭 배치 (녹화 중이면 저장 후) |
| `space` | 일시정지 · `s` 스냅샷 · `q` 종료 |

### 조작 패널 (오른쪽 아래, 마우스)
- **리더 모드 / 수동 모드**: 수동 버튼을 누르면 자동으로 수동 모드로 바뀌고 리더 입력은 무시된다. 리더 모드로 돌아가면 팔이 리더 자세로 천천히 따라간다
- **관절 ±**: 누르고 있는 동안 계속 이동 (빠름 0.6 rad/s, 정밀 0.15 rad/s)
- **그리퍼 끝 X/Y/Z**: 현재 방향을 유지하며 직선 이동 (빠름 4 cm/s, 정밀 1 cm/s, IK). 도달할 수 없으면 멈추고 안내
- **홈 / 열기 / 닫기 / 영점 자세 / 정지**
- 리더 없이도 수동 모드로 조종·녹화 가능

### 캘리브레이션 (패널의 "캘리브레이션" 탭)
1. 탭을 열면 시뮬 팔이 **기준 자세(모든 관절 0)** 로 이동한다
2. 리더를 같은 자세로 맞추고 **① 영점 캡처** → 관절별 오프셋 (0.3 rad 넘으면 경고)
3. 리더 트리거를 놓고 **② 그리퍼 놓음**, 끝까지 당기고 **③ 그리퍼 당김** → 시뮬 그리퍼 0.5(열림)–0(닫힘)으로 매핑
4. **저장** → `~/omx_color_sort_ws/config/leader_calib.yaml` (다음 실행부터 자동 로드)
5. **리더로 확인** → 리더 모드로 돌아가 시뮬 팔이 같은 자세인지 확인

- 입력 토픽: `/leader/joint_trajectory` (리더 launch의 `joint_trajectory_command_broadcaster`가 그리퍼 반전까지 적용한 **팔로워 목표값**, ROBOTIS physical_ai와 같은 액션 정의)
- 안전: 명령 속도 제한 `--max-vel 2.0` rad/s → 시작 시 시뮬 팔이 리더 자세로 천천히 따라감. 리더 신호가 0.5초 끊기면 마지막 자세 유지
- 그리퍼: 캘리브레이션 전에는 리더값 그대로 0–1.0으로 클립, 캘리브레이션 후에는 트리거 범위 → 0.5–0
- 리더 없이 시험: `scripts/mock_leader.py --seed 1000 [--per-block]` (터미널 1 대신) + `teleop_leader.py --seed 1000 [--mode block]`
- venv에서 rclpy 사용: ROS를 source하면 됨 (venv에 `pyyaml` 설치 필요)
- 3D 뷰어 Key 슬라이더용 키프레임 `home`, `zero` (키프레임이 1개뿐이면 뷰어에서 Save/Load key 시 오류로 종료될 수 있어 2개로 둠)

## 실제 로봇: 리더로 팔로워 움직이기 + 실제 영상 보기
포트는 연결 순서에 따라 바뀔 수 있음 → `ls -l /dev/serial/by-id/` 로 확인 (리더 모터 ID 1–6, 팔로워 ID 11–16).
현재 장비: 리더 `/dev/ttyACM0`, 팔로워 `/dev/ttyACM1`.
```bash
# 터미널 1: 리더
ros2 launch open_manipulator_bringup omx_l_leader_ai.launch.py port_name:=/dev/ttyACM0
# 터미널 2: 실제 팔로워 — 명령 토픽을 /follower/joint_trajectory로 바꾼 launch (~/omx_ws 원본은 그대로 include)
#   real_view.py가 리더 명령을 속도 제한해서 중계 → real_view를 켜기 전엔 팔로워가 움직이지 않음
ros2 launch ~/omx_color_sort_ws/src/omx_block_sort/launch/follower.launch.py port_name:=/dev/ttyACM1
#   (ROBOTIS 원본 omx_f_follower_ai.launch.py도 됨: 팔로워가 리더를 직접 따라가고, 속도 조절은 안 됨)
# 터미널 3: 실제 카메라 + 관절값 화면
source /opt/ros/jazzy/setup.bash
cd ~/omx_color_sort_ws/src/omx_block_sort
~/omx_color_sort_ws/.venv/bin/python scripts/real_view.py [--mode block]   # → ~/omx_color_sort_ws/datasets/block_sort_real
```
| 카메라 | 장치 (`/dev/v4l/by-id`) | 옵션 |
|---|---|---|
| 상단 | SNAP U2 | `--top SNAP_U2` (또는 video 번호) |
| 손목 | Innomaker U20CAM 720P | `--wrist Innomaker` |
(LG Camera는 노트북 내장 웹캠이라 쓰지 않음)

화면 아래 패널: 리더 명령 / 팔로워 실제 관절값 / 차이 (초록 < 0.05, 주황 < 0.2, 빨강 ≥ 0.2 rad).

카메라는 MJPG 30 fps로 열고 `exposure_dynamic_framerate=0`으로 둔다 (손목 Innomaker는 어두우면 자동 노출이 12 fps까지 낮춤 → 대신 영상이 조금 어두움).
`CAP_PROP_BUFFERSIZE=1`은 쓰지 않음 (버퍼 1개면 15 fps로 떨어짐, 지연은 읽기 스레드가 최신 프레임만 보관해서 해결).

### 실제 로봇 녹화
처음 해 보는 사람용 단계별 안내: [docs/DATA_COLLECTION.md](../../../Docs/sungyong/block_sort/DATA_COLLECTION.md)
녹화 → 검사 → 학습 → 실물 실행 명령어 모음: [docs/TRAIN_AND_RUN.md](../../../Docs/sungyong/block_sort/TRAIN_AND_RUN.md)

| 키 | 동작 |
|---|---|
| `r` / **● 녹화 시작** 버튼 | 바로 녹화 시작 (카운트다운 없음, 팔로워가 접힌 자세 근처일 때만) / 한 번 더 누르면 **성공**으로 저장 |
| `p` / **따라가기** 버튼 | 팔로워 따라가기 켬/끔 (끄면 제자리, 다시 켜면 지금 자세에서 천천히) |
| **팔로워 속도 ◀ ▶** | 0.3–3.0 rad/s (그리퍼는 3배). 녹화 `action` = 속도 제한된 실제 보낸 명령 |
| `f` | **실패**로 저장 (대상 색 유지) |
| `d` | 버리기 |
| `m` | 블럭 1개(기본) ↔ 4개 모드 (대기 중에만) |
| `1`–`4` | 대상 색 직접 선택 (빨·노·파·초) |
| `s` 스냅샷 · `q` 종료 (녹화 중이면 버림) | |

- **대상 색 무작위 (`--random-target`, 기본)**: 4색을 섞은 묶음에서 하나씩. 성공 저장하면 다음 색, 실패면 같은 색.
  색 순서가 고정이면 모델이 "몇 번째인지"로 색을 외워 버려 원하는 색을 지정할 수 없음 → 무작위 + 색을 모델 입력으로 줌
- **시작 자세 검사 (`--rest-tol 0.35`)**: 팔로워가 접힌 자세(`REST_Q`, 실측값)에서 0.35 rad 넘게 떨어져 있으면 녹화 시작 안 함
- **Excel 보고서 (`--excel`, 기본)**: 저장할 때마다 `report/<데이터셋>/<에피소드>/report.xlsx` (팀 OMX 모니터와 같은 양식).
  낮은 우선순위(nice 15) **별도 프로세스**에서 만듦 — 처음엔 같은 프로세스 스레드였는데, 저장 직후 바로 다음 녹화를 하면
  보고서 작업이 녹화 루프를 밀어 v4 프레임 간격의 8%가 50 ms를 넘었음(최대 225 ms, 에피소드당 약 24프레임 빠짐, v3은 0.8%).
  보고서 코드는 팀 저장소 `subOmx/src/monitor` 사본 `tools/team_monitor/` (수정 없음, 출처·갱신 방법 `SOURCE.txt`).
  부하·전류는 `follower.launch.py telemetry:=true`(기본)의 `/dynamic_joint_states`
  (ID11–13 Present Load %, ID14–16 Present Current mA·전압·온도 — 팀 패치를 적용한 `config/omx_f_telemetry.ros2_control.xacro`)

- 저장 형식은 시뮬 teleop과 같음 (`dataset.py`): `qpos`·`qvel` = 팔로워 `/joint_states`, `action` = 리더 명령, `images/top`, `images/wrist` (320×240, 깊이 없음), `timestamp`(s)
- attrs: `sim=False`, `source=leader_teleop_real`, `mode`, `target_color`, `stale_frames`(카메라 프레임이 0.2초 넘게 오래된 프레임 수)
- 성공 여부는 자동 판정이 없어서 사람이 `r`(성공) / `f`(실패)로 정함. 2초 미만은 저장하지 않음
- 리더·팔로워·카메라 중 하나라도 끊기면 녹화 시작이 안 되고, 녹화 중 끊긴 동안은 기록하지 않음
- 녹화 루프 30 Hz (`timestamp` 간격 확인: 평균 33.3 ms)

## 모방학습 데이터 녹화
모방학습(ACT)은 **같은 시각의 영상 + 관절 각도 + 명령**이 한 프레임으로 묶인 데이터가 필요하다.
teleop이 30 Hz로 매 프레임 다음을 함께 저장한다:

| 저장 항목 | 내용 |
|---|---|
| `observations/images/top`, `top_depth`, `wrist` | 상단 RGB, 상단 깊이(mm), 손목 영상 |
| `observations/qpos`, `qvel` | **팔로워 관절 각도**·속도 6개 (joint1–5, 그리퍼) |
| `action` | 이번 프레임에 보낸 관절 목표 = 리더 명령 6개 (학습 정답) |

### 녹화 탭 (패널 → "녹화")
- **● 녹화 시작** → 3초 카운트다운 후 녹화 (`r` 키도 같음). 녹화 중엔 버튼이 **■ 저장**으로 바뀜
- **버리기**: 실수한 시연 삭제 (`d`) · **새 배치**: 블럭 위치 새로 (`n`)
- **단위: 블럭 4개 / 블럭 1개** (`--mode full|block`으로 시작 시 지정 가능)
  - 블럭 4개: 에피소드 하나에 4개 모두 정리 (약 30초)
  - 블럭 1개: 에피소드 하나에 블럭 1개 (약 8초). 대상 = 아직 안 넣은 블럭 중 순서상 첫 번째(빨→노→파→초). 4개 다 넣으면 새 배치
- **자동 저장(넣고 홈 복귀)**: 대상 블럭(들)이 상자에 들어가고 팔이 홈 자세로 돌아와 0.5초 유지되면 저장 → 매 에피소드가 홈에서 시작해 홈에서 끝남
- 옵션: 카운트다운 켬/끔, **저장 후 자동 새 배치** (연속 수집용)
- 창을 닫거나 `q`로 끝내면 진행 중이던 녹화는 **저장하지 않음** (미완성 데이터 방지)
- 실수 방지 (수동 저장 `r` / ■ 저장):
  - **2초 미만** 녹화는 저장하지 않고 버림
  - 대상 블럭이 상자에 없으면(실패) 바로 저장하지 않고 **3초 안에 한 번 더** 눌러야 저장 (배지 `한 번 더 = 저장`)
  - `n`(새 배치)은 성공한 녹화만 저장하고, 실패한 녹화는 버린 뒤 새 배치
- 데이터셋 개수·총 시간, 최근 에피소드(길이, 성공 n/4) 표시
- 화면 오른쪽 위 배지: `시작 3…` → `● REC 12.3s` → `ALL DONE`(4개 다 넣음)

권장 수집 흐름: 녹화 시작 → 리더로 4개 정리 → ALL DONE 보이면 저장 → (자동 새 배치) → 반복. 50개 이상 권장.

### 커버리지 탭 (패널 → "커버리지")
블럭 영역(로봇 왼쪽 15 × 15 cm)을 1.5 cm 칸으로 나눠, 지금까지 녹화한 에피소드의 **블럭 시작 위치** 개수를 히트맵으로 보여준다
(블럭 1개 모드는 대상 블럭만 셈). 회색 칸 = 팔이 닿지 않거나 상자에 가까워 블럭을 놓지 않는 곳.
- 빈 칸 수, 색별 개수·빈 칸, **회전 분포**(0–90°, 큐브 대칭)
- 색 줄을 누르면 그 색만 보기
- **화면 겹치기**: 상단 RGB 화면 위에 칸을 겹쳐 표시 (빨강 = 아직 없음)
- **빈 곳 우선**: 새 배치 때 후보 40개 중 덜 모인 칸·회전에 블럭이 놓이는 배치를 고름
  (시험: 88칸을 다 채우는 데 무작위는 60배치 후에도 6칸 남음, 빈 곳 우선은 40배치에 0칸)
- 에피소드 attrs의 `block_init`(시작 시점 블럭 x, y, yaw)로 계산하므로, 이 기능 이전 녹화는 집계에서 빠짐

### 녹화 확인 (dataset_viewer.py)
```bash
~/omx_color_sort_ws/.venv/bin/python scripts/dataset_viewer.py            # 기본: datasets/block_sort_teleop
```
영상 3개 + 관절 6개 그래프(실선 팔로워 각도, 점선 리더 명령, 빨간 세로선 = 현재 시점).
`space` 재생 · `a/d` 프레임 · `[ ]` 에피소드 · `1/2/4` 속도 · `x` 두 번 = `trash/`로 이동 · 타임라인 클릭 = 이동

### 녹화 일괄 검사 (check_dataset.py)
```bash
~/omx_color_sort_ws/.venv/bin/python scripts/check_dataset.py ~/omx_color_sort_ws/datasets/block_sort_real_v4
```
에피소드마다 확인하고 문제 있는 것만 출력 (HDF5는 읽기만 함):
- 프레임 간격(50 ms 초과 비율, 빠진 프레임), 시작·끝 자세가 접힌 자세(`REST_Q`)에서 0.35 rad 안인지
- **잡은 색**: 리더 그리퍼가 벌림→닫힘으로 바뀐 뒤 10프레임의 손목 영상 가운데 색(HSV) = 대상 색인지
- **놓은 상자**: 마지막 벌림 순간 그리퍼 끝 x, y (MuJoCo 정기구학). 실물 상자 배치는 시뮬과 달라
  대상 색별 중앙값을 상자 위치로 보고, 가장 가까운 상자가 대상 색인지 + 3.5 cm 안인지
- 실패 저장, 움직임 없음(변환 때 제외), 다시 잡기(실패 후 복구)

### 실제 녹화를 시뮬에서 재생 (replay_real_in_sim.py)
```bash
~/omx_color_sort_ws/.venv/bin/python scripts/replay_real_in_sim.py ~/omx_color_sort_ws/datasets/block_sort_real_v4            # 화면
~/omx_color_sort_ws/.venv/bin/python scripts/replay_real_in_sim.py ~/omx_color_sort_ws/datasets/block_sort_real_v4 --batch    # 전체 → 시뮬 성공률
~/omx_color_sort_ws/.venv/bin/python scripts/replay_real_in_sim.py ~/omx_color_sort_ws/datasets/block_sort_real_v4 --ep 11 --save-mp4 ~/omx_color_sort_ws/rollouts/replay
```
화면: 위 = 실제 상단·손목, 아래 = 시뮬 상단·손목. 키 `space` 정지 · `a/d` 프레임 · `n/p` 에피소드 · `r` 처음 · `1/2/4` 속도 · `q` 종료.

실제 녹화에는 블럭 위치가 없어서 장면을 복원한다 (`real_layout.py`, 결과 `config/real_layout_<데이터셋>.json`):
- **대상 블럭** = 잡은 순간 그리퍼 끝 위치·손가락 방향 (정기구학)
- **나머지 블럭** = 첫 프레임 상단 영상 색 검출 → 영상→작업대 호모그래피.
  호모그래피는 "잡은 위치(정기구학) ↔ 첫 프레임 대상 블럭 픽셀" 쌍 110개로 맞춤 (오차 중앙값 4.3 mm). 바닥에 없는 색은 이미 상자 안
- **상자** = 대상 색별 놓은 위치 중앙값 (실물 배치는 시뮬 기본값과 다름: 빨 (0.213, -0.052) · 노 (0.140, -0.052) · 파 (0.205, -0.138) · 초 (0.136, -0.133))
- **관절 보정**: 그리퍼 실물 0점 -0.15 → 시뮬 0 (+0.15). 관절2는 실물 값을 그대로 넣으면 잡을 때 손가락이 블럭 위에 떠서,
  잡는 순간 손가락 끝이 바닥 위 0.8 cm가 되도록 데이터에서 맞춤 → **+0.080 rad** (잔차 4.4 mm).
  관절3·4 보정 조합은 상자 중심 간격이 상자 폭(7 cm)보다 작아져 물리적으로 맞지 않아 제외
- 주의: 시뮬 `grasp` site는 손가락 끝이 아니라 **손가락 끝보다 약 4.3 cm 위** (link6/7 메쉬 최저점 실측)
- 재생은 녹화된 리더 명령(`--source action`, 기본) 또는 실제 측정 관절값(`--source qpos`)을 30 Hz로 넣고, 끝에서 대상 블럭이 대상 상자 안인지 판정
- **v4 결과: 시뮬 성공 127/159 (80%)** — 빨 33/42 · 노 30/39 · 파 32/39 · 초 32/39.
  실패에는 실물에서 블럭 윗부분을 잡은 에피소드가 많음 (0–4번: 손가락 끝 1.3–2.2 cm → 시뮬에선 돌기에 걸려 미끄러짐).
  시뮬 그리퍼 마찰·손가락 모양이 실물과 달라서 생기는 차이로, 실물 시연 자체는 모두 성공

## 모방학습 (train_ui.py, 경량 ACT)
```bash
~/omx_color_sort_ws/.venv/bin/pip install torch --index-url https://download.pytorch.org/whl/cpu   # 처음 한 번
~/omx_color_sort_ws/.venv/bin/python scripts/train_ui.py        # → ~/omx_color_sort_ws/models/act_<날짜>_<데이터셋>/
```
GPU 없는 노트북에서 돌릴 수 있게 원본 ACT를 줄인 버전 (`act_lite.py`):
| 항목 | 원본 ACT | 경량 ACT |
|---|---|---|
| 백본 | ResNet18 | 작은 CNN 5층, 96×128 입력 → 카메라당 토큰 12개 |
| 트랜스포머 | d 512, 인코더 4 · 디코더 7 | d 128, 인코더 3 · 디코더 2 (파라미터 1.5M) |
| CVAE | 있음 | 없음 (L1 회귀만) — 사람 시연처럼 방식이 섞이면 약할 수 있음 |
| 입력 / 출력 | | 상단·손목 RGB + 팔로워 qpos 6 → 앞으로 K 프레임 action (기본 30 = 1초) |

- 깊이 영상은 쓰지 않음 (실제 손목·상단 USB 카메라에 없음) → 시뮬·실제 데이터를 같은 모델 구조로 학습
- 증강: 무작위 평행이동 ±4 px, 밝기 ×0.8–1.2. qpos·action은 학습 데이터 평균·표준편차로 정규화
- 검증 분할: 에피소드 10개 중 1개 (고정 규칙, 다시 학습해도 같음). 검증 L1이 가장 낮을 때 `best.pt` 저장
- 학습은 별도 프로세스 → 학습 중에도 화면이 멈추지 않음. **중지**를 누르면 그때까지 검증 후 저장

화면:
- 왼쪽: 데이터셋 체크(`datasets/*`, 여러 개 함께 가능) · 학습 스텝/배치/액션 덩어리/이미지 크기 · 학습 시작/중지 · 진행률 · 학습된 모델 목록
- 오른쪽 위: 손실 곡선 (로그 축, 파랑 학습 L1 · 주황 검증 L1, 정규화된 값)
- 오른쪽 아래: 검증 에피소드 재생 — 영상 2개, 관절별 평균 오차, 관절 그래프 6개
  (회색 녹화된 명령 · 파랑 예측 첫 스텝 · 주황 현재 프레임에서 예측한 앞으로 1초)
- 키: `space` 재생 · `a/d` 프레임 · `[ ]` 에피소드 · 그래프 클릭/드래그 = 이동 · `q` 종료 (학습 중이면 저장 후 종료)

속도 (4코어 CPU, 스레드 4): batch 32 약 0.6 s/스텝 → 3000 스텝 약 30분. 시뮬 80에피소드(2만 프레임) 메모리 약 1.5 GB.
여기서 보는 오차는 **녹화된 상태를 그대로 넣었을 때**의 예측 오차(오프라인)라, 실제 성공률은 시뮬/로봇에서 정책을 돌려 봐야 안다.

## 모방학습 (LeRobot ACT, GPU, 대상 색 입력)
```bash
python3 -m venv ~/omx_color_sort_ws/.venv_lerobot && ~/omx_color_sort_ws/.venv_lerobot/bin/pip install lerobot==0.7.0   # 처음 한 번
~/omx_color_sort_ws/.venv_lerobot/bin/python scripts/to_lerobot.py --src ~/omx_color_sort_ws/datasets/block_sort_real_v4 --color-cond
DATASET=block_sort_real_v4_color scripts/train_lerobot.sh      # → models/lerobot_act_<날짜>_<데이터셋>/checkpoints/<스텝>/
```
- `to_lerobot.py`: HDF5 → LeRobot 데이터셋 (`datasets/lerobot/<이름>`). `--color-cond` = `observation.state`에 대상 색 원-핫 4칸 추가(6+4),
  `--min-motion 0.2`(기본) = 팔이 0.2 rad도 안 움직인 에피소드(실수 저장)는 뺌. 원본 HDF5는 읽기만 함
- `train_lerobot.sh`: 원본 ACT (ResNet18), batch 8, 40k 스텝, 5k마다 저장. RTX 4050 Laptop 6 GB에서 약 4–6.7 스텝/s

**데이터를 더 모으면?** 같은 조건(같은 상자·카메라 배치, 접힌 자세 시작)으로 같은 폴더(v4)에 이어서 녹화 →
`check_dataset.py`로 검사 → **전체를 다시 변환**(`--color-cond --overwrite`) → **처음부터 다시 학습**이 기본.
- 새 데이터만으로 이어서 학습하면 예전 데이터를 잊고(망각), 정규화 통계(평균·표준편차)도 학습 시작 때 데이터로 고정됨
- 시간을 줄이려면 마지막 체크포인트에서 **전체 데이터로** 짧게(10–20k 스텝) 이어서 학습해도 되지만, 비교 실험은 처음부터가 깔끔
- v3은 섞지 않음: 카운트다운 때문에 100개 모두 팔이 이미 움직이는 중에 시작(접힌 자세에서 0.8–2.2 rad),
  상자 위치도 v4와 약 1.5 cm 다름
- 학습 venv(`.venv_lerobot`, numpy 2·CUDA torch)는 UI venv와 따로 둠 → 실행 때는 `lerobot_infer_server.py`를 자식 프로세스로 띄워
  표준 입출력으로 원시 바이트만 주고받음 (`lerobot_policy.py`)

### 다른 PC(현장 노트북)에서 실행
처음 실행하는 사람용 단계별 안내: [docs/RUN_ON_LAB_PC.md](../../../Docs/sungyong/block_sort/RUN_ON_LAB_PC.md)

같은 코드(이 저장소 최신)가 `~/omx_color_sort_ws`에 있으면 **모델 묶음만 옮기면 된다** — 학습 데이터 HDF5(수십 GB)는 필요 없음.
```bash
# 학습 PC
~/omx_color_sort_ws/.venv/bin/python scripts/export_model.py <실행 이름> --steps 20000 40000   # → ~/omx_color_sort_ws/export/<실행 이름>.tar.gz
# 현장 PC
tar -xzf <실행 이름>.tar.gz -C ~/omx_color_sort_ws       # → models/<실행 이름>/ → policy_run.py 목록에 나옴
```
- 묶음 = `checkpoints/<스텝>/pretrained_model`(스텝당 약 200 MB) + `runtime_meta.json`(명령 범위·시작 자세·녹화 모드).
  이어 학습용 `training_state`(약 400 MB)는 뺌
- `runtime_meta.json`이 없으면 실행 UI가 HDF5에서 안전장치 통계를 계산하는데, HDF5도 없으면 **범위 검사가 꺼지고
  시작 자세가 똑바로 선 홈 자세가 됨** → 꼭 이 스크립트로 옮길 것 (모델을 학습 PC에서 한 번 열면 자동으로 만들어짐)
- 추론 서버는 ImageNet 백본 가중치를 받지 않음 (학습된 가중치로 덮어쓰므로 불필요) → 인터넷 없이 실행
- 현장 PC에 필요한 것: ROS 2 Jazzy, `.venv`(UI), `.venv_lerobot`(lerobot 0.7.0), 같은 USB 카메라(by-id 이름),
  그리고 **녹화 때와 같은 카메라·상자·작업대 배치** (가장 중요)
- 추론 시간(v4 모델): RTX 4050 약 14 ms, CPU 약 80 ms → GPU가 없으면 시간 앙상블(매 프레임 추론, 33 ms 안에 끝나야 함) 대신
  **덩어리 실행** 방식을 쓸 것

## 정책 실행 (policy_run.py)
```bash
# 터미널 1: 팔로워 (follower.launch.py면 리더를 켜 둬도 됨, 원본 launch면 리더 끄기)
ros2 launch ~/omx_color_sort_ws/src/omx_block_sort/launch/follower.launch.py port_name:=/dev/ttyACM1
# 터미널 2
source /opt/ros/jazzy/setup.bash
~/omx_color_sort_ws/.venv/bin/python scripts/policy_run.py [--model @10000] [--start data|home]   # 시뮬: --sim
```
- 모델 목록: `models/act_*` (경량 ACT) + `models/lerobot_act_*/checkpoints/<스텝>` (LeRobot, 이름 `<실행>@<스텝>`)
- **대상 색**: 색 입력이 있는 모델(state 10칸)은 패널 색 버튼 / `1`–`4`로 색을 골라야 실행됨 (없는 모델은 안내 표시)
- `--start data`(기본) = 시연 첫 프레임 평균 자세, `home` = 똑바로 선 홈 자세
- 명령은 `/leader/joint_trajectory`로 30 Hz (녹화 때 리더 명령과 같은 자리), 영상은 녹화와 같게 320×240으로 줄여 입력
- 안전: 속도 제한(기본 1.0 rad/s), 학습 데이터 명령 범위 밖 차단, 팔 추종 오차 0.4 rad 1초 → 멈춤, 신호 끊김 → 멈춤,
  시작 자세(시연 첫 프레임 평균) 근처에서만 실행, 같은 토픽에 다른 발행자(리더)가 있으면 실행 안 함
- 키: `r` 실행 · `space` 정지 · `h` 시작 자세로 · `y` 성공 · `f` 실패 · `x` 판정 안 함 · `[ ]` 모델 · `v` 말하기 · `q` 종료
- 실행 방식: 시간 앙상블(매 프레임 추론, 추론 약 15 ms) / 덩어리 N프레임씩
- 그리퍼(설정 ◀▶): **보조 (벌림·놓기)**(실제 기본) = 시작 자세에서 0.45로 벌린 채 출발 → 모델 명령이 벌림(>0.25)을 지나 닫힘(<0.1)이 되면 잡기 → 쥔 채로 대상 색 상자에 놓던 자세(`config/release_poses_lab.json`, 관절1–4) 근처에서 모델이 놓으려 하거나 0.5초 머물면 확실히 벌림 / 모델대로 (`--no-grip-open`). 상자 위치가 바뀌면 놓는 자세를 다시 뽑아야 함 (ISSUES #16)
- 결과: `models/<모델>/eval.csv` (실제·시뮬 따로 집계), "실행 녹화" 켜면 `rollouts/<모델>/<real|sim>/`
- 시뮬은 자동 판정(대상 블럭이 상자 안 + 홈 복귀 0.5초) + 자동 반복 평가
- 덩어리 실행은 다음 덩어리를 다른 스레드에서 미리 추론 → 추론이 느린 모델(SmolVLA 약 0.46초)도 끊기지 않음

### 말로 실행 (다시 학습 없음)
**마이크로 말하기**: 화면에서 `v`(또는 "말하기" 버튼) → "빨강 옮겨줘" → 말이 끝나고 0.8초 조용하면 자동으로 끝
(`v`를 다시 눌러도 끝) → 약 1초 뒤 글자로 바뀌어 아래 표대로 처리. 끝나면 다시 `v` → "파랑 옮겨줘" …
- `omx_block_sort/voice.py`: `arecord` 녹음 + faster-whisper `small` (CPU int8, 한국어). 처음 한 번 인터넷 필요
  (`.venv/bin/pip install faster-whisper`, 모델 약 0.5 GB → `~/.cache/huggingface`)
- 화면에 듣는 중(빨강)·소리 크기 막대·알아들은 글자가 보임. 말소리가 4초 안에 없으면 취소
- **마이크 음소거**면 "마이크 소리 0" 표시 → `wpctl set-mute @DEFAULT_SOURCE@ 0` (또는 노트북 마이크 키).
  USB 마이크 등 다른 장치: `--mic plughw:<카드>,<장치>` (`arecord -l`로 확인). 끄기: `--no-voice`
- 시험(합성 음성 7문장 + 잡음): 7/7 맞음, 잡음 섞인 "빨강 옮겨줘"는 "빨간 뭉겨져"(색만 고름, 실행 안 함).
  무음·잡음만 넣으면 아무것도 안 알아들음 — 힌트 문장(initial_prompt)을 넣으면 무음에서 "실패."를 지어내서 뺌 (ISSUES #11)

**글로 입력**: policy_run.py를 띄운 **터미널에 지시를 입력하고 Enter** (한글 입력은 터미널에서 됨), 또는 다른 터미널에서 토픽으로:
```bash
ros2 topic pub --once /block_sort/command std_msgs/msg/String "{data: '파란 블럭 옮겨'}"
```
| 말 | 동작 |
|---|---|
| "빨간 블럭 넣어줘", "put the red block in the box" | 대상 색 빨강 → 시작 자세가 아니면 먼저 이동 → 자동 실행 |
| "파랑" | 색만 고름 |
| "멈춰", "정지", "stop" | 정지 |
| "처음 자세", "home" | 시작 자세로 |
| "성공" / "실패" | 결과 기록 |
- `omx_block_sort/command.py`가 말에서 색·동작만 뽑음. ACT는 그 색을 원-핫으로, SmolVLA는 학습과 같은 문장("Put the red block in the red box")으로 받음
- 화면 오른쪽에 마지막 지시("말: …")와 SmolVLA에 들어가는 문장이 보임

### SmolVLA (문장으로 지시받는 VLA)
`POLICY=smolvla scripts/train_lerobot.sh` — 미리 학습된 `lerobot/smolvla_base`를 우리 녹화 + 문장으로 이어 학습.
처음 실행 때 `.venv_lerobot/bin/pip install "lerobot[smolvla]==0.7.0"` + 인터넷(모델 내려받기). 자세한 내용 [docs/SMOLVLA.md](../../../Docs/sungyong/block_sort/SMOLVLA.md)
- ⚠ 시뮬 데이터로만 학습한 모델은 실제 영상에서 동작 보장 없음 → 실제 시연(real_view.py) 수집 후 학습 권장

## 캘리브레이션이 필요한가?
| 항목 | 시뮬(지금) | 실제 로봇 | 비고 |
|---|---|---|---|
| 리더 관절 영점 | **권장** | **필요** | 리더와 팔로워의 0점이 다르면 같은 손동작이 다른 자세가 됨. ROBOTIS 기본 오프셋은 0이라 공장 상태면 작음 → 캘리브레이션 탭에서 확인 |
| 리더 그리퍼 범위 | **필요** | **필요** | 트리거 놓음/당김 값을 팔로워 열림/닫힘에 맞춤 |
| 카메라 내부 파라미터 | 불필요 (시뮬은 정확) | RealSense는 공장 보정, 손목 USB 카메라는 체커보드 보정 권장 | 모방학습(ACT)만 쓰면 필수는 아님 |
| 카메라 외부 파라미터 (카메라↔로봇) | 불필요 | 깊이로 블럭 좌표를 계산(고전 비전)할 때만 필요 | ACT만 쓰면 **카메라 위치를 수집·실행 때 똑같이 고정**하는 게 핵심 |
| 작업대·상자 위치 | 불필요 | 고정 지그/테이프로 위치 고정 권장 | |

실제 로봇 연결 단계에서 카메라 캘리브레이션 탭(체커보드·ArUco)을 추가할 예정.

## 데이터 형식 (ACT/ALOHA HDF5)
```
episode_XXXX.hdf5
  /observations/qpos          (T, 6) float32
  /observations/qvel          (T, 6) float32
  /observations/images/<cam>  (T, H, W, 3) uint8, gzip      (top, wrist)
  /observations/images/top_depth (T, H, W) uint16 mm, gzip  (0 = 무효, 범위 0.1–1.5 m)
  /action                     (T, 6) float32
  attrs: sim, seed, success, success_mask, colors, fps, cameras, source(scripted_expert|leader_teleop),
         mode(full|block), target_color(block 모드), block_init(4×4: x, y, 0, yaw — 시작 시점, COLOR_NAMES 순)
```
에피소드 하나 = 블럭 4개 전부 정리 (자동 시연 기준 약 25–33초, 760–990 스텝).
실패 에피소드는 기본으로 버림 (`--keep-failed`로 보존).

## 검증 결과
- 스크립트 전문가 (작은 상자 7 cm): 10/10 에피소드, 블럭 40/40 성공
- 스크립트 전문가 (상자 12.4 cm + 깊이 카메라): 8/8 에피소드, 블럭 32/32 성공
- 배치 변경 (상자 7×7×3 cm 2×2 오른쪽, 블럭 왼쪽): 40/40 에피소드, 블럭 160/160 성공
- 상자를 키운 뒤 일부 배치에서 벌린 손가락이 상자 벽에 걸림 → 그리퍼 벌림 0.6→0.4, 블럭을 상자에서 5 cm 이상 떨어뜨려 배치 → 40/40 에피소드, 블럭 160/160 성공
- 가짜 리더 → ROS 토픽 → teleop 녹화: 실시간 962 스텝, 블럭 4/4 성공

## 성능 메모 (Intel 내장 GPU)
그림자 렌더가 프레임당 20 ms 이상 → 그림자·반사·MSAA 끔 (카메라 2대 29 → 5.5 ms).
teleop 루프: 물리+녹화 렌더 약 17 ms + UI 약 16 ms (UI는 15 Hz로 갱신) → 30 Hz 실시간 유지.
한글 텍스트는 글자 마스크를 캐시 (캐시 전 57 ms → 16 ms).
화면 헤더의 `loop` 값이 33 ms를 넘으면 `--no-viewer`로 3D 창을 끄면 된다.

## 진행 기록
- 2026-12-03: MuJoCo 씬·IK 전문가·HDF5 수집 → 실제 블럭 치수 → RGB-D·카메라 UI → 리더 텔레오퍼레이션(가짜 리더로 검증)
  → 3화면 UI·수동 조작·리더 캘리브레이션 → 상자 7×7×3 cm 2×2 배치·전개도 → 녹화 탭·확인 도구
  → 블럭 1개 단위 녹화·자동 저장·커버리지 히트맵 → 실수 저장 방지
- 2026-12-05: 실제 로봇 보기·녹화 (리더→팔로워, 상단·손목 카메라) → 모방학습 UI (경량 ACT 학습·예측 확인)
  → 정책 실행 UI (실제/시뮬, 안전 제한) → 실제 녹화 색별 수집·녹화 버튼·팔로워 속도 조절(follower.launch.py 중계)
  → **실제 시연 20개 수집** (색별 5개, 모두 성공, 총 7.5분 · 에피소드당 16–30초)
  → 실제 데이터로 첫 학습 `act_1205_1032_real20`: 3000스텝 20분, 검증 L1 0.222 → 최저 0.175 (2250스텝, 이후 0.18 근처 정체)
  → 정책 실행 UI로 실제 로봇 실행 준비까지 (실행 시험은 아직)
- 2026-12-07: LeRobot 원본 ACT(GPU) 학습·실행 연결 → v3(색 순서 고정 빨→노→파→초) 20k 모델 실물 7회 모두 실패
  (원인: 색 입력 없음 + 순서 고정이라 대상이 모호, 카운트다운 때문에 시연 앞 1–3초 빠짐 → 시작 자세가 학습 분포 밖)
  → 녹화 수정: 대상 색 무작위, 카운트다운 제거, 접힌 자세에서만 시작, 저장마다 팀 양식 Excel(부하·전류 포함)
  → v4 재녹화 108개 → 색 입력 ACT 학습 시작 (`lerobot_act_1207_2153_block_sort_real_v4_color`), 학습 중 v4 추가 녹화 계속
- 2026-12-08: v3·v4 전체 검사(`check_dataset.py`): v4 160개 모두 접힌 자세에서 시작, **잡은 색·놓은 상자 모두 대상 색과 일치**,
  실패 저장 0. 사소한 것: 움직임 없음 1개(0009, 변환 때 자동 제외), 접힌 자세로 덜 돌아온 채 저장 6개(0.35–0.85 rad),
  다시 잡기 1개(0068, 복구 성공). 프레임 빠짐(평균 8.5%)은 Excel 보고서 스레드 때문 → 별도 프로세스로 수정
  → 12.7k 스텝에서 멈춘 v4 학습 대신 **v4 160개(159개 사용) 전체 다시 변환·처음부터 40k 학습**
  → 현장 노트북 실행 준비: 안전장치 통계를 모델 폴더(`runtime_meta.json`)에 저장, 추론 서버가 백본을 인터넷에서 받지 않게,
  `export_model.py` (HOME을 바꿔 HDF5·캐시 없는 PC를 흉내 낸 시험에서 예측값이 학습 PC와 같음 확인)
  → 학습 완료 `lerobot_act_1208_1003_block_sort_real_v4_color` (40k, 1시간 37분, 6.9 스텝/s, GPU):
  학습 손실 4k 0.53 → 20k 0.14 → 36k 0.11 (검증 분할 없음 — 실제 성능은 실물 실행으로 판단)
  → 20k·40k를 `export/lerobot_act_1208_1003_block_sort_real_v4_color.tar.gz`(383 MB)로 내보냄
  → 실제 녹화 시뮬 재생 `replay_real_in_sim.py`: 장면 복원(호모그래피 4.3 mm) + 관절2 보정 +0.08 rad → 시뮬 성공 127/159
  → 학습→실물 실행 명령어 모음 `docs/TRAIN_AND_RUN.md`
  → **강의장 시험: 색을 골라도 그 색으로 가지 않음** → 원인 분석·조치 기록 [`docs/ISSUES.md`](../../../Docs/sungyong/block_sort/ISSUES.md)
  - `color_check.py`(같은 장면에 색만 바꿔 넣기): v4_color@40000 지시한 색으로 35%(무작위 32%), 색 바꿔도 도착 지점 0.9 cm 차이
    → 색 입력을 무시하고 장면을 외움. 녹화 방식(넣은 블럭은 상자에 둠 → 장면당 정답 1개, 1개 남은 녹화 25%)이 원인
  - 강의장 영상: 밝기 1.6배, 상자 약 2 cm 밀림, 리더 그리퍼를 벌린 채 시작 → 강의장 장면에서 모든 색에 초록으로 감
  - 1단계(내 노트북): 대상 색 강조 `highlight.py`(고른 색만 컬러) + 밝기 보강 `AUG=1`로 v4 재학습 (`…v4_color_hl_aug`)
  - 2단계(강의장): `real_view.py --layout-mode` 배치 모드로 재녹화 (같은 배치에서 4색, 매번 블럭을 원래 자리로)
  - 리더마다 그리퍼 범위가 달라 강의장 녹화가 "잡기/놓기 없음"으로 나오던 검사 수정 (`grasp_events`)
  - 배치별 요약(`check_dataset.py`) + 4색 다 있는 배치만 변환(`to_lerobot.py --full-layouts`, `layouts.py`)
  → 12-09 색 강조 모델 40k 완료 (15k에서 `--resume`으로 이어 학습, loss 0.118). color_check (학습 장면 159개 / 강의장 장면 5개):
  20k 81% / 86%, **30k 82% / 95%**, 40k 79% / 86% (예전 35% / 38%), 색 바꿨을 때 도착 지점 5.4–6.1 cm 차이
  → loss는 계속 내려가도 색 맞히기는 20k 이후 그대로 → 30k 권장, 30k·40k를 `export/lerobot_act_1208_2202_block_sort_real_v4_color_hl_aug.tar.gz`(383 MB)로 내보냄
  → v3 확인: 상자 고정(놓은 위치 표준편차 0.8 cm, v4와 1.4–1.9 cm 차이), 블럭은 색마다 거의 같은 2×2 자리(빨강 왼쪽 위·파랑 오른쪽 위·
  노랑 왼쪽 아래·초록 오른쪽 아래, 잡은 위치 표준편차 2 cm, v4는 4 cm) → 색↔위치 지름길이 있음. 그래도 데이터 양을 늘리는 실험으로
  `to_lerobot.py --src v4 v3`(여러 폴더 합치기, 시작 자세 기준은 첫 폴더만) → `block_sort_real_v4_v3_color_hl` 259개 변환
  → `swap_check.py`(두 블럭 색만 바꾸기): 예전 v4_color 위치를 따라감 94% · 색 강조 모델 색을 따라감 77%
  → v4+v3 259개 40k 학습: 학습 장면 82–83%, 강의장 90–95%, 색 따라감 76–77% — v4만과 같아서 v3는 쓰지 않음
- 2026-12-11: 강의장 녹화 v5 145개 받음 → 검사: 0000–0026은 예전 방식(블럭을 상자에 둔 채 / 1개만) → 0027–0144 중 111개 사용,
  상자 위치가 v4와 4–5 cm 다름 → v5 카메라 보정 따로 ([ISSUES.md](../../../Docs/sungyong/block_sort/ISSUES.md) #7)
  → `to_lerobot.py --episodes/--exclude`, 학습에 안 쓴 강의장 장면 24개 시험 세트(`block_sort_lab_holdout`, `eval_holdout.sh`):
  지금 강의장 모델 v4_color_hl_aug@30000 고른 색 94% · 색 따라감 89%
  → ACT v5(80k)·v5+v4(100k) 학습 + 저장본마다 자동 채점·점수 안 오르면 멈춤(`early_stop_watch.py`), v5 25k까지 83점(오르는 중)
  → **말로 실행**(`command.py`, 터미널 입력·`/block_sort/command` 토픽) + **SmolVLA** 학습·실행 지원(문장 전달, 예측 100프레임,
  덩어리 미리 추론), SmolVLA v5+v4 60k는 ACT 학습 뒤 밤새 → 12-12 이 노트북을 강의장에 가져가 실물 비교
  → 발표 자료에 VLA 2장 추가
  → 결과: v5만 최고 25k 83점 (40k 자동 멈춤), **v5+v4 10k·30k 91.5점** = v4 모델과 같음 (50k 자동 멈춤) → 시연 모델 v5+v4@30000
  → **말하기(v)**: 마이크 → faster-whisper(CPU) → 말로 실행 (`voice.py`), 무음·잡음에서 지어내기 막음 (ISSUES #11)
  → SmolVLA: 학습 장면에서는 문장대로 75%, 처음 보는 장면에서는 무작위 수준 (ISSUES #12) → **시연은 ACT + 말하기**, SmolVLA는 비교 결과로
  → 발표용 정리 [docs/PPT_RESULTS.md](../../../Docs/sungyong/block_sort/PPT_RESULTS.md), 내일 시험 목록 [docs/LAB_TEST_1212.md](../../../Docs/sungyong/block_sort/LAB_TEST_1212.md)
  → 발표 자료: 팀 발표에 VLA·문제점·최종 구성 4장, 개인 발표 16장(개요 → 문제·개선 → VLA 비교 → 최종 구성) 따로 만듦 (저장소 밖)
- 2026-12-12: 최종 ACT·SmolVLA에 안 쓴 데이터(v3, 시험 세트, 예전 변환 6개, 17 GB)를 `~/logan_Study/omx_datasets_archive/`로 옮김 — 시험 세트 채점(`eval_holdout.sh`)은 거기서 다시 가져와야 함
- 2026-12-12: SmolVLA 55k까지 점수 22–25 · 색 따라감 0%로 그대로 → **56k에서 학습 그만둠** (최고 20k 34.5점, ACT 91.5점)
- 2026-12-12: `~/omx_color_sort_ws` 고정 경로 없앰 → `paths.py`가 코드 위치에서 작업 폴더를 찾음 (팀 저장소 `block_sort/`에 받아도 그대로 동작)

## 다음 할 일
- [x] 상단 깊이(RGB-D) 카메라
- [x] 카메라 상태 UI
- [x] 상자 치수 7×7×3 cm 반영, 전개도 PDF
- [x] 리더 팔(OMX-L)로 시뮬 팔로워 조종 → 사람 시연 수집 (가짜 리더로 검증, 실제 리더 연결 시험 필요)
- [x] 3화면 UI + 수동 조작 패널 + 리더 캘리브레이션 탭
- [x] 녹화 탭(카운트다운·저장·버리기·자동 새 배치) + 녹화 확인 도구
- [x] 블럭 1개 단위 녹화 + 자동 저장(넣고 홈 복귀) + 커버리지 히트맵·빈 곳 우선 배치
  (가짜 리더 시험: 4개 모드 1에피소드 4/4, 1개 모드 4에피소드 모두 성공)
- [x] 실제 리더 연결 · 실제 로봇 녹화 (상단·손목 카메라 30fps, 리더→속도 제한→팔로워 중계)
- [x] 실제 OMX-L 리더 시연 수집 (색별 블럭 1개 모드, 1차 20개)
- [x] 실제 데이터로 경량 ACT 1차 학습 (`act_1205_1032_real20`)
- [x] 정책 실행 UI (`policy_run.py`): 실제/시뮬, 속도·범위·추종 오차 안전장치, 성공/실패 기록(eval.csv)
- [x] 실제 시연 추가 수집 (v3 색 순서 고정, v4 대상 색 무작위 108개+)
- [x] 모델에 대상 색 입력 추가 (`to_lerobot.py --color-cond`, 정책 실행 UI 색 버튼)
- [x] v4 160개 모델(`lerobot_act_1208_1003_…`) 강의장 실행 → 색 입력 무시 확인 ([ISSUES.md](../../../Docs/sungyong/block_sort/ISSUES.md) #1)
- [x] 색 강조 모델(`lerobot_act_1208_2202_…v4_color_hl_aug`) 40k 학습 → color_check 30k 82%/95% → 30k·40k 내보내기
- [x] v4+v3 학습(`lerobot_act_1209_2142_…v4_v3_color_hl_aug`) → 82–83% / 90–95% / 색 따라감 76–77%, v4만과 같음 → v3 안 씀
- [ ] 상자를 보고 넣는지, 위치를 외웠는지 시험 (상단 영상에서 상자만 옮겨 넣어 보기 / 실물에서 상자 2–3 cm 옮기기).
  외웠다면 강의장 녹화에서 배치마다 상자 위치도 바꾸기
- [x] 강의장 배치 모드 재녹화 받음(v5 145개 → 111개 사용) → v5 / v5+v4 학습 (12-11)
- [ ] **12-12 강의장 실물 시험** (이 노트북, [LAB_TEST_1212.md](../../../Docs/sungyong/block_sort/LAB_TEST_1212.md)): v5+v4@30000 + 말하기, 색별 5회, 파랑·초록만 남은 경우, 시간 남으면 v4@30000·SmolVLA 비교
- [ ] 강의장 노트북 CPU 추론 설정 변경·보정 수정(`lab_fix.patch`) 받아서 반영 ([ISSUES.md](../../../Docs/sungyong/block_sort/ISSUES.md) #5)
- [x] v4 추가 녹화분까지 다시 변환(`--color-cond --overwrite`)·재학습 (12-08 시작)
- [ ] 시뮬 정책 평가: `policy_run.py --sim` 자동 반복 (자동 반복 2회차 시작 확인 필요) → 25/50/100개 비교
- [ ] 리더 캘리브레이션 탭으로 영점·그리퍼 보정 (시뮬 teleop용)
- [ ] 카메라 캘리브레이션 탭 (고전 비전 방식과 비교할 때)
- [ ] 시뮬 자동 시연 200개(`--per-block`) → LeRobot 데이터셋 변환 + 원본 ACT와 비교
- [ ] 상자 실물 제작 (`docs/box_net_A4_4boxes.pdf`)
