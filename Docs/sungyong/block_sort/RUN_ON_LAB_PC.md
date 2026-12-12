# 강의장 OMX 노트북에서 학습된 모델 실행하기

처음 실행하는 사람을 위한 안내입니다.

> **2026-12-09 업데이트**
> - 예전 모델(`…v4_color`)은 색을 무시하고 위치만 보고 움직였습니다. 원인과 조치는 [ISSUES.md](ISSUES.md)에 있습니다.
> - 새 모델 **색 강조 모델(`…v4_color_hl_aug`)** 로 바꿨습니다. 시험에서 고른 색으로 가는 비율이 82%(예전 35%)이고, 강의장 장면에서는 95%입니다.
> - 기본은 **30k**, 비교용으로 40k도 들어 있습니다.
> - **강의장에서 데이터를 다시 모읍니다** (같은 배치에서 4색, 매번 블럭을 원래 자리로) → [DATA_COLLECTION.md](DATA_COLLECTION.md) "5-1. 배치 모드"
> - 먼저 `cd ~/omx_color_sort_ws && git pull`로 최신 코드를 받으세요.
대상: Ubuntu 24.04 + ROS 2 Jazzy + ROBOTIS `~/omx_ws`(open_manipulator)가 이미 설치되어 있고 실물 OMX-F와 연결된 노트북.

## 받아야 할 것 2가지
1. **코드**: 이 저장소 (`git clone`)
2. **학습된 모델 파일**: `lerobot_act_1208_2202_block_sort_real_v4_color_hl_aug.tar.gz` (383 MB)
   - 용량이 커서 Git에는 없습니다. 저장소 주인에게 USB나 드라이브로 받으세요.
   - 안에 들어 있는 것: 30k·40k 스텝 모델 2개와 안전장치 설정(`runtime_meta.json`)

## 1. 준비 (처음 한 번, 인터넷 필요)
```bash
git clone https://github.com/ddoyo88/omx_color_sort_ws.git ~/omx_color_sort_ws   # 위치는 꼭 ~/omx_color_sort_ws
cd ~/omx_color_sort_ws
python3 -m venv .venv && .venv/bin/pip install -r src/omx_block_sort/requirements.txt pillow
.venv/bin/pip install torch --index-url https://download.pytorch.org/whl/cpu
python3 -m venv .venv_lerobot && .venv_lerobot/bin/pip install lerobot==0.7.0     # 용량이 커서 오래 걸림
sudo apt install fonts-noto-cjk ros-jazzy-rmw-cyclonedds-cpp                     # 한글 글꼴, ROS 통신(CycloneDDS)
```
모델 파일을 **`~/Downloads`(다운로드 폴더)에 넣은 뒤** 아래를 붙여 넣습니다 (다른 곳에 뒀다면 `~/Downloads`만 바꾸기):
```bash
tar -xzf ~/Downloads/lerobot_act_1208_2202_block_sort_real_v4_color_hl_aug.tar.gz -C ~/omx_color_sort_ws
ls ~/omx_color_sort_ws/models/lerobot_act_1208_2202_block_sort_real_v4_color_hl_aug/checkpoints   # 030000 040000 이 보이면 OK
```
압축 안의 내용이 `~/omx_color_sort_ws/models/` 아래로 풀립니다. tar.gz 파일은 그 자리에 남고, 풀고 나면 지워도 됩니다.
이미 클론해 둔 경우에는 `cd ~/omx_color_sort_ws && git pull`로 최신 코드를 받으세요.
옛 코드로 실행하면 안전장치가 꺼지고, 인터넷이 없을 때 실행이 실패합니다.

## 2. 장비 확인
- 상단 카메라 **SNAP U2**, 손목 카메라 **Innomaker U20CAM**을 연결합니다. `ls /dev/v4l/by-id/`에 두 카메라가 보여야 합니다.
- **카메라 위치·각도, 상자 배치, 작업대 위치를 녹화 때와 같게** 둡니다. 모델은 영상으로 위치를 판단하기 때문에 이게 가장 중요합니다.
- 팔로워 USB 포트는 `ls -l /dev/serial/by-id/`로 확인합니다. 팔로워 모터 ID는 11–16입니다.
- 포트 권한 오류가 나면 `sudo usermod -aG dialout $USER`를 실행한 뒤 다시 로그인합니다.

## 3. 실행
**모든 터미널에서 먼저 `source ~/omx_color_sort_ws/src/omx_block_sort/scripts/ros_env.sh`** — ROS 기본 설정 + `~/omx_ws` + 같은 도메인(37)·같은 통신 방식(CycloneDDS, 이 PC 안에서만)을 맞춤.
팔로워와 실행 화면이 서로 보이려면 둘 다 이걸로 시작해야 하고, 개인 DDS 설정(`CYCLONEDDS_URI`)이 있으면 노드 생성이 실패할 수 있어 이 스크립트가 끔.
터미널 1 — 팔로워 (포트는 2단계에서 확인한 것으로):
```bash
source ~/omx_color_sort_ws/src/omx_block_sort/scripts/ros_env.sh
ros2 launch ~/omx_color_sort_ws/src/omx_block_sort/launch/follower.launch.py port_name:=/dev/ttyACM0
```
터미널 2 — 정책 실행 화면:
```bash
source ~/omx_color_sort_ws/src/omx_block_sort/scripts/ros_env.sh
# 30k 모델로 시작 (실행 영상도 녹화). 40k로 하려면 v4_color_hl_aug@40000
~/omx_color_sort_ws/.venv/bin/python ~/omx_color_sort_ws/src/omx_block_sort/scripts/policy_run.py --model v4_color_hl_aug@30000 --record
```
화면 위쪽 모델 이름이 `lerobot_act_1208_2202_block_sort_real_v4_color_hl_aug@30000`인지 확인하세요.
(예전 `lerobot_act_1208_1003_block_sort_real_v4_color`도 풀어 두었다면 `[` `]`로 바꿀 때 섞여 보이니 이름 끝 `_hl_aug`를 확인하세요.)

## 4. 조작
| 키 | 동작 |
|---|---|
| `[` `]` | 모델 바꾸기 — `…v4_color_hl_aug@30000`, `…v4_color_hl_aug@40000` |
| `1` `2` `3` `4` | 대상 색: 빨강 · 노랑 · 파랑 · 초록 (고르지 않으면 실행 안 됨) |
| `h` | 시작 자세(접힌 자세)로 이동 |
| `r` | 실행 |
| `space` | **정지** (위험하면 바로) |
| `y` / `f` / `x` | 성공 / 실패 / 판정 안 함으로 기록 |
| `q` | 종료 |

순서: (모델 확인) → 색 선택 → **`h`(항상)** → `r` → 끝나면 `y` 또는 `f`

- `h`는 학습 데이터의 시작 자세(그리퍼 닫힘)로 맞춥니다. 강의장 리더는 그리퍼를 벌린 채 쉬는 경우가 있어 꼭 `h`부터 누르세요.
- 색 강조 모델(`_hl`)이면 카메라 화면에 **"모델이 보는 영상"**이 나옵니다. 고른 색의 블럭과 상자만 컬러로 보여야 정상입니다.
  블럭이 회색으로 보이면 조명 때문에 색을 못 잡는 것입니다. 너무 밝으면 상단 카메라 밝기를 낮추세요:
  `v4l2-ctl -d /dev/videoN --set-ctrl=brightness=-40`

- 안전장치: 속도 제한, 학습 범위 밖 명령 차단, 팔이 명령을 못 따라가면 멈춤, 접힌 자세 근처에서만 시작합니다.
- 노트북에 NVIDIA GPU가 없으면 화면에서 실행 방식을 **덩어리**로 바꿉니다. CPU는 추론 한 번에 약 80 ms가 걸려서 매 프레임 추론(앙상블)을 따라가지 못합니다.
- 화면의 "실행 녹화"를 켜면 영상이 `~/omx_color_sort_ws/rollouts/`에 남습니다.

## 5. 결과 전달
30k·40k 모델을 **색별로 5회씩** 실행하고, 실패했다면 어떤 실패인지 적어 주세요:
- 다른 색 블럭으로 감
- 맞는 블럭으로 갔지만 빗나감(몇 cm)
- 잡았다가 떨어뜨림
- 머뭇거림·떨림·멈춤

전달할 파일: `~/omx_color_sort_ws/models/lerobot_act_1208_2202_block_sort_real_v4_color_hl_aug/checkpoints/*/pretrained_model/eval.csv`
(실행 녹화를 켰다면 `~/omx_color_sort_ws/rollouts/`도)

## 문제가 생기면
| 증상 | 확인 |
|---|---|
| 모델 목록이 비어 있음 | 압축을 `~/omx_color_sort_ws`에 풀었는지 (`models/` 폴더가 생겨야 함) |
| "LeRobot 추론 서버 시작 실패" | `.venv_lerobot` 설치 확인: `~/omx_color_sort_ws/.venv_lerobot/bin/python -c "import lerobot"` |
| 카메라가 안 나옴 | `ls /dev/v4l/by-id/`, 다른 프로그램이 카메라를 쓰고 있지 않은지 |
| "error creating node"로 바로 종료 | `source …/scripts/ros_env.sh`로 시작했는지 (`echo $CYCLONEDDS_URI`가 비어 있어야 함), `ros-jazzy-rmw-cyclonedds-cpp` 설치 |
| 화면에 "팔로워 신호 없음" | 팔로워 터미널도 `ros_env.sh`로 시작했는지 (도메인·통신 방식이 같아야 보임) |
| `r`을 눌러도 실행 안 됨 | 색을 골랐는지, 팔이 시작 자세 근처인지(`h`), 터미널 1의 팔로워가 켜져 있는지 |
| 팔로워가 안 움직임 | 터미널 1을 위 `follower.launch.py`로 켰는지 (ROBOTIS 원본 launch를 썼다면 리더 launch를 끄기 — 같은 토픽에 다른 발행자가 있으면 실행 안 됨) |
