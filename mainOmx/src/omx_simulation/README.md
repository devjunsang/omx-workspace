# OMX 양팔 사각 삽입 시뮬레이션

Cyclo 녹화와 LeRobot v3 에피소드를 읽어 기존 ROBOTIS OMX-F MJCF 두 대를 실행하는 MuJoCo 패키지다. State/Action Replay, 캘리브레이션 분석, 오프스크린 MP4, ACT가 같은 모델을 사용한다. CLI는 로봇 제어 서비스와 ROS 노드를 생성하지 않는다. MCAP을 읽을 때만 Jazzy 직렬화 라이브러리를 불러온다.

## 환경

Ubuntu 24.04, Python 3.12, ROS 2 Jazzy에서 확인했다. 검증 환경은 MuJoCo 3.6.0(Apache-2.0), NumPy 1.26.4(BSD-3-Clause), SciPy 1.11.4(BSD-3-Clause), OpenCV 4.x(Apache-2.0), FFmpeg의 libx264 빌드(GPL)와 `ffprobe`를 사용했다. OpenCV는 체커보드 검출 및 영상 디코딩, SciPy는 FK 검증, FFmpeg는 MP4 인코딩을 담당한다. PyArrow는 Parquet을 읽을 때만 필요하다(Apache-2.0). Cyclo Dockerfile의 기존 PyArrow 24.0.0 구성을 재사용할 수 있다. LeRobot 추론은 기존 LeRobot 환경의 Torch, TorchVision 및 ACT 프로세서를 사용한다. 이 패키지의 설치는 호스트·Isaac Sim·Cyclo 의존성을 갱신하지 않는다.

MuJoCo가 없는 호스트는 독립 Python 3.12 환경에 `mujoco==3.6.0`을 설치하고, ROS MCAP을 사용할 경우 Jazzy 설치와 호환되는 Python에서 `source /opt/ros/jazzy/setup.bash`를 실행한다. 이미 PyArrow가 있는 다른 Python은 `--arrow-python`으로 지정할 수 있다. 오프스크린은 `MUJOCO_GL=egl`로 검증했다. 데스크톱 Viewer는 GLFW와 유효한 디스플레이를 사용한다. `colcon build`에서도 설치 가능하며 수동 설치 경로에서 실행할 경우 `--description`으로 ROBOTIS 설명 패키지를 직접 지정할 수 있다.

## 재현 명령

저장소 루트에서 시작한다. 기존 기록은 읽기 전용으로 사용하며 출력 이름은 실행마다 새 경로를 지정한다.

```bash
cd mainOmx/src/omx_simulation
source /opt/ros/jazzy/setup.bash
D=../../data/cyclo/workspace
OUT=../../data/twin_validation
DATASET="$D/lerobot/Task_3_task_sobin_03_MCAP_lerobot_v30"
T99="$D/rosbag2/Task_99_3d_check_MCAP/0"
T99_APPEARANCE="$D/rosbag2/Task_99_3d check_MCAP/0"
EPISODE="$D/rosbag2/Task_3_task_sobin_03_MCAP/0"
mkdir -p "$OUT"

python3 -B -m pytest -q -p no:cacheprovider tests
python3 -B -m omx_simulation fk --urdf "$T99/robot.urdf" \
  --urdf ../open_manipulator/open_manipulator_description/urdf/omx_f/omx_f.urdf \
  --output "$OUT/fk-new.json"
python3 -B -m omx_simulation calibrate "$T99" --stride 10 \
  --output "$OUT/task99-new.json"
MUJOCO_GL=egl python3 -B -m omx_simulation replay --lerobot "$DATASET" --episode 0 \
  --output "$OUT/state-new" \
  --camera wrist_left --camera wrist_right --camera camera3 --camera camera4 \
  --compare configs/comparison_cameras.json --fps 10 --speed 2 --width 320 --height 240
MUJOCO_GL=egl python3 -B -m omx_simulation replay --mcap "$EPISODE" --mode action \
  --output "$OUT/action-new" --fps 10 --speed 2
python3 -B -m omx_simulation viewer --mcap "$T99" --calibration-scene
MUJOCO_GL=glfw python3 -B -m omx_simulation viewer --mcap "$T99_APPEARANCE"
```

재현 오차 진단은 `python3 -B -m omx_simulation reproduce "$D/rosbag2/<task>/<episode>" --output "$OUT/<new>"`로 실행한다. 카메라 타임스탬프 sidecar를 읽을 PyArrow가 없으면 `--arrow-python` 또는 미리 내보낸 `--camera-timestamps` JSON을 지정한다. 영상 정렬은 `recv_ns`를 사용한다.

관절 원점 확인은 팔별로 진행한다. `python3 -B -m omx_simulation touch-plan --output "$OUT/<new>"`이 양팔의 목표 자세표(CSV·JSON)와 미리보기를 만든다. 이 자세는 공칭 모델 기준의 수동 조작 안내값이며 명령 파일이 아니다. 부품을 치운 매트 위에서 그리퍼를 닫고 Leader로 각 목표에 저속 접근해, 바닥에 가볍게 닿은 상태로 2초 이상 멈춘 녹화를 만든다. 이어서 `python3 -B -m omx_simulation touch-solve "$D/rosbag2/<task>/<episode>" --side right --output "$OUT/<new>.json"`을 실행한다. 결과 JSON은 `reproduce --joint-offsets`에 그대로 지정할 수 있다.

Viewer에서 Space로 정지·재개, 좌우 화살표로 1초 이동, `-`와 `=`로 배속 변경, `R`로 초기화한다. `--clip-s`는 미리보기 길이를 지정한다. 네 시점을 선택하면 개별 MP4와 2×2 합성본이 생성된다. `--compare`는 LeRobot v3의 비디오 오프셋으로 실영상과 가상 영상을 나란히 쓰고 밝기 오차와 SSIM을 계산한다. 원본 해상도와 다른 해상도로 인코딩한 비교는 해당 출력 해상도에서 평가한다.

## MuJoCo Studio

저장소 루트의 터미널에서 시작한다. Studio에는 Ubuntu의 Python Tk(`python3-tk` 3.12, Tk 8.6, Python 및 Tcl/Tk 라이선스)와 데스크톱 디스플레이가 필요하다. 검증 호스트에 이미 설치된 패키지를 사용했다. CLI 경로는 Tk 없이도 실행할 수 있다.

```bash
cd mainOmx/src/omx_simulation
source /opt/ros/jazzy/setup.bash
python3 -B -m omx_simulation studio
```

- **에피소드 재생**에서 MCAP 파일 또는 폴더, LeRobot 데이터셋 폴더 또는 `meta/info.json`을 고른다. 파일 탐색은 `mainOmx/data/cyclo/workspace`에서 시작하며 선택 경로는 그곳을 기준으로 표시된다. MCAP 작업 폴더(예: `rosbag2/Task_5_right_T_MCAP`)를 고르면 **에피소드 번호**에 해당하는 하위 폴더를 재생과 영상 저장에 사용한다. MCAP 파일이나 에피소드 폴더를 직접 고르면 번호 입력을 잠그고, 경로에서 확인되는 번호를 표시한다. LeRobot에서는 데이터셋과 에피소드 번호를 선택한다. **Viewer 열기**는 첫 프레임에서 멈춘 상태로 시작한다. Studio에서 **재생**, **일시정지**, **처음으로**를 사용한다.
- **재생 기준**의 기본값은 **물리 재생 (기록 명령 → 서보 → 접촉)**(`--mode action`)이다. 보정된 서보·관절·접촉 모델로 블록을 실제로 잡고 옮기는 것은 이 모드뿐이다. **측정 자세 표시**(`state`)와 **명령 자세 표시**(`action_qpos`)는 관절 자세만 덮어쓰므로 블록이 움직이지 않는다.
- 창 아래 **블록 위치**는 Viewer, 영상 저장, ACT 추론, 강화학습에 공통으로 적용한다. **1 · 오른팔**은 Task 5 배치를 사용하며 모든 녹화 이름에 적용되는 기본값이다. **2 · 왼팔**은 같은 T 블록 자세를 쓰고 사각 구멍 블록을 Task 6 에피소드 1의 시작 자세로 옮긴다. **3 · 랜덤 (양팔)**은 배치 2를 중심으로 오른팔의 T 블록과 왼팔의 구멍 블록을 축마다 −8, 0, +8 mm 중 하나만큼 옮긴다. 3을 다시 선택하면 새로 추첨한다. 다시 선택하기 전에는 Viewer와 영상 저장에 같은 위치를 적용한다. 이 범위의 접근 자세는 MuJoCo에서 검사했으며 실물 도달 및 파지 성공률은 `UNVERIFIED`다.
- **녹화 에피소드 배치**를 고르면 아래 **녹화 배치 (작업:에피소드)** 칸의 에피소드(예: `Task_7:54`)에서 측정한 시작 블록 자세를 쓴다. `configs/recorded_layouts.json`은 Task 5 에피소드 52개와 Task 6 에피소드 51개의 시작 프레임을 고정 카메라 3·4에서 CAD 실루엣으로 맞춘 뒤 MuJoCo에서 1.5초 정지시킨 자세다. Task 7은 Task 5 에피소드 0–53과 Task 6 에피소드 0–50을 순서대로 이은 데이터셋이라 `Task_7:N`을 해당 에피소드로 바꿔 읽는다. Task 5 에피소드 52·53은 블록이 서로 닿아 있어 제외했다. 구멍이 가려진 구멍 블록의 방향은 판별할 수 없어 개구가 아래를 향한다고 두었다. 값은 `UNVERIFIED`다. CLI는 `--recorded-layout Task_7:54`다.
- CLI의 `viewer`, `replay`, `act`, `rl`에서 `--block-layout 1|2|3`으로 같은 배치를 지정할 수 있다. 배치 3은 실행 로그의 `--layout-seed` 값으로 재현할 수 있다. 기존 `--config` 사용법도 지원한다.
- 리플레이 영상은 **저장할 시점**을 고른 뒤 **영상 저장**을 눌러 MP4 경로를 지정했을 때만 생성한다. 작업대 전체, 상부, 카메라 1–4 개별 화면 또는 4분할을 선택할 수 있다. 선택한 에피소드 전체에 화면의 재생 기준과 배속을 적용한다. 내보내는 동안에도 Viewer는 계속 사용할 수 있다. 기존 파일을 보존하려면 다른 이름으로 저장한다.
- **추론 확인**에서 ACT 체크포인트 또는 워커 설정을 선택하고 **시뮬레이션 길이 (초)**를 지정한다. 기본 10초다. **실시간 MuJoCo Viewer**에서 추론 중인 팔을 볼 수 있다. 추론이 느리면 화면의 경과 시간은 저장 영상보다 길어진다. **중지**하거나 Viewer를 닫으면 완료한 스텝까지 영상과 보고서를 저장한다. 기존 카메라 번호를 사용해 양팔을 로컬 MuJoCo에서 구동한다. 워커 파일은 기존 JSON 인수 배열 형식을 사용한다. Studio에서는 `{checkpoint}`를 호스트 체크포인트 경로로, `{workspace_checkpoint}`를 Cyclo의 `/workspace` 마운트 기준 경로로 치환한다. 실행 환경에 따라 유효한 LeRobot 워커 또는 ACT 패키지가 있는 Python을 사용한다.
- **강화학습**은 선택한 MCAP의 관절 명령을 기준으로 시간 구간별 보정을 탐색한다. 삽입 자세 보상으로 후보를 평가하고 최상위 보정량과 재생 영상을 저장한다. 현재 단계는 시간 기반 잔차 탐색이며, 범용 상태 기반 정책과 실물 전이는 검증 전이다.

기본 결과 경로는 `mainOmx/data/cyclo/simulation_runs`이며 각 실행은 개별 폴더를 사용한다. **영상 열기**로 추론과 학습 결과 MP4를 볼 수 있다. Studio에는 ROS 명령 발행 경로가 없다.

에피소드 재생 또는 추론 실행 중 **카메라 4대**를 누르면 왼손목(1), 오른손목(2), 고정 카메라(3·4)가 2×2 창에 표시된다. 창이 열려 있을 때 최대 초당 5회 갱신하며, ACT에 이미 전달하는 카메라 영상은 다시 렌더링하지 않는다. 재생을 멈추거나 실행이 끝나면 마지막 프레임을 확인할 수 있다.

## ACT와 확장

기존 LeRobot 환경에서 `PYTHONPATH`에 이 패키지의 루트를 추가하고 다음을 실행한다. 예제 체크포인트는 `pretrained_model` 디렉터리다. 오프라인 모드는 저장된 영상을 읽으므로 MuJoCo와 ROS가 필요 없다.

```bash
ACT="$D/model/lerobot/act_bimanual_square_20fps_bs4_amp_60000_20261209_031639/checkpoints/060000/pretrained_model"
PYTHONPATH="$PWD:${PYTHONPATH:-}" HF_HUB_OFFLINE=1 python -B -m omx_simulation.act_offline \
  "$ACT" "$DATASET" --episode 0 --frames 3 --device cpu
MUJOCO_GL=egl HF_HUB_OFFLINE=1 python -B -m omx_simulation act --checkpoint "$ACT" \
  --cameras configs/recorded_cameras.json --hz 20 --frames 3 --initial-dataset "$DATASET" \
  --output "$OUT/act-new.json" \
  --video-output "$OUT/act-new.mp4"
```

두 번째 명령은 MuJoCo와 LeRobot이 같은 환경에 있을 때 실행한다. 분리된 환경에서는 `--checkpoint` 대신 `--worker-command`에 `["/path/to/policy/python", "-m", "omx_simulation.act_worker", "/path/to/pretrained_model"]` 형태의 로컬 JSON argv 파일을 지정한다. 이 경우 호스트는 영상 생성과 물리 계산을 처리하고 워커에는 표준 입출력으로 관측값을 전달한다. 키와 프레임 크기를 체크포인트에서 읽고, 저장된 전·후처리기와 LeRobot의 ACT 큐를 사용한다.

`environment.py`의 `AssemblyEnvironment`는 사용자가 지정한 주기와 평가 함수를 사용해 로봇 관측, 보상·종료 신호, 시뮬레이션 전용 평가값을 전달한다. `residual_action`은 ACT 기본 행동에 관절 공간 보정량을 더한다. Gymnasium 어댑터, 보상 기준 승인, 독립 강화학습과 도메인 무작위화는 후속 단계다.

## 모델과 시간

- 기본 장면과 Task 5 접촉 검증 장면은 공통 `motor_model: omx_f_datasheet`를 사용한다. 시연의 `action` 재생, MuJoCo에서 동작하는 ACT, 강화학습은 같은 모터 한계와 50 ms 시간 기반 위치 프로파일을 적용한다. `state`와 `action_qpos`는 관절 자세를 직접 표시하고, 녹화 영상 기반 ACT 오프라인 평가는 시뮬레이션을 적분하지 않는다. 이전 동역학으로 비교하려면 별도 장면 설정에서 `motor_model`을 `legacy`로 지정한다.
- `scene.py`는 ROBOTIS OMX-F MJCF·메시에서 두 팔을 생성하고 이름을 `left/`, `right/`로 구분한다. 관절은 각 팔의 `joint1..joint5, gripper_joint_1` 순서이며 ROS 토픽 이름은 원본 MCAP 조회에만 사용한다.
- `configs/scene.json`의 World 원점은 작업대 상판 중심이다. +X가 오른쪽, +Y가 팔에서 작업 영역을 향하는 방향, +Z가 위다. 고정 카메라는 World, 손목 카메라는 해당 팔의 `link5`에서 정의한다. `optical_rotation`은 부모 프레임으로 가는 OpenCV 카메라 회전이다. MuJoCo 3.6에서 +Y 위, −Z 시선이며 주점은 이미지 중심에 대한 오프셋으로 변환한다. [MuJoCo 카메라 속성](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-camera)
- 양쪽 손목 카메라 원점은 `follower_06_pan_Revised.stl` 렌즈 앞면의 중심으로, `link5` 기준 (49.654, 0, 35.148) mm다. 화각과 방사 왜곡은 Task_99의 저속 프레임에서 모터 각도와 독립적으로 적합했고, 카메라 방향은 시각을 맞춘 관절각으로 추정했다. 이미지 중심선 기준 왜곡 포함 화각은 Camera 1 약 53.83×40.18°, Camera 2 약 56.39×41.11°다.
- 손목 영상의 Brown–Conrady 왜곡은 오프스크린 Replay 및 ACT 이미지 출력에 적용한다. MuJoCo 데스크톱 Viewer의 기본 카메라 화면은 핀홀 투영이다. 카메라별 녹화 시각 보정량은 비교 영상에만 사용했다.
- 작업대 상판은 680×480 mm다. 베이스 바닥판은 설치 기준 가로 150 mm, 깊이 120 mm, 가장자리 두께 13 mm다. `base_left`와 `base_right`의 `center_xy_m`은 World 기준 바닥판 중심이고, `yaw_offset_rad`는 `yaw_rad`의 설치 방향에 더한다. 현재 중심은 왼쪽 (−205.97, −179.26) mm, 오른쪽 (+205.97, −180.74) mm이며 상대 Yaw는 각각 −0.63°, −0.98°다. Task_99 영상 정합 결과로 실물 설치 치수는 `UNVERIFIED`다.
- 장면은 원본 STL에서 구한 바닥판 중심을 회전시켜 `link0` 원점 오프셋을 보상한다. `mat_z_offset_m`은 매트 윗면에 대한 각 바닥판 하단 높이이며, 기본값 0에서 서로 맞닿는다. 중심 좌표를 직접 지정한 배치에서는 STL이 책상 후면을 넘을 수 있다.
- 고정 카메라와 체커보드의 현재 설정은 Task_99 영상의 체커보드 코너, 베이스 볼트 홀, 안쪽 모서리를 공동 적합한 값이다. 고정 카메라는 640×480 기준 핀홀 모델이며 왜곡은 0으로 가정했다. 두 시점의 영상 및 오차는 검증 기록에 있다. 렌더링 시 보정된 시점은 4:3 종횡비로 사용한다.
- 매트 가로는 618 mm이며 상판 왼쪽·오른쪽 여백은 각각 40·22 mm다. 기존 매트 깊이와 두께는 각각 480 mm, 4 mm의 근사값이다. 기본 `mat_repeat.png`는 사진 속 반복 구간의 골을 정렬하고 끊긴 윤곽을 복원한 단색 타일이다. 타일 방향을 유지한 채 평행 이동하면 좌우·상하 경계가 이어진다. 26×20번 반복하고 색은 공통 매트 재질에서 정한다. `--texture`를 지정하면 사용자가 제공한 텍스처를 사용한다.
- 천장 조명은 흰색 확산등 한 개로 근사한다. 링크 자세를 따라가는 반투명 그림자를 매트에 그려 데스크톱 Viewer와 카메라 RGB를 각각 한 번의 렌더로 출력한다. `ceiling_lighting.ground_shadow_opacity`로 그림자 농도를 조절할 수 있다. 이 투영은 로봇팔과 매트에 대한 시각적 근사다.
- `classroom`은 밝은 단색 배경, 회색 타일 바닥 및 뒤편의 밝은 책상 면을 표시한다. 배경색과 바닥 높이는 `configs/scene.json`에서 조절한다. 바닥은 상판 기준 −0.68 m이며 책상 다리는 그 높이까지 이어진다. 주변 가구와 바닥은 시각 전용이다.
- `appearance`의 노출·대비·화이트밸런스·색상 회전·블랙 레벨은 체커보드 없는 `Task_99_3d check_MCAP` 녹화에서 적합한 값이다. 고정 카메라 몸체 뒷면은 거치대의 원통형 끝단 축에 수직이며, 거치대와 테이프 위치는 사진 기반 초기 근사다.
- 부품은 제공 STL을 동일 삼각형의 binary STL로 변환했다. 외형과 충돌체를 분리했다. 암부품의 14.50 mm 개구와 깊이 18 mm는 바닥과 벽 4개로 구성한다. 입구 챔퍼·수부품 테이퍼는 렌더링에 반영되며 충돌체는 직벽 근사다. 사용자 측 공차 0.25 mm는 설계 기준이며 출력물이나 물리 모델의 실측 오차가 아니다.
- 두 부품은 동일한 무광 흰색 PLA 재질로 표시한다. 별도 윤곽선 없이 암부품 구멍 입구의 경사면만 무광 검은색으로 칠했다.
- `parts`는 체커보드 없는 `Task_99_3d check_MCAP` 에피소드 0의 초기 블록 배치를 정의한다. 좌표와 회전은 블록 STL 원점 기준이다. 암부품은 개구가 위를 향하고, 수부품은 모자와 봉이 매트에 닿도록 기울어져 놓인다.
- `--mode state`는 보간한 Follower 측정 관절을 `qpos`에 적용한다. `--mode action_qpos`는 최신 Leader 명령을 그대로 `qpos`에 적용한다. 두 모드 모두 `mj_forward`를 실행하고 물체는 초기 상태에 둔다. `--mode action`은 Follower 측정 자세에서 시작해 Leader 명령을 위치 액추에이터에 입력하고 물리를 적분한다. 물체 실측 6-DOF가 없는 에피소드는 장면의 초기 배치를 사용한다. 영상 시간은 `source_time = begin + frame_index × speed / output_fps`로 샘플링한다. FFprobe로 프레임 수와 길이를 검사한다.
- 캘리브레이션은 `camera*_timestamps.parquet`의 recv_ns를 MCAP log time에 맞춘 초기 분석이다. 카메라 헤더 시각과 수신 시각의 편차를 보고하며 시간 동기화의 물리적 정확도는 미확정이다. `--intrinsics`로 실제 카메라 내부 파라미터를 공급하면 보드 상대 PnP와 손목 변환 후보를 계산한다. 절대 World 위치에는 보드의 World 자세 검증이 추가로 필요하다. 체커보드는 Calibration Scene의 비충돌 표적이다.

검증 기록과 남은 항목은 [VALIDATION.md](VALIDATION.md), [TODO.md](TODO.md)를 참고한다.
