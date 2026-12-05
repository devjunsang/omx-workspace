# 공중조립 시뮬레이션 (sim_mujoco)

OMX 2대로 블럭을 공중에서 조립하는 과제를 연습하는 MuJoCo 시뮬입니다.
팔로워(OMX-F) 2대만 시뮬에 있고, UI 버튼으로 움직이거나 실제 리더(OMX-L) 2대를 손으로 움직여 조작합니다.
부품은 작업대 위 아무 곳에나 무작위로 놓이고, 집어서 공중에서 조립합니다.

> 팀 표준(루트 `AGENTS.md`)의 시뮬레이션 기준은 Isaac Sim 입니다.
> 이 시뮬은 그 예외로 **승인 대기 중**입니다 → [STANDARD_EXCEPTION.md](STANDARD_EXCEPTION.md)

## 실행
```bash
OMX_SIM_ONLY=1 sim_mujoco/start_sim.sh   # 리더 없이, UI 버튼으로 조작
OMX_MOCK=1 sim_mujoco/start_sim.sh       # 가짜 리더(mock hardware)로 토픽/배선 점검
OMX_ARMED=1 sim_mujoco/start_sim.sh      # 실제 리더 2대 + 시뮬 (실물 모터가 켜짐, 아래 안전 참고)
```
처음 실행 때 `sim_mujoco` 안에 패키지를 빌드합니다. 필요: `~/omx_ws` 빌드(`subOmx/src/setup/build.sh`)와 아래 의존성.

팀 코드(`subOmx/`, `mainOmx/`)·Isaac Sim 미러와는 별개이고, 팀 파일은 읽기만 합니다.
- 리더 시리얼: 팀 양팔 설정 `mainOmx/src/cyclo_intelligence/tools/omx_dual_teleop/devices.json` 의 좌우 리더를 그대로 씁니다
  (`mapping_confirmed` 일 때만). 다른 리더를 쓰려면 `sim_mujoco/config.example.env` 를 `config.env` 로 복사해 적습니다.
- ROS 도메인은 `OMX_DOMAIN` (기본 42), 로컬 전용입니다. 토픽 이름이 실물 양팔 세트와 같아서 **실물용 도메인 30 에선 실행되지 않게** 막아뒀습니다.
- 리더 포트를 다른 프로그램(실물 양팔 세트 `omx.py start` 등)이 쓰고 있으면 시작하지 않습니다.

## 안전
- 이 시뮬은 **실물 팔로워에 명령을 보내지 않습니다.** 시뮬 팔로워만 움직입니다.
- 실제 리더 모드는 리더 2대의 ros2_control(리더 그리퍼 트리거 모터 위치 제어 포함)을 켭니다. `OMX_ARMED=1` 없이는 시작하지 않습니다
  (팀 양팔 도구의 `--armed` 와 같은 취지).
- 리더 명령 처리 (시뮬 팔로워):
  - 0.5 s 동안 리더 메시지가 없으면 `리더 수신 없음` → 목표를 그대로 둬서 팔이 멈춥니다.
  - 빠진 관절, NaN·무한대 값은 "값 없음"으로 보고 그 관절은 멈춥니다 (0 으로 채우지 않음).
  - 목표는 관절 한계(실물 다이나믹셀 Min/Max Position Limit) 안으로 묶고, 관절별 최대 속도(2~5 rad/s)로만 움직입니다.
    이 속도는 시뮬 전용 값이며 실물 한계가 아닙니다 — UNVERIFIED.
- UI 의 `정지` 는 시뮬 입력 정지일 뿐 비상정지가 아닙니다.

## 창
- **조작 UI**: 카메라 4개(상단·측면·왼팔 손목·오른팔 손목), 팔별 관절값 표, 조작 버튼
- **MuJoCo 3D 뷰어**: 전체 장면 (마우스로 시점 회전/확대). 보기 전용이라 뷰어에서 물체를 끌어도 시뮬에는 반영되지 않습니다.
  닫았으면 `3D 뷰어 열기`.

## 조작
팔마다 입력 모드를 고릅니다: **버튼 조작**(기본) · 리더 추종 · 정지
- 버튼은 그리퍼 끝을 움직입니다 (관절은 IK 로 계산). 누르고 있으면 계속 움직입니다.
  - `앞/뒤/왼쪽/오른쪽/위/아래`: 로봇 뒤에서 작업 영역을 볼 때 기준 (맞은편 카메라 화면에선 좌우가 반대)
  - `숙이기/들기`: 손목 각도, `회전`: 그리퍼를 축 기준으로 돌림 (위에서 잡을 때 부품 각도에 맞추기)
  - `수평`, `아래 보기`: 손목 자세 프리셋, `홈`: 시작 자세
  - `한 번에`: 1 / 5 / 10 mm (각도 0.6 / 3 / 6°)
  - 닿지 않거나 관절 한계면 움직이지 않고 주황색으로 알려줍니다.
- 리더 추종: 리더를 안전한 자세로 둔 뒤 `▶ 양팔 리더 추종`. 리더 명령/오차 열은 이 모드에서만 보입니다.
- `부품 무작위 배치`: 부품을 작업대 위 무작위 위치·각도로 (서로 안 겹치고, 팔이 집을 수 있는 곳만). `전체 리셋`도 새로 배치합니다.

UI 는 mm·° 로 보여주지만 내부 계산과 ROS 메시지는 m·rad (SI) 입니다.

## 배치
| 항목 | 값 | 출처 |
|---|---|---|
| 팔 베이스 | 나란히, 간격 260 mm (x = ∓0.13 m), 둘 다 작업 영역(+y)을 봄 | 사용자 실측 |
| 측면 카메라 | 팔 맞은편, 두 베이스 중앙에서 450 mm (+y), 높이 250 mm, 조립 위치를 봄 | 사용자 실측. "중앙에서 450 mm" 를 베이스 중점 기준 수평거리로 해석 — UNVERIFIED |
| 상단 카메라 | 부품 쪽 작업 영역(y 180 mm) 위 450 mm, 아래를 봄. 화면 위쪽 = 팔 쪽 | 높이는 사용자 실측, 조준점 — UNVERIFIED |
| 손목 카메라 | 팔마다 1대, 그리퍼 몸체(link5) 윗면에서 집게 끝 앞쪽을 내려다봄. 손목 회전을 따라 돎 | 위치·각도·화각 70° 추정 — UNVERIFIED |
| 카메라 화각 | 상단 50°, 측면 45° | 추정 — UNVERIFIED |
| 바닥 | 검정 판 (시뮬에선 보기 좋게 어두운 회색, 무광). 판 크기·반사는 모름 → 바닥 전체를 같은 색으로 둠 | UNVERIFIED |
| 부품 | 받침대 없이 판 위 무작위 (x ±220 mm, y 130~280 mm) | 시뮬 설정 |
| 공중 조립 위치(참고) | 두 팔 사이 정면 (0, 150 mm), 높이 180 mm | 시뮬에서 IK 로 맞춘 값 — UNVERIFIED |

두 카메라 화면 모두 맞은편에서 본 방향이라 오른팔(+x)이 화면 왼쪽에 보입니다.
고치는 곳 (패키지 폴더 `sim_mujoco/omx_assembly_sim/` 기준): 고정 카메라·배치는 `tools/gen_assets.py`, 손목 카메라는 `omx_assembly_sim/mj_scene.py` 의 `WRIST_CAM`.

## ROS 인터페이스
이름은 팀 양팔 구성(`omx_dual_teleop`)의 `/omx/<side>/<role>`, `/omx/cameras/<name>` 규칙을 따릅니다.
표준 §7.2 상 `/omx/...` 네임스페이스 자체가 아직 **UNVERIFIED** 이므로 팀 계약이 확정되면 맞춰 바꿉니다.

| 방향 | 토픽 | 타입 | QoS (실측, 아래 참고) |
|---|---|---|---|
| 구독 | `/omx/<left\|right>/leader/joint_trajectory` | trajectory_msgs/JointTrajectory | RELIABLE, VOLATILE |
| 발행 | `/omx/<left\|right>/follower/joint_states` | sensor_msgs/JointState | RELIABLE, VOLATILE |
| 발행 | `/omx/cameras/<camera1\|camera2\|camera3\|camera4>/image_raw` | sensor_msgs/Image (rgb8, 640×480) | RELIABLE, VOLATILE |

- 노드 이름 `omx_mujoco_sim`. 시뮬이 실물 팔로워 자리를 대신해서 `/omx/<side>/follower/joint_states` 를 냅니다 (실물과 다른 도메인에서만).
- 카메라 이름은 팀 `omx_dual_teleop/devices.json` 의 `camera1~4` 를 그대로 씁니다 (해상도도 팀 `camera_profiles` 와 같은 640×480).
  역할 대응은 상단=`camera1`, 측면=`camera2`, 왼팔 손목=`camera3`, 오른팔 손목=`camera4` 로 두었지만
  실물에서 어느 카메라가 어디에 달리는지는 팀 문서에 없습니다 — **UNVERIFIED, 팀 확인 필요**.
  바꾸려면 `omx_assembly_sim/teleop_sim.py` 의 `CAMS`.
- 팀 녹화 설정(`omx_dual_config.yaml`)은 `image_raw/compressed` 와 `camera_info` 도 쓰지만 시뮬은 `image_raw` 만 냅니다 — **TBD**.
- 이미지는 구독자가 있을 때만 발행합니다. TF 는 발행하지 않습니다 (`frame_id` 만 팀 형식 `omx_cameraN_optical_frame`) — 카메라 TF 는 **TBD**.
- `JointState.effort` 는 비워 둡니다 (시뮬에서 측정한 토크가 아님).
- 리더 2대는 `leaders.launch.py` 가 `/omx/<side>/leader` 로 띄웁니다 (팀 `dual.launch.py` 의 리더 부분과 같은 구성, TF 접두사 `omx_<side>_leader_`).
  팀 구성처럼 리더 그리퍼 자동 -0.7 명령은 넣지 않았습니다.

**QoS 실측** (2026-12-05, mock 리더, `ros2 topic info --verbose`): 리더 `joint_trajectory_command_broadcaster` 발행은 RELIABLE + TRANSIENT_LOCAL,
시뮬 구독은 RELIABLE + VOLATILE → 호환. 시뮬 발행은 모두 RELIABLE + VOLATILE (코드상 depth: 관절 10, 영상 2).
실물 양팔 세트는 `rmw_zenoh_cpp` 를 쓰고 이 시뮬은 기본 RMW 를 씁니다 — 같은 그래프에 붙이는 건 **NOT RUN**.

**시간**: 모든 `header.stamp` 는 노드의 ROS Time 입니다 (`use_sim_time` 꺼짐 → 시스템 시계). MuJoCo 내부 시간은 물리 계산에만 쓰고 메시지에 넣지 않습니다.
물리는 벽시계에 맞춰 진행합니다 (밀리면 최대 50 ms 분량까지만 따라잡음).

## 부품
지금은 과제 1(수직 끼움: Bottom 포켓 ← Top 페그) 한 종류만 띄웁니다. 과제 2·3 정의도 들어 있습니다 (`task:=2|3`).
- 원본 CAD(NX `.prt`)는 직접 읽을 수 없어서, 파일 안의 치수로 **근사 형상**을 만들었습니다 — 치수 UNVERIFIED.
- 정확한 모양: NX 에서 STL(mm)로 내보내 `omx_assembly_sim/cad/stl/<부품>.stl` (예: `t1_bottom.stl`)에 두고
  `python3 tools/gen_assets.py` 실행. 보이는 모양만 바뀌고 충돌은 근사 형상을 씁니다.
- 치수/배치를 바꾸려면 `tools/gen_assets.py` 수정 → 실행 (`omx_assembly_sim/tasks.py` 재생성). `tools/` 안 치수는 CAD 단위(mm), 생성 결과는 m.

## 의존성
| 이름 | 용도 | 검증 버전 | 라이선스 | 설치 | 대안 |
|---|---|---|---|---|---|
| MuJoCo (`mujoco`) | 물리 시뮬·카메라 렌더링 | 3.6.0 | Apache-2.0 | `pip install --user mujoco` (rosdep 키 없음) | Isaac Sim (팀 표준, 이 PC 는 NVIDIA GPU 없음), Gazebo |
| PyQt5 | 조작 UI | 5.15.10 | **GPLv3** (상용 라이선스 별도) | apt `python3-pyqt5` (rosdep) | PySide6 (LGPL) |
| numpy | 계산 | 1.26.4 | BSD-3 | apt `python3-numpy` (rosdep) | — |
| ROBOTIS OMX 패키지 | 팔 모델(MJCF/URDF), 리더 컨트롤러 | `~/omx_ws` 빌드본 | Apache-2.0 | `subOmx/src/setup/build.sh` | — |

- 패키지 라이선스는 Apache-2.0 으로 적혀 있지만 PyQt5(GPLv3)를 씁니다 → 배포 조건 검토 필요 — **TBD — 승인 필요**.
- 영향 범위: `sim_mujoco/` 안에서만 씁니다. 시스템·팀 환경은 바꾸지 않습니다.

## 테스트
```bash
cd sim_mujoco
source /opt/ros/jazzy/setup.bash && source ~/omx_ws/install/local_setup.bash
colcon build --symlink-install --base-paths omx_assembly_sim && source install/local_setup.bash
ROS_DOMAIN_ID=89 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST colcon test --base-paths omx_assembly_sim
colcon test-result --verbose
```
| 파일 | 내용 |
|---|---|
| `test_flake8.py`, `test_pep257.py` | 정적 검사 (ament) |
| `test_limits.py` | 리더 값 검사(빠짐·NaN), 속도 제한, 관절 한계 유지 |
| `test_ik.py` | IK ↔ FK 왕복, 도달 불가 처리, 정면 조립 자세 관절 한계 |
| `test_scene.py` | 카메라 4대·팔 2대 생성, 무작위 배치(겹침 없음·집기 가능) |
| `test_ros_interface.py` | 토픽 이름·타입 계약, 리더 끊김 판정, NaN 무시 |

화면(디스플레이)이 필요한 테스트가 있습니다 (`MUJOCO_GL=glfw`, PyQt5).

## 알려진 점
- 집기는 마찰만으로 합니다 (붙이기 꼼수 없음). 시험 결과 (작업대 위 부품):
  - 수평으로 옆면 잡기: 높이 15~25 mm, 부품이 30° 돌아가 있어도 집게가 닫히며 맞춰져서 성공
  - 위에서 수직으로 잡기: `회전` 으로 집게를 부품 각도에 맞추면 성공, 안 맞추면 실패
- Top 부품을 40 mm 캡으로 잡으면 회전형 집게 끝에만 닿아 돌아가거나 떨어지기 쉽습니다. 실물 치수로 다시 확인이 필요합니다.
- 그리퍼를 수평으로 두 팔 사이 정면(y 80~300 mm)에 모으는 건 높이 약 160 mm 이상이면 관절 한계 안입니다.
- 카메라 4개를 한 렌더러로 돌려서 화면 갱신이 약 11 fps, 팔로워 `joint_states` 가 목표 50 Hz 대신 약 26 Hz 입니다 (이 PC, Intel 내장 그래픽).
- 이 PC 에선 MuJoCo EGL 렌더링이 안 돼서 `MUJOCO_GL=glfw`(화면 필요)를 씁니다.
