# OMX 독립 양팔 Teleoperation

기존 OMX xacro, ros2_control controller 설정과 설치 패키지를 재사용한다.
기존 단일 팔 launch, Cyclo, ACT 체크포인트, 데이터, LPF 및 백업은 수정하지 않는다.
Docker 재빌드·재시작·패키지 설치 없이 기존 `open_manipulator` 컨테이너에서 실행한다.

## 빠른 시작: 웹 버튼으로 제어 (가장 쉬운 방법)

**1. 터미널 두 개를 열고 순서대로 실행한다.** 터미널 1을 먼저 켠다. 두 창은 사용하는 동안 열어 둔다.

```bash
# 터미널 1
docker exec -it open_manipulator bash
zenohd
```

```bash
# 터미널 2
docker exec -it cyclo_intelligence bash
cyclo_intelligence
```

**2. 브라우저에서 http://localhost:7080 에 접속한다.**
**Home → Robot Type Selection에서 `omx_dual` 선택 → Set Robot Type**을 누르면 아래에 **OMX Dual Control** 패널이 나온다.

**3. 팔·카메라를 연결하고 패널 버튼을 누른다.**

| 버튼 | 하는 일 |
|---|---|
| Start demonstration (teleop) | 카메라와 양팔 텔레옵 시작 (데이터 수집용) |
| Start inference (followers only) | 텔레옵을 끄고 Follower만 시작 (추론용) |
| Stop all | 팔·카메라 모두 종료. 터미널 1·2는 계속 켜져 있으므로 다시 버튼으로 시작하면 된다 |
| Left / Right 칸의 Connect·Disconnect Leader | 해당 쪽 텔레옵 시작·종료 |
| Left / Right 칸의 Start Follower only·Stop Follower | 해당 쪽 Follower만 시작·종료 |
| Cameras on / off | 카메라 4대 시작·종료 |

버튼은 상태에 따라 켜기/끄기로 바뀐다. 팔을 켜거나 끌 때는 안전 확인 창이 뜬다.
끝낼 때는 **Stop all**을 누른 뒤 터미널 2, 터미널 1 순서로 Ctrl+C 한다.

### 카메라 번호 지정 (PC를 바꿨거나 카메라 케이블을 옮겼을 때)

camera1–camera4는 녹화할 때와 추론할 때 **같은 시점의 카메라**여야 한다. 번호가 바뀌면 학습한 모델이 엉뚱한 영상을 받는다.
카메라에는 고유 번호가 없어서(Innomaker 두 대는 Serial 중복, SNAP U2는 없음) **꽂은 USB 포트**로 구분하며, 이 포트는 PC마다 다르다.

1. 패널의 **Cameras off** 상태에서 **Camera assignment (this PC)** → **Detect cameras**를 누른다.
2. 우리 제품(Innomaker, SNAP U2)만 미리보기 사진, 모델, USB 포트와 함께 나온다. 노트북 웹캠 등 다른 카메라는 "Ignored"로 표시만 되고 고를 수 없다.
   사진을 보고 각 카메라에 camera1–camera4를 고른다. 쓰지 않을 카메라는 **Not used**로 둔다.
3. **Save assignment**를 누른다. 이 PC 전용 파일 `devices.local.json`(git에 올라가지 않음)에 저장되고 바로 적용된다.

- 기준 시점은 기존 데이터의 번호를 따른다: camera1·camera2 = Innomaker, camera3·camera4 = SNAP U2.
  각 카메라가 무엇을 보는지(위치)는 녹화 데이터의 영상과 비교해 맞춘다.
- 저장 후에는 같은 USB 포트에 같은 카메라를 꽂아 두면 된다. 케이블을 옮기면 다시 지정한다.
- **같은 모델 두 대를 서로 바꿔 꽂으면 자동으로 알 수 없다.** 녹화·추론 전에 미리보기로 확인하고, 케이블에 번호를 붙여 둔다.
- 저장한 지정을 없애고 공용 기본값(`devices.json`)으로 돌아가려면 `devices.local.json`을 지우고 `omx.py prepare`를 실행한다.

### 안 될 때

- **`docker exec`가 `No such container` 또는 `is not running` 오류를 낸다** → 컨테이너를 켠다.
  ```bash
  docker start open_manipulator cyclo_intelligence
  ```
  컨테이너가 아예 없으면(새 PC 등) 저장소 루트에서 `mainOmx/scripts/open_manipulator.sh start`, `mainOmx/scripts/cyclo.sh start`.
- **로봇 목록이 비어 있다** → 터미널 2를 Ctrl+C 하고 다시 `cyclo_intelligence`. 터미널 1(`zenohd`)이 먼저 떠 있어야 한다.
- **`Policy Runtime is already running` 오류** → Cyclo가 이미 다른 곳에서 실행 중이다. 하나만 실행한다.
- **패널이 안 보인다** → 브라우저 강력 새로고침(Ctrl+Shift+R), 로봇 타입이 `omx_dual`인지 확인.

### 학습·추론할 때 (LeRobot 워커)

ACT **학습**(Training 탭)과 학습된 모델로 돌리는 **추론**(Inference 탭의 3D Sim Deploy, Real Robot Deploy)에는
`lerobot_server` 컨테이너가 필요하다. 텔레옵·데이터 녹화만 할 때는 필요 없다. 자동으로 켜지지 않는다.

```bash
docker start lerobot_server
docker ps        # lerobot_server가 (healthy)가 될 때까지 기다린다. (health: starting)이면 아직 사용 불가
```

컨테이너가 없으면 저장소 루트에서 `mainOmx/scripts/cyclo.sh start-lerobot`(최초 빌드는 오래 걸림).

### 웹 버튼 주의사항

- 버튼은 아래 터미널 명령과 같은 `omx.py`를 실행하므로 PING 검사, 같은 쪽 팔 중복 실행 거부 등 안전 검사가 그대로 적용된다.
  안전 확인 창의 체크는 터미널의 `--armed`와 같은 의미다.
- 팔을 끄면 토크가 풀려 처질 수 있으니 Follower를 받친다. 버튼은 비상 정지 장치가 아니다. 물리적 전원 차단 수단을 준비한다.
- 추론 중이면 패널에 경고가 뜬다. Inference 탭에서 먼저 추론을 정지한다.
- 한 번에 하나의 작업만 실행된다. 중간에 실패하면 완료된 단계와 오류를 보여 주고, 이미 켠 유닛은 끄지 않는다.
- 웹 경로의 포트 점유 검사는 `open_manipulator` 컨테이너 안의 프로세스만 본다. 호스트에서 포트를 연 프로세스는 보이지 않는다.
- 도구 코드나 `devices.json`을 바꿨으면 먼저 터미널에서 `omx.py prepare`를 실행한다(버튼에는 없다).
- 별칭 `zenohd`, `cyclo_intelligence`는 Docker 이미지에 들어 있어 같은 이미지를 쓰는 PC에서 동일하게 동작한다(다른 PC는 UNVERIFIED).

### 검증 상태 (2026-12-06)

| 항목 | 결과 |
|---|---|
| 백엔드 단위 테스트 `docker/supervisor_api/test_omx_dual.py` (cyclo_intelligence 컨테이너 안) | 17 passed |
| `tools/omx_dual_teleop/test_safety.py` | 21 passed |
| UI 단위 테스트 `OmxDualControlPanel.test.js`, `OmxDualCameraAssignment.test.js` | 8 passed |
| 터미널 두 개로 실행 후 Home 패널 표시, `omx_dual` 선택 | 사용자 확인 |
| 카메라 감지 API: 노트북 웹캠이 Ignored로 빠지고 미리보기·지정이 거부됨 | 동작 확인 |
| **실물 팔·카메라를 연결한 상태에서 패널 버튼 동작** | **NOT RUN — 검증 필요** |
| **실제 카메라 4대로 번호 지정·저장 후 Cameras on** | **NOT RUN — 검증 필요** |

실물 시험 전까지 패널의 하드웨어 시작·종료는 UNVERIFIED다. 첫 시험은 텔레옵을 한 팔씩, Follower를 받치고
전원 차단 수단을 준비한 상태에서 하고 결과를 이 표에 기록한다. 확인 항목: 팔별 Connect/Disconnect,
Start/Stop Follower only, Cameras on/off, Start demonstration, Start inference(텔레옵 자동 종료 포함), Stop all,
포트 점유·PING 실패 시 오류 표시.

## 확인된 장치 매핑

사용자가 2026-12-05 기존 조합을 L로 승인했다. 실제 양쪽 팔·그리퍼의 독립 추종도 확인했다.
2026-12-07 L 세트를 여러 번 교체했다. 사용자가 현재 L로 Leader `6F866210…`·Follower `4FE67225…` 한 쌍을
지정했다(Leader `usb-0:8.4`, Follower `usb-0:8.1`, 조사 당시). 이 한 쌍의 실물 추종 확인은 **UNVERIFIED**다.
아래 ttyACM 번호는 조사 당시 값이며 실행은 **고유 Serial ID**를 사용한다.

| 세트 | 역할 | 조사 당시 장치 | OpenRB Serial ID | PING 모터 ID |
|---|---|---|---|---|
| L | Leader | ttyACM1 | 6F86621050323952582E3120FF051D3F | 1–6 |
| L | Follower | ttyACM0 | 4FE6722550323952582E3120FF071E12 | 11–16 |
| R | Leader | ttyACM3 | AF27855250323952582E3120FF05231D | 1–6 |
| R | Follower | ttyACM2 | 1A6E643A50323952582E3120FF07262C | 11–16 |

PING 모델 번호: Leader 1–5=1200, 6=1190; Follower 11–13=1060, 14–16=1200.
전체 24개 모터의 PING 오류는 0이었다. 현재 L 세트 12개도 2026-12-07 PING 오류 0, 모델 번호 동일.
현재 L 세트 읽기 전용 점검(2026-12-07): Leader 6개 4.2 V, Follower ID 11–13 11.6 V·14–16 6.0 V, Hardware Error 0.
Leader 방아쇠 ID 6 Current Limit 100(이전 Leader들은 300), Follower 집게 ID 16 Current Limit 600, 둘 다 전류 기반 위치 모드.

이전 L 세트(Leader `8476366E50323952582E3120FF061425`, Follower `826540C950323952582E3120FF070C2C`)는
2026-12-07 Follower 집게(ID 16)가 명령에 반응하지 않고, Hardware Error 16(Electrical Shock)이 두 번 났으며,
마지막 실행에서 USB 통신이 끊겨 교체했다.
직전 L 한 쌍(Leader `5BD83DA45157375037202020FF0F1E17`, Follower `25F6857250323952582E3120FF060C26`)은 같은 날 앞선 시험에서 Follower 집게(ID 16)가
열림·닫힘 명령 모두에 움직이지 않고 Hardware Error 16이 반복되었다(보드·전원선 교체 후에도 같은 증상, R 세트는 정상).
Leader 방아쇠 시작 명령(PR #20)을 적용해 열림 명령(+0.698)을 보낸 상태에서도 집게는 +0.060에 머물렀다.
그 사이 단일 팔(mainOmx) 한 쌍(Leader `C42B24BB50323952582E3120FF071C01`, Follower `FDC73ADC50323952582E3120FF061B2A`)을
L로 임시 사용해 집게까지 정상 추종을 확인했고(Leader -0.693 → Follower +0.695), 이후 사용자가 현재 한 쌍으로 다시 교체했다.
이 한 쌍을 다시 설치해 시험한 결과(2026-12-07)도 같았다. Leader 방아쇠는 -0.70까지 열리고 당김·놓음에 반응했지만
Follower 집게는 +0.552에 머물렀다. 그 전 시험에서는 Leader 방아쇠(ID 6)에 Hardware Error 1(Input Voltage)이 났고,
마지막 시험 약 15초 뒤 두 보드의 USB가 끊겼다. 사용자가 현재 한 쌍으로 교체했다.
집게 증상의 원인(집게 모터·기구·명령)은 **UNVERIFIED**이며, 이 두 보드는 원인 확인 전 재사용하지 않는다.
PING은 토크·목표·EEPROM 설정을 변경하지 않는다.

## 통신 분리 방식

| 방식 | 장점 | 비용 / 판단 |
|---|---|---|
| 세트별 ROS Domain | 기존 절대 이름도 domain 사이에 분리됨 | 향후 양팔 관측·동기화에 bridge/다중 context 필요; Zenoh 연결 운용도 별도 검토 필요 |
| 같은 Domain + namespace | 한 ROS 그래프에서 관측 가능, 향후 Cyclo 연결에 유리 | 절대 토픽·TF·controller 이름을 명시적으로 분리해야 함; 이번 구성에서 검증 |

`ROS_DOMAIN_ID=30`, `RMW_IMPLEMENTATION=rmw_zenoh_cpp`를 유지한다.
기본 Zenoh endpoint는 `tcp/localhost:7447`이다. endpoint가 없으면 이 도구 소유 router만 시작한다.
시스템 전체 환경 변수나 기존 컨테이너 설정은 변경하지 않는다.

| 항목 | L | R |
|---|---|---|
| Leader controller manager | `/omx/left/leader/controller_manager` | `/omx/right/leader/controller_manager` |
| Follower controller manager | `/omx/left/follower/controller_manager` | `/omx/right/follower/controller_manager` |
| Teleop 명령 | `/omx/left/leader/joint_trajectory` | `/omx/right/leader/joint_trajectory` |
| Leader 상태 | `/omx/left/leader/joint_states` | `/omx/right/leader/joint_states` |
| Follower 상태 | `/omx/left/follower/joint_states` | `/omx/right/follower/joint_states` |
| Follower 실제 입력 (gripper_guard 출력) | `/omx/left/follower/guarded_joint_trajectory` | `/omx/right/follower/guarded_joint_trajectory` |
| collision flag 입력 | `/omx/left/collision_flag` | `/omx/right/collision_flag` |

각 로봇의 TF와 TF static은 해당 로봇 namespace 아래로 분리하며 frame prefix도 구분한다.
관절 이름은 기존 controller YAML을 재사용하기 위해 그대로 유지한다.
Follower arm controller는 `guarded_joint_trajectory`만 구독하고, 이 토픽은 `gripper_guard.py`만 발행한다.
teleop에서는 gripper_guard가 같은 세트의 Leader 명령을 받는다.

### 집게 명령 제한 (gripper_guard)

Leader 방아쇠를 놓은 상태의 집게 명령이 Follower 집게가 닫히는 위치보다 더 닫는 값이다
(2026-12-07 실측: 왼쪽 명령 -0.183 / 닫힘 +0.002 rad, 오른쪽 명령 -0.207 / 닫힘 -0.086 rad).
Follower 집게(ID 16)는 전류 기반 위치 모드(Goal Current 600)라서 닫힘 위치에서 계속 힘을 주고,
왼쪽 집게가 Hardware Error 16(Electrical Shock)으로 두 번 토크가 꺼졌다.

`gripper_guard.py`는 `gripper_joint_1` 위치만 `devices.json`의 `gripper_limits_rad` 범위로 자르고
다른 관절과 필드는 그대로 전달한다. 스스로 명령을 만들지 않으며, 멈추면 Follower는 마지막 목표를 유지한다.
범위는 토크를 끈 상태에서 손으로 끝까지 닫고 연 위치(읽기 전용 측정)에서 닫힘 +0.02, 열림 -0.05 rad를 둔 값이고
**UNVERIFIED**다. 로봇(Follower 보드)을 바꾸면 다시 측정한다.
교체한 L Follower(`25F68572…`)는 닫힘 +0.058 / 열림 +0.913 rad로 이전 L(+0.002 / +1.155)과 달라 L 범위를 0.078–0.863으로 바꿨다.
새 L 집게는 토크를 끈 상태에서 손으로 움직일 때 뻑뻑했다(사용자 확인). 범위가 없거나 잘못되면 launch가 시작을 거부한다.

- Cyclo가 녹화하는 action은 여전히 `/omx/{left,right}/leader/joint_trajectory`(제한 전 값)다.
  녹화 action과 실제 Follower 입력의 집게 값이 범위 밖에서 다르다. 녹화 토픽을 바꿀지는 **TBD**.
- 물체를 잡은 채로 오래 유지하면 같은 원리로 집게가 계속 힘을 준다. Goal Current 조정은 공식 설정 변경이라 하지 않았다(**TBD**).
- 방아쇠 방향(당기면 열림, 놓으면 닫힘)은 바꾸지 않았다.
기존 단일 팔 `/leader/joint_trajectory`, `/joint_states`를 사용하지 않는다.

이 구성은 양팔 충돌 회피 알고리즘을 제공하지 않는다. collision flag 토픽을 분리했지만
충돌 검출기를 새로 실행하지는 않는다. 물리적 작업 반경을 분리해야 한다.

Follower 초기 자세 실행기는 넣지 않았다. Leader 방아쇠 시작 목표는 공식 `omx_l_leader_ai.launch.py`와 같은
`-0.7`이다. spawner 종료 후 `trigger_ramp.py`가 `/omx/<side>/leader/joint_states`에서 방아쇠 현재 위치를 읽고,
`/omx/<side>/leader/trigger_position_controller/commands`에 현재 위치에서 `-0.7`까지 직선 램프를 50 Hz로 보낸 뒤
`-0.7`을 50회 더 보낸다. 공식처럼 한 번에 보내면 집게가 순간적으로 확 벌어지므로 천천히 열리게 했다.
램프 시간은 launch 인자 `trigger_ramp_s`(기본 6.0초)다. 5초 안에 현재 위치를 읽지 못하면 명령을 보내지 않는다.
mock 확인(2026-12-07): 3초 설정에서 0 → -0.7 rad를 3.01초, 6초 설정에서 7.06초(유지 50회 포함). 실물 확인은 **UNVERIFIED**.
2026-12-07 실물 L(Leader `5BD83DA4`): 3초 램프로 시작했을 때 방아쇠(ID 6)가 +0.178에서 움직이지 않았고,
ID 6에 Hardware Error 1(Input Voltage)이 남았다. 모터 전압은 4.2 V(한계 3.5–7.0 V)로 USB 전원 강하가 의심된다
(**UNVERIFIED**). 전류를 줄이려고 램프를 6초로 늘렸다. 오류는 보드 전원을 다시 넣어야 풀린다.

방아쇠 모터(ID 6)는 전류 기반 위치 모드(Current Limit 300)라 이 명령이 방아쇠를 놓았을 때 돌아갈 위치가 된다.
이 명령이 없으면 방아쇠가 닫힘 쪽 끝(+0.18)에 머물러 Follower 집게가 닫힘 한계 너머(약 -0.18 rad)로
계속 명령받는다. 2026-12-07 이 상태에서 L Follower 집게(ID 16)가 Hardware Error 16(Electrical Shock)을 반복했다.
시작 직후 Leader 방아쇠가 스스로 열림 쪽으로 움직이고 Follower 집게도 열린다. 놓으면 열림, 당기면 닫힘이다.
그래도 실제 hardware/controller 활성화와 Leader 추종 과정에서 움직일 수 있다.

### Follower 속도 제한 (smooth, 기본 꺼짐)

2026-12-07 사용자 요청으로 기본값을 `smooth:=false`(Leader → Follower 직결)로 바꿨다. 직결에서는 시작 시 저속 동기화가 없고
Follower가 모터 위치 프로파일 속도(1.199 rad/s)로 Leader 자세로 바로 이동한다. 시작 전 팔을 받친다.
`smooth:=true`로 launch하면 Leader와 Follower 사이에 `smoother.py`를 넣는다.
`scripts/motion_smoothing/smoother.py`의 복사본이다. Cyclo 컨테이너에는 `cyclo_intelligence`만 마운트되기 때문이며,
`test_smoothing.py`가 두 파일이 같은지 검사한다.

- 경로: `/omx/<side>/leader/joint_trajectory` → smoother(`/omx/<side>/omx_motion_smoother_test`)
  → `/omx/<side>/smoother/joint_trajectory` → `/omx/<side>/follower/arm_controller`.
  추론용 `/omx/<side>/follower/arm_controller/joint_trajectory`는 텔레옵 중 구독자가 없다.
- 시작(초기 연결): Follower 실측 위치에서 출발해 `smooth_sync_vel`(0.2 rad/s)로 Leader 자세(집게 포함)에 맞춘다.
- 추종: 스무더가 추가로 제한하지 않는다. 상한은 직결 경로에도 걸리는 Follower 모터 위치 프로파일
  (공식 xacro의 Profile Velocity 50, Profile Acceleration 25 → 1.199 rad/s, 9.363 rad/s²)이며
  `smooth_track_ratio`(기본 1.0)로 낮출 수 있다(예: 0.8 → 0.959 rad/s, 7.49 rad/s²). `track_limits.py`가 launch 때
  Follower URDF에서 계산한다(단위: ROBOTIS e-manual XL430-W250/XL330-M288 0.229 rev/min, 214.577 rev/min²).
  저역 필터 `smooth_filter_tau`는 기본 0(지연 없음)이다. 데이터 끊김·걸림 정지는 그대로 동작한다.
- Leader/Follower 데이터가 끊기거나 Follower가 명령에서 0.6 rad 넘게 0.25초 이상 벗어나면(걸림·과부하) 명령을 멈추고
  Follower는 마지막 명령을 유지한다. 다시 움직이려면 해당 유닛을 껐다 켠다. 비상정지가 아니다.
- Cyclo가 녹화하는 action은 그대로 Leader 원본 `leader/joint_trajectory`이다. Follower는 이 값보다 늦게 따라간다.
- `smooth:=false`(기본)는 직결이다. 스무더 자체 제한은 없고 Follower 모터 위치 프로파일만 적용된다.
- mock 확인(2026-12-07): SYNC → TRACK 전환, 집게 명령 0.7 일치, 명령 그래프 위와 같음.
  시작 직후 `arm_controller`에서 `Failed to set value for joint 'joint4'` 오류가 1회 기록됨(원인 **UNVERIFIED**).
- 실물 확인(2026-12-07, 이전 제한 1.0 rad/s·3.0 rad/s²): 양팔 40초 동안 6관절·집게 모두 추종, 오류·USB 끊김 0건.
  정지 상태 오차는 R 0.03 rad 이내, L joint2 0.12·집게 0.11 rad가 남음(원인 **UNVERIFIED**). 80% 제한의 실물 확인은 **NOT RUN**.

## 카메라 연결

Innomaker 두 대는 Serial `SN0001`이 중복되고 SNAP U2 두 대는 USB Serial이 없다.
`/dev/v4l/by-id`를 고유 식별자로 사용하지 않는다. 다음 **USB 물리 포트**를 유지한다.

| 논리 이름 | 모델 | by-path의 USB 부분 | 조사 후 장치 |
|---|---|---|---|
| camera1 | Innomaker | `usb-0:1.1:1.0-video-index0` | video2 |
| camera2 | Innomaker | `usb-0:8.4:1.0-video-index0` | video10 |
| camera3 | SNAP U2 | `usb-0:8.2:1.0-video-index0` | video6 |
| camera4 | SNAP U2 | `usb-0:1.4:1.0-video-index0` | video12 |

위 표는 개발 PC 기준이며 전체 경로는 `devices.json`(공용 기본값)에 있다. 다른 PC는 Home 패널의
**Camera assignment**로 `devices.local.json`(PC별, git 제외)에 저장한다. 감지 대상은 `devices.json`의 `camera_models`에 있는 제품뿐이다(새 제품을 쓰려면 여기에 추가). 이 파일은 카메라 항목만 덮어쓸 수 있고
로봇 Serial·L/R 매핑은 바꿀 수 없다. `prepare`는 두 파일을 합쳐 컨테이너에 복사한다.
터미널로 지정하려면 `omx.py cameras`로 감지 결과를 보고 `omx.py assign-cameras --mapping '{"camera1": "/dev/v4l/by-path/...", ...}'`를 실행한다.
재부팅으로 videoN이 바뀌어도 launch 시 by-path를 다시 resolve한다.
설치된 usb_cam은 중첩 상대 symlink를 잘못 해석하므로, resolve한 videoN을 프로세스에 전달한다.
포트를 옮기면 설정을 갱신해야 한다. 동일 모델끼리의 물리적 교환은 자동 구분되지 않으므로 케이블에 이름을 표시한다.
launch는 경로 존재와 카메라 모델도 확인한다.

초기에는 두 SNAP을 같은 USB 2.0 허브에 연결하여 `Not enough bandwidth for altsetting 11`이 발생했다.
낮은 해상도/YUYV도 해결하지 못했다. 사용자가 SNAP 한 대와 다른 허브의 Innomaker 한 대의 연결 위치를 바꾸어,
각 허브에 Innomaker 1대 + SNAP 1대로 분산한 후 네 대 동시 스트리밍이 성공했다.
커널 quirk, USB 드라이버, udev rule은 변경하지 않았다.

기본 프로파일은 네 대 모두 USB MJPEG, 640×480, 요청 30 FPS이며 ROS에는 RGB8을 발행한다.
각 `/omx/cameras/cameraN/` 아래 `image_raw`, `image_raw/compressed`, `camera_info` 등이 분리된다.
카메라 캘리브레이션은 이번 범위에서 수행하지 않았다. camera_info 경고는 캘리브레이션 파일 부재에 관한 것이다.

### Cyclo 카메라 설정

**Record** 또는 **Inference**에서 OMX 카메라 영상의 설정 버튼을 누른다.
카메라마다 지원하는 노출 모드·노출 시간, 화이트 밸런스, 밝기, 대비, 채도를 조절할 수 있다.
수동 노출과 수동 화이트 밸런스 값은 각각 자동 모드를 꺼야 조절할 수 있다.
**Apply & Save**로 실제 카메라에 적용한 뒤 저장한다. 장치에서 읽은 값이 일치하면 저장 성공으로 표시한다.

설정은 화면별로 저장하지 않는다. 해당 카메라의 스트림에 반영되므로 두 화면에서 같은 영상을 사용한다.
프리셋은 OpenManipulator 컨테이너의 영속 마운트인 `/workspace/camera_settings/`에 카메라별로 저장되며,
이 가이드의 카메라 실행기로 재시작하면 자동 복원된다.
장치의 고정 USB 경로나 모델이 바뀌면 새 장치에서 값을 다시 선택해 저장한다.

## 터미널 코드로 제어

호스트 터미널에서 실행한다. Docker 접근 권한이 필요하다. 권한 오류가 있을 때만 `sudo python3`를 사용한다.
이 문서의 모든 명령은 저장소 안의 `mainOmx/src/cyclo_intelligence` 디렉터리를 기준으로 한다.
저장소를 clone한 위치는 사람마다 다르므로, 저장소 폴더 안에서 아래처럼 이동한다.
저장소 밖(예: 새 터미널의 홈 디렉터리)이나 서브모듈 폴더 안에서는 이 명령이 올바른 경로를 찾지 못한다.

```bash
cd "$(git rev-parse --show-toplevel)/mainOmx/src/cyclo_intelligence"
```

### 준비 명령: 필수/선택

아래 세 명령은 로봇을 움직이지 않는다. 매번 실행할 필요는 없고 표의 조건에 해당할 때만 실행한다.

| 명령 | 구분 | 실행 조건 | 하는 일 |
|---|---|---|---|
| `omx.py prepare` | **조건부 필수** | 최초 1회, `tools/omx_dual_teleop/` 코드나 `devices.json`을 바꾼 뒤, 컨테이너 재생성으로 `/tmp`가 비었을 때 | 도구 파일을 컨테이너 `/tmp/omx_dual_teleop/`에 복사한다. 실제 실행은 이 복사본으로 한다 |
| `omx.py check` | 선택 | 재부팅 후 장치 확인, 시작 실패 원인 확인 | 시리얼·카메라 경로, 매핑 중복, router 상태, 포트 점유 프로세스를 출력한다(읽기 전용) |
| `omx.py probe` | 선택 | 모터 연결·역할 문제 진단 | 4개 보드의 모터에 PING을 보내 역할·ID·오류를 `runtime/serial_probe.json`에 저장한다 |

```bash
python3 tools/omx_dual_teleop/omx.py prepare   # 조건부 필수
python3 tools/omx_dual_teleop/omx.py check     # 선택
python3 tools/omx_dual_teleop/omx.py probe     # 선택
```

- `prepare`는 팔 유닛이 실행 중이면 코드·매핑 교체를 거부한다. 로봇 매핑이 동일한 카메라 설정 변경은 허용한다.
- `probe`는 포트가 모두 비어 있을 때만 PING한다. 실행 중인 포트를 점검하려면 `check`와 `observe`를 사용한다.
- `start ... --armed`는 시작 직전에 해당 포트의 점유와 PING 역할·오류를 다시 검사하므로, 평소에는 `probe`를 생략해도 된다.
  `start`가 PING 단계에서 실패하면 해당 유닛을 끈 상태에서 `probe`로 원인을 확인한다.

평소 실행 흐름: (코드를 바꿨으면 `prepare`) → `start cameras` → 데이터 수집은 `start both --armed`,
추론은 `start followers --armed`.

실물 시작 전 고정 상태, 두 팔 작업 반경, 사람·물체 제거, 즉시 전원 차단 수단을 확인한다.
`--armed`는 이 준비를 확인했다는 명시적인 실행 옵션이다. 자동으로 붙이지 않는다.

```bash
# 왼쪽 / 오른쪽 개별 실행
python3 tools/omx_dual_teleop/omx.py start left --armed
python3 tools/omx_dual_teleop/omx.py start right --armed

# 두 세트가 모두 꺼져 있을 때 동시 구성 실행
python3 tools/omx_dual_teleop/omx.py start both --armed

# 추론용 Follower 전용 모드 (Leader 미실행, Leader 추종 remap 없음)
python3 tools/omx_dual_teleop/omx.py start followers --armed

# 카메라 네 대
python3 tools/omx_dual_teleop/omx.py start cameras

# 상태 / 로그 / 수신 주파수와 연결 검증
python3 tools/omx_dual_teleop/omx.py status
python3 tools/omx_dual_teleop/omx.py logs left
python3 tools/omx_dual_teleop/omx.py verify --seconds 20
python3 tools/omx_dual_teleop/omx.py collect
```

실물 시작마다 해당 두 포트의 점유와 PING 역할을 재확인한다. 두 세트는 순서대로 시작되며,
실패 시 먼저 시작한 세트를 임의로 종료하지 않는다. `start`의 PID 출력만으로 준비 완료를 판단하지 말고
controller 활성화 로그와 `verify`를 확인한다.

`verify`는 각 관절/명령 80 Hz 이상, 각 영상 10 FPS 이상, 영상 payload 크기, 명령 구독자 분리를 검사한다.
이미지/상태 측정은 수신 전용이며 목표 명령이나 서비스 요청을 보내지 않는다.
실제 움직임과 그리퍼 정상 여부는 사람의 물리적 확인이 별도로 필요하다.

영상은 `rqt_image_view`에서 각 `/omx/cameras/cameraN/image_raw`를 선택하거나
`collect`로 저장된 `runtime/omx_dual_teleop_state/cameraN.jpg` 샘플을 확인할 수 있다.
샘플 파일은 마지막 측정 시각을 확인한다. 이전 실패 시험의 샘플이 남아 있을 수 있다.

## 종료 및 복구

Leader 조작을 멈추고 Follower가 안전한 지지 상태인지 확인한 뒤 종료한다.
controller 종료나 전원 차단 시 팔이 처질 수 있다. 소프트웨어 종료는 비상 정지 장치가 아니다.

```bash
python3 tools/omx_dual_teleop/omx.py stop left
python3 tools/omx_dual_teleop/omx.py stop right
# 또는 두 로봇 세트만 종료
python3 tools/omx_dual_teleop/omx.py stop both
# Follower 전용 모드 종료
python3 tools/omx_dual_teleop/omx.py stop followers
python3 tools/omx_dual_teleop/omx.py stop cameras
```

`stop all`은 로봇·카메라 유닛을 먼저 종료하고 마지막에 도구가 시작한 router까지 종료하므로 공유 router를 쓰는 다른 ROS 노드에 영향이 있을 수 있다.
일반적으로 위 명령으로 로봇과 카메라만 종료하고 router는 유지한다.
`session.py`는 PID와 `/proc` 생성 시각을 확인해 이 도구 소유 프로세스 그룹만 SIGINT로 종료한다.
임의 `pkill`, 기존 학습 종료, 컨테이너 재시작, 자동 토크 OFF 명령은 하지 않는다.

기존 단일 팔 환경으로 돌아가려면 새 양팔 세트를 먼저 종료한 뒤 기존 방식으로 실행한다.
같은 시리얼 포트를 두 실행 방식이 동시에 열어서는 안 된다. 이번에는 기존 launch의 실물 재실행은 하지 않았다.
기존 launch와 체크포인트는 수정하지 않았으므로 파일 원복은 필요 없다.

L/R 표기 반전은 두 세트를 종료하고 `devices.json`의 `pairs.left`와 `pairs.right` 전체를 교환한 후
`prepare`하여 반영한다. ttyACM 번호만 바꾸지 않는다.

## Cyclo에서 양팔 보기와 학습용 데이터 수집

1. 위 실행 절차로 양팔과 카메라를 시작하고 `verify`에서 각 ROS 토픽이 수신되는지 확인한다.
2. Cyclo 웹 화면을 새로고침한다. **Home → Robot Type Selection → `omx_dual` → Set Robot Type**을 선택한다.
3. **Record**에서 아래쪽 **L Follower**, **R Follower**의 3D 모델과 **Live** 상태를 확인한다.
   각 모델은 해당 Follower의 관절 상태를 표시한다. 카메라 4대는 위쪽 2×2에서 확인한다.
4. **Topic Monitor**에서 10개 항목이 수신되는지 확인한다. **Task Num**, **Task Name**, **Task Instruction**을 입력해 동기화한 후 **Record Start**로 데모를 녹화한다. 데모가 끝나면 녹화를 저장한다.
5. **Data Tools**에서 해당 MCAP 녹화 폴더를 열어 **LeRobot v3.0**으로 변환한다.
   두 Innomaker의 프레임 속도가 30 FPS보다 낮게 측정될 수 있으므로 이번 검증과 같은 **15 FPS**부터 사용한다.

`omx_f`는 기존 단일 팔 프로필이다. `omx_dual`은 두 Follower가 같은 OMX F URDF를 재사용하면서
상태·명령을 좌우 ROS namespace로 구분하는 녹화 프로필이다. 양쪽 Follower 상태와 Leader 명령은
학습용 상태·행동 벡터로 변환되고, Leader 관절 상태도 MCAP에 참고용으로 저장된다.
변환 결과는 **L 6개 + R 6개**의 12차원 상태와 12차원 행동, 카메라 4대다.
열 이름은 `left.joint1`부터 `left.gripper_joint_1`, 이어서 같은 순서의 `right.*`다.
이 데이터로 양팔 ACT를 새로 학습할 때 같은 12차원 구조와 카메라 입력을 사용한다.
### Inference 탭에서 양팔 예측 보기

`omx_dual`을 선택하고 **Inference → 3D Sim Deploy**에서 양팔 ACT 체크포인트의 `pretrained_model` 폴더를 지정한다. **Start Inference**를 누르면 **L Follower**와 **R Follower**에 각 팔의 예측값이 표시된다. 각 모델의 소스 선택기로 실시간 관절 상태를 볼 수 있다. 모델을 불러오려면 좌우 관절 상태와 체크포인트가 요구하는 카메라 입력이 수신되어야 한다.

로더는 체크포인트의 `cyclo_io_mapping.json`을 사용한다. 이 파일이 없는 기존 체크포인트는 `train_config.json`에 기록된 `/workspace/lerobot/` 아래 학습 데이터의 `meta/info.json`을 읽는다. 다른 PC로 옮길 때는 채널 매핑 파일 또는 원래 데이터셋의 메타데이터도 같은 경로에 준비한다.

### Real Robot Deploy (Follower 전용 모드)

실물 추론에서는 Leader 추종(teleop)을 끄고 Follower만 실행한다. teleop 모드에서는 gripper_guard가
Leader 명령 토픽만 받으므로 추론 명령이 Follower에 전달되지 않는다.
Follower 전용 모드(`dual.launch.py leader:=false`)에서는 gripper_guard가 각 Follower의 토픽
`/omx/{left,right}/follower/arm_controller/joint_trajectory`만 받아 집게 범위를 자른 뒤 전달한다.

```bash
# 1) teleop 종료: Follower가 처지지 않도록 지지한 뒤 실행
python3 tools/omx_dual_teleop/omx.py stop both
# 2) Follower만 시작: Follower 포트만 점유·PING 확인, Leader 포트는 열지 않음
python3 tools/omx_dual_teleop/omx.py start followers --armed
python3 tools/omx_dual_teleop/omx.py status
```

같은 쪽 팔에서 teleop·Follower 전용·mock 세션은 동시에 실행할 수 없다(`Stop ... before starting ...`).
Cyclo에서 **Inference → Real Robot Deploy**를 선택하고 Start한다. 정책 출력 12차원은 L 6개, R 6개 순으로
각 Follower 컨트롤러에 나뉘어 전달된다. 현재 자세 유지(hold)와 Slow Start는 각 팔의 Follower 상태만 사용하며,
한쪽 팔 상태가 없거나 오래되면 명령을 보내지 않는다. 처음에는 3D Sim Deploy로 확인한 뒤 전환하고,
작업 반경에서 사람을 제거하고 물리적 정지 수단을 준비한다.

데이터 수집으로 돌아갈 때는 `stop followers` 후 `start both --armed`로 다시 시작한다.

#### Clear 후 자동 정리 (`--release-on-clear`, 기본 꺼짐)

`python3 tools/omx_dual_teleop/omx.py start followers --armed --smooth --release-on-clear`

Cyclo에서 추론이 INFERENCING까지 갔다가 READY로 돌아오면(Clear 버튼, 세션 종료·오류) 호스트 감시기
`release_on_clear.py`가 `park.py`로 양팔을 스무더의 느린 SYNC(0.3 rad/s)로 접은 자세(학습 시작 자세 평균,
UNVERIFIED)까지 옮긴 뒤 Follower 유닛을 종료해 토크를 끕니다. Stop(일시정지)은 토크를 유지합니다.
모델 로드 실패처럼 INFERENCING에 도달하지 않은 경우에는 동작하지 않습니다. `--smooth` 없이는 거부합니다
(스무더 없이 자세 명령을 보내면 컨트롤러가 그대로 점프하기 때문). 토크가 꺼질 때 팔이 접힌 자세에서
처질 수 있으니 받칠 준비를 합니다. 로그: `runtime_release_on_clear.log`.

#### 추론 동작 스무딩 (`--smooth`, 기본 꺼짐)

```bash
python3 tools/omx_dual_teleop/omx.py prepare                     # 코드를 바꿨으면 (팔을 끈 상태에서)
python3 tools/omx_dual_teleop/omx.py start followers --armed --smooth
```

- 경로: Cyclo → `/omx/<side>/follower/arm_controller/joint_trajectory` → `smoother.py`
  → `/omx/<side>/smoother/joint_trajectory` → `gripper_guard.py` → `guarded_joint_trajectory` → arm_controller.
- 값(`session.py`의 `FOLLOWER_SMOOTH`, **UNVERIFIED** 시험값): 모터 위치 프로파일의 0.7배
  (약 0.84 rad/s, 6.6 rad/s²), 입력·출력 저역 필터 0.08 s, 시작 동기화 0.3 rad/s.
- 매 실행 시작마다 Follower 실측 자세에서 0.3 rad/s로 첫 명령 자세까지 천천히 맞춘 뒤 따라간다(Cyclo Slow Start와 별개).
  정책이 멈추면(명령 0.3 s 이상 끊김) 마지막 명령을 유지하고 대기하며, 다음 Start에서 다시 천천히 동기화한다.
  Follower가 명령에서 0.6 rad 넘게 0.25 s 이상 벗어나면(걸림·과부하) 멈추고 유닛을 다시 켜야 한다.
- 오프라인 확인(2026-12-11): 그날 실물 기록(시연 31 배치, 46 s)의 명령을 그대로 넣으면 속도 방향 반전이
  초당 6–12회 → 0회, 가속도 상위 1%가 48–194 → 2–6 rad/s², 최고 속도 7.5 → 0.84 rad/s.
  원래 명령과의 차이는 평균 0.01–0.04 rad. Mock Follower 양팔에서 SYNC → TRACK → WAIT 전환과 토픽 연결을 확인했다.
  **실물에서 `--smooth`로 돌린 결과는 NOT RUN.**
- 느려진 만큼 정책이 학습 때보다 늦게 따라가므로, 성공률이 달라질 수 있다.
- 끄기(Rollback): `--smooth` 없이 `start followers --armed`로 다시 시작한다.

> 안전 승인 필요: 이 경로의 명령은 AGENTS.md §8의 Control Manager/Arbiter를 거치지 않고
> Follower 컨트롤러로 직접 전달된다. 저장 자세(Saved Pose)는 양팔 관절 이름이 겹쳐 지원하지 않는다(UNVERIFIED).
> `verify`/`observe`는 Leader 토픽을 전제로 하므로 Follower 전용 모드에서는 Leader 항목이 실패로 표시된다.

#### 조립 보조 (`--assist`, 기본 꺼짐)

T를 U 큐브에 끼우는 작업(`left_U`, `right_T`) 전용이다. 정책 명령과 스무더 사이에 `assist.py`를 넣어, 집기 직전의 위치·손목 각도를
맞추고 들어서 옮긴 뒤 놓는다. 속도 제한(smoother)과 집게 제한(gripper_guard)은 그대로 거친다.

```bash
python3 omx.py start followers --armed --smooth --assist   # Follower 구동: 팔 주변을 비운다
python3 assist_ctl.py auto                                  # 대기 → Cyclo에서 추론 Start를 누르면 진행
python3 assist_ctl.py status                                # 양팔 보조 상태
python3 omx.py stop followers                               # 종료(토크 꺼짐)
```

- 경로: 정책 → `assist.py` → `/omx/<side>/assist/joint_trajectory` → smoother → gripper_guard → arm_controller.
  명령은 `/omx/<side>/assist/command`, 상태는 `/omx/<side>/assist/status`(둘 다 `std_msgs/String`)이다.
- `auto` 순서: camera3로 위치 확인 → T를 정해진 자리로 옮김 → 상자를 중앙에 놓음 → T를 끼움 → 결과 확인 후 추론 일시정지.
  쉬는 팔은 접은 자세로 묶어 둔다.
- 부품 자세: T는 위에서 봤을 때 T자가 보이게 눕히고, 상자는 구멍이 위로 오게 놓는다. 다른 자세면 시작하지 않는다.
- `auto`가 멈추는 경우: 손이 두 번 연속 보임, 두 팔이 동시에 나옴, 부품 수가 다름, 상자가 넘어짐, T가 상자 위에 걸림, 420초 초과.
  멈출 때는 추론만 일시정지하며 토크는 켜져 있다. **비상정지가 아니며 충돌 검사도 하지 않는다.**
- 좌표 변환과 자세 값은 이 카메라 설치와 Task 7 시연에서 구했다. 카메라나 로봇을 옮기면 다시 구해야 한다(다른 환경은 **UNVERIFIED**).
- 실물 결과(2026-12-12, SmolVLA 50k): 개발하며 버전을 계속 바꾼 기록이라 한 버전의 성공률이 아니다.
  무작위 배치 8번 중 4번 완주, 마지막 두 번은 모두 완주. 정책이 움직인 시간은 측정한 성공 실행 4개(정해진 위치 2개, 무작위 2개)에서 19~28 %이고 나머지는 보조 동작이다. 마지막 두 번은 재지 않았다.

## 비구동 검증

실물 세트를 모두 종료한 상태에서만 같은 namespace의 mock 세트를 시작할 수 있다.

```bash
python3 tools/omx_dual_teleop/omx.py start mock-both
python3 tools/omx_dual_teleop/omx.py observe --seconds 15
python3 tools/omx_dual_teleop/omx.py stop mock-both
python3 -B tools/omx_dual_teleop/test_safety.py
```

## 문제 진단

- `PORT_BUSY`: `check`의 포트 점유와 기존 s6/UI 서비스 상태를 확인한다. 다른 프로세스를 임의로 종료하지 않는다.
- `PING role/health verification failed`: 모터 전원·케이블·ID 구성을 확인한다. 역할을 추측해 실행하지 않는다.
- `Not enough bandwidth`: SNAP 두 대를 같은 허브에 두지 않는다. 현재 검증된 포트 배치를 복구한다.
- 카메라 경로/모델 오류: `ls -l /dev/v4l/by-path`, `lsusb -t`, `v4l2-ctl --list-devices`로 배치를 확인한다.
- 실제 FPS가 요청 30보다 낮음: 조명·자동 노출·USB·수신 처리 부하를 구분한다. FPS 저하를 곧바로 전송 손실로 해석하지 않는다.
- 영상 손실 판단: `verify` JSON의 count, fps, max_gap_s, bad_frames와 드라이버 로그를 함께 본다.
  이번 observer는 USB 패킷 손실이나 모든 센서 프레임 누락을 정확히 계수하지는 않는다.
- ROS 수신 없음: domain/RMW, `localhost:7447`, router 로그를 확인한다. 기존 통신 환경을 임의 교체하지 않는다.
- 컨테이너 내부 상세 로그: `/tmp/omx_dual_teleop_state/*.log`, 측정 JSON과 샘플 이미지도 같은 디렉터리에 있다.

로그·샘플·검증 결과는 `runtime/` 아래에 보존되며 Git에서 제외한다.
이미지·데이터셋·체크포인트를 이 도구 디렉터리에 복사하지 않는다.
