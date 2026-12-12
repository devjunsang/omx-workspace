# omx_assembly 인수인계 (Task 2: 학습 없는 T–U 조립 제어기)

상태: **PARTIAL**. 시뮬 검증과 첫 실물 실행 기록이 있다. 영상 서보 추가 이후 실물 검증은 NOT RUN.
최종 갱신: 2026-12-12.

## 목표 (사용자 결정 사항)
- 모방학습 모델 미사용. 고정 카메라(camera3/4)로 대략 인식 → 손목 카메라(1인칭)로 근접 보정 → 스크립트 동작 → 매 단계 재인식·검증·재시도.
- 왼팔: U(소켓) 구멍을 위로(한 번에 90°씩: 잡고-회전-내려놓기) → Task_5 위치(0.0054, -0.0717)에 배치. yaw는 오른팔 radial 방향(도킹 정렬용, 사용자 승인).
- 오른팔: T를 눕혀 다리가 바깥을 향하게 스테이징 → 머리 기울여 잡기 → 다리 수직 → 삽입. 소켓이 목표 영역+구멍 위일 때만 도킹.
- AprilTag 사용 안 함(문제 생기면 그때). 블록 위치는 고정하지 않음(어디 있든 인식해서 수행).
- 속도: 먼저 느리게 확실히 → 이후 점점 빠르게. 도킹만 신중, 나머지는 신속(도킹도 가능하면 마지막에 가속).
- 5번 관절(roll) 회전 시 현재·목표 자세 모두 가능한 그리퍼 자세를 선택할 것(구현: `Skills.choose_roll`).

## 파일
| 파일 | 내용 |
|---|---|
| `omx_assembly/parts.py` | CAD 치수, 면, 정지 상태(female opening_*, male leg_up/leg_down/lying±x/±y) |
| `omx_assembly/cameras.py` | 핀홀 카메라, 삼각측량 |
| `omx_assembly/perception.py` | 고정카메라 인식(흰색 블롭, 테이프 제거, 상태 피팅, 구멍 림), `assembly_check`(조립 검증), `rebuild_block` |
| `omx_assembly/wrist.py` | 손목 카메라 look-down(피치 41°에서 광축 수직), 왜곡 보정, 실루엣 정밀 보정, 림 검사 |
| `omx_assembly/kinematics.py` | 5축 IK(도구점=손가락 패드 중점), 그리퍼 hull, 중력 토크 |
| `omx_assembly/skills.py` | 잡기/놓기/90° 회전/끌어오기/기울여 잡기/삽입, 엔코더 보정+중력 피드포워드, roll 계획 |
| `omx_assembly/controller.py` | 양팔 상태기계, 인계(handover), 빈 자리 선택, 라운드 재시도 |
| `omx_assembly/twin_rig.py` | MuJoCo 트윈 실행기(SIM_ONLY). `close()` 필수(GL 컨텍스트) |
| `omx_assembly/twin_layouts.py` | MuJoCo 기준 양팔 공통 도달 영역의 랜덤 배치 생성 |
| `data/twin_validation/task2-controller-20261211/run_twin.py` | 랜덤 배치 일괄 평가(정답 비교), 기존 배치는 `--legacy` |
| `data/twin_validation/task2-perception-20261211/` | 인식 검증(실데이터 156프레임, 시뮬 80장면) |

## 검증 결과 (실제 실행)
- 인식(실데이터): 두 블록 154/156, 테이프 오검출 0. 시뮬 80/80.
- 손목 보정(시뮬): 위치 오차 < 0.1 mm, yaw < 0.3°, IoU 0.995. 림: 위 0.59 / 그 외 0.0.
- 조립 검증: 조립 IoU 0.98 vs 소켓만 0.85(분리 명확). 컨트롤러 성공 판정의 거짓양성 0(28회).
- 전체 제어(시뮬, 랜덤 28배치, 워커 2): **26/28** 성공 → 이후 seed 14 수정 단독 재실행 성공 ⇒ 27/28. 실패 1건은 seed 22(양팔 작업공간 밖, 물리적 한계). 성공 시 삽입 깊이 17.0 mm, 오프셋 ≤ 0.3 mm, 거짓 성공 0.
- 이동 평활화 후(아래 '이동 방식') 회귀: seed 0~13 **14/14** 성공(깊이 17.0 mm, 오프셋 ≤ 0.2 mm, 배치당 100~186 s). seed 14~27은 사용자 요청으로 중단(NOT RUN).
- T 머리 방향 수정 후(아래 할 일 9) 회귀: seed 0~13 **14/14** 성공, 머리–소켓 몸통 어긋남 ≤ 0.6°(수정 전 90°), 깊이 17.0 mm, 오프셋 ≤ 0.2 mm.
- 조립 판정(실데이터 Task_5): 종료 프레임 53/53 조립, 시작 프레임 0/53(임계 IoU 0.84, gain 0.04 + 손목 림 가림 검사).
- 로봇 실루엣 기반 카메라 보정: 오히려 악화(갭 2.6→6.3 mm) → 폐기.

## 이동 방식 (SIM_ONLY pacing, 실물 UNVERIFIED)
- 모든 이동: 최고 관절속도 `MAX_JOINT_SPEED_RAD_S`(1.0) 이하. 지정 시간은 느리게만 가능(`twin_rig._paced`).
- 속도 프로파일: `RAMP_S`(0.35 s) 부드러운 가속 → 등속 → 감속(`_cruise_profile`, 가속도 연속).
- 직선 이동: 3 mm 경유점을 멈추지 않고 하나의 궤적으로(`TwinRig.move_path`, `Skills.go_path`), 끝에서만 엔코더 보정.
- 마찰 보상: 서보가 정지마찰로 약 15 mrad 덜 가는 것을 이동 방향으로 점진 보상(`FRICTION_COMP_RAD`). 보정 전 잔여 오차 중앙값 4.3 → 1.4 mm.
- 삽입: 림 3 mm 위까지 부드럽게 → 정밀 정렬 → 10 mm/s로 진입(`ENTRY_*`). 입구에서 9 mm 툭 떨어지던 것이 약 3 mm 미끄러짐으로 감소(잔존).
- 정밀 보정은 관절이 더 안 움직이면(접촉·바닥) 중단(`PRECISE_BLOCKED_RAD`).
- 실시간 보기: `data/twin_validation/task2-controller-20261211/view_twin.py <seed> --speed 1` (`MUJOCO_GL=glfw`). data/는 git 미추적.

## 실물 실행 (2026-12-11 추가, 실물 동작 NOT RUN)
사용자 결정: 프로젝트 안전 규칙 통과 확인됨 → 실물 실행 환경 구성, 정지(연결 끊기) 버튼 필수.
- 구조: 호스트(`real_app` UI + 제어기 + `RealRig`, MuJoCo는 기구학만) ↔ 로컬 소켓 ↔ 컨테이너 `open_manipulator` 안의 `real_bridge.py`(rclpy, `docker exec -i`로 stdin 전달, 설치 없음). 호스트에 rmw_zenoh가 없고 컨테이너에 MuJoCo/SciPy가 없어서 분리.
- 명령: `/omx/<side>/follower/arm_controller/joint_trajectory`에 단일점 setpoint 100 Hz(리더 스트림과 같은 형태, `header.frame_id=omx_assembly`). 최고 관절속도 기본 0.5 rad/s(`--max-speed`). 중력 FF는 기본 끔(`--gravity-ff`).
- 안전: 시작 전 점검(follower-only arm_controller, joint_states 신선, 리더 없음, 다른 명령 없음) / 틱마다 STOP 래치, joint_states 0.25 s 지연, 외부 명령, 추종오차 0.35 rad, setpoint 점프, 관절 envelope, 제어기 연결 끊김(이동 중 포함) → 측정 자세 0.5 s 유지 후 명령 거부. 자동 재개 없음(다시 '연결 · 점검'). 소프트 STOP은 물리 E-Stop 대체 아님.
- 기록(사용자 요청: Cyclo 레코딩 형식 + 추가 데이터): [시작] 시 `cyclo_recording.py`(cyclo_intelligence 컨테이너, `/data/recording` START/FINISH)로 **일반 Cyclo 에피소드(robotis_v2)** 를 `/workspace/rosbag2/Task_<num>_<name>_MCAP/<n>/`에 저장(기본 `Task_scripted_TU_assembly_MCAP`, `--task-num/--task-name`). MCAP 토픽: follower joint_states, follower 명령(`arm_controller/joint_trajectory` = 실물 추론 action과 같은 토픽), camera_info, **추가 `/omx/assembly/events`**(std_msgs/String JSON: 제어기 로그·판단·정지). 영상은 Cyclo 비디오 파이프라인(mp4+timestamps). 저장 후 **`<episode>/assembly/`** 에 추가 데이터 복사(ticks.csv: 틱별 명령·위치·속도·effort, events.csv, controller.log, frames/, run.json, bridge.log). 호스트 사본: `data/raw/assembly_runs/assembly_real_<UTC>_NNNN/`. Cyclo가 꺼져 있으면 브리지가 자체 MCAP(카메라 JPEG 포함)으로 대체. 주의: 리더 action 토픽이 없으므로 기존 LeRobot 변환(리더 action 기준)에는 그대로 쓰이지 않음. effort는 follower가 내보내지 않아 NaN(토크 미측정).
- 흐름(사용자 요청): [연결 · 점검] 통과 → 확인 → 양팔 초기 위치로 0.25 rad/s 이동 → [시작]부터 녹화와 조립.
- 실행: 라우터·카메라·양팔 follower-only 기동 후 `PYTHONPATH=src/omx_simulation:src/omx_assembly python3 -m omx_assembly.real_app` → 연결 · 점검(초기 위치로 천천히 이동) → 시작. 정지: 빨간 버튼 / Space / Esc.
- 검증(실제 실행): 실 ROS 그래프 읽기 전용 점검(팔·카메라 꺼짐 → BLOCKED 정상 보고). MOCK_ONLY(도메인 77 가짜 follower): 홈 이동, 30 mm 직선(29.9 mm), 그리퍼, STOP 1.0 s 내 정지·이후 거부, 제어기 강제종료 시 즉시 정지·유지, joint_states 끊김 0.5 s 내 정지, MCAP/CSV 기록, Cyclo 없을 때 대체 기록 + events 토픽, 앱 흐름(점검→초기위치→시작→해제, 숨긴 창). 실 Cyclo `/data/recording` 서비스 응답 확인(START는 실행 안 함 - 원본 데이터 폴더에 시험 에피소드가 생기므로). 실물 동작·실영상 인식·손목 영상 보정은 NOT RUN.
- UNVERIFIED(실물): 마찰 보상 15 mrad, 중력 FF gain, 그리퍼 열림/닫힘·잡힘 판정값, 손목 카메라 장착, 관절 envelope, 오늘의 고정 카메라 보정.

- 실물 첫 실행(2026-12-11): 왼팔 U 파지가 손가락 끝에 걸려 달랑거리고 회전 중 미끄러짐. 그리퍼 세기는 gripper_guard(왼팔 min 0.078)로 리더 최대와 같음. 측정: 쥔 위치 0.112~0.118(데모 0.083), 손목 look 높이 오차 +1.7~2.5 mm(모자라지 않음). 대응: 수직 파지 직전 블록 위 25 mm에서 손목 영상 수평 보정(`Skills.pre_grasp_shift`, `wrist.refine_shift`, IoU ≥ 0.8일 때만 적용). 트윈 seed 0~3 4/4, 보정량 ≈ 0 mm. 실물 효과 UNVERIFIED.

## 실물 잡기 개선 (2026-12-11 저녁, 인수인계용 — Codex 포함)
상황: 실물 1차 실행에서 왼팔 U를 손가락 끝으로 잡아 미끄러지고 회전 중 돌아감. 사용자 결정: 손목 카메라 장착 보정은 시간 없음 → **손목 영상 피드백 보정**으로 간다. 데모(Task_5/6)는 '초기 좋은 값'일 뿐 최적 아님 → 실물에서 더 좋은 위치를 찾아갈 것.
- 분석 결과(스크립트 `data/twin_validation/task2-real-20261211/`): 잡는 순간 엔코더는 계획과 ≤2 mrad 일치. 손목 vs 고정카메라 블록 위치가 일관되게 다름(접선 +4~7 mm, 반경 −3~8 mm) → 왼손목 장착 모델 의심. 시뮬은 그리퍼 guard 클램프가 없어 쥐는 힘이 실물의 약 6배. 왼쪽 gripper_affine은 오른쪽 값 복사.
- 데모 기준(`demo_grasp_pixels.py`, 잡은 직후 손목 영상, 왜곡 보정, `wrist.block_blob` 색 분할): U(Task_6, 26회) cx 454.5(IQR 452~456) cy 228(212~247) 면적 135k, 패드 높이 24~27 mm, pitch 84°. T 머리 기울여 잡기(Task_5, 9회) cx 447 cy 205 면적 72k, pitch ~28°, 패드 ~14 mm. 이번 실행 U는 z 17 mm·pitch 90°였고 잡기 직전 블록 cx 280~400 px로 데모 분포 밖.
- 구현:
  - `Skills.servo_grasp`: 잡는 높이에서 손가락 연 채로 손목 영상의 블록 중심(px)을 데모 기준에 맞춤. 위치만 보정(`SERVO_YAW=False`), 최대 8회, 이득 0.5, 회당 ≤6 mm, 4 px 이내면 종료, 면적비 0.5~2 밖이면 보정 안 함. 이미지끼리 비교하므로 장착 오차와 무관하고, 카메라 모델은 보정 방향·크기 추정에만 사용.
  - `wrist.segment`/`block_blob`: 그리퍼 그늘에서도 되도록 색으로 분할(매트 청록 H 70~110 S>45, 손가락 V<70, 블록 옅은 색). 각도는 매트와 맞닿은 윤곽에서만 측정.
  - 기준값은 `real_rig.GRASP_VIEW_REFERENCE`에 있고 실물에서만 사용(시뮬 손목 카메라는 실물과 시야가 다름). 잡기 pitch가 기준 ±10° 안일 때만 적용.
  - 소켓 잡기 자세를 데모와 같게: `controller.SOCKET_GRASP_PITCH` 84°, `SOCKET_PAD_BELOW_TOP_M` 2 mm. 기존 배치(`--legacy`) seed 0~27 27/28(실패 seed 22는 작업공간 밖 배치 → 당시 평가 세트에서 제외) = 평가 세트 27/27, 삽입 깊이 17.0 mm, 오프셋 ≤ 0.3 mm, 머리 어긋남 ≤ 1.2°.
  - 쥐는 명령은 리더를 끝까지 쥔 값(`real_rig.GRIPPER_CLOSE_RAD` 왼팔 −0.181 / 오른팔 −0.199). 단 gripper_guard가 왼팔을 0.078에서 자름 → 더 세게 쥐려면 `devices.json` 왼팔 min 변경이 필요하며 사용자 결정 사항.
  - 이전의 25 mm 위 모델 기반 보정(`pre_grasp_shift`)은 장착 오차에 취약해서 제거함.
- 트윈 폐루프 시험(기준 = 트윈의 정확한 잡기 영상, 6.4 mm 어긋나게 시작): 최종 1.5~2.0 mm와 4.4 mm. 정확한 잡기의 영상도 블록 상태·팔 자세에 따라 달라져 고정 기준 하나로는 수 mm 남음. 영상 각도(yaw) 보정은 원근 때문에 모호(영상은 맞는데 실제 20~27° 틀어짐) → 꺼 둠.
- 2026-12-12 오프라인 확인: 오른팔 T의 `grasp_lean`도 `grasp`를 호출하며 선택된 피치가 데모 기준 ±10° 안일 때 영상 서보를 적용한다. 새 보정점의 역기구학을 풀지 못하거나 영상 미분행렬이 특이해 유효한 이동량을 얻지 못하면 마지막으로 도달한 계획을 유지하도록 수정했다. 역기구학 실패, 특이행렬, 비유한 보정량, 첫 보정 성공 후 다음 보정 실패를 각각 모의 검증했다. 워커 1개로 seed 0의 왼팔 U 폐루프 시험을 재실행했으며, 초기 6.4 mm 오차가 두 파지에서 각각 약 4.2 mm와 2.1 mm 남았다.
- 다음: 실물 실행 → 로그의 `grasp servo step ...` 값과 잡힌 결과 확인. 기준값(cx/cy)과 패드 높이를 조금씩 옮겨 가며 더 깊게 잡히는 위치 탐색. 블록 상태별 기준값 분리 검토. 실물 효과 NOT RUN.

### 왼팔 U 파지 시험 모드

- `real_app`에서 **왼팔 U 파지만**을 먼저 선택하고 [연결 · 점검]을 누른다. 기존 ROS 점검을 통과한 뒤 초기 위치와 파지 명령을 왼팔에만 보낸다. U를 왼팔이 직접 닿는 곳에 놓는다.
- [시작]을 확인하면 고정 카메라로 U의 초기 위치를 찾고, 하강 전에 왼손목 영상의 흰색 윗면 외곽으로 XY를 보정한다. 윗면이 확인되면 한 번 집어 올리고 약 2초 동안 왼손목 영상 세 장과 그리퍼 측정값을 남긴 뒤 기존 STOP으로 종료한다. 파지에 실패하거나 윗면을 확인할 수 없거나 닿지 않으면 그 시도로 끝난다. 그리퍼는 자동으로 열지 않는다.
- 단일 파지에서는 트윈 배치 및 블록 인계 판단에 쓰는 265 mm 반경으로 잘라내지 않는다. 손목 확인 위치의 역기구학을 확인하고, 마지막 XY 보정 뒤에는 하강·파지·들어 올림 경로의 관절 한계와 매트 여유를 계산한 뒤 그리퍼에 명령한다. 2026-12-12 10:06 실물 녹화에서 거부됐던 265.34 mm 위치는 저장 영상으로 다시 추정했을 때 이 경로 검사를 통과했다. 변경 후 실물 동작은 NOT RUN.
- 실물 시험 2·3에서 닫기 직전 패드 높이는 24.6~24.7 mm였다. 시험 2에서는 닫는 중 U가 화면에서 크게 이동했고, 들어 올린 뒤 손가락 사이에 남지 않았다. 시험 3에서는 U를 들어 올렸으나 기존 데모보다 얕게 잡혔다. 두 시험에서 그리퍼 열림은 약 0.31 rad였으며, 저장된 Task_6 데모의 유효한 예에서는 0.419 rad 이상이었다. 단일 파지의 실물 그리퍼 열림을 0.42 rad로 설정하고 닫기 직전 손목 장면을 따로 기록한다. 왼팔 그리퍼 센서만으로 파지 성공을 판정할 수 없을 때 UI는 검증되지 않았다고 표시한다.
- 닫기 직전 영상과 데모 비교는 `data/twin_validation/task2-face-rim-20261212/real-grasp-calibration/`에 있다. 두 실물 회차의 하강 전 손목 영상 4장으로 카메라 평행 이동을 계산했는데, 각 회차에서 얻은 세로 방향 보정은 약 −8.3 mm와 −5.3 mm로 달랐다. 다른 회차의 재투영 오차는 줄었지만 고정 오프셋을 제어에 적용할 만큼 검증되지 않았다. 0.42 rad 변경 이후 실물 동작은 NOT RUN.
- 현재 실물 보정 기준은 `omx_assembly/gripper_reference.json`에 팔별로 저장한다. 왼팔은 실물 시험 4번 프레임 659(열림 0.121 rad, 실물 파지 유지값 0.118 rad와 비슷)의 (430, 220) px, 오른팔은 Task_5 데모 38번 프레임 192의 (365, 321) px다. 패드 안쪽 좌우 경계를 잰 행은 로봇 모델에서 참고했다. **제어에는 x 좌표만 쓰며**, y 좌표는 이미지에 측정 줄을 표시하는 데 사용한다. U와 T의 계획된 파지점을 각각 손가락이 닫히는 방향으로만 보정하고, 파지할 때 왼팔 0.50 rad·오른팔 0.60 rad로 연다. 표시 영상은 `data/twin_validation/task2-face-rim-20261212/gripper-relative/`에 있다. 실물 보정 효과는 NOT RUN.
- 그리퍼 중점 보정을 쓰는 두 파지 경로는 접근 높이에서 현재 XY를 기준으로 방향을 먼저 맞춘다. 이후 같은 방향으로 목표 위치까지 이동한다. 닫기 전 위치를 다시 보정할 때도 물체 위로 물러난 뒤 파지 방향을 유지하며 이동한다.
  - 2026-12-12 검증(MOCK_ONLY 트윈): MuJoCo에서 이 경로를 강제로 켜고 영상 중점 보정은 생략해 seed 0~3을 실행했다. 4/4 조립 성공(깊이 17.0 mm, 오프셋 ≤ 0.23 mm). 방향을 돌리는 동안 공구 XY 이동은 최대 3.0 mm였고, 회전 직후 닫힘축 오차는 ≤ 1.1°였다. `colcon test` 32건 통과. 실물 동작은 NOT RUN.
- 2026-12-12 실물 왼팔 U(`assembly_real_20261212T015436Z_0001`): 방향 먼저 정렬 후 이동은 동작했고, 0.50 rad로 벌려 U는 잡혔다. 닫기 전 중점 보정은 블록 맞춤 IoU 부족으로 건너뛰었다. 사용자 관찰로는 그리퍼가 영상에서 조금 더 왼쪽으로 가야 했다. 시험 4번 프레임 657~659에서 손가락 중점이 열림 0.193→0.121 rad 동안 약 405→430 px로 이동해, 왼팔 기준 x를 414.5에서 430 px로 옮겼다. 이 값은 중점 보정의 맞춤이 성공할 때만 제어에 쓰인다. `gripper-relative/left-gripper-center.png`는 이전 기준을 그린 그림이다. 변경 후 실물 동작은 NOT RUN.
- **2026-12-12 실물 파지 단순화 (`demo-preclose-v1`, 사용자 결정)**: 보정이 너무 많아 실물 파지 보정을 하나로 줄였다. 시뮬은 바꾸지 않았다.
  - 순서: 고정 카메라와 손목 look-down 인식 → 접근 높이에서 방향 먼저 정렬 → 이동 → 하강 → 파지 높이에서 손가락을 벌린 채 `Skills.servo_grasp`로 데모의 닫기 직전 손목 화면에 맞춤 → 닫기.
  - 실물에서 끈 것: 윗면 외곽선 이동(`real_app`이 `socket_top_outline=False`로 실행), 그리퍼 중점 보정(`RealRig`가 `grasp_midpoint_reference`를 두지 않음). 코드는 남겨 두었다.
  - 기준: `real_rig.GRASP_VIEW_REFERENCE`. Task_6과 Task_5에서 30 mm 들어 올린 뒤에도 블록이 손가락 사이에 남은 회차만 골랐다(왼팔 U 30회, 오른팔 T 17회). 각 회차의 닫기 직전 블록 화면 위치를 닫힌 시점의 카메라 자세로 옮긴 값의 중앙값이다. 조작자가 닫는 동안 약 12 mm 움직였기 때문이다. 왼팔 (378, 265) px, 오른팔 (319, 242.5) px. 떨어뜨린 왼팔 회차는 더 얕게 잡았다(공구 높이 30.5 mm, 잘 잡은 회차 25.6 mm). 분석 스크립트·CSV·회차별 시트: `data/twin_validation/task2-good-grasp-20261212/`. 왼팔 기준의 사분위 범위는 cx 281~404 px로 넓다.
  - 열림: `real_rig.GRASP_OPENING_RAD` 왼팔 0.50, 오른팔 0.60 rad.
  - 직전 실물 회차(`assembly_real_20261212T015436Z_0001`)의 닫기 직전 영상에서 블록은 (254, 192) px였다. 새 기준을 적용하면 서보가 닫힘 방향으로 약 10 mm, 전체 약 12.7 mm 움직인다고 오프라인으로 계산했다. 사용자가 관찰한 "그리퍼가 더 왼쪽으로"와 방향이 같다. 실물 동작은 NOT RUN.
  - UI 제목, 상단, 첫 로그와 `controller.log` 첫 줄에 `demo-preclose-v1 @ <커밋>`을 표시한다. 미커밋 변경이 있으면 `+미커밋 변경`을 붙인다. 다음 조정에서는 `GRASP_PROFILE`을 올린다.
  - 실물 결과를 볼 때는 `controller.log`의 `grasp servo step ...` 줄(픽셀 오차, 이동 mm)과 닫기 직전 손목 영상을 확인한다.
- **2026-12-12 `demo-preclose-v2` (실물만, 사용자 결정)**: v1 실물 회차(`assembly_real_20261212T022125Z_0001`)는 잡았다. 다만 서보가 매번 8단계를 다 쓰며 약 24초 동안 오갔다. 화면 세로 중심(cy)은 블록 윗부분이 잘려 잘 수렴하지 않았다(−30 → −89 px). 가로(cx)는 첫 단계에 맞았다.
  - 파지 보정: `Skills.one_shot_view_correction`. 파지 높이에서 손가락을 벌린 채 한 번 보고, 닫힘 방향으로만 한 번 직선 이동한다. 데드밴드 15 px, 최대 10 mm이고 cy는 쓰지 않는다. `RealRig.one_shot_view_correction=True`일 때만 동작하며 시뮬은 기존 서보 그대로다.
  - 소켓: `Assembly(rough_socket=True)`(실물 앱). 왼팔이 직접 구멍 위로 놓았으면, 고정 카메라가 구멍을 못 보더라도(아래를 향한 것으로 보이지 않는 한) 믿는다. 위치 30 mm, 방향 15° 안이면 바로 오른팔 작업으로 넘어간다. 오른팔은 소켓의 인식 위치에 끼운다. 허용값은 UNVERIFIED.
  - 검증: `colcon test` 47건 통과(한 번 보정·소켓 허용 테스트 추가). 사용자 요청으로 MuJoCo 확인은 하지 않는다. 실물 동작은 NOT RUN.
- **2026-12-12 `demo-preclose-v3` (실물만, 사용자 결정)**: v2 회차(`assembly_real_20261212T022805Z_0001`)에서 소켓은 한 번에 놓고 바로 오른팔로 넘어갔다. 왼팔 보정은 7 px로 이동 없음이었다.
  - 왼팔이 짧게 잡는다는 사용자 관찰: 그 회차의 파지 높이 손목 화면을 데모 닫기 직전 화면과 맞추려면 팔 바깥쪽으로 8.8 mm, 닫힘 방향으로 −0.8 mm가 필요했다. `real_rig.GRASP_REACH_EXTRA_M[('left','female')] = 0.008`로 정했고, `Skills._reach_further`가 파지점만 닫힘축에 수직인 바깥쪽으로 옮긴다(블록 위치는 그대로라 손 안 자세에 반영된다). UNVERIFIED.
  - 오른팔이 T를 눕힌 뒤 "T not found"로 멈춘 원인: T는 두 고정 카메라 모두에 보였다. camera4 가장자리(59 px)에서 두 화면으로 계산한 높이가 5.1 mm로 나와 테이프 기준(6 mm 미만)에 버려졌다. `detect_blocks(..., single_view_fallback=True)`(실물 앱)는 높이 3~6 mm 쌍을 버리지 않고, 화면 가장자리에서 더 먼 쪽 한 카메라로 기존의 한 카메라 판정(맞춤 IoU 0.8 이상)을 받게 한다. 이 회차 마지막 장면 3개에서 T를 camera3 단독으로 찾았다(누운 T, (0.146, 0.012) m). 이전 두 회차의 판정은 같다.
  - 검증: `colcon test` 53건 통과. MuJoCo 확인은 하지 않는다(사용자 요청). 실물 동작은 NOT RUN.
- **2026-12-12 `demo-preclose-v4` (실물, 사용자 결정)**: v3 두 회차(`024041Z`, `024931Z`)를 분석했다.
  - 속도: 실물 기본 관절 속도를 0.5에서 1.0 rad/s로 올려 시뮬과 같게 했다. 연결 직후 초기 위치 이동만 0.25 rad/s다.
  - 구멍 오판: `024931Z`에서 소켓은 처음부터 구멍이 위였다(고정 카메라도 seen up). 그런데 손목 테두리 띠 검사가 0.09로 "아래"로 확정해 소켓을 세 번 뒤집었다. 원인: 조명이 바뀌어 손목 영상의 매트 채도가 29~46으로 떨어졌고, `wrist.segment`의 매트 조건(S > 45)이 매트 대부분을 블록으로 분류했다(화면의 46%). 맞춤 IoU가 0.766으로 떨어져 위치 보정이 채택되지 않았고, 띠가 테두리를 비켜 갔다. 조치: 매트 조건을 H 70~110, S > 20, V < 200으로 바꿨다(시뮬 영향은 확인하지 않음, 사용자 요청). 실물 앱은 `pose_free_rim=True`로 흰 벽 안에 닫힌 검은 테두리 비율(`wrist.enclosed_dark_fraction`)을 먼저 본다. 0.05 이상이면 위, 0.02 이하가 아니면 판정을 보류해 고정 카메라 판정을 유지한다. 기록 영상에서 위 0.11, 막힌 면 0.0이었다.
  - T not found(`024041Z`): T가 두 카메라에서 짝은 맞았지만 모양 맞춤이 camera4 0.91, camera3 0.53이라 최솟값 기준 0.6에 걸렸다. `single_view_fallback`일 때 한 카메라가 0.8 이상이면 그 카메라 하나로 다시 맞춰 받는다. 네 회차의 처음과 끝 장면에서 모두 T를 찾았다.
  - 검증: `colcon test` 56건 통과. 실물 동작은 NOT RUN.
- **2026-12-12 `demo-preclose-v5`**: v4 회차(`035234Z`)에서 오른팔이 일을 하지 못했다. 한 카메라로만 본 T의 머리 방향이 `lying+x`와 `lying+y` 사이에서 바뀌었고, 그때마다 `socket_x_radial`이 바뀌어 소켓 목표 방향이 90° 달라졌다. 그래서 놓인 소켓이 "준비 안 됨"이 되어 왼팔이 다시 놓았다. 사용자 결정: 왼팔이 놓은 자리에 오른팔이 맞춘다. `rough_socket`에서는 구멍이 위이고 목표 30 mm 안이면 방향을 보지 않고 준비로 본다. 이 판정은 `socket_pose`에 실제 위치·방향을 저장하고, 조립 확인(`assembly_check`)도 그 위치·방향을 쓴다. `Skills.insert`는 원래 구멍 위치만 쓴다. 테스트 58건 통과. 실물 동작은 NOT RUN.
- **2026-12-12 `demo-preclose-v6` 두 팔 동시 작업 (실물, 사용자 결정)**: 동시 진행 조건은 소켓이 왼팔 쪽, T가 오른팔 쪽(각 팔 base에 더 가까움)이고, 둘 사이가 120 mm 이상, 각자 top-down 도달 범위 안, T가 도킹 자리 밖일 때다. 그 밖에는 기존처럼 순서대로 한다.
  - 흐름: 첫 라운드에서 `Assembly._run_parallel_phase`가 왼팔 `run_socket`과 오른팔 `prepare_male`(T를 staging 자세까지)을 스레드 두 개로 동시에 돌린다. 둘 다 끝나면 `run_male`이 도킹·확인을 한다. 즉 도킹은 항상 소켓 준비 뒤다. 동시 단계에서 반대팔이 필요하면(`bring_within_reach`, T가 도킹 자리를 막음) `NeedsOtherArm`으로 그 팔의 동시 단계를 끝내고, 상대 팔이 끝난 뒤 순서대로 이어 한다. 동시 단계의 `recover`는 자기 팔만 움직인다. 예상하지 못한 오류가 나면 `rig.stop`으로 두 팔을 모두 멈춘다.
  - 브리지: 세 번째 연결(오른팔 작업용)을 받아 별도 스레드로 처리한다. 퍼블리셔 생성과 ticks/events 기록에 잠금을 걸었다. 각 play는 자기 팔만 검사·전송하고, STOP이나 컨트롤러 연결 끊김은 두 팔을 모두 멈춘다.
  - `RealRig`: `acting_as(side)`로 스레드별 연결을 고른다. 연결마다 잠금이 있어 play 중에 같은 연결로 다른 요청을 보내지 않는다(보내면 브리지가 STOP). `move`/`move_path`는 자기 팔만 보내고, 명령 벡터는 잠금으로 갱신한다. 기구학 `Arm`은 원래 팔마다 `MjData`를 따로 쓴다.
  - 검증: `colcon test` 67건 통과(동시 실행 Barrier 시험, 반대팔 필요 시 순서 전환, 자기 팔만 전송, 연결 라우팅). 격리 ROS 도메인 99에서 브리지가 두 팔 연결로 상태 조회에 응답하고 정상 종료함을 확인했다(동작 명령 없음). 실물 동시 동작은 NOT RUN. 두 팔 충돌 방지는 시작 배치 조건뿐이고 실시간 간섭 검사는 없다(UNVERIFIED 위험).
- **2026-12-12 `demo-preclose-v7` 동작 연결 속도 (실물만)**: v6 회차 `043011Z`의 정지 시간을 분석했다.
  - 두 팔이 같은 장면을 동시에 다시 인식하느라 약 15초 동안 움직이지 않았다. 소켓을 놓은 뒤 조립 확인과 재인식에 약 11초가 걸렸다. 정밀 보정은 0.002 rad를 실물에서 맞추지 못해 동작마다 4번(약 2초)을 다 썼다. 동작 사이 짧은 정지는 84번, 합계 14초였다.
  - 조치: 동시 단계의 두 작업은 시작 인식을 재사용한다(`_reuse`). 왼팔의 마지막 장면이 T 준비 뒤에 찍혔으면 오른팔 도킹도 그 장면을 쓰고, 첫 조립 확인을 건너뛴다(`_skip_first_check`). 실물 rig는 정밀 보정 최대 2번·0.004 rad(`precise_iterations`, `precise_tolerance_rad`), 동작 후 대기 0.08초, 그리퍼 뒤 대기 0.05초로 줄였다. 시뮬 값은 그대로다.
  - 검증: `colcon test` 69건 통과. 실물 동작은 NOT RUN. 정밀 보정 완화로 파지 위치 정확도가 떨어질 수 있다(UNVERIFIED).
- **2026-12-12 첫 실물 조립 성공 (v6 회차 `043317Z`, Cyclo `Task_scripted_TU_assembly_MCAP` 최신 에피소드)**: 동시 작업(블록 간격 123 mm). 왼팔이 소켓을 놓고(85 s), 오른팔이 꽂았다(151 s). 마지막 고정 카메라 장면에서 T가 소켓에 꽂혀 블록 하나로 보인다. 그러나 조립 확인 IoU 0.776~0.781이 기준 0.84에 못 미쳐 확인만 36초 반복하다 실패로 끝났다.
  - `demo-preclose-v8`: 실물은 `assembled_min_iou=0.75`(`controller.REAL_ASSEMBLED_MIN_IOU`)를 쓴다. 소켓만 있는 모양보다 0.04 이상 더 잘 맞아야 한다는 조건, 다른 곳에 T가 보이면 실패, 손목 구멍 가림 검사는 그대로다. 기록 영상으로 다시 돌린 결과: 성공 회차 장면은 조립됨(0.777~0.779 대 0.732~0.733), 블록이 따로 있는 장면은 모두 아님. 테스트 69건 통과. 실물 동작은 NOT RUN.
- **2026-12-12 `demo-preclose-v9` 동작 사이 대기 추가 단축 (실물만)**: v6 회차 `043317Z` 기준으로 한 팔당 동작 사이 정지가 39~53번(회당 약 0.18초), 0.5초 미만 보정 동작이 33~43번(12~15초)이었다. 0.05 rad 미만 작은 동작은 0.35초 가감속과 최소 0.4초 대신 0.1초 가감속만 쓴다. 정밀 보정 동작은 0.1초, 동작 뒤 대기는 0.03초, 그리퍼 뒤 추가 대기는 0초다. 브리지 틱당 이동 제한(0.0235 rad)은 그대로이며, 작은 동작은 그보다 훨씬 작다(테스트로 확인). 0.5~2초 정지(손목 영상 계산)는 그대로다. 테스트 70건 통과. 실물 동작은 NOT RUN(v7~v9 모두 미실행).
- **2026-12-12 `demo-preclose-v10` 오른팔 미리 집기 (실물, 사용자 결정)**: 최근 두 동시 회차에서는 T가 이미 staging 자세라 오른팔이 할 일 없이 기다렸다. `pregrasp=True`(실물 앱)이면 동시 단계에서 T가 staging이 된 뒤 `pregrasp_t`가 손목으로 T를 보고 기울여 잡기를 한 다음, staging 위 운반 높이(9 cm)에서 들고 기다린다(`_held_t`). `run_male`은 T를 들고 있으면 매트에서 T를 찾지 않고, 소켓이 준비되면 `dock_held`로 바로 꽂는다. T를 든 채로는 소켓 손목 보기를 하지 않고 고정 카메라 장면을 쓴다. 미리 집기를 놓치면 기존 도킹 집기로 돌아간다. 꽂기 계획이 실패하면 `recover`가 T를 집었던 자리에 내려놓는다. 테스트 72건 통과. 실물 동작은 NOT RUN. 운반 높이 대기 위치와 왼팔 도킹 동작 사이 간격은 약 15 cm로 추정했다(실측 아님, UNVERIFIED).
- **2026-12-12 실행 버전 선택 (실물 UI, 사용자 결정)**: 실물에서 마지막으로 돌린 버전은 v6(`043317Z`, 꽂기 성공)이다. UI에 "실행 버전: v10 (기본) / v6 (실물 검증)" 선택을 두었다(`real_rig.RUN_PROFILES`). v6은 동작 뒤 대기 0.15 s, 그리퍼 뒤 0.2 s, 작은 동작도 0.35 s 가감속·최소 0.4 s, 정밀 보정 4번·0.002 rad·0.3 s, 인식 재사용 없음(`Assembly(reuse_perception=False)`), 오른팔 미리 집기 없음이다. 파지·소켓·인식·병렬 조건과 조립 판정 0.75는 두 버전이 같다(v6 당시 판정 기준 0.84는 되살리지 않음). 선택은 [연결 · 점검] 때 적용되고, `controller.log`의 `run profile ...` 줄과 `run.json`의 `run_profile`에 남는다. 테스트 76건 통과. 실물 동작은 NOT RUN.
- **2026-12-12 고정 카메라 짝짓기 수정 (실물 `081724Z`, v10)**: 오른팔이 T를 미리 집은 뒤 왼팔이 "socket not found"를 반복하다 끝났다. 소켓은 두 카메라에 구멍이 위로 또렷이 보였다. 원인 둘: (1) camera3의 소켓 광선과 camera4의 위쪽 종이 테이프 광선이 매트 위 93 mm에서 0.4 mm 간격으로 우연히 만나, 간격 순 짝짓기가 소켓을 테이프와 먼저 묶고 높이 범위 밖으로 버리면서 소켓 덩어리를 소모했다. (2) 진짜 소켓 짝의 광선 간격이 9.7 mm로 허용치 8 mm를 넘었다. 조치: 너무 높은 짝은 덩어리를 소모하지 않는다(바닥 높이의 테이프 짝은 그대로 소모). `MAX_RAY_GAP_M` 8 → 12 mm. 기록된 156장면(02:21Z~08:17Z) 재생: 블록을 잃은 장면 0, `081724Z`의 소켓이 보이는 19장면에서 소켓(구멍 위, 도킹 자리에서 15 mm)을 찾음, `043317Z`에서 놓치던 3장면도 찾음, 27장면은 같은 블록에 위치만 몇 mm 차이. 테스트 78건 통과. 실물 동작은 NOT RUN.
- 기본 Cyclo 기록 위치는 `Task_scripted_TU_assembly_left_grasp_MCAP`이다. `controller.log`의 `left: lift sample`과 `assembly/frames/`를 함께 본다. 화면의 종료 표시는 시험이 끝났다는 뜻이며, 파지 깊이와 미끄러짐은 영상과 그리퍼 측정값으로 판정한다.
- 2026-12-12 검증. 두 패키지의 `colcon build`와 `colcon test --packages-select omx_assembly --python-testing pytest` 10건을 통과했다. MuJoCo seed 0에서 왼팔 파지로 U가 59.9 mm 들렸고, 별도 전체 조립 실행에서 삽입 깊이 17.0 mm, 오프셋 0.23 mm를 확인했다. 새 모드의 실물 동작·Cyclo 에피소드 저장은 NOT RUN이다.

## 남은 실패 원인 / 할 일
1. 작업공간 밖(양팔 0.37 m 초과, 매트 위쪽 중앙): 물리적 한계(seed 22, 평가 세트에서 제외).
2. (해결) 삽입 시 다리–구멍 yaw 44° 어긋남: roll 한계에서 잘린 배치(±18° 허용)가 원인 → `ALIGN_MIN_COS`(4°), `LEG_OUTWARD_MIN_COS`(5°)로 강화.
3. (해결) 반바퀴 roll이 필요한 경우(T 다리/소켓 구멍이 팔 쪽): 상단 배치에서 yaw = joint1 + roll 이라 위치를 바꿔도 안 됨 → 90°씩 두 번(옆으로 → 재파지). 회전 스테이션은 `spot_with_roll`로 roll 가능한 자리 탐색. 인계는 90° 단위 4방향 허용.
4. 이동 평활화 이후 seed 14~27 회귀 미실행(NOT RUN). 도킹 입구 약 3 mm 미끄러짐 잔존(정렬 허용오차 2 mrad ≈ 0.5 mm > 틈 0.25 mm).
5. 속도 단계 상향(최대 1 rad/s 유지 중) — 도킹 외 구간부터. 마찰 보상값은 실물에서 재측정 필요.
6. 실데이터 검증: `assembly_check`를 Task_5 종료 프레임에 적용, 손목 카메라 실영상 보정 확인.
7. 실물 실행: 승인된 Control Manager/안전 계층 경유 필요. 관절 한계 `JOINT_ENVELOPE_RAD`, 서보 gain(중력 FF)은 UNVERIFIED.
8. 검증: 조립 패키지 전용 pytest·ament lint 미작성(NOT RUN).
9. (해결) T 머리가 소켓 몸통과 90° 어긋나게 꽂힘(실물 Task_5 52/53 에피소드는 0°). 눕힌 T의 머리 파지축이 삽입 시 접선 방향이 되므로, 소켓의 같은 로컬 축도 접선이 되게 소켓 yaw를 선택(`Assembly.socket_x_radial`, `socket_target_yaw`, `head_axis_wants_x_radial`).
10. 실물 대비: 삽입은 16 mm까지 명령 후 놓음(다리 17 mm). 명령 경로 마지막 수 mm가 바닥 접촉 뒤에도 이어져 서보가 잠깐 약하게 누름 → 접촉 시 하강 중단 검토(미구현).

## 손목 영상 기준과 이동 프로파일 시험 (2026-12-12)

- `experiments/socket_grasp_benchmark.py`는 MuJoCo 정답 위치에서 U를 잡아 들어 올린다. 정상적으로 들고 2초 동안 유지한 튜닝 시드 0·4·11·12·21의 닫기 직전 영상으로 OpenCV 중심과 면적 기준을 만든다. 검토 시드 9·15·22·23·38에서는 고정 카메라 초기 추정과 손목 영상만으로 파지하고, 정답 좌표는 채점에 사용한다. 초기 추정에 의도적으로 6 mm 위치 오차를 더했다.
- 검토용 다섯 배치에서 파지 직전 XY 오차 중앙값은 무보정 6.88 mm, 영상 고정 기준 1.04 mm, 시점별 투영 기준 2.01 mm였다. 세 방식 모두 5/5 파지에서 들어 올린 뒤 2초 유지 기준을 통과했다. 투영 기준은 검토용 오차가 더 커 고정 기준을 사용한다. 결과와 영상은 `data/twin_validation/task2-grasp-camera-reviewed-20261211T192758Z/`에 있다.
- 첫 실물 에피소드를 다시 읽었을 때 닫기 직전 프레임 7장 중 6장에서 `block_blob`이 값을 냈다. 기존 제어기 로그의 손목 실루엣 보정은 7회 중 4회만 IoU 0.85 이상이었다. `wrist-recognition-real-vs-twin.png`에서 잘림과 가림 차이를 확인할 수 있다. 시뮬의 픽셀 기준은 실물에 적용하지 않았다.
- `experiments/twin_motion_benchmark.py`는 같은 영상 기준으로 작업 시작부터 조립까지의 MuJoCo 내부 시간과, 삽입 중 U 소켓의 최대 평면 이동·회전을 기록한다. 궤적 실험에는 가속도가 이어지는 5차 보간, 모터 무부하 속도와 URDF 제한 중 낮은 값의 80%(현재 모델 3.84 rad/s), 더 넓은 그리퍼 열림을 적용한다. 림의 관절 추종 오차가 허용값을 넘으면 기존 삽입 속도로 낮춘다. 실물 제어 파라미터는 그대로다.
- 이동 검토에서 전 구간 `fast`는 시드 9·22를 모두 삽입했지만 두 시드에서 소켓이 더 크게 움직였다. 후속 `guarded`는 이송을 빠르게 하고 소켓 위로 내려갈 때 기존 정밀 속도 프로파일을 다시 사용한다. 별도 검토 시드 15·23에서 2/2 삽입, 작업 시간 중앙값 122.92→110.33 s(고정 초기화 1 s 제외), 최대 평면 변위 중앙값 1.91→0.34 mm, 최대 회전 중앙값 4.15→1.30°. 시드 23은 평면 변위가 0.25→0.33 mm로 늘었다. 검토용 자세 모두에서 무진동이나 무접촉이 검증된 상태는 아니다. 결과는 `data/twin_validation/task2-motion-guarded-20261211T194028Z/results.json`에 있다.
- 기존 로컬 평가·뷰어의 공통 도달 영역 모드는 `guarded`를 사용하고, `--legacy` 모드는 기존 속도를 사용한다. `--grasp-reference <results.json>`와 `--motion-profile <baseline|moderate|fast|guarded>`를 명시해 시뮬 결과를 비교할 수 있다. 실험 영상을 보려면 `view_twin.py`에 동일 옵션을 준다. 시뮬의 모터 무부하 사양 출처는 [ROBOTIS XL430](https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/)과 [ROBOTIS XL330](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/)이다.

## U 소켓의 면과 구멍 인식 (2026-12-12)

- 윗면 피팅과 관측 판정에는 흰 플라스틱과 매트가 만나는 RANSAC 선분만 사용한다. 검은 림 안의 밝은 영역보다 매트에 닿은 흰색 영역을 선택하며, 림 검출은 별도로 수행한다. 수정 영상에서 흰색은 관측한 외곽, 분홍색은 관측한 림, 주황색은 잘린 화면 경계다. 가려진 사변형의 투영은 추적 초기값으로만 쓰고 영상에 외곽으로 그리지 않는다.
- 현재 손목 영상 검토는 작업대 기준 윗면 한 장을 추적한다. 구멍이 다른 면에 있으면 윗면 추적에 사용하지 않는다. 현재 영상의 방향성 엣지와 RANSAC 외곽선으로 매 프레임 자세를 다시 맞춘다. 직전 윗면 내부의 특징점 중 왕복 옵티컬 플로우와 RANSAC을 통과한 점으로 현재 프레임의 초기 위치를 잡는다. 인접한 두 변의 영상 근거가 있어야 윗면을 확인한 것으로 표시하며, 확인이 연속 3프레임 끊기면 독립 초기 위치에서 재검출한다. 단계별 정지 이미지는 별도로 검사하고, 영상 출력은 원본 프레임 순서대로 처리한다.
- 첫 실물 파지의 연속 322프레임에서 윗면 확인 160장, 일부 확인 111장, 추정 51장이었다. 146장에서 직전 프레임의 옵티컬 플로우 초기값을 사용했다. 닫기 전 마지막 2초의 60장은 모두 윗면이 화면에서 잘려 일부 확인으로 남았다. 결과는 `data/twin_validation/task2-face-rim-20261212/top-face/`에 있다. 세 패키지 빌드와 pytest 22건, 시뮬레이션 시드 11과 22의 단계별 검사도 실행했다. 실물 제어 연동은 NOT RUN.
- `face_vision.py`는 손목 영상에서 옅은 색의 플라스틱 영역을 찾고 매트와 맞닿은 외곽 직선을 RANSAC으로 맞춘다. 화면 테두리 주변 6 px와 검색 영역이 잘라낸 점은 선 피팅에서 제외한다. 고정 카메라와 측정 관절로 투영한 CAD 면은 이 외곽과 방향성 엣지에 맞추고, 가려진 경계는 CAD 투영으로 이어 그린다.
- 구멍 후보는 투영된 구멍 면 안쪽의 닫힌 사각 림과 림의 양쪽보다 어두운 선 조각을 이용해 검증한다. 중심은 림 사각형의 대각선 교점이다. 결과에서 `observed`는 림 변 3개 이상이 확인된 경우이고, `partial`은 인접한 두 변 등의 근거로 일부를 추정한 경우다. `inferred`와 `hidden`은 중심을 반환하지 않는다.
- 첫 실물 에피소드의 왼팔 7회 파지를 사전 손목 확인부터 들어 올린 뒤까지 8장씩 검토했다. `camera1_timestamps.parquet`의 `recv_ns`로 영상과 제어 틱을 맞췄다. RANSAC 결과의 흰 선은 추출한 블록 외곽, 주황색은 블록이 닿은 화면 경계, 분홍색은 구멍 림이다. 점선은 모델 추정이다. JSON의 `frame_cut_sides`와 `search_cut`에서 두 종류의 잘림을 확인할 수 있다.
- 실물 56장 중 구멍 림을 3장에서 확인했다. 모두 사전 손목 확인·접근 중이었다. 나머지는 추정 40장·가림 13장이었으며, 하강과 닫기 직전 각각 7/7에서 흰 윤곽의 잘림을 감지했다. MuJoCo는 시드 11에서 네 단계의 구멍 중심 오차가 최대 0.40 px였고, 옆으로 열린 시드 22에서는 네 단계 모두 중심을 보류했다. 두 시드는 모두 전문가 파지로 들어 올렸다. 삽입은 이 시험에서 NOT RUN.
- 관련 세 패키지의 `colcon build`와 `omx_assembly` pytest 19건을 통과했다. 별도의 린트와 실물 제어 시험은 NOT RUN.
- RANSAC 변경 후 첫 실물 시도만 다시 검사했다. 4 Hz로 추출한 43장 중 32장에서 외곽선을 찾았고, 화면 잘림을 감지한 32장 중 21장에서도 보이는 외곽선을 남겼다. 닫기 직전에는 보이는 외곽 직선 두 개와 구멍 림 일부를 찾았다. 결과는 `data/twin_validation/task2-face-rim-20261212/ransac/`에 있다. 세 패키지 빌드와 pytest 20건을 통과했다.
- 실물 UI에서 윗면 XY 보정을 두 모드의 왼팔 U 파지에 연결했다. 기존 손목 확인으로 파지 자세와 놓을 위치를 계획한 뒤, 파지 지점 위에서 찍은 윗면 영상으로 하강 전 XY를 보정한다. 해당 파지의 닫기 직전 블롭 보정은 끄며, 림 방향 판정과 T 제어는 기존 경로를 쓴다. 적용한 XY는 `controller.log`의 `top_outline_shift_xy_mm`에 남는다. 이 연결 이후 실물 동작은 NOT RUN.
- 기존 실물 녹화로 윗면 XY 보정 후보를 계산했다. 사전 손목 확인에서 7회 중 6회가 검출됐고 후보 이동량은 5.47~8.77 mm였다. 접근 중에는 1회, 하강·닫기 직전에는 0회였다. 이 값은 기존 카메라 및 관절 기록에 기반한 오프라인 추정이다. 결과는 `real-top-outline-preflight/real-face-aperture-review.json`에 있다.

오프라인 실험은 `mainOmx/`에서 아래처럼 재현한다. 실물은 `--attempt 1`을 붙여 첫 이동 구간만 검토할 수 있다. `camera1_frames.csv`는 기존 결과에서 복사하거나 기존 Cyclo의 PyArrow로 원본 Parquet에서 `frame_index,recv_ns` 두 열을 내보낸다. 시뮬레이션의 정답 CAD 자세는 전문가 파지와 오차 채점에 사용한다.

```bash
export PYTHONPATH=src/omx_simulation:src/omx_assembly
episode=data/cyclo/workspace/rosbag2/Task_scripted_TU_assembly_MCAP/0
out=data/twin_validation/task2-face-rim-20261212/review
python3 src/omx_assembly/experiments/wrist_face_review.py "$episode" "$out"
MUJOCO_GL=egl python3 src/omx_assembly/experiments/sim_wrist_face_review.py "$out"
```

동일한 윗면 추적기로 구멍이 위·옆·아래를 향한 세 배치를 비교할 때는 시뮬레이션 검토 명령에 `--seeds 11 22 21 --track-hz 6`을 붙인다. 단계 사이의 영상은 시뮬레이션 시간으로 초당 6장씩 추적하며, 네 단계의 비교 이미지와 상태별 프레임 수를 저장한다. 파지 궤적은 시뮬 정답 자세 기반이고 윗면 검출은 채점에만 사용한다.

세 배치 모두 들어 올렸다. 윗면 확인은 시드 11에서 22/39장, 22에서 25/44장, 21에서 23/39장이었다. 세 배치 모두 접근·닫기 직전·닫는 중의 대표 프레임에서 윗면을 확인했고, 들어 올린 뒤의 대표 프레임은 22번만 일부 확인이었다. 결과는 `data/twin_validation/task2-face-rim-20261212/three-seeds/`에 있다.

### 윗면 검출을 실제 파지 입력으로 사용한 트윈 시험

시뮬레이션에서 고정 카메라의 초기 XY 위치에 6 mm 오차를 준 뒤, 손목 영상에서 관측한 윗면의 네 점을 CAD 수평면에 역투영해 파지 XY를 보정했다. 피치와 그리퍼 방향은 기존 파지 계획을 사용했다. 대조군은 같은 초기 위치와 손목 접근에서 XY를 보정하지 않았다. 시뮬레이션 정답 자세는 채점에 사용했다.

시드 11·22·21 모두 두 방식에서 2초 파지 유지 기준을 통과했다. 윗면 보정을 사용했을 때 닫기 직전 XY 오차는 각각 5.57→1.00 mm, 6.79→1.79 mm, 5.88→0.11 mm였다. 결과와 영상 프레임은 `data/twin_validation/task2-face-rim-20261212/top-outline-grasp/`에 있다. 실물 제어와 삽입은 이 시험에서 NOT RUN.

```bash
MUJOCO_GL=egl python3 src/omx_assembly/experiments/socket_grasp_benchmark.py \
  data/twin_validation/task2-face-rim-20261212/top-outline-grasp-replay \
  --top-outline-seeds 11 22 21
```

트윈 삽입 시험은 같은 보정을 왼팔의 U 파지에 연결하고 전체 조립을 실행한다. 첫 U 파지에 6 mm XY 오차를 넣고, 삽입 채점에는 기존 배치 시험의 기하 판정과 U의 최대 평면 이동·회전을 사용한다.

두 시드 모두 삽입과 정밀도 판정을 통과했다. 시드 11은 깊이 17.01 mm, 중심 오차 0.22 mm, 삽입 중 U의 최대 이동 0.43 mm·회전 2.41°였다. 시드 22는 깊이 17.01 mm, 중심 오차 0.25 mm, 최대 이동 1.37 mm·회전 8.98°였다. 결과는 `data/twin_validation/task2-face-rim-20261212/top-outline-insertion/top-outline-insertion.json`에 있다.

```bash
PYTHONPATH=src/omx_simulation:src/omx_assembly:data/twin_validation/task2-controller-20261211 \
  MUJOCO_GL=egl python3 src/omx_assembly/experiments/socket_grasp_benchmark.py \
  data/twin_validation/task2-face-rim-20261212/top-outline-insertion-replay \
  --insert-seeds 11 22
```

## 실행

랜덤 평가와 뷰어는 블록 원점과 파지 중심을 양쪽 `joint1` 중심 기준 265 mm 원의 교집합에서 뽑는다(`SIM_ONLY`, 기존 `TOP_DOWN_REACH_M`). 두 블록 원점은 70 mm 넘게 띄우고, 안정 자세와 yaw도 시드로 뽑는다. 이 조건은 평면 도달 거리 필터이며 개별 파지의 역기구학이나 충돌 검사 결과는 실행 로그에서 확인한다.

```bash
cd mainOmx
export PYTHONPATH=src/omx_simulation:src/omx_assembly
TWIN_WORKERS=2 python3 data/twin_validation/task2-controller-20261211/run_twin.py 0 28 2   # seed 0..27, 앞 2개 영상
```
새 평가 결과와 영상은 매 실행의 별도 폴더 `shared_reach_*/`에 저장한다. 기존 배치와 비교할 때는 평가나 `view_twin.py` 명령에 `--legacy`를 붙인다. 기존 평가에서만 seed 22를 제외한다.

2026-12-12 검증. 새 방식에서 시드 0~999를 생성했다. MuJoCo 조립 회귀는 시드 21과 22 모두 성공했다(각 삽입 깊이 약 17.0 mm, 오프셋 약 0.2 mm). 나머지 시드의 전체 조립 회귀와 실물 시험은 NOT RUN이다.
주의: 한 프로세스에서 TwinRig 여러 개 만들면 `close()` 안 하면 렌더가 깨짐.
주의: GL 렌더러를 동시에 많이 띄우면(워커 14) GPU hang → 시스템 재부팅(`nvidia-modeset: Error while waiting for GPU progress`). `TWIN_WORKERS=2` 사용.
디버그: `trace_seed.py <seed>`(삽입 추적), `debug_stage.py`, `debug_roll.py`(roll 계획 추적).
