# Codex 인수인계: OMX Task 2 (학습 없는 T–U 조립) — 실물 잡기 개선과 검증

> 주의: 4절의 `data/twin_validation/**` 스크립트와 결과는 gitignore 대상이라 원래 작업 PC에만 있다. 다른 환경이면 사용자에게 받아야 한다.

## 0. 먼저 할 것
- 저장소 루트 `AGENTS.md` 전체를 읽고 MUST/SHOULD를 적용한다.
- 사용자 고정 지시:
  - 사용자에게 보고는 **한국어**로 한다.
  - Build/Test는 실제로 실행한 것만 통과로 보고한다. 나머지는 NOT RUN, FAILED, UNVERIFIED로 표시한다.
  - feature 브랜치에서만 작업하고, push는 요청이 있을 때만 한다.
  - 테스트를 삭제하거나 건너뛰지 않고, 통과시키려고 기준값을 완화하지 않는다.
- **실물 로봇을 움직이는 명령은 매번 사용자 확인을 받은 뒤 실행한다.** 사용자가 직접 앱 버튼을 누르는 실행은 사용자 몫이다.
- 바꾸지 않는 것:
  - 원본 녹화와 데이터셋: `data/cyclo/workspace/rosbag2/**`, `data/raw/**`
  - 공식 MJCF, 공식 open_manipulator 패키지
  - `tools/omx_dual_teleop/devices.json`의 `gripper_limits_rad`(안전 설정, 사용자 결정 사항)
- GPU 주의: MuJoCo 렌더러를 동시에 많이 띄우면 GPU가 멈춘다. 반드시 `TWIN_WORKERS=2` 이하로 실행한다.
- 전체 맥락: `mainOmx/src/omx_assembly/HANDOFF.md`. 특히 "실물 실행"과 "실물 잡기 개선 (2026-12-11 저녁)" 절을 먼저 읽는다.

## 1. 현재 상태
- 브랜치: `feature/mujoco-block-layouts` (push 안 됨). 최근 커밋:
  - `e83442cd` docs: seed 22 평가 세트에서 제외
  - `b17d8acc` docs: 전체 트윈 회귀 기록
  - `30502135` feat: 데모 손목 영상 기준으로 실물 잡기 서보
  - `9626f228` 25 mm 위 모델 기반 보정 → `30502135`에서 제거됨
  - `c2b684b1` fix: 팔로워 명령 stamp 0 (JointTrajectoryController가 "ends in the past"로 거부하던 문제)
  - `3f444dad` fix: gripper_guard 경유 인정, 팔별 잡힘 판정, 관절 범위 밖 휴식 자세에서 안쪽 이동만 허용
  - `1f487db0` fix: T 머리를 소켓 몸통과 정렬
- 시뮬(트윈) 결과: 평가 세트 seed 0~27(22 제외) **27/27 성공**.
  - 삽입 깊이 17.0 mm, 오프셋 ≤ 0.3 mm, 머리 어긋남 ≤ 1.2°.
  - 트윈에서는 손목 영상 서보가 꺼져 있다. 이 결과는 소켓 잡기 자세 변경(84°, 윗면 2 mm 아래)에 대한 회귀다.
- 실물: 1차 실행 1회(2026-12-11). 왼팔이 U를 손가락 끝으로 잡아 미끄러지고 돌아갔고, 사용자가 STOP을 눌렀다.
  - 그 뒤의 수정(서보, 데모 자세, 리더 최대 닫힘 명령)은 **실물 NOT RUN**.

## 2. 이번에 넘기는 작업 (우선순위 순)
1. **실물 잡기 서보 검증과 튜닝.** 사용자가 앱을 실행하고, Codex는 로그와 영상을 분석한다.
   - 실행 명령:
     `cd mainOmx && PYTHONPATH=src/omx_simulation:src/omx_assembly python3 -m omx_assembly.real_app`
     → [연결 · 점검] → 초기 위치 → [시작]. 정지는 빨간 버튼, Space, Esc.
   - 실행 전에 라우터, 카메라, 팔로워(`omx.py start followers --armed`), Cyclo가 켜져 있어야 하고, 리더는 꺼져 있어야 한다.
   - 결과 위치:
     - Cyclo 에피소드: `data/cyclo/workspace/rosbag2/Task_scripted_TU_assembly_MCAP/<n>/`
       - `videos/<n>_0/camera1.mp4`(왼손목), `camera2.mp4`(오른손목)
       - `assembly/`: ticks.csv, events.csv, controller.log, frames/
     - 호스트 사본: `data/raw/assembly_runs/assembly_real_<UTC>_NNNN/`
   - 볼 것:
     - `controller.log`의 `grasp servo step k: px dx/dy ... area r -> move ...`
     - 잡은 직후 손목 영상 블록 위치(`wrist.block_blob`)가 기준에 수렴했는지
     - 잡힌 깊이와 미끄러짐(영상, 그리퍼 측정값)
   - 튜닝 대상(모두 UNVERIFIED 시작값):
     - `real_rig.GRASP_VIEW_REFERENCE` (cx, cy, area, pitch_deg)
     - `controller.SOCKET_GRASP_PITCH` 84°, `SOCKET_PAD_BELOW_TOP_M` 2 mm
     - `skills.SERVO_*` (이득 0.5, 최대 8회, 회당 6 mm, 4 px 종료, ±10° pitch 일치 조건)
   - 사용자 의도: 데모 값은 "초기 좋은 값"일 뿐 최적이 아니다. 실물 결과를 보며 **더 깊고 안정적으로 잡히는 위치를 찾아간다.**
2. **T(오른팔 머리 기울여 잡기)도 같은 서보가 적용됐는지 실물 로그로 확인한다.**
   - 기준: Task_5 9회, pitch ~28°, cx 447, cy 205, 면적 72k. 표본이 적어 cy 편차가 크다.
3. **알려진 한계(트윈 폐루프 시험 `servo_loop_test.py`)**
   - 6.4 mm 어긋나게 시작하면 1.5~2.0 mm, 나쁜 경우 4.4 mm가 남는다. 정확한 잡기의 영상도 블록 상태와 팔 자세에 따라 달라지기 때문이다.
   - 개선 후보: 블록 상태별(opening_up/side/down) 기준값 분리.
4. **각도(yaw) 영상 보정은 꺼져 있다(`SERVO_YAW=False`).** 2D 윤곽 각도는 원근 때문에 모호했다(영상은 맞는데 실제로는 20~27° 틀어짐). 켜려면 더 나은 측정이 필요하다.
5. **그리퍼 세기:** 명령은 리더 최대 닫힘(왼팔 −0.181, 오른팔 −0.199)이지만, gripper_guard가 왼팔을 0.078에서 자른다. 더 세게 쥐려면 `devices.json` 왼팔 min 변경이 필요하고, **사용자가 결정**한다. 제안만 한다.

## 3. 원인 분석 요약 (1차 실물 실행)
- 잡는 순간 엔코더는 계획과 ≤ 2 mrad로 일치했다. 관절 추종은 원인이 아니다.
- 손목 vs 고정 카메라 블록 위치가 일관되게 달랐다(접선 +4~7 mm, 반경 −3~8 mm). 왼손목 장착 모델이 의심되지만 사용자가 장착 보정을 미뤘다. 그래서 장착 모델에 의존하지 않는 영상 비교 서보를 택했다.
- 트윈은 gripper_guard 클램프가 없어서 쥐는 힘이 실물의 약 6배다. 왼쪽 `gripper_affine`은 오른쪽 값을 복사한 것이다.
- 트윈의 손목 카메라 시야는 실물과 다르다. 트윈에서는 손가락이 한쪽만 보이고, 실물에서는 양쪽이 다 보인다. 그래서 서보는 실물 전용이다.
- 실물 관절은 0.5 rad/s에서 joint3가 약 80 mrad 늦고, joint2가 16 mrad 넘어간다. 내려가는 경로 중간이 몇 mm 휠 수 있다.

## 4. 도구와 스크립트 (`mainOmx/data/twin_validation/`, gitignore라 커밋 안 됨)
- `task2-controller-20261211/run_twin.py <start> <stop> [videos]`: 트윈 회귀(seed 22 제외). 예:
  `TWIN_WORKERS=2 PYTHONPATH=src/omx_simulation:src/omx_assembly python3 data/twin_validation/task2-controller-20261211/run_twin.py 0 28 0 --legacy`
- `task2-real-20261211/`:
  - `demo_grasp_pixels.py`: 데모/실행의 잡기 영상 기준 추출. ROS 환경이 필요하다: `source /opt/ros/jazzy/setup.bash`
  - `reference/`: 데모 영상 timestamp json, 추출 결과 csv
  - `servo_loop_test.py`: 트윈 폐루프 서보 시험
  - `wrist_vs_fixed.py`, `grasp_offset.py`, `wrist_height.py`: 분석
  - `mock/`: 가짜 팔로워(도메인 77)와 RealRig, 정지, 앱 시험
    - 실제 앱이 켜져 있으면 포트 47321이 겹친다. `RealRig(..., port=47399)`로 바꿔 실행한다.
    - `mock_follower.py`는 `docker exec -i open_manipulator ... python3 -u -`로 stdin 실행하고, `timeout`으로 감싸서 남지 않게 한다.

## 5. 끝낼 때 보고 (AGENTS.md 15절)
- 보고할 항목: 상태, 변경 파일, 실행한 테스트와 결과, NOT RUN 항목, 안전 영향, 롤백 방법, 다음 할 일
- `HANDOFF.md`를 실제 결과에 맞게 갱신하고 같은 feature 브랜치에 커밋한다.
