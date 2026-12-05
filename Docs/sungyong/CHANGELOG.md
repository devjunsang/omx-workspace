# 변경 이력

## 2026-12-05

- 공중조립 연습용 MuJoCo 시뮬을 최상위 `sim_mujoco/` 에 추가했다 (팀 코드 `subOmx/`, `mainOmx/` 와 별도).
  팔로워 2대는 시뮬, 리더 2대는 실물 또는 mock, UI 버튼(IK 조그) 조작, MuJoCo 3D 뷰어 창.
- 카메라를 4대로 늘렸다: 상단, 측면, 왼팔·오른팔 손목(link5 위, 위치 UNVERIFIED).
- 바닥을 검정 판 대신 어두운 회색 무광으로 표시했다 (판 크기 UNVERIFIED).
- 토픽·네임스페이스를 팀 양팔 구성 규칙으로 바꿨다: `/omx/<side>/leader/joint_trajectory` 구독,
  `/omx/<side>/follower/joint_states`·`/omx/cameras/<name>/image_raw` 발행, 리더 TF 접두사 `omx_<side>_leader_`.
  리더 그리퍼 자동 -0.7 명령은 뺐다.
- 리더 시리얼은 팀 `omx_dual_teleop/devices.json` 을 읽는다 (`mapping_confirmed` 일 때만). 공용 `config.example.env`·README 는 수정하지 않는다.
- 안전: 실물용 도메인 30 실행 거부, 실제 리더 모드는 `OMX_ARMED=1` 필요, 리더 값의 NaN·빠진 관절은 무시(정지)하고 목표를 관절 한계 안으로 묶는다
  (NaN 이 들어오면 목표가 한쪽으로 계속 밀리던 버그 수정).
- ament_flake8·pep257 정리와 단위·계약 테스트 26개를 추가했다. 부품 생성기 출력(`tasks.py`)은 값 변화 없이 줄바꿈만 바꿨다.
- 카메라 토픽을 팀 이름 `/omx/cameras/camera1~4/image_raw` 로 바꿨다 (상단 1, 측면 2, 왼팔 손목 3, 오른팔 손목 4 — 대응 UNVERIFIED).
  `frame_id` 는 `omx_cameraN_optical_frame`, 해상도는 팀 프로필과 같은 640×480.
- 문서: `sim/README.md` (의존성·인터페이스·QoS 실측·시간·안전·테스트), `sim/STANDARD_EXCEPTION.md` (Isaac Sim 예외 요청).
