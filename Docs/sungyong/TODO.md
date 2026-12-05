# 공중조립 MuJoCo 시뮬 구현 현황

| 번호 | 항목 | 현재 상태 |
| --- | --- | --- |
| 1 | 표준 예외 승인 (Isaac Sim 대신 MuJoCo 별도 시뮬) | TBD — 승인 필요. 요청서: `sim/STANDARD_EXCEPTION.md`. |
| 2 | 시뮬 장면 (팔로워 2대, 부품, 카메라 4대, 바닥 판) | PARTIAL. 생성·무작위 배치·카메라 4대를 테스트로 확인했다. 부품 치수, 카메라 화각·손목 마운트, 바닥 판 크기는 UNVERIFIED. |
| 3 | 버튼 조작 (IK 조그) | PARTIAL. UI 조그 이동과 도달 불가·관절 한계 표시를 시뮬에서 확인했다. |
| 4 | 실제 리더 2대 원격조작 | UNVERIFIED. mock 리더 2대로 `/omx/<side>/leader/joint_trajectory` → 시뮬 팔로워 추종을 확인했다. 실물 리더 연결은 NOT RUN. |
| 5 | ROS 인터페이스 계약 | PARTIAL. 팀 양팔 구성(`omx_dual_teleop`) 이름 규칙을 따르고 토픽 계약 테스트가 있다. 카메라는 팀 이름 `camera1~4` 를 쓴다. `/omx/...` 네임스페이스, 실물 `camera1~4` 의 위치 대응(상단·측면·손목), 카메라 TF, compressed·camera_info 발행은 TBD — 팀 확인 필요. |
| 6 | 공중 조립 과정 (집기 → 공중에서 끼우기) | PARTIAL. 작업대 위 집기는 성공. 40 mm 캡 잡기는 불안정. 공중 끼우기 전체 시나리오와 과제 2·3 은 재검증 NOT RUN. |
| 7 | 의존성·라이선스 | PARTIAL. 표로 기록했다. PyQt5(GPLv3)와 패키지 Apache-2.0 의 호환 검토는 TBD — 승인 필요. |
| 8 | 성능 | PARTIAL. 카메라 4대에서 화면 약 11 fps, `joint_states` 약 26 Hz (목표 50 Hz). 손목 카메라 갱신 분리 등 개선 필요. |
| 9 | 실물 양팔 세트와 같은 그래프 연결 (rmw_zenoh, 도메인 30) | NOT RUN. 지금은 의도적으로 분리 (도메인 30 실행 거부). |
| 10 | CI | NOT RUN. 팀 저장소에 CI 가 없어 로컬 `colcon test` 만 실행했다. |
