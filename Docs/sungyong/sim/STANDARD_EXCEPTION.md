# 표준 예외 요청: 공중조립 연습용 MuJoCo 시뮬

상태: **승인 대기** (AGENTS.md §18)

| 항목 | 내용 |
|---|---|
| 대상 규칙 | AGENTS.md §4 개발 환경 — Simulation: Isaac Sim (MUST) |
| 요청 | 공중조립 과제 연습용으로 MuJoCo 시뮬(`sim_mujoco/`)을 Isaac Sim 과 **별도로** 둔다 |
| 사유 | 1) 두 팔이 부품을 마찰로 집어 공중에서 끼우는 접촉 물리 연습이 목적 (팀 Isaac 장면은 실물 관절값을 보여주는 미러). 2) 작성자 PC 에 NVIDIA GPU 가 없어 Isaac Sim 을 실행할 수 없음 |
| 범위 | `sim_mujoco/` 와 `Docs/sungyong/` 만. 팀 코드·Launch·Controller·Isaac 장면은 바꾸지 않음. 통합 Gate 4(Simulation)의 공식 검증은 계속 Isaac Sim 으로 함 |
| 위험 | 1) 물리 결과가 Isaac·실물과 다를 수 있음 (근사 부품 형상, 추정 카메라 화각) 2) 실물 양팔 세트와 같은 토픽 이름 → 같은 도메인이면 혼선 3) PyQt5(GPLv3) 라이선스 |
| 보완책 | 1) 추정값은 문서·코드에 UNVERIFIED 로 표시 2) 실물용 도메인 30 에서는 실행 거부, 기본 42 · LOCALHOST 3) 실물 팔로워에 명령하지 않음, 실제 리더는 `OMX_ARMED=1` 필요 4) 라이선스는 승인 전까지 팀 배포물에 넣지 않음 (대안 PySide6) |
| 기간 | 공중조립 과제 기간 동안. 과제가 끝나거나 Isaac Sim 으로 같은 연습이 가능해지면 재검토 |
| 승인자 | TBD — 승인 필요 |
| 요청자 | sungyong |
| 요청일 | 2026-12-05 |
