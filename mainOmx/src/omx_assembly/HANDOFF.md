# omx_assembly 인수인계 (Task 2: 학습 없는 T–U 조립 제어기)

상태: **PARTIAL / SIM_ONLY**. 실물 로봇 실행 경로 없음(의도적).
최종 갱신: 2026-12-11.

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
| `data/twin_validation/task2-controller-20261211/run_twin.py` | 랜덤 배치 일괄 평가(정답 비교) |
| `data/twin_validation/task2-perception-20261211/` | 인식 검증(실데이터 156프레임, 시뮬 80장면) |

## 검증 결과 (실제 실행)
- 인식(실데이터): 두 블록 154/156, 테이프 오검출 0. 시뮬 80/80.
- 손목 보정(시뮬): 위치 오차 < 0.1 mm, yaw < 0.3°, IoU 0.995. 림: 위 0.59 / 그 외 0.0.
- 조립 검증: 조립 IoU 0.98 vs 소켓만 0.85(분리 명확). 컨트롤러 성공 판정의 거짓양성 0(28회).
- 전체 제어(시뮬, 랜덤 28배치, 워커 2): **26/28** 성공 → 이후 seed 14 수정 단독 재실행 성공 ⇒ 27/28. 실패 1건은 seed 22(양팔 작업공간 밖, 물리적 한계). 성공 시 삽입 깊이 17.0 mm, 오프셋 ≤ 0.3 mm, 거짓 성공 0.
- 조립 판정(실데이터 Task_5): 종료 프레임 53/53 조립, 시작 프레임 0/53(임계 IoU 0.84, gain 0.04 + 손목 림 가림 검사).
- 로봇 실루엣 기반 카메라 보정: 오히려 악화(갭 2.6→6.3 mm) → 폐기.

## 남은 실패 원인 / 할 일
1. 작업공간 밖(양팔 0.37 m 초과, 매트 위쪽 중앙): 물리적 한계(seed 22).
2. (해결) 삽입 시 다리–구멍 yaw 44° 어긋남: roll 한계에서 잘린 배치(±18° 허용)가 원인 → `ALIGN_MIN_COS`(4°), `LEG_OUTWARD_MIN_COS`(5°)로 강화.
3. (해결) 반바퀴 roll이 필요한 경우(T 다리/소켓 구멍이 팔 쪽): 상단 배치에서 yaw = joint1 + roll 이라 위치를 바꿔도 안 됨 → 90°씩 두 번(옆으로 → 재파지). 회전 스테이션은 `spot_with_roll`로 roll 가능한 자리 탐색. 인계는 90° 단위 4방향 허용.
4. seed 14 수정(소켓 2단계 회전) 이후 28배치 전체 재실행은 아직(NOT RUN) — 예외 경로만 바뀜.
5. 속도 단계 상향(현재 느림: 최대 1 rad/s, 정밀 보정 반복) — 도킹 외 구간부터.
6. 실데이터 검증: `assembly_check`를 Task_5 종료 프레임에 적용, 손목 카메라 실영상 보정 확인.
7. 실물 실행: 승인된 Control Manager/안전 계층 경유 필요. 관절 한계 `JOINT_ENVELOPE_RAD`, 서보 gain(중력 FF)은 UNVERIFIED.
8. 검증: 조립 패키지 전용 pytest·ament lint 미작성(NOT RUN).

## 실행
```bash
cd mainOmx
export PYTHONPATH=src/omx_simulation:src/omx_assembly
TWIN_WORKERS=2 python3 data/twin_validation/task2-controller-20261211/run_twin.py 0 28 2   # seed 0..27, 앞 2개 영상
```
주의: 한 프로세스에서 TwinRig 여러 개 만들면 `close()` 안 하면 렌더가 깨짐.
주의: GL 렌더러를 동시에 많이 띄우면(워커 14) GPU hang → 시스템 재부팅(`nvidia-modeset: Error while waiting for GPU progress`). `TWIN_WORKERS=2` 사용.
디버그: `trace_seed.py <seed>`(삽입 추적), `debug_stage.py`, `debug_roll.py`(roll 계획 추적).
