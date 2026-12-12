# SmolVLA — 말(문장)로 지시받는 모델 (ACT와 비교)

2026-12-11 작성. 결과는 아래 "결과"에 채움.

## 한 줄 요약
ACT는 대상 색을 **상태값 4칸 + 색 강조 영상**으로 받고, SmolVLA는 **문장**("Put the red block in the red box")으로 받는다.
같은 강의장 녹화(v5+v4)로 학습해서, 같은 시험(color_check, swap_check)과 실물 시연으로 비교한다.

## SmolVLA란
Hugging Face가 공개한 작은 VLA(Vision-Language-Action) 모델. 전체 약 4.5억 파라미터 (`lerobot/smolvla_base`).

| 부분 | 하는 일 |
|---|---|
| 영상·언어 모델 (SmolVLM2-500M) | 카메라 영상 + 문장을 함께 읽고 무엇을 할지 이해. 공개 로봇 데이터로 미리 학습됨 |
| 행동 전문가 (약 1억) | 위 결과 + 현재 관절값 → 앞으로 N프레임 관절 움직임. 노이즈에서 시작해 10단계로 다듬음 (flow matching) |

## 우리 학습 방식 (파인튜닝)
- `scripts/train_lerobot.sh`에 `POLICY=smolvla` 추가 → `--policy.path=lerobot/smolvla_base`에서 이어 학습
- 영상 인식 부분은 고정, **행동 전문가 + 관절 입력만 학습** (4.5억 중 1억, 학습 로그 `num_learnable_params=99880992`)
- 카메라 이름 바꾸기: 상단 `top` → `camera1`, 손목 `wrist` → `camera2` (base는 카메라 3대 → `camera3`은 빈 영상으로 자동 채움)
- 예측 길이: base 50프레임(1.7초) → **100프레임(3.3초)으로 바꿈** (ACT와 같게)
  - 녹화에서 처음 잡기까지 평균 4.6초 (v5, 10–90%: 3.3–6.0초). 50프레임이면 끝 지점이 블럭에 닿기 전이라
    color_check(끝 지점에 가장 가까운 블럭)로 판정이 안 됨
  - "방향으로 판정"도 시험해 봤으나 ACT 예측을 앞 50프레임만 잘라 비교하니 끝 지점 판정과 45/62만 일치 → 쓰지 않음
- 데이터: **`block_sort_real_v5_v4`** — 원본 영상(색 강조 없음), 상태값은 관절 6개만(색 원-핫 없음).
  색은 문장으로만 알려 줌 → 모델이 말을 듣고 블럭을 고르는지 시험이 됨 (영상에 정답 색이 표시돼 있으면 말을 안 들어도 맞힘)
  - 변환: `to_lerobot.py --src …/block_sort_real_v5 …/block_sort_real_v4 --episodes v5=27-144 --exclude v5=86,95,108`
- 학습률 등은 SmolVLA 기본값 (lr 1e-4, 워밍업 1000, 코사인 감소)

```bash
POLICY=smolvla DATASET=block_sort_real_v5_v4 STEPS=<스텝> BATCH=8 scripts/train_lerobot.sh
# 결과: models/lerobot_smolvla_<날짜>_block_sort_real_v5_v4/checkpoints/<스텝>/pretrained_model
```
처음 실행 때 인터넷 필요 (base 모델·SmolVLM2 내려받음 → `~/.cache/huggingface`). 체크포인트 안에 토크나이저가 같이 저장됨.

## 실행 (policy_run.py, ACT와 같은 화면)
- `scripts/lerobot_infer_server.py`가 정책 종류를 보고 ACT/SmolVLA를 불러옴. 요청마다 문장을 같이 보냄 (ACT는 무시)
- `lerobot_policy.py`: SmolVLA면 고른 색으로 학습과 같은 문장을 만듦 (`task_text()`), 화면에 "모델 문장" 표시
- `--model smolvla@<스텝>`으로 시작하거나 `[` `]`로 바꿈
- 말로 실행(아래)과 같이 쓰면: "빨간 블럭 넣어줘" → 색 빨강 → 문장 "Put the red block in the red box" → SmolVLA

## 말로 실행 (ACT·SmolVLA 공통, 다시 학습 없음)
`omx_block_sort/command.py`가 말에서 색과 동작을 뽑음. policy_run.py를 띄운 **터미널에 입력 + Enter**, 또는 토픽:
```bash
ros2 topic pub --once /block_sort/command std_msgs/msg/String "{data: '파란 블럭 옮겨'}"
```
| 말 | 동작 |
|---|---|
| "빨간 블럭 넣어줘", "put the red block in the box" | 대상 색 빨강 → 시작 자세가 아니면 이동 → 자동 실행 |
| "파랑" | 색만 고름 |
| "멈춰", "정지", "stop" | 정지 |
| "처음 자세", "home" | 시작 자세로 |
| "성공" / "실패" | 결과 기록 (eval.csv) |

ACT 모델에서 "말로 실행"은 프로그램이 색 이름만 뽑아 넘기는 것(인터페이스)이고, SmolVLA는 **모델이 문장을 직접 읽음**.

## ACT와 비교
| | ACT (색 강조) | SmolVLA |
|---|---|---|
| 색을 알려 주는 법 | 상태값 4칸 + 대상 색만 컬러인 영상 | 문장 |
| 크기 | 약 5,000만 | 4.5억 (학습 1억) |
| 시작점 | 처음부터 | 미리 학습된 모델 |
| 예측 길이 | 100프레임 | 100프레임 (base 50에서 바꿈) |

## 결과 (12-11)
학습: v5+v4 원본 270개, 배치 8, 60k로 시작해 56k에서 멈춤 (12-11 15:26 → 12-12 00:10, 초당 1.8번, RTX 4050 6 GB에서 약 3.7 GB). 5k마다 시험 세트로 채점.

| 저장본 | 고른 색 (무작위 37%) | 색 따라감 | 점수 |
|---|---|---|---|
| 5k | 40% | 20% | 30 |
| 10k | 48% | 0% | 24 |
| 15k | 42% | 9% | 25.5 |
| 20k | 44% | 25% | 34.5 |
| 25k | 48% | 0% | 24 |
| 30k | 50% | 5% | 27.5 |
| 35k | 45% | 0% | 22.5 |
| 40k | 45% | 0% | 22.5 |
| 45k | 47% | 0% | 23.5 |
| 50k | 44% | 0% | 22 |
| 55k | 50% | 0% | 25 |
| (비교) ACT v5+v4 색 강조 @30000 | 94% | 89% | 91.5 |

**55k에서 그만둠 (12-12 00:10)**: 30k 이후 점수 22–25에 머물고 색 따라감은 계속 0% → 더 학습해도 의미 없다고 판단. 저장본은 5k–55k (`last` = 55k).

- **학습 장면**(v5 배치 모드, 블럭 4개)에서는 문장 속 색대로 감: @30000 15/20 (75%), ACT 20/20
- **처음 보는 장면**(시험 세트)에서는 무작위 수준 — 문장만 바꿨을 때 도착 지점 차이가 같은 문장 반복 때 흔들림과 비슷
- 판단: 단어와 블럭의 연결을 학습 때 본 배치에서만 배워 새 배치로 일반화 못 함. ACT도 색 강조 없이는 색을 무시했음 (ISSUES #1, #12)
- 추론 약 0.46초 (GPU) → 덩어리 실행 + 다음 덩어리 미리 추론
- 결론: 시연은 **ACT(색 강조) + 말하기**. SmolVLA는 비교 결과로. 살리려면 블럭 배치를 훨씬 다양하게 녹화
- 발표용 요약: [PPT_RESULTS.md](PPT_RESULTS.md)
