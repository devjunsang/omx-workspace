# 워크스페이스 구성 — 데이터 · 모델 · 코드 (12-12 기준)

어디에 무엇이 있고, 최종 시연이 어떤 데이터·모델·코드로 돌아가는지 한 장으로 정리.
git에 올라가는 것은 **코드와 문서뿐**. 데이터·모델·녹화·영상은 용량이 커서 이 노트북에만 있음 (`.gitignore`).

## 이름 규칙 (12-12 바꿈)
최종 데이터·모델은 이름만 보고 알 수 있게 바꿈. 코드가 이름에서 보는 규칙 두 가지는 지킴:
**모델 폴더는 `lerobot_`로 시작** (목록에 뜨는 조건), **색 강조 데이터는 `_hl`로 끝남** (실행 때 색 강조를 켜는 조건 — 지우면 색 강조 없이 돌아서 실패).

| 예전 이름 | 새 이름 |
|---|---|
| `datasets/lerobot/block_sort_real_v5_v4_color_hl` | `datasets/lerobot/final_act_v5_v4_color_hl` |
| `datasets/lerobot/block_sort_real_v5_v4` | `datasets/lerobot/vla_v5_v4` |
| `models/lerobot_act_1211_1300_block_sort_real_v5_v4_color_hl_aug` | `models/lerobot_final_act_v5_v4_color_hl_aug` |
| `models/lerobot_smolvla_1211_1525_block_sort_real_v5_v4` | `models/lerobot_vla_smolvla_v5_v4` |
| `rollouts/` 아래 두 폴더 | 모델 이름에 맞춰 같이 바꿈 |

모델 안 `train_config.json`(모든 저장본)의 데이터 경로·출력 경로도 새 이름으로 고침 → 이어 학습·다시 채점도 그대로 됨.
ISSUES.md·진행 기록에 남은 예전 이름은 그때 기록이라 그대로 둠. `--model v5_v4_color_hl_aug@30000`(예전 명령)도 새 이름에 포함돼 그대로 됨.

## 한눈에

```
녹화 (리더 시연, HDF5)                 변환 (to_lerobot.py)                   학습 (train_lerobot.sh)                    실행 (policy_run.py)
datasets/block_sort_real_v5 ─┐   ┌→ lerobot/final_act_v5_v4_color_hl ─→ ACT  v5+v4 @30000  (최종 시연) ─┐
datasets/block_sort_real_v4 ─┴───┤                                                                          ├→ 실제 OMX-F + 말하기(v)
                                 └→ lerobot/vla_v5_v4 ──────────→ SmolVLA v5+v4 @30000 (비교) ──┘   → rollouts/ (실행 녹화)
```

## 1. 데이터 — `~/omx_color_sort_ws/datasets/` (git 제외)

| 폴더 | 크기 | 내용 | 쓰는 곳 |
|---|---|---|---|
| `block_sort_real_v4/` | 18 GB | 내 노트북 환경 리더 시연 160개 (159개 사용) | 최종 ACT·SmolVLA의 원본 |
| `block_sort_real_v5/` | 19 GB | 강의장 리더 시연 145개 (배치 모드 0027–0144 중 111개 사용) | 최종 ACT·SmolVLA의 원본 |
| `lerobot/final_act_v5_v4_color_hl/` | 1.7 GB | v5+v4 270개, 색 입력 4칸 + **색 강조** 영상 | **최종 ACT** 학습 |
| `lerobot/vla_v5_v4/` | 1.7 GB | v5+v4 270개, 원본 영상 + 관절 6개 (색은 문장으로) | **SmolVLA** 학습 |

에피소드 HDF5 하나 = 블럭 1개 옮기기: 상단·손목 영상(320×240, 30 fps) + 관절 6개 + 리더 명령 6개 + 대상 색 (형식: README "데이터 형식").

**보관으로 옮긴 것** — `~/logan_Study/omx_datasets_archive/` (17 GB, 12-12, 되돌리려면 같은 이름으로 다시 mv)
- `block_sort_real_v3/` (첫 녹화, 색 순서 고정), `block_sort_lab_holdout/` (**시험 세트 24개** — `eval_holdout.sh`를 쓰려면 다시 가져올 것)
- `lerobot/` 예전 변환 6개: v3, v3_color, v4_color(색 강조 전), v4_color_hl, v4_v3_color_hl, v5_color_hl

## 2. 모델 — `~/omx_color_sort_ws/models/` (git 제외)

| 모델 폴더 | 데이터 | 쓰는 저장본 | 시험 세트 점수* | 상태 |
|---|---|---|---|---|
| `lerobot_final_act_v5_v4_color_hl_aug` | v5+v4 색 강조 | **@30000** | **91.5** (94% / 89%) | **최종 시연 모델** |
| `lerobot_vla_smolvla_v5_v4` | v5+v4 원본 + 문장 | @30000 | 27.5 (50% / 5%) | VLA 비교용, 55k에서 그만둠 |
| `lerobot_act_1208_2202_block_sort_real_v4_color_hl_aug` | v4 색 강조 | @30000 | 91.5 | 예비 (v5 전 강의장 모델) |
| `lerobot_act_1211_1104_block_sort_real_v5_color_hl_aug` | v5만 | @25000 | 83 | 비교용 |
| `lerobot_act_1209_2142_…v4_v3_color_hl_aug` | v4+v3 | — | v4와 같음 | 실험 (안 씀) |
| `lerobot_act_1208_1003_…v4_color`, `1207_2153_…v4_color` | v4 색 입력만 | — | 색 무시 (35%) | 문제 확인용 (ISSUES #1) |
| `lerobot_act_1207_1904_…v3` | v3 | — | — | 첫 실물 시험 (7회 실패) |

\* 점수 = (지시한 색으로 감 % + 색 바꾼 가짜 영상에서 색을 따라감 %) / 2. 자세한 표: ISSUES #7·#12, `models/eval_v5_checkpoints.txt`.
각 저장본 폴더 `checkpoints/<스텝>/pretrained_model/`에 가중치·설정·`eval.csv`(실물 실행 결과), 모델 폴더에 `runtime_meta.json`(안전장치 범위·시작 자세 — 데이터 없이 실행 가능).
`export/`: 다른 PC로 옮기는 묶음(tar.gz, v4 모델 2개).

## 3. 실행 녹화·영상 (git 제외)

| 위치 | 내용 |
|---|---|
| `rollouts/lerobot_final_act_v5_v4_color_hl_aug@30000/real/` | 12-12 강의장 ACT 실물 실행 녹화 (HDF5, 실행 중 영상·관절·명령) |
| `rollouts/lerobot_vla_smolvla_v5_v4@30000/real/` | 12-12 SmolVLA 실물 실행 녹화 |
| `report/videos_1212/` | 성공 8번 mp4 (상단 · 모델 입력 · 손목 3칸), `demo_4colors.mp4` (4색 이어 붙임) |
| `report/` | 발표 파일 백업 |
| 바탕화면 `OMX_개인발표_김성용.pptx` | 개인 발표 16장 (빌드 스크립트는 저장소 밖) |

**12-12 강의장 실물 결과** (`eval.csv`)
- ACT v5+v4@30000: 녹화 때 블럭 자리에서 첫 8번 **8/8**. 블럭을 학습 때 없던 자리(상자·로봇 가까이)에 두면 헛잡음 → 전체 36번 중 16번 성공 (ISSUES #13·#14)
- SmolVLA@30000 (덩어리 30): 빨강 4번 모두 실패
- 말하기: "~색 옮겨줘"는 거의 다 알아들음, 짧게 "빨강"은 가끔 잘못 들음

## 4. 코드 — `src/` (git)

```
src/
├─ omx_mujoco/              OMX-F MuJoCo + ros2_control (colcon 패키지)
└─ omx_block_sort/          블럭 정리 (순수 Python, .venv, COLCON_IGNORE)
   ├─ omx_block_sort/       라이브러리
   │   ├─ 시뮬레이션        scene.py · env.py · ik.py · expert.py
   │   ├─ 녹화·데이터       dataset.py · coverage.py · layouts.py · real_layout.py · calib.py
   │   ├─ UI                ui.py · control_panel.py
   │   ├─ 모방학습          highlight.py(색 강조) · act_lite.py(경량 ACT) · lerobot_policy.py(LeRobot 어댑터)
   │   ├─ 실행              policy_runner.py(안전장치·실행 방식·그리퍼 미리 벌림)
   │   └─ 말로 지시         voice.py(마이크→Whisper) · command.py(글자→색·동작)
   ├─ scripts/              실행 프로그램
   │   ├─ 시뮬              sim_ui.py · view_sim.py · collect_demos.py · teleop_leader.py · mock_leader.py
   │   ├─ 실물 녹화         real_view.py (--layout-mode 배치 모드) · ros_env.sh
   │   ├─ 데이터 확인       dataset_viewer.py · check_dataset.py · replay_real_in_sim.py · replay_episode.py
   │   ├─ 학습              to_lerobot.py → train_lerobot.sh (POLICY=act|smolvla, AUG=1) · train_ui.py(경량)
   │   ├─ 시험(로봇 없이)   color_check.py · swap_check.py · eval_holdout.sh · early_stop_watch.py
   │   ├─ 실행              policy_run.py (+ lerobot_infer_server.py) · export_model.py
   │   └─ 기타              make_box_net.py
   ├─ launch/follower.launch.py   팔로워 (ROBOTIS 원본 + 텔레메트리, 리더 명령 중계)
   ├─ config/                     팔로워 ros2_control xacro
   └─ docs/                       아래 문서
config/ (워크스페이스)  real_layout_block_sort_real_v4/v5.json (카메라↔작업대 보정) · leader_calib.yaml(리더 보정, git 제외)
models/early_stop_1211.py · run_1211.sh 등 12-11 학습 돌린 스크립트 (models/ 안이라 git 제외, 같은 내용이 scripts/early_stop_watch.py)
```

가상환경: `.venv` (시뮬·UI·녹화·실행, faster-whisper), `.venv_lerobot` (LeRobot 0.7.0 학습·추론 서버, GPU).

## 5. 문서 — `src/omx_block_sort/docs/`

| 문서 | 내용 |
|---|---|
| `README.md` (패키지) | 실행 방법 전체, 진행 기록, 할 일 |
| `ISSUES.md` | 문제·원인·조치 기록 #1–#14 |
| `STRUCTURE.md` | 이 문서 |
| `PPT_RESULTS.md` | 발표용 숫자 정리 |
| `SMOLVLA.md` | VLA 설명·학습·결과 |
| `DATA_COLLECTION.md` · `TRAIN_AND_RUN.md` · `RUN_ON_LAB_PC.md` | 녹화 · 학습→실행 명령어 · 다른 PC 실행 |
| `LAB_TEST_1212.md` | 12-12 강의장 시험 목록 |

## 6. 최종 시연 띄우기

```bash
# 터미널 1 — 팔로워 (USB 번호가 바뀌어도 되게 보드 이름으로)
ws_me && source src/omx_block_sort/scripts/ros_env.sh
ros2 launch src/omx_block_sort/launch/follower.launch.py \
  port_name:=/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_FDC73ADC50323952582E3120FF061B2A-if00
# 터미널 2 — 실행 화면
ws_me && cd src/omx_block_sort && source scripts/ros_env.sh
~/omx_color_sort_ws/.venv/bin/python scripts/policy_run.py --model final_act_v5_v4_color_hl_aug@30000 --record
#   SmolVLA: --model vla_smolvla_v5_v4@30000 --exec chunk30
# h 시작 자세 → v 누르고 "빨간색 옮겨줘" → 끝나면 y / f
```
