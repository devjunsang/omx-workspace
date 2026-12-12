# block_sort — 색 블럭 분류 (김성용 개인 과제)

카메라로 색 블럭을 보고 같은 색 상자에 옮기는 Pick & Place. MuJoCo 시뮬레이션으로 검증한 뒤 OMX-F 실물에 적용했고, ACT 모방학습과 SmolVLA를 비교했습니다.

| 폴더 | 내용 |
|---|---|
| `src/omx_block_sort/` | 시뮬, 시연 녹화, 학습, 실물 실행 UI (Python, `.venv` 사용) |
| `src/omx_mujoco/` | OMX-F MuJoCo + ros2_control |
| `config/` | 실물 블럭 배치, 상자별 놓는 자세 |

- 실행과 학습 방법: [src/omx_block_sort/README.md](src/omx_block_sort/README.md)
- 문서 (문제·해결 기록, 구조, 강의장 결과): [Docs/sungyong/block_sort/](../Docs/sungyong/block_sort/)
- 데이터셋과 학습된 모델은 용량 때문에 저장소에 넣지 않았습니다.
- 코드가 자기 위치에서 작업 폴더를 찾습니다 (`block_sort/` 아래에 `datasets/`, `models/`, `rollouts/`가 생김, git에서는 제외). 다른 곳의 데이터를 쓰려면 `OMX_BLOCK_SORT_WS=<폴더>`.

## 처음 받았을 때

준비: Ubuntu 24.04 · ROS 2 Jazzy, ROBOTIS 원본 작업 공간 `~/omx_ws` (open_manipulator, mujoco_ros2_control) 빌드돼 있을 것.

```bash
cd <저장소>/block_sort

# 1. 시뮬·UI·녹화용 파이썬 환경
python3 -m venv .venv && .venv/bin/pip install -r src/omx_block_sort/requirements.txt

# 2. (ACT 실행·학습 할 때만) LeRobot 환경, GPU
python3 -m venv .venv_lerobot && .venv_lerobot/bin/pip install lerobot==0.7.0

# 3. ROS 패키지 빌드 (omx_mujoco; omx_block_sort는 COLCON_IGNORE로 빌드 대상 아님)
source ~/omx_ws/install/setup.bash
colcon build --symlink-install && source install/setup.bash

# 4. 시뮬 확인: 자동 시연 1개 → datasets/block_sort_sim
.venv/bin/python src/omx_block_sort/scripts/collect_demos.py --episodes 1
.venv/bin/python src/omx_block_sort/scripts/sim_ui.py          # 3D 화면
```

학습된 모델로 실물 시연하려면 모델 묶음(`export_model.py`로 만든 tar.gz, 스텝마다 약 200 MB)을 받아 이 폴더에 풉니다:

```bash
tar -xzf lerobot_final_act_v5_v4_color_hl_aug.tar.gz -C .      # → models/lerobot_final_act_.../
ros2 launch src/omx_block_sort/launch/follower.launch.py port_name:=/dev/serial/by-id/<팔로워 OpenRB>
.venv/bin/python src/omx_block_sort/scripts/policy_run.py --model final_act_v5_v4_color_hl_aug@30000
```
