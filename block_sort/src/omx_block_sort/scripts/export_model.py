"""학습한 LeRobot 모델을 다른 PC(같은 코드)로 옮길 묶음 만들기.

  ~/omx_color_sort_ws/.venv/bin/python scripts/export_model.py lerobot_act_1208_1030_block_sort_real_v4_color --steps 20000 40000
  → ~/omx_color_sort_ws/export/<실행 이름>.tar.gz   (스텝마다 약 200 MB)

받는 PC:  tar -xzf <파일>.tar.gz -C ~/omx_color_sort_ws     → models/<실행 이름>/... 로 풀림
그다음 policy_run.py 모델 목록에 바로 나옴.

묶는 것: checkpoints/<스텝>/pretrained_model (추론에 필요한 것만, 이어 학습용 training_state 약 400 MB는 뺌)
        + runtime_meta.json (안전장치 통계: 명령 범위·시작 자세, 녹화 모드)
          → 받는 PC에는 학습 데이터 HDF5(수십 GB)가 없어도 같은 안전장치로 실행됨
"""
import argparse
import os
import sys
import tarfile

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from omx_block_sort.paths import WS  # noqa: E402
from omx_block_sort import lerobot_policy as L  # noqa: E402



def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run', help='models/ 아래 실행 폴더 이름 (예: lerobot_act_1207_2153_block_sort_real_v4_color)')
    ap.add_argument('--steps', type=int, nargs='*', help='넣을 스텝 (기본: 전부)')
    ap.add_argument('--out', default=os.path.join(WS, 'export'))
    args = ap.parse_args()

    run_dir = os.path.join(WS, 'models', os.path.basename(os.path.normpath(args.run)))
    ckpts = sorted(L.lerobot_dirs(os.path.join(WS, 'models')))
    ckpts = [d for d in ckpts if d.startswith(run_dir + os.sep)]
    if args.steps:
        ckpts = [d for d in ckpts if int(os.path.basename(os.path.dirname(d))) in args.steps]
    if not ckpts:
        sys.exit(f'체크포인트 없음: {run_dir} {args.steps or ""}')

    meta = os.path.join(run_dir, 'runtime_meta.json')
    if not os.path.exists(meta):          # 학습 데이터 HDF5에서 한 번 계산해 저장 (추론 서버는 띄우지 않음)
        cfg = L.json.load(open(os.path.join(ckpts[0], 'train_config.json')))
        name = os.path.basename(os.path.normpath(cfg['dataset']['root'] or cfg['dataset']['repo_id']))
        name = name[:-len('_color')] if name.endswith('_color') else name
        eps = sorted(L.glob.glob(os.path.join(WS, 'datasets', name, 'episode_*.hdf5')))
        L.LeRobotPolicy._runtime_meta(ckpts[0], eps)
    if not os.path.exists(meta):
        sys.exit(f'runtime_meta.json을 만들 수 없음 (학습 데이터 HDF5 없음?): {meta}')

    os.makedirs(args.out, exist_ok=True)
    out = os.path.join(args.out, os.path.basename(run_dir) + '.tar.gz')
    with tarfile.open(out, 'w:gz') as tar:
        tar.add(meta, arcname=os.path.relpath(meta, WS))
        for d in ckpts:
            tar.add(d, arcname=os.path.relpath(d, WS))
            print('  +', os.path.relpath(d, WS))
    print(f'완료: {out} ({os.path.getsize(out) / 1e6:.0f} MB)')
    print(f'받는 PC: tar -xzf {os.path.basename(out)} -C ~/omx_color_sort_ws')


if __name__ == '__main__':
    main()
