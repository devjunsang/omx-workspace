"""LeRobot 추론 서버 (ACT · SmolVLA) — .venv_lerobot 파이썬으로 실행 (policy_run.py가 자식 프로세스로 띄움).

ROS·MuJoCo가 있는 시스템 파이썬(numpy 1.x)과 LeRobot venv(numpy 2.x, torch)를 섞지 않으려고
추론만 이 프로세스에서 하고, 표준 입출력으로 원시 바이트만 주고받는다 (pickle 없음).

  .venv_lerobot/bin/python scripts/lerobot_infer_server.py <checkpoints/<스텝>/pretrained_model> [--device cuda]

프로토콜:
  시작 시  stdout 한 줄 JSON: {"chunk": N, "h": H, "w": W, "cams": [...], "device": "...", "state_dim": S,
                               "type": "act"|"smolvla", "language": bool}
  요청     stdin: state float32×S (관절 6 [+ 대상 색 원-핫 4]) + 문장 길이 uint16 + 문장 UTF-8
           + 카메라마다 uint8 H×W×3 RGB (cams 순서). 문장은 SmolVLA만 씀 (ACT는 무시).
SmolVLA: 학습 때 카메라 이름을 camera1/2로 바꿨어도 저장된 전처리기가 같은 이름 바꾸기를 하므로
  여기서는 데이터셋 이름(top, wrist)으로 넣으면 됨. 인터넷 없이 쓰려면 ~/.cache/huggingface에
  SmolVLM2 설정·토크나이저가 있어야 함 (docs/SMOLVLA.md).
  응답     stdout: float32 N×6 (rad, 학습 데이터 action과 같은 관절 순서)
"""
import argparse
import json
import sys

import numpy as np
import torch


def read_exact(f, n):
    buf = bytearray()
    while len(buf) < n:
        b = f.read(n - len(buf))
        if not b:
            return None
        buf += b
    return bytes(buf)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('model_dir')
    ap.add_argument('--device', default='cuda' if torch.cuda.is_available() else 'cpu')
    args = ap.parse_args()

    out = sys.stdout.buffer
    sys.stdout = sys.stderr          # 불러오는 동안 라이브러리 출력이 프로토콜(stdout)에 섞이지 않게

    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.policies.factory import get_policy_class, make_pre_post_processors

    # 미리 학습된 백본/VLM 가중치를 따로 받지 않음 (학습된 전체 가중치를 바로 덮어씀) → 인터넷 없는 PC에서도 실행
    cfg = PreTrainedConfig.from_pretrained(args.model_dir)
    if hasattr(cfg, 'pretrained_backbone_weights'):
        cfg.pretrained_backbone_weights = None
    if hasattr(cfg, 'load_vlm_weights'):
        cfg.load_vlm_weights = False
    policy = get_policy_class(cfg.type).from_pretrained(args.model_dir, config=cfg)
    policy.config.device = args.device
    policy.to(args.device).eval()
    pre, post = make_pre_post_processors(policy.config, pretrained_path=args.model_dir,
                                         preprocessor_overrides={'device_processor': {'device': args.device}})
    # 카메라: 학습 데이터셋 이름(top, wrist). SmolVLA는 정책 쪽 이름(camera1..)이라 데이터셋 정보에서 가져옴
    with open(f'{args.model_dir}/train_config.json') as f:
        tc = json.load(f)
    rename = tc.get('rename_map') or {}
    if rename:                                                # 정책 이름 → 데이터셋 이름 (없는 camera3 등은 뺌)
        back = {v: k for k, v in rename.items()}
        cams = [back[k] for k in policy.config.image_features if k in back]
        h, w = 240, 320                                       # 녹화 영상 크기 (to_lerobot.py), 정책이 알아서 맞춤
    else:
        cams = list(policy.config.image_features)
        h, w = policy.config.image_features[cams[0]].shape[1:]
    chunk = policy.config.chunk_size
    sdim = policy.config.input_features['observation.state'].shape[0]
    out.write((json.dumps({'chunk': chunk, 'h': h, 'w': w, 'device': args.device,
                           'cams': [c.rsplit('.', 1)[-1] for c in cams], 'state_dim': sdim,
                           'type': cfg.type, 'language': cfg.type != 'act'}) + '\n').encode())
    out.flush()

    inp = sys.stdin.buffer
    img_n = h * w * 3
    while True:
        sn = 4 * sdim
        head = read_exact(inp, sn + 2)
        if head is None:
            return
        state = np.frombuffer(head[:sn], np.float32)
        tl = int(np.frombuffer(head[sn:], np.uint16)[0])
        raw = read_exact(inp, tl + img_n * len(cams))
        if raw is None:
            return
        task, base = raw[:tl].decode('utf-8'), tl
        batch = {'observation.state': torch.from_numpy(state.copy()), 'task': task}
        for i, c in enumerate(cams):
            img = np.frombuffer(raw[base + i * img_n:base + (i + 1) * img_n], np.uint8).reshape(h, w, 3)
            batch[c] = torch.from_numpy(img.copy()).permute(2, 0, 1).float() / 255.0   # 학습 때와 같은 [0,1] CHW
        with torch.no_grad():
            b = pre(batch)
            act = policy.predict_action_chunk(b)                  # (1, chunk, 6) 정규화된 값
            act = post(act)                                       # rad
        out.write(act[0].float().cpu().numpy().astype(np.float32).tobytes())
        out.flush()


if __name__ == '__main__':
    main()
