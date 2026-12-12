"""리더(OMX-L) → 팔로워 관절 보정.

- arm_offsets: 리더를 기준 자세(모든 관절 0)에 맞췄을 때 읽힌 값의 반대 → raw + offset = 0
- 그리퍼: 리더 트리거를 놓았을 때/끝까지 당겼을 때 값을 캡처해
  팔로워 그리퍼 [follower_grip_open, follower_grip_closed]로 선형 매핑
"""
import os
from dataclasses import asdict, dataclass, field

import numpy as np
import yaml

from . import scene as S
from .paths import WS

DEFAULT_PATH = os.path.join(WS, 'config', 'leader_calib.yaml')
REF_POSE = np.array([0.0, 0.0, 0.0, 0.0, 0.0, S.GRIPPER_OPEN])   # 영점 캡처 기준 자세


@dataclass
class LeaderCalib:
    arm_offsets: list = field(default_factory=lambda: [0.0] * 5)
    grip_released: float = None      # 리더 트리거 놓음 (raw)
    grip_squeezed: float = None      # 리더 트리거 끝까지 당김 (raw)
    follower_grip_open: float = 0.5
    follower_grip_closed: float = 0.0

    def apply(self, raw):
        q = np.array(raw, dtype=float)
        q[:5] += np.asarray(self.arm_offsets)
        if self.grip_released is not None and self.grip_squeezed is not None \
                and abs(self.grip_squeezed - self.grip_released) > 1e-3:
            t = np.clip((raw[5] - self.grip_released) / (self.grip_squeezed - self.grip_released), 0, 1)
            q[5] = self.follower_grip_open + t * (self.follower_grip_closed - self.follower_grip_open)
        q[5] = np.clip(q[5], 0.0, 1.0)
        return q

    @property
    def grip_done(self):
        return self.grip_released is not None and self.grip_squeezed is not None

    @classmethod
    def load(cls, path=DEFAULT_PATH):
        if not os.path.exists(path):
            return cls()
        with open(path) as f:
            d = yaml.safe_load(f) or {}
        return cls(**{k: v for k, v in d.items() if k in cls.__dataclass_fields__})

    def save(self, path=DEFAULT_PATH):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        d = asdict(self)
        d['arm_offsets'] = [float(v) for v in d['arm_offsets']]
        for k in ('grip_released', 'grip_squeezed'):
            d[k] = None if d[k] is None else float(d[k])
        with open(path, 'w') as f:
            f.write('# 리더(OMX-L) → 시뮬/팔로워 보정값. teleop_leader.py 캘리브레이션 탭에서 생성\n')
            yaml.safe_dump(d, f, sort_keys=False, allow_unicode=True)
        return path
