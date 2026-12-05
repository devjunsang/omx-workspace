"""
MuJoCo 기본 3D 뷰어 창 (별도 프로세스).

같은 프로세스에서 카메라 렌더러(glfw)와 뷰어(glfw)를 같이 돌리면 멈춰서,
뷰어는 따로 띄우고 시뮬 상태(qpos)를 공유 메모리로 받아 화면만 그린다.
(뷰어에서 마우스로 물체를 끌어도 시뮬에는 반영되지 않음 — 보기 전용)
"""
import multiprocessing as mp
import time
import warnings

import numpy as np


def _run(task, shared, nq):
    import mujoco
    import mujoco.viewer
    from .mj_scene import build
    warnings.filterwarnings('ignore')   # Wayland 창 위치 경고
    model, data, _ = build(task)
    with mujoco.viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False) as v:
        v.cam.lookat[:] = [0.0, 0.12, 0.1]
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 0.95, 55, -28
        q = np.frombuffer(shared, dtype=np.float64)
        while v.is_running():
            with v.lock():
                data.qpos[:] = q[:nq]
                mujoco.mj_forward(model, data)
            v.sync()
            time.sleep(1 / 60)


class Viewer:
    def __init__(self, task, nq):
        self.ctx = mp.get_context('spawn')
        self.task, self.nq = task, nq
        self.shared = self.ctx.RawArray('d', nq)
        self.q = np.frombuffer(self.shared, dtype=np.float64)
        self.proc = None

    def launch(self):
        if self.proc is None or not self.proc.is_alive():
            self.proc = self.ctx.Process(target=_run, args=(self.task, self.shared, self.nq),
                                         daemon=True)
            self.proc.start()

    def push(self, qpos):
        self.q[:] = qpos

    def close(self):
        if self.proc is not None and self.proc.is_alive():
            self.proc.terminate()
