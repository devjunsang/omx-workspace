"""Run from the Isaac Sim Script Editor after opening the OMX dual scene."""
import asyncio
import base64
import json
import math
from pathlib import Path
import subprocess
import time

import cv2
import numpy as np
import omni.kit.app
import omni.timeline
import omni.usd
import omni.ui as ui
from pxr import Gf, Usd, UsdGeom
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.sensors.camera import Camera


async def publish_manual_recording():
    stage = omni.usd.get_context().get_stage()
    paths = {"left": "/World/RightFollower", "right": "/World/LeftFollower"}
    if not stage or not all(stage.GetPrimAtPath(path) for path in paths.values()):
        raise RuntimeError("Open the OMX dual scene before starting the report bridge")
    bridge = Path(__file__).with_name("sim_report_ros.py").resolve()
    process = subprocess.Popen(
        ["/bin/bash", "-c",
         'unset PYTHONHOME PYTHONPATH LD_LIBRARY_PATH; source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=177 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && exec /usr/bin/python3 "$1"',
         "isaac-report", str(bridge)], stdin=subprocess.PIPE, text=True,
    )
    timeline = omni.timeline.get_timeline_interface()
    app = omni.kit.app.get_app()
    arms = {side: SingleArticulation(path, name=f"report_{side}") for side, path in paths.items()}
    cameras = {}
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for side, view in (("left", "front"), ("right", "right")):
            bounds = UsdGeom.BBoxCache(0, ["default", "render"]).ComputeWorldBound(
                stage.GetPrimAtPath(paths[side])).ComputeAlignedRange()
            center = bounds.GetMidpoint()
            offset = Gf.Vec3d(.30 if side == "left" else -.30, -.36, .25)
            camera_path = f"/World/ReportHand_{side}"
            prim = UsdGeom.Camera.Define(stage, camera_path)
            prim.MakeMatrixXform().Set(Gf.Matrix4d().SetLookAt(
                center + offset, center, Gf.Vec3d(0, 0, 1)).GetInverse())
            cameras[view] = Camera(prim_path=camera_path, resolution=(640, 480))
        top_path = "/World/ReportTop"
        top = UsdGeom.Camera.Define(stage, top_path)
        top.MakeMatrixXform().Set(Gf.Matrix4d().SetLookAt(
            Gf.Vec3d(0, -.06, .90), Gf.Vec3d(0, .04, .12), Gf.Vec3d(0, 1, 0)).GetInverse())
        cameras["top"] = Camera(prim_path=top_path, resolution=(640, 480))
        for camera in cameras.values():
            prim = UsdGeom.Camera(stage.GetPrimAtPath(camera.prim_path))
            prim.GetClippingRangeAttr().Set(Gf.Vec2f(.005, 50))
    panel = ui.Window("OMX 수동 조작 및 녹화", width=380, height=410)
    pending = {}
    fields = {}
    with panel.frame:
        with ui.VStack(spacing=4):
            ui.Label("타임라인 Play 중에 각도를 입력하고 적용하세요 (도).", height=26)
            for side, label in (("left", "왼쪽 채널 (RightFollower)"), ("right", "오른쪽 채널 (LeftFollower)")):
                ui.Label(label, height=22)
                for index in range(1, 6):
                    name = f"joint{index}"
                    with ui.HStack(height=24):
                        ui.Label(name, width=65)
                        field = ui.FloatField()
                        fields[side, name] = field.model
                        ui.Button("적용", width=65, clicked_fn=lambda s=side, n=name, m=field.model:
                                  pending.__setitem__((s, n), m.get_value_as_float()))
    initialized = False
    retry_at = 0
    announced = False
    next_frame = 0
    try:
        while process.poll() is None and omni.usd.get_context().get_stage() == stage:
            await app.next_update_async()
            if not timeline.is_playing():
                initialized = False
                pending.clear()
                continue
            now = time.monotonic()
            if not initialized:
                if now < retry_at:
                    continue
                try:
                    for arm in arms.values():
                        arm.initialize()
                    initialized = all(arm.get_joint_positions() is not None for arm in arms.values())
                except Exception:
                    initialized = False
                if not initialized:
                    retry_at = now + 1
                    continue
                for camera in cameras.values():
                    camera.initialize()
                for (side, name), model in fields.items():
                    arm = arms[side]
                    model.set_value(math.degrees(arm.get_joint_positions()[arm.dof_names.index(name)]))
            for (side, name), degrees in tuple(pending.items()):
                arm = arms[side]
                index = arm.dof_names.index(name)
                angle = math.radians(degrees)
                limits = arm.dof_properties[index]
                if math.isfinite(angle):
                    target = max(float(limits["lower"]), min(float(limits["upper"]), angle))
                    arm.apply_action(ArticulationAction(joint_positions=np.array([target]),
                                                       joint_indices=np.array([index])))
            pending.clear()
            if now < next_frame:
                continue
            next_frame = max(next_frame + 1 / 30, now)
            joints = {}
            for side, arm in arms.items():
                names = [f"joint{i}" for i in range(1, 6)]
                indices = np.array([arm.dof_names.index(name) for name in names])
                efforts = arm.get_measured_joint_efforts(joint_indices=indices)
                joints[side] = {"names": names, "position": arm.get_joint_positions()[indices].tolist(),
                                "velocity": arm.get_joint_velocities()[indices].tolist(),
                                "effort": efforts.tolist() if efforts is not None and np.isfinite(efforts).all() else []}
            images = {}
            for role, camera in cameras.items():
                rgba = np.asarray(camera.get_rgba())
                if rgba.shape == (480, 640, 4) and np.any(rgba[:, :, :3]):
                    ok, jpg = cv2.imencode(".jpg", cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGR))
                    if ok:
                        images[role] = base64.b64encode(jpg).decode("ascii")
            process.stdin.write(json.dumps({"joints": joints, "images": images}) + "\n")
            process.stdin.flush()
            if len(images) == 3 and not announced:
                print("OMX Sim 녹화 연결: 양팔 관절과 카메라 3개 송신 중")
                announced = True
    finally:
        panel.destroy()
        process.stdin.close()
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


if "report_capture_task" not in globals() or report_capture_task.done():
    report_capture_task = asyncio.ensure_future(publish_manual_recording())
