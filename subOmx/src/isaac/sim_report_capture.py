"""Run from the Isaac Sim Script Editor after opening the OMX dual scene."""
import asyncio
import base64
import json
from pathlib import Path
import subprocess
import time

import cv2
import numpy as np
import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Gf, Usd, UsdGeom
from isaacsim.core.prims import SingleArticulation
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
            camera = Camera(prim_path=f"{paths[side]}/link5/ReportHand", resolution=(640, 480))
            camera.set_local_pose(translation=np.array([.03, 0, .045]),
                                  orientation=np.array([.5, .5, -.5, -.5]), camera_axes="usd")
            cameras[view] = camera
        top_path = "/World/ReportTop"
        top = UsdGeom.Camera.Define(stage, top_path)
        top.MakeMatrixXform().Set(Gf.Matrix4d().SetLookAt(
            Gf.Vec3d(0, -.06, .90), Gf.Vec3d(0, .04, .12), Gf.Vec3d(0, 1, 0)).GetInverse())
        cameras["top"] = Camera(prim_path=top_path, resolution=(640, 480))
        for camera in cameras.values():
            prim = UsdGeom.Camera(stage.GetPrimAtPath(camera.prim_path))
            prim.GetClippingRangeAttr().Set(Gf.Vec2f(.005, 50))
    initialized = False
    next_frame = 0
    try:
        while process.poll() is None and omni.usd.get_context().get_stage() == stage:
            await app.next_update_async()
            if not timeline.is_playing():
                initialized = False
                continue
            if not initialized:
                for obj in (*arms.values(), *cameras.values()):
                    obj.initialize()
                initialized = True
            now = time.monotonic()
            if now < next_frame:
                continue
            next_frame = max(next_frame + 1 / 30, now)
            joints = {side: {"names": arm.dof_names, "position": arm.get_joint_positions().tolist(),
                             "velocity": arm.get_joint_velocities().tolist()} for side, arm in arms.items()}
            images = {}
            for role, camera in cameras.items():
                rgba = np.asarray(camera.get_rgba())
                if rgba.shape == (480, 640, 4):
                    ok, jpg = cv2.imencode(".jpg", cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGR))
                    if ok:
                        images[role] = base64.b64encode(jpg).decode("ascii")
            process.stdin.write(json.dumps({"joints": joints, "images": images}) + "\n")
            process.stdin.flush()
    finally:
        process.stdin.close()
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


if "report_capture_task" not in globals() or report_capture_task.done():
    report_capture_task = asyncio.ensure_future(publish_manual_recording())
