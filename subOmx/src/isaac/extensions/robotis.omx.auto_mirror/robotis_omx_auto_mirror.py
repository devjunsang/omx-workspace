"""Attach the OMX mirror only to its stage and only while both arms publish feedback."""

import importlib.util
import json
import os
from pathlib import Path
import subprocess
from threading import Lock, Thread
import time

import carb
import carb.settings
import omni.ext
import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Sdf, Usd

PROJECT = Path(os.environ.get("OMX_ASSET_DIR", Path.home() / "ROBOTIS_OMX")).resolve()
TARGET = PROJECT / "OMX_IsaacSim.usdc"
ROLES = ("Leader", "Follower")
OPEN_STAGE = "/exts/robotis.omx.auto_mirror/openStage"
MAX_SAMPLE_AGE = 1.0


class Feedback:
    def __init__(self, ros_domain=173):
        env = {
            key: value for key, value in os.environ.items()
            if key in {"HOME", "LANG", "USER"} or key.startswith("LC_")
        }
        env.update(PATH="/usr/bin:/bin", ROS_DOMAIN_ID=str(ros_domain), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
        relay = Path(__file__).with_name("omx_joint_feedback.py")
        self.process = subprocess.Popen(
            ["/bin/bash", "-c", 'source /opt/ros/jazzy/setup.bash && exec /usr/bin/python3 "$1"',
             "omx-feedback", str(relay)],
            env=env, stdout=subprocess.PIPE, text=True, bufsize=1,
        )
        self.samples = {}
        self.lock = Lock()
        self.reader = Thread(target=self.read, daemon=True)
        self.reader.start()

    def read(self):
        for line in self.process.stdout:
            try:
                role, timestamp, angles = json.loads(line)
            except (ValueError, TypeError):
                continue
            if role in ROLES:
                with self.lock:
                    self.samples[role] = (timestamp, angles)

    def snapshot(self):
        with self.lock:
            return self.samples.copy()

    def close(self):
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=0.5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.reader.join()
        self.process.stdout.close()


class AutoMirror(omni.ext.IExt):
    def on_startup(self, _ext_id):
        self.stage = None
        self.feedback = None
        self.layer = None
        self.arms = {}
        self.last_applied = {}
        self.retry_at = 0.0
        self.arm_class = None
        self.active_stage = False
        self.stage_closing = False
        self.context = omni.usd.get_context()
        self.timeline = omni.timeline.get_timeline_interface()
        self.open_stage_on_start = carb.settings.get_settings().get_as_bool(OPEN_STAGE)
        self.stage_subscription = self.context.get_stage_event_stream().create_subscription_to_pop(
            self.on_stage_event, name="OMX stage lifecycle",
        )
        self.subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            self.on_update, name="OMX live joint feedback",
        )

    def on_stage_event(self, event):
        if event.type in (int(omni.usd.StageEventType.CLOSING), int(omni.usd.StageEventType.CLOSED)):
            self.stage_closing = True
        elif event.type == int(omni.usd.StageEventType.OPENED):
            self.stage_closing = False

    def clear_mirror(self):
        if self.arms:
            self.layer.Clear()
            self.arms.clear()
            self.last_applied.clear()
            carb.log_info("OMX live mirroring stopped")

    def forget_stage(self):
        # Kit owns stage teardown. Do not edit a closing stage's session layer.
        self.arms.clear()
        self.last_applied.clear()
        self.layer = None
        self.stage = None

    def close_feedback(self):
        if self.feedback is not None:
            self.feedback.close()
            self.feedback = None

    def on_shutdown(self):
        self.subscription = None
        self.stage_subscription = None
        self.forget_stage()
        self.close_feedback()

    def start_mirror(self):
        if self.arm_class is None:
            spec = importlib.util.spec_from_file_location("omx_live_mirror", os.environ.get("OMX_MIRROR_MODULE", PROJECT / "omx_live_mirror.py"))
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            self.arm_class = module.Arm
        if self.layer is None:
            self.layer = Sdf.Layer.CreateAnonymous("OMX Live Session")
            self.stage.GetSessionLayer().subLayerPaths.insert(0, self.layer.identifier)
        with Usd.EditContext(self.stage, self.layer):
            self.stage.GetDefaultPrim().GetVariantSets().SetSelection("representation", "Simulation")
            try:
                self.arms = {role: self.arm_class(self.stage, role) for role in ROLES}
            except Exception:
                self.layer.Clear()
                raise
        carb.log_info("OMX live mirroring started: both robots are publishing feedback")
        print("OMX: 실물 리더와 팔로워 연결 완료", flush=True)

    def on_update(self, _event):
        if self.open_stage_on_start:
            self.open_stage_on_start = False
            if not self.context.open_stage(str(TARGET)):
                carb.log_error(f"Could not open OMX USD: {TARGET}")
        if self.stage_closing or self.context.get_stage_state() != omni.usd.StageState.OPENED:
            return
        stage = self.context.get_stage()
        if stage != self.stage:
            self.forget_stage()
            self.close_feedback()
            self.stage = stage
            path = stage.GetRootLayer().realPath if stage is not None else ""
            self.active_stage = bool(path) and Path(path).resolve() == TARGET
            self.retry_at = 0.0
        if not self.active_stage:
            return

        now = time.monotonic()
        if now < self.retry_at:
            return
        try:
            if self.feedback is None:
                domain = int(os.environ.get("OMX_MIRROR_ROS_DOMAIN", "173"))
                self.feedback = Feedback(ros_domain=domain)
            if self.feedback.process.poll() is not None:
                raise RuntimeError("ROS feedback reader exited")
            samples = self.feedback.snapshot()
            online = all(role in samples and now - samples[role][0] <= MAX_SAMPLE_AGE for role in ROLES)
            if not online or self.timeline.is_playing():
                self.clear_mirror()
                return
            if not self.arms:
                self.start_mirror()
            with Usd.EditContext(self.stage, self.layer):
                for role in ROLES:
                    timestamp, angles = samples[role]
                    if timestamp != self.last_applied.get(role):
                        self.arms[role].apply(angles)
                        self.last_applied[role] = timestamp
        except Exception as error:
            self.clear_mirror()
            self.close_feedback()
            self.retry_at = now + 5
            carb.log_warn(f"OMX live mirror waiting to retry: {error}")
