"""Display physical OMX joint feedback in Isaac Sim, using a read-only ROS 2 relay."""

import json
import math
import os
from pathlib import Path
import subprocess
import sys
from threading import Lock, Thread
import time

SCENE = Path(__file__).with_name("OMX_IsaacSim.usdc")
TOPICS = {"Leader": "/leader/joint_states", "Follower": "/joint_states"}
JOINTS = tuple(f"joint{i}" for i in range(1, 6)) + ("gripper_joint_1",)


def joint_positions(names, positions):
    samples = dict(zip(names, positions))
    if not all(name in samples and math.isfinite(samples[name]) for name in JOINTS):
        return None
    return {name: samples[name] for name in JOINTS}


def ros_relay():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState

    def publish_to_viewer(role, message):
        positions = joint_positions(message.name, message.position)
        if positions is not None:
            print(json.dumps([role, time.monotonic(), positions], allow_nan=False), flush=True)

    rclpy.init(args=[])
    node = rclpy.create_node("omx_isaac_joint_state_reader")
    subscriptions = [
        node.create_subscription(
            JointState, topic, lambda message, role=role: publish_to_viewer(role, message),
            qos_profile_sensor_data,
        )
        for role, topic in TOPICS.items()
    ]
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.try_shutdown()


class Arm:
    """Mirror measured angles onto visual link poses with the timeline stopped."""

    def __init__(self, stage, role):
        from pxr import Gf, UsdGeom, UsdPhysics

        self.Gf = Gf
        self.joints = []
        root = f"/World/{role}"
        cache = UsdGeom.XformCache()
        base = stage.GetPrimAtPath(f"{root}/link0")
        self.base_path = base.GetPath()
        self.base_pose, _ = cache.GetLocalTransformation(base)
        joints = stage.GetPrimAtPath(f"{root}/Joints")
        available = {
            prim.GetName(): UsdPhysics.RevoluteJoint(prim)
            for prim in joints.GetChildren()
            if prim.IsA(UsdPhysics.RevoluteJoint)
        }
        order = JOINTS + (("gripper_joint_2",) if role == "Follower" else ())
        axes = {"X": Gf.Vec3d(1, 0, 0), "Y": Gf.Vec3d(0, 1, 0), "Z": Gf.Vec3d(0, 0, 1)}

        def joint_frame(position, orientation):
            frame = Gf.Matrix4d(1)
            frame.SetRotate(Gf.Rotation(Gf.Quatd(orientation)))
            frame.SetTranslateOnly(Gf.Vec3d(position))
            return frame

        for name in order:
            joint = available[name]
            parent = joint.GetBody0Rel().GetTargets()[0]
            child = joint.GetBody1Rel().GetTargets()[0]
            parent_frame = joint_frame(joint.GetLocalPos0Attr().Get(), joint.GetLocalRot0Attr().Get())
            child_frame = joint_frame(joint.GetLocalPos1Attr().Get(), joint.GetLocalRot1Attr().Get())
            body = UsdGeom.Xformable(stage.GetPrimAtPath(child))
            original_pose = cache.GetLocalTransformation(body.GetPrim())[0]
            transform = body.AddTransformOp(opSuffix="liveMirror")
            transform.Set(original_pose)
            body.SetXformOpOrder([transform])
            self.joints.append((name, parent, child, axes[joint.GetAxisAttr().Get()],
                                parent_frame, child_frame.GetInverse(), transform))

    def apply(self, positions):
        poses = {self.base_path: self.base_pose}
        for name, parent, child, axis, parent_frame, inverse_child_frame, transform in self.joints:
            radians = -positions["gripper_joint_1"] if name == "gripper_joint_2" else positions[name]
            rotation = self.Gf.Matrix4d(1).SetRotate(self.Gf.Rotation(axis, math.degrees(radians)))
            pose = inverse_child_frame * rotation * parent_frame * poses[parent]
            poses[child] = pose
            transform.Set(pose)


def start_relay():
    # Isaac ships a different Python/ROS runtime. Run Jazzy in a clean system process.
    env = {
        name: value for name, value in os.environ.items()
        if name in {"HOME", "LANG", "USER"} or name.startswith("LC_")
    }
    env.update(PATH="/usr/bin:/bin", ROS_DOMAIN_ID="173", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    return subprocess.Popen(
        ["/bin/bash", "-c", 'source /opt/ros/jazzy/setup.bash && exec /usr/bin/python3 "$1" --relay',
         "omx-relay", str(Path(__file__).resolve())],
        env=env, stdout=subprocess.PIPE, text=True, bufsize=1,
    )


def view_live():
    if not SCENE.is_file():
        raise FileNotFoundError(SCENE)

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": False, "renderer": "RaytracedLighting"})
    relay = None
    try:
        import omni.timeline
        import omni.usd
        from isaacsim.core.utils.stage import is_stage_loading
        from omni.kit.viewport.utility import get_active_viewport

        context = omni.usd.get_context()
        if not context.open_stage(str(SCENE)):
            raise RuntimeError(f"Could not open {SCENE}")
        app.update()
        while is_stage_loading():
            app.update()

        timeline = omni.timeline.get_timeline_interface()
        timeline.stop()
        stage = context.get_stage()
        stage.SetEditTarget(stage.GetSessionLayer())
        stage.GetDefaultPrim().GetVariantSets().SetSelection("representation", "Simulation")
        arms = {role: Arm(stage, role) for role in TOPICS}
        viewport = get_active_viewport()
        if viewport:
            viewport.camera_path = "/World/Overview"

        relay = start_relay()
        pending = {}
        lock = Lock()

        def read_feedback():
            for line in relay.stdout:
                try:
                    role, timestamp, positions = json.loads(line)
                    if role in arms:
                        with lock:
                            pending[role] = (timestamp, positions)
                except (ValueError, TypeError):
                    continue

        reader = Thread(target=read_feedback, daemon=True)
        reader.start()
        last_update = {role: 0.0 for role in arms}
        connected = set()
        print("Waiting for OMX feedback: /leader/joint_states and /joint_states", flush=True)
        while app.is_running():
            if context.get_stage() != stage:
                break
            if relay.poll() is not None:
                raise RuntimeError(f"ROS 2 feedback relay exited with status {relay.returncode}")
            if timeline.is_playing():
                timeline.stop()
            with lock:
                updates = pending.copy()
                pending.clear()
            now = time.monotonic()
            for role, (timestamp, positions) in updates.items():
                if now - timestamp <= 1:
                    arms[role].apply(positions)
                    last_update[role] = timestamp
            active = {role for role, timestamp in last_update.items() if now - timestamp <= 1}
            for role in sorted(active - connected):
                print(f"{role}: receiving live joint positions", flush=True)
            for role in sorted(connected - active):
                print(f"{role}: feedback interrupted, displaying last received pose", flush=True)
            connected = active
            app.update()
    finally:
        if relay is not None and relay.poll() is None:
            relay.terminate()
            try:
                relay.wait(timeout=3)
            except subprocess.TimeoutExpired:
                relay.kill()
                relay.wait()
        if relay is not None:
            relay.stdout.close()
        app.close()


if __name__ == "__main__":
    if sys.argv[1:] == ["--relay"]:
        ros_relay()
    else:
        view_live()
