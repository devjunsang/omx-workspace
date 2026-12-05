"""Bake MoveIt Mock joint positions into a standalone, kinematic USD preview."""
import argparse
import importlib.util
import json
import math
from pathlib import Path

from pxr import Usd, UsdPhysics

TIMECODES_PER_SECOND = 60


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trajectory", type=Path)
    parser.add_argument("scene", type=Path)
    parser.add_argument("mirror_module", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists() or args.output.resolve() == args.scene.resolve():
        parser.error("Preview output must be a new file")
    data = json.loads(args.trajectory.read_text())
    spec = importlib.util.spec_from_file_location("installed_omx_mirror", args.mirror_module)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    stage = Usd.Stage.Open(str(args.scene.resolve()))
    stage.SetEditTarget(stage.GetSessionLayer())
    world = stage.GetDefaultPrim()
    if not world.GetVariantSets().SetSelection("representation", "Simulation"):
        raise RuntimeError("The OMX Simulation representation was unavailable")
    follower = module.Arm(stage, "Follower")
    names = data["joint_names"]
    if len(names) != len(module.JOINTS) - 1 or set(names) != set(module.JOINTS) - {"gripper_joint_1"}:
        raise ValueError("Unexpected MoveIt arm joint set")
    last = -1
    for point in data["points"]:
        stamp = point["time_ns"]
        values = point["positions_rad"]
        gripper = data["gripper_rad"]
        if stamp <= last or len(values) != len(names) or not all(map(math.isfinite, [*values, gripper])):
            raise ValueError("Invalid trajectory sample")
        pose = dict(zip(names, values), gripper_joint_1=gripper)
        follower.apply(pose)
        timecode = Usd.TimeCode(stamp * TIMECODES_PER_SECOND / 1e9)
        for joint in follower.joints:
            transform = joint[-1]
            transform.Set(transform.Get(), timecode)
        last = stamp
    end = last * TIMECODES_PER_SECOND / 1e9
    if end <= 0:
        raise ValueError("Preview requires positive duration")
    # Flatten first, then author preview-only metadata on the new root layer.
    # Root stage timing does not belong on the source scene or anonymous session.
    preview = Usd.Stage.Open(stage.Flatten())
    preview.SetStartTimeCode(0)
    preview.SetEndTimeCode(end)
    preview.SetFramesPerSecond(TIMECODES_PER_SECOND)
    preview.SetTimeCodesPerSecond(TIMECODES_PER_SECOND)
    for prim in preview.Traverse():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr(False)
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
        if prim.IsA(UsdPhysics.Joint):
            UsdPhysics.Joint(prim).CreateJointEnabledAttr(False)
    preview.GetRootLayer().customLayerData = {
        "omxPreview": "MOCK_ONLY: time-sampled kinematic preview, without physics validation",
    }
    if not preview.GetRootLayer().Export(str(args.output)):
        raise RuntimeError("Could not save USD")
    verified = Usd.Stage.Open(str(args.output))
    animated = [attr for prim in verified.Traverse() for attr in prim.GetAttributes()
                if attr.GetName() == "xformOp:transform:liveMirror" and attr.GetNumTimeSamples() > 1]
    assert verified.GetEndTimeCode() == end and animated
    assert any(attr.Get(0) != attr.Get(end) for attr in animated)
    print(f"PASS USD readback: {len(animated)} animated follower links, {last / 1e9:.3f} s")


if __name__ == "__main__":
    main()
