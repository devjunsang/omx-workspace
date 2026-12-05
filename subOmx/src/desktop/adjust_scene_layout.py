"""Set the OMX bases to a measured outer span, with Leader on camera right."""
import argparse
import math
from pathlib import Path

from pxr import Gf, Usd, UsdGeom, UsdPhysics

ROLES = ("Leader", "Follower")


def cache():
    return UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])


def base_edges(stage):
    boxes = cache()
    return {
        role: boxes.ComputeWorldBound(stage.GetPrimAtPath(f"/World/{role}/link0")).ComputeAlignedBox()
        for role in ROLES
    }


def apply_layout(stage, span_m):
    right = UsdGeom.XformCache().GetLocalToWorldTransform(
        stage.GetPrimAtPath("/World/Overview")
    ).TransformDir(Gf.Vec3d(1, 0, 0))
    if (right - Gf.Vec3d(1, 0, 0)).GetLength() > 1e-6:
        raise ValueError("The Overview camera's right direction is not world +X")
    unit_m = UsdGeom.GetStageMetersPerUnit(stage)
    span = span_m / unit_m
    boxes = base_edges(stage)
    deltas = {
        "Leader": span / 2 - boxes["Leader"].GetMax()[0],
        "Follower": -span / 2 - boxes["Follower"].GetMin()[0],
    }
    for role, delta in deltas.items():
        for name in (role, f"CAD_{role}_STEP"):
            prim = stage.GetPrimAtPath(f"/World/{name}")
            ops = UsdGeom.Xformable(prim).GetOrderedXformOps()
            if not ops or ops[0].GetOpType() != UsdGeom.XformOp.TypeTranslate:
                raise ValueError(f"Unexpected transform on {name}")
            position = ops[0].Get()
            ops[0].Set(Gf.Vec3d(position[0] + delta, position[1], position[2]))

        joint = UsdPhysics.FixedJoint.Get(stage, f"/World/{role}/Joints/world_fixed")
        if not joint or joint.GetBody0Rel().GetTargets():
            raise ValueError(f"Expected a world-anchored fixed joint for {role}")
        anchor = joint.GetLocalPos0Attr().Get()
        joint.GetLocalPos0Attr().Set(Gf.Vec3f(anchor[0] + delta, anchor[1], anchor[2]))


def verify(stage, span_m):
    variants = stage.GetDefaultPrim().GetVariantSet("representation")
    stage.SetEditTarget(stage.GetSessionLayer())
    unit_m = UsdGeom.GetStageMetersPerUnit(stage)
    for variant in ("Simulation", "CAD"):
        variants.SetVariantSelection(variant)
        boxes = base_edges(stage)
        follower, leader = boxes["Follower"], boxes["Leader"]
        span = leader.GetMax()[0] - follower.GetMin()[0]
        gap = leader.GetMin()[0] - follower.GetMax()[0]
        assert gap > 0 and math.isclose(span * unit_m, span_m, rel_tol=0, abs_tol=1e-6)
        transforms = UsdGeom.XformCache()
        for role in ROLES:
            robot = transforms.GetLocalToWorldTransform(stage.GetPrimAtPath(f"/World/{role}")).ExtractTranslation()
            cad = transforms.GetLocalToWorldTransform(
                stage.GetPrimAtPath(f"/World/CAD_{role}_STEP")
            ).ExtractTranslation()
            anchor = UsdPhysics.FixedJoint.Get(
                stage, f"/World/{role}/Joints/world_fixed"
            ).GetLocalPos0Attr().Get()
            assert (robot - cad).GetLength() < 1e-6
            assert (robot - Gf.Vec3d(anchor)).GetLength() < 1e-6
        print(f"{variant}: Follower left, Leader right, span {span * unit_m * 100:.3f} cm, gap {gap * unit_m * 100:.3f} cm")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--outer-span-m", type=float, required=True)
    args = parser.parse_args()
    if args.source.resolve() == args.output.resolve() or args.output.exists():
        parser.error("Output must be a new file")
    if not math.isfinite(args.outer_span_m) or args.outer_span_m <= 0:
        parser.error("Use a positive finite outer span")
    stage = Usd.Stage.Open(str(args.source.resolve()))
    apply_layout(stage, args.outer_span_m)
    if not stage.GetRootLayer().Export(str(args.output)):
        raise OSError("Could not export the adjusted scene")
    verify(Usd.Stage.Open(str(args.output.resolve())), args.outer_span_m)


if __name__ == "__main__":
    main()
