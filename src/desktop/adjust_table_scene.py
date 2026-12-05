"""Apply the measured tabletop and top-view camera to an OMX USD scene."""
import argparse
import math
from pathlib import Path

from pxr import Gf, Usd, UsdGeom, UsdPhysics

from adjust_scene_layout import ROLES, base_edges, cache

WIDTH, DEPTH = 0.68, 0.48
OUTER_SPAN, RIGHT_MARGIN = 0.553, 0.075
CAMERA_Z = 0.654
# Placement estimated from the photos; tabletop is the existing Z=0 datum.
BASE_Y, TABLE_THICKNESS = 0.14, 0.025
CAMERA_PATH = "/World/TopView"


def apply(stage):
    if UsdGeom.GetStageMetersPerUnit(stage) != 1 or UsdGeom.GetStageUpAxis(stage) != "Z":
        raise ValueError("Expected a metre-based Z-up OMX scene")
    if stage.GetPrimAtPath("/World/Tabletop") or stage.GetPrimAtPath(CAMERA_PATH):
        raise ValueError("Start from the previous scene, before tabletop setup")
    rightmost = WIDTH / 2 - RIGHT_MARGIN
    targets = {"Follower": rightmost, "Leader": rightmost - OUTER_SPAN}
    # Place rear-row robots facing the open workspace in the photo.
    yaw_flip = Gf.Quatf(0, Gf.Vec3f(0, 0, 1))
    for role in ROLES:
        for name in (role, f"CAD_{role}_STEP"):
            prim = stage.GetPrimAtPath(f"/World/{name}")
            yaw = prim.GetAttribute("xformOp:rotateZ")
            yaw.Set((yaw.Get() + 180) % 360)
    edges = base_edges(stage)
    for role in ROLES:
        bound = edges[role]
        edge = bound.GetMax()[0] if role == "Follower" else bound.GetMin()[0]
        shift_x = targets[role] - edge
        for name in (role, f"CAD_{role}_STEP"):
            prim = stage.GetPrimAtPath(f"/World/{name}")
            translation = prim.GetAttribute("xformOp:translate")
            position = translation.Get()
            translation.Set(Gf.Vec3d(position[0] + shift_x, BASE_Y, position[2]))
        joint = UsdPhysics.FixedJoint.Get(stage, f"/World/{role}/Joints/world_fixed")
        if not joint or joint.GetBody0Rel().GetTargets():
            raise ValueError(f"Expected a world-anchored fixed joint for {role}")
        anchor = joint.GetLocalPos0Attr().Get()
        joint.GetLocalPos0Attr().Set(Gf.Vec3f(anchor[0] + shift_x, BASE_Y, anchor[2]))
        joint.GetLocalRot0Attr().Set(yaw_flip * joint.GetLocalRot0Attr().Get())

    # The old floor occupies the same plane; avoid duplicate collision surfaces.
    UsdGeom.Imageable(stage.GetPrimAtPath("/World/Floor")).MakeInvisible()
    UsdPhysics.CollisionAPI.Apply(stage.GetPrimAtPath("/World/Floor")).CreateCollisionEnabledAttr(False)
    table = UsdGeom.Cube.Define(stage, "/World/Tabletop")
    table.CreateSizeAttr(1)
    table.CreateExtentAttr([Gf.Vec3f(-.5), Gf.Vec3f(.5)])
    table.AddTranslateOp().Set(Gf.Vec3d(0, 0, -TABLE_THICKNESS / 2))
    table.AddScaleOp().Set(Gf.Vec3f(WIDTH, DEPTH, TABLE_THICKNESS))
    table.CreateDisplayColorAttr([Gf.Vec3f(.72, .72, .72)])
    UsdPhysics.CollisionAPI.Apply(table.GetPrim())

    camera = UsdGeom.Camera.Define(stage, CAMERA_PATH)
    camera.AddTranslateOp().Set(Gf.Vec3d(0, 0, CAMERA_Z))
    camera.CreateHorizontalApertureAttr(36)
    camera.CreateVerticalApertureAttr(27)
    camera.CreateFocalLengthAttr(21)
    camera.CreateClippingRangeAttr(Gf.Vec2f(.01, 10))


def verify(stage):
    stage.SetEditTarget(stage.GetSessionLayer())
    world = stage.GetDefaultPrim()
    table = stage.GetPrimAtPath("/World/Tabletop")
    camera = UsdGeom.Camera.Get(stage, CAMERA_PATH)
    width, height, focal = (camera.GetHorizontalApertureAttr().Get(),
                            camera.GetVerticalApertureAttr().Get(), camera.GetFocalLengthAttr().Get())
    xyz = UsdGeom.XformCache().GetLocalToWorldTransform(camera.GetPrim()).ExtractTranslation()
    for variant in ("Simulation", "CAD"):
        world.GetVariantSet("representation").SetVariantSelection(variant)
        bounds = cache()
        surface = bounds.ComputeWorldBound(table).ComputeAlignedBox()
        ends = base_edges(stage)
        left, right = ends["Leader"], ends["Follower"]
        assert right.GetMin()[0] > left.GetMax()[0]
        values = (surface.GetSize()[0], surface.GetSize()[1], surface.GetMax()[0] - right.GetMax()[0],
                  right.GetMax()[0] - left.GetMin()[0], xyz[2] - surface.GetMax()[2])
        assert all(math.isclose(actual, expected, abs_tol=1e-6) for actual, expected in zip(
            values, (WIDTH, DEPTH, RIGHT_MARGIN, OUTER_SPAN, CAMERA_Z)
        )), values
        xforms = UsdGeom.XformCache()
        paths = [str(table.GetPath())]
        for role in ROLES:
            prim = stage.GetPrimAtPath(f"/World/{role}")
            cad = stage.GetPrimAtPath(f"/World/CAD_{role}_STEP")
            transform = xforms.GetLocalToWorldTransform(prim)
            joint = UsdPhysics.FixedJoint.Get(stage, f"/World/{role}/Joints/world_fixed")
            rotation = transform.ExtractRotationQuat()
            anchor_rot = joint.GetLocalRot0Attr().Get()
            dot = rotation.GetReal() * anchor_rot.GetReal() + (
                rotation.GetImaginary() * Gf.Vec3d(anchor_rot.GetImaginary())
            )
            assert math.isclose(abs(dot), 1, abs_tol=1e-6)
            assert (transform.ExtractTranslation() - Gf.Vec3d(joint.GetLocalPos0Attr().Get())).GetLength() < 1e-6
            assert (transform.ExtractTranslation() - xforms.GetLocalToWorldTransform(cad).ExtractTranslation()).GetLength() < 1e-6
            paths.extend(str(child.GetPath()) for child in prim.GetChildren() if child.GetName().startswith("link"))
        for path in paths:
            box = bounds.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedBox()
            depth = xyz[2] - box.GetMax()[2]
            assert depth > 0
            assert max(abs(box.GetMin()[0]), abs(box.GetMax()[0])) < depth * width / (2 * focal), path
            assert max(abs(box.GetMin()[1]), abs(box.GetMax()[1])) < depth * height / (2 * focal), path
        print(f"{variant}: tabletop, 7.5 cm margin, 55.3 cm span, 65.4 cm camera and framing verified")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Output must be a new file")
    stage = Usd.Stage.Open(str(args.source.resolve()))
    apply(stage)
    if not stage.GetRootLayer().Export(str(args.output)):
        raise OSError("Could not export tabletop scene")
    verify(Usd.Stage.Open(str(args.output.resolve())))


if __name__ == "__main__":
    main()
