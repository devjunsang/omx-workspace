"""Import the OMX-F URDF alongside the existing OMX mirror stage."""

import asyncio
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

import carb
import omni.kit.app
import omni.kit.commands
import omni.usd
from pxr import Usd, UsdGeom, UsdPhysics


DESCRIPTION = Path(os.environ.get("OMX_DESCRIPTION_DIR", Path.home() / "open_manipulator/open_manipulator_description"))
URDF = DESCRIPTION / "urdf/omx_f/omx_f.urdf"
MIRROR_STAGE = Path(os.environ.get("OMX_ASSET_DIR", Path.home() / "ROBOTIS_OMX")).resolve() / "OMX_IsaacSim.usdc"
PREVIEW = "/World/OMX_F_URDF"
# The referenced USD and its generated mesh layers must live as long as Kit.
assets = None


def resolve_mesh_paths(destination):
    tree = ET.parse(URDF)
    prefix = "package://open_manipulator_description/"
    for mesh in tree.iter("mesh"):
        filename = mesh.attrib["filename"]
        if not filename.startswith(prefix):
            raise ValueError(f"Unexpected OMX mesh path: {filename}")
        path = DESCRIPTION / filename.removeprefix(prefix)
        if not path.is_file():
            raise FileNotFoundError(path)
        mesh.set("filename", str(path))
    tree.write(destination, encoding="utf-8", xml_declaration=True)


async def load_preview():
    global assets
    app = omni.kit.app.get_app()
    context = omni.usd.get_context()
    for _ in range(600):
        stage = context.get_stage()
        if stage and stage.GetRootLayer().realPath == str(MIRROR_STAGE):
            break
        await app.next_update_async()
    else:
        raise RuntimeError(f"OMX stage did not open: {MIRROR_STAGE}")

    manager = app.get_extension_manager()
    manager.set_extension_enabled_immediate("isaacsim.asset.importer.urdf", True)
    assets = tempfile.TemporaryDirectory(prefix="omx-urdf-")
    folder = Path(assets.name)
    resolved = folder / URDF.name
    resolve_mesh_paths(resolved)
    ok, config = omni.kit.commands.execute("URDFCreateImportConfig")
    if not ok:
        raise RuntimeError("URDF importer is unavailable")
    # Merge fixed links to avoid empty visual references on dummy links.
    config.merge_fixed_joints = True
    config.fix_base = True
    config.create_physics_scene = False
    config.distance_scale = 1.0
    usd_path = folder / "omx_f.usd"
    ok, prim_path = omni.kit.commands.execute(
        "URDFParseAndImportFile",
        urdf_path=str(resolved),
        import_config=config,
        dest_path=str(usd_path),
    )
    imported = Usd.Stage.Open(str(usd_path)) if ok and usd_path.is_file() else None
    if not imported or not prim_path or not imported.GetPrimAtPath(prim_path):
        raise RuntimeError(f"OMX-F URDF import failed: {URDF}")

    # Keep the preview and all of its overrides in the current session.
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        preview = UsdGeom.Xform.Define(stage, PREVIEW)
        meters_per_unit = UsdGeom.GetStageMetersPerUnit(stage)
        scale = UsdGeom.GetStageMetersPerUnit(imported) / meters_per_unit
        preview.AddTranslateOp().Set((0.0, 0.8 / meters_per_unit, 0.0))
        preview.AddScaleOp().Set((scale, scale, scale))
        model = stage.DefinePrim(f"{PREVIEW}/Model")
        model.GetReferences().AddReference(str(usd_path), prim_path)
        for prim in Usd.PrimRange(model):
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr(False)
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
            if prim.IsA(UsdPhysics.Joint):
                UsdPhysics.Joint(prim).CreateJointEnabledAttr(False)
    carb.log_info(f"OMX-F URDF loaded at {PREVIEW}: {URDF}")


async def open_preview():
    try:
        await load_preview()
    except Exception as error:
        carb.log_error(f"OMX-F URDF preview: {error}")


preview_task = asyncio.ensure_future(open_preview())
