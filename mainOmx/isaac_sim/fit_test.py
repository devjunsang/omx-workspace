"""Drop the top (t1_top) cap up onto the box (t1_bottom) and check whether it seats by itself.

The real top drops into the box once its edges are lined up (user report, 2026-12-09). This checks
that the simulated fit does the same, for a post narrowed by --clearance per side and given a lead-in
of height --lead at its bottom (the real edges are rounded). Each drop starts 6 mm above the rim with
an xy offset of 0-4 mm and a tilt of 0 or 5 degrees. Clearance and lead are not measured: UNVERIFIED.

    ~/isaacsim/python.sh mainOmx/isaac_sim/fit_test.py [--clearance 0.002] [--lead 0.004] [--gui]
    C:\isaacsim\python.bat mainOmx\isaac_sim\fit_test.py --gui        (Windows, watch the drops)
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--clearance', type=float, default=0.002, help='extra gap per side (m); the scene models 0.5 mm')
ap.add_argument('--lead', type=float, default=0.004, help='lead-in height at the post bottom (m); 0 disables')
ap.add_argument('--gui', action='store_true', help='open the Isaac Sim window and play the drops in real time')
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({'headless': not args.gui})
import omni.usd
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema
from isaacsim.core.api import SimulationContext
from isaacsim.core.prims import SingleRigidPrim
clr, lead = args.clearance, args.lead
omni.usd.get_context().open_stage(str(Path(__file__).resolve().parent / 'omx_dual_table.usdc'))
for _ in range(10): app.update()
st = omni.usd.get_context().get_stage()
post = UsdGeom.Xformable(st.GetPrimAtPath('/World/Parts/t1_top/box0'))
half = 0.0105 - clr
for op in post.GetOrderedXformOps():
    if op.GetOpType() == UsdGeom.XformOp.TypeTranslate: op.Set(Gf.Vec3d(0, 0, (0.025 + lead) / 2))
    elif op.GetOpType() == UsdGeom.XformOp.TypeScale: op.Set(Gf.Vec3f(2 * half, 2 * half, 0.025 - lead))
if lead:
    tip = UsdGeom.Cube.Define(st, '/World/Parts/t1_top/post_lead'); tip.CreateSizeAttr(1.0)
    tip.AddTranslateOp().Set(Gf.Vec3d(0, 0, lead / 2))
    tip.AddScaleOp().Set(Gf.Vec3f(2 * (half - lead / 2), 2 * (half - lead / 2), lead))
    UsdPhysics.CollisionAPI.Apply(tip.GetPrim())
mat = UsdShade.Material.Define(st, '/World/PhysicsMaterials/P')
m = UsdPhysics.MaterialAPI.Apply(mat.GetPrim()); m.CreateStaticFrictionAttr(1.0); m.CreateDynamicFrictionAttr(1.0)
for n in ('t1_bottom', 't1_top'):
    for p in Usd.PrimRange(st.GetPrimAtPath('/World/Parts/' + n)):
        if p.HasAPI(UsdPhysics.CollisionAPI):
            c = PhysxSchema.PhysxCollisionAPI.Apply(p); c.CreateContactOffsetAttr(0.001); c.CreateRestOffsetAttr(0.0)
            UsdShade.MaterialBindingAPI.Apply(p).Bind(mat, UsdShade.Tokens.weakerThanDescendants, 'physics')
sim = SimulationContext(physics_dt=1 / 120, rendering_dt=1 / 30, stage_units_in_meters=1.0)
box, top = SingleRigidPrim('/World/Parts/t1_bottom', name='b'), SingleRigidPrim('/World/Parts/t1_top', name='t')
sim.initialize_physics(); sim.play()
res = []
for off in (0.0, 0.001, 0.002, 0.003, 0.004):
    for tilt in (0.0, 5.0):
        box.set_world_pose(np.array([0.0, 0.05, 0.0005]), np.array([1.0, 0, 0, 0]))
        h = np.radians(tilt) / 2
        top.set_world_pose(np.array([off, 0.05 + off / 2, 0.036]), np.array([np.cos(h), np.sin(h), 0, 0]))
        for pr in (box, top):
            pr.set_linear_velocity(np.zeros(3)); pr.set_angular_velocity(np.zeros(3))
        for _ in range(240):
            sim.step(render=args.gui)
            if args.gui:
                time.sleep(1 / 120)
        pb, pt = (np.array(p.get_world_pose()[0]) for p in (box, top))
        dz = pt[2] - pb[2]
        res.append({'xy_off_mm': off * 1e3, 'tilt_deg': tilt, 'seated': bool(abs(dz - 0.005) < 0.004 and np.hypot(*(pt - pb)[:2]) < 0.004), 'dz_mm': round(dz * 1e3, 1)})
print('RESULT', json.dumps({'clearance_mm': clr * 1e3, 'lead_mm': lead * 1e3, 'seated': sum(r['seated'] for r in res), 'of': len(res), 'runs': res}), flush=True)
app.close()
