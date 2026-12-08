"""Set the distance between the two Follower bases in omx_dual_table.usdc, keeping their midpoint.

    ~/isaacsim/python.sh mainOmx/isaac_sim/set_base_spacing.py [SPACING_M]

Default 0.407 m (the zip scene). The recordings give 0.414 +- 0.02 m centre to centre: where one arm
set the box down and where the other arm released the top on it must coincide (6 episodes, arms
assumed parallel). A tape measure gave 0.26 m, which matches the gap between the bases (each base is
0.15 m wide across, official follower_01_base.stl), not the centre distance. Only the x of /World/LeftFollower and /World/RightFollower changes; y, height and
yaw are not measured and stay as they were. reconstruct_part_poses.py keeps the same values in BASES.
"""
import sys
from pathlib import Path

from isaacsim import SimulationApp

app = SimulationApp({'headless': True})
from pxr import Gf, Usd, UsdGeom  # noqa: E402

spacing = float(sys.argv[1]) if len(sys.argv) > 1 else 0.407
path = Path(__file__).resolve().with_name('omx_dual_table.usdc')
stage = Usd.Stage.Open(str(path))
ops = {}
for name in ('LeftFollower', 'RightFollower'):
    xf = UsdGeom.Xformable(stage.GetPrimAtPath(f'/World/{name}'))
    ops[name] = next(o for o in xf.GetOrderedXformOps() if o.GetOpName() == 'xformOp:translate')
left, right = (ops[n].Get() for n in ('LeftFollower', 'RightFollower'))
mid = (left[0] + right[0]) / 2
ops['LeftFollower'].Set(Gf.Vec3d(mid - spacing / 2, left[1], left[2]))
ops['RightFollower'].Set(Gf.Vec3d(mid + spacing / 2, right[1], right[2]))
stage.GetRootLayer().Save()
Path(path.with_name('.set_base_spacing.log')).write_text(
    f'LeftFollower x {left[0]:.4f} -> {mid - spacing / 2:.4f}\nRightFollower x {right[0]:.4f} -> {mid + spacing / 2:.4f}\n')
app.close()
