"""Add the two white assembly parts seen in the sobin videos to the Isaac scene.

Run with Isaac Sim's Python (rewrites omx_dual_table.usdc in place; running it again replaces /World/Parts):
    ~/isaacsim/python.sh subOmx/src/isaac/omx_dual_scene/add_task_parts.py

The videos show an open square box and a stepped block (a square post under a wider cap) that goes
into it. Their sizes come from sim_mujoco/omx_assembly_sim/tools/gen_assets.py (parts t1_bottom and
t1_top), which reads the team's CAD (.prt) files and calls the result an approximation. Mass is the
PLA volume estimate from the same file. Friction is left at the Isaac default; it is not measured.

Units: m, kg. Each part's origin is the centre of its bottom face.
"""
from pathlib import Path

HERE = Path(__file__).resolve().parent

# (centre xyz, half size xyz) of each collision box, from gen_assets.py
PARTS = {
    't1_bottom': {  # open box, 30 x 30 x 30 mm, 22 mm square opening
        'mass': 0.018476,
        'boxes': [((0.0, 0.0, 0.0025), (0.015, 0.015, 0.0025)),
                  ((0.0, -0.013, 0.0175), (0.015, 0.002, 0.0125)),
                  ((0.0, 0.013, 0.0175), (0.015, 0.002, 0.0125)),
                  ((-0.013, 0.0, 0.0175), (0.002, 0.011, 0.0125)),
                  ((0.013, 0.0, 0.0175), (0.002, 0.011, 0.0125))],
        'pos': (-0.200, -0.020),  # in front of the left Follower
    },
    't1_top': {  # 21 x 21 x 25 mm post under a 40 x 40 x 15 mm cap
        'mass': 0.043431,
        'boxes': [((0.0, 0.0, 0.0125), (0.0105, 0.0105, 0.0125)),
                  ((0.0, 0.0, 0.0325), (0.02, 0.02, 0.0075))],
        'pos': (0.207, -0.020),  # in front of the right Follower
    },
}
WHITE = (0.92, 0.92, 0.90)


def main():
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True})
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

    stage = Usd.Stage.Open(str(HERE / 'omx_dual_table.usdc'))
    if stage.GetPrimAtPath('/World/Parts'):
        stage.RemovePrim('/World/Parts')
    UsdGeom.Xform.Define(stage, '/World/Parts')

    mat = UsdShade.Material.Define(stage, '/World/Parts/WhitePLA')
    shader = UsdShade.Shader.Define(stage, '/World/Parts/WhitePLA/Shader')
    shader.CreateIdAttr('UsdPreviewSurface')
    shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*WHITE))
    shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.6)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')

    for name, p in PARTS.items():
        root = UsdGeom.Xform.Define(stage, f'/World/Parts/{name}')
        root.AddTranslateOp().Set(Gf.Vec3d(p['pos'][0], p['pos'][1], 0.0005))  # 0.5 mm above the desk
        UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
        UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(p['mass'])
        for i, (c, h) in enumerate(p['boxes']):
            box = UsdGeom.Cube.Define(stage, f'/World/Parts/{name}/box{i}')
            box.CreateSizeAttr(1.0)
            box.AddTranslateOp().Set(Gf.Vec3d(*c))
            box.AddScaleOp().Set(Gf.Vec3f(*(2 * v for v in h)))
            UsdPhysics.CollisionAPI.Apply(box.GetPrim())
            UsdShade.MaterialBindingAPI.Apply(box.GetPrim()).Bind(mat)
    stage.GetRootLayer().Save()
    app.close()


if __name__ == '__main__':
    main()
