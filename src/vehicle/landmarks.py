"""Static cubes / cylinders placed in the scene to be scanned by the lidar."""

from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema
from omni.physx.scripts.physicsUtils import add_collision_to_collision_group
import omni.usd

from .scene import COLLISION_GROUPS


def _add_cube(stage, path: str, x: float, y: float, size_xyz: tuple, color):
    cube = UsdGeom.Cube.Define(stage, path)
    z = float(size_xyz[2]) * 0.5
    cube.AddTranslateOp(precision=UsdGeom.XformOp.PrecisionFloat).Set(Gf.Vec3f(float(x), float(y), z))
    cube.AddScaleOp(precision=UsdGeom.XformOp.PrecisionFloat).Set(
        Gf.Vec3f(float(size_xyz[0]) * 0.5, float(size_xyz[1]) * 0.5, float(size_xyz[2]) * 0.5)
    )
    cube.CreateDisplayColorAttr().Set([Gf.Vec3f(*[float(c) for c in color])])

    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    add_collision_to_collision_group(stage, cube.GetPrim().GetPrimPath(), COLLISION_GROUPS["ground"])
    PhysxSchema.PhysxCollisionAPI.Apply(cube.GetPrim())


def _add_cylinder(stage, path: str, x: float, y: float, radius: float, height: float, color):
    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.AddTranslateOp(precision=UsdGeom.XformOp.PrecisionFloat).Set(Gf.Vec3f(float(x), float(y), height * 0.5))
    cyl.CreateAxisAttr(UsdGeom.Tokens.z)
    cyl.CreateRadiusAttr(float(radius))
    cyl.CreateHeightAttr(float(height))
    cyl_extent = UsdGeom.Cylinder.ComputeExtentFromPlugins(cyl, 0)
    cyl.CreateExtentAttr(cyl_extent)
    cyl.CreateDisplayColorAttr().Set([Gf.Vec3f(*[float(c) for c in color])])

    UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
    add_collision_to_collision_group(stage, cyl.GetPrim().GetPrimPath(), COLLISION_GROUPS["ground"])
    PhysxSchema.PhysxCollisionAPI.Apply(cyl.GetPrim())


def setup_landmarks(cfg) -> None:
    stage = omni.usd.get_context().get_stage()
    root = cfg["landmarks"]["prim_root"]
    UsdGeom.Xform.Define(stage, root)

    cubes = cfg["landmarks"]["cubes"]
    if cubes.get("enabled", True):
        size = float(cubes["size_m"])
        height = float(cubes["height_m"])
        color = cubes["color_rgb"]
        for i, (x, y) in enumerate(cubes["positions"]):
            _add_cube(stage, f"{root}/Cube_{i:02d}", x, y, (size, size, height), color)

    cyls = cfg["landmarks"]["cylinders"]
    if cyls.get("enabled", True):
        radius = float(cyls["radius_m"])
        height = float(cyls["height_m"])
        color = cyls["color_rgb"]
        for i, (x, y) in enumerate(cyls["positions"]):
            _add_cylinder(stage, f"{root}/Cylinder_{i:02d}", x, y, radius, height, color)
