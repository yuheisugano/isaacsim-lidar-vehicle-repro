"""Stage / lighting / ground plane / collision-group / material setup for the
RTX-Lidar sliding-issue minimal reproduction (PhysX Vehicle SDK case).

Convention: Z-up world, X = vehicle longitudinal (forward), Y = lateral (left).

Builds everything the Vehicle SDK car needs around it: world up-axis + units,
lights, the physics scene + vehicle context, the ground physics material, the
tire friction table, the Vehicle SDK collision groups, and the ground plane.
"""

from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade, PhysxSchema
from omni.physx.scripts.physicsUtils import (
    add_collision_to_collision_group,
    add_physics_material_to_prim,
)
import omni.usd


# Prim paths exposed to the rest of the package.
ROOT_PATH = "/World"
TARMAC_MATERIAL_PATH = ROOT_PATH + "/TarmacMaterial"
TIRE_FRICTION_TABLE_PATH = ROOT_PATH + "/TireFrictionTable"

COLLISION_GROUPS = {
    "chassis":      ROOT_PATH + "/VehicleChassisCollisionGroup",
    "wheel":        ROOT_PATH + "/VehicleWheelCollisionGroup",   # VehicleSDK wheels (no ground contact)
    "ground_query": ROOT_PATH + "/VehicleGroundQueryGroup",      # suspension raycast rays
    "ground":       ROOT_PATH + "/GroundSurfaceCollisionGroup",
}


def setup_stage(cfg) -> None:
    """Configure stage units / up-axis and ensure ``/World`` is the default prim."""
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, cfg["stage"]["meters_per_unit"])
    UsdPhysics.SetStageKilogramsPerUnit(stage, cfg["stage"]["kilograms_per_unit"])
    if not stage.GetDefaultPrim():
        world_prim = UsdGeom.Xform.Define(stage, ROOT_PATH).GetPrim()
        stage.SetDefaultPrim(world_prim)


def setup_lights(cfg) -> None:
    """Create a dome light + a small sphere light from the ``light:`` config."""
    stage = omni.usd.get_context().get_stage()
    light_cfg = cfg["light"]

    dome = UsdLux.DomeLight.Define(stage, ROOT_PATH + "/DomeLight")
    dome.CreateIntensityAttr().Set(float(light_cfg["dome_intensity"]))

    sphere = UsdLux.SphereLight.Define(stage, ROOT_PATH + "/SphereLight")
    sphere.CreateRadiusAttr().Set(float(light_cfg["sphere_radius_m"]))
    sphere.CreateIntensityAttr().Set(float(light_cfg["sphere_intensity"]))
    pos = light_cfg["sphere_position_m"]
    sphere.AddTranslateOp(precision=UsdGeom.XformOp.PrecisionFloat).Set(
        Gf.Vec3f(float(pos[0]), float(pos[1]), float(pos[2]))
    )


def setup_physics_scene(cfg):
    """Create the ``UsdPhysics.Scene`` + ``PhysxVehicleContextAPI`` (Z-up, +X forward)."""
    stage = omni.usd.get_context().get_stage()
    scene_path = ROOT_PATH + "/PhysicsScene"
    scene_prim = stage.GetPrimAtPath(scene_path)
    if not scene_prim or not scene_prim.IsValid():
        scene = UsdPhysics.Scene.Define(stage, scene_path)
    else:
        scene = UsdPhysics.Scene(scene_prim)
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
    scene.CreateGravityMagnitudeAttr().Set(float(cfg["stage"]["gravity_mps2"]))

    vehicle_ctx = PhysxSchema.PhysxVehicleContextAPI.Apply(scene.GetPrim())
    vehicle_ctx.CreateUpdateModeAttr().Set(PhysxSchema.Tokens.velocityChange)
    vehicle_ctx.CreateVerticalAxisAttr(PhysxSchema.Tokens.posZ)
    vehicle_ctx.CreateLongitudinalAxisAttr(PhysxSchema.Tokens.posX)
    return scene


def setup_ground_material(cfg) -> str:
    """Create the shared ground PhysicsMaterial at ``/World/TarmacMaterial``.

    Returns its prim path. Used by both the ground plane and the tire friction
    table.
    """
    stage = omni.usd.get_context().get_stage()
    UsdShade.Material.Define(stage, TARMAC_MATERIAL_PATH)
    material_api = UsdPhysics.MaterialAPI.Apply(stage.GetPrimAtPath(TARMAC_MATERIAL_PATH))
    material_api.CreateStaticFrictionAttr().Set(float(cfg["ground"]["static_friction"]))
    material_api.CreateDynamicFrictionAttr().Set(float(cfg["ground"]["dynamic_friction"]))
    material_api.CreateRestitutionAttr().Set(float(cfg["ground"]["restitution"]))
    PhysxSchema.PhysxMaterialAPI.Apply(material_api.GetPrim())
    return TARMAC_MATERIAL_PATH


def setup_tire_friction_table(cfg, ground_material_path: str) -> str:
    """Create the ``PhysxVehicleTireFrictionTable`` consumed by the SDK tires."""
    stage = omni.usd.get_context().get_stage()
    table = PhysxSchema.PhysxVehicleTireFrictionTable.Define(stage, TIRE_FRICTION_TABLE_PATH)
    table.CreateGroundMaterialsRel().AddTarget(ground_material_path)
    table.CreateFrictionValuesAttr([float(cfg["vehicle"]["tire"]["friction"])])
    return TIRE_FRICTION_TABLE_PATH


def setup_collision_groups() -> dict:
    """Define the Vehicle SDK collision groups.

    Four groups participate:
      * chassis      -- the chassis collision cube.
      * wheel        -- the SDK wheel collision cylinders (filtered off the
                        ground; the SDK resolves wheel-ground contact via the
                        suspension raycasts, not direct rigid-body contact).
      * ground_query -- the suspension raycast rays.
      * ground       -- the ground plane (and the static landmarks).
    """
    stage = omni.usd.get_context().get_stage()

    chassis = UsdPhysics.CollisionGroup.Define(stage, COLLISION_GROUPS["chassis"])
    chassis.CreateFilteredGroupsRel().AddTarget(COLLISION_GROUPS["ground_query"])

    wheel = UsdPhysics.CollisionGroup.Define(stage, COLLISION_GROUPS["wheel"])
    wheel_rel = wheel.CreateFilteredGroupsRel()
    wheel_rel.AddTarget(COLLISION_GROUPS["ground_query"])
    wheel_rel.AddTarget(COLLISION_GROUPS["ground"])

    ground_query = UsdPhysics.CollisionGroup.Define(stage, COLLISION_GROUPS["ground_query"])
    gq_rel = ground_query.CreateFilteredGroupsRel()
    gq_rel.AddTarget(COLLISION_GROUPS["chassis"])
    gq_rel.AddTarget(COLLISION_GROUPS["wheel"])

    ground = UsdPhysics.CollisionGroup.Define(stage, COLLISION_GROUPS["ground"])
    g_rel = ground.CreateFilteredGroupsRel()
    g_rel.AddTarget(COLLISION_GROUPS["ground"])   # landmarks/ground do not self-collide
    g_rel.AddTarget(COLLISION_GROUPS["wheel"])

    return COLLISION_GROUPS


def setup_ground_plane(cfg, ground_material_path: str) -> None:
    """Create the visible ground mesh + its collision plane in the ground group."""
    stage = omni.usd.get_context().get_stage()
    size = float(cfg["ground"]["size_m"])

    ground_path = ROOT_PATH + "/GroundPlane"
    ground = UsdGeom.Mesh.Define(stage, ground_path)
    ground.AddTranslateOp(precision=UsdGeom.XformOp.PrecisionFloat).Set(Gf.Vec3f(0.0, 0.0, 0.0))
    ground.AddOrientOp(precision=UsdGeom.XformOp.PrecisionFloat).Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    ground.CreateDisplayColorAttr().Set([Gf.Vec3f(0.45, 0.45, 0.45)])

    ground.CreateFaceVertexCountsAttr().Set([4])
    ground.CreateFaceVertexIndicesAttr().Set([0, 1, 2, 3])
    ground.CreateNormalsAttr().Set([Gf.Vec3f(0.0, 0.0, 1.0)] * 4)
    ground.CreatePointsAttr().Set([
        Gf.Vec3f(-size, -size, 0.0),
        Gf.Vec3f( size, -size, 0.0),
        Gf.Vec3f( size,  size, 0.0),
        Gf.Vec3f(-size,  size, 0.0),
    ])

    collision_path = ground_path + "/CollisionPlane"
    collision_plane = UsdGeom.Plane.Define(stage, collision_path)
    collision_plane.CreatePurposeAttr().Set(UsdGeom.Tokens.guide)
    collision_plane.CreateAxisAttr().Set(UsdGeom.Tokens.z)
    collision_prim = collision_plane.GetPrim()
    UsdPhysics.CollisionAPI.Apply(collision_prim)
    add_collision_to_collision_group(stage, collision_prim.GetPrimPath(), COLLISION_GROUPS["ground"])
    add_physics_material_to_prim(stage, collision_prim, Sdf.Path(ground_material_path))
