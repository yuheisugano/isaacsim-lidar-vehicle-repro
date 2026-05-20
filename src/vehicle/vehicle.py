"""PhysX-Vehicle (drive basic) setup for the RTX-Lidar sliding-issue minimal reproduction.

Adapted from
  /isaac-sim/extscache/omni.physx.vehicle-*/omni/physxvehicle/scripts/samples/BasicSetup.py
to a Z-up world with X as the longitudinal (forward) axis.
"""

from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema
from omni.physx.scripts.physicsUtils import add_collision_to_collision_group
from omni.physx.scripts.utils import set_custom_metadata
import omni.usd

from .scene import COLLISION_GROUPS


WHEEL_INDICES = {
    "front_left":  0,
    "front_right": 1,
    "rear_left":   2,
    "rear_right":  3,
}


def _wheel_position(side: str, half_track: float, half_wheelbase: float, wheel_z: float) -> Gf.Vec3f:
    """Return the rest position of a wheel in vehicle-local coordinates (Z-up, +X forward)."""
    sign_x = +1.0 if side.startswith("front") else -1.0
    sign_y = +1.0 if side.endswith("left") else -1.0
    return Gf.Vec3f(sign_x * half_wheelbase, sign_y * half_track, wheel_z)


def _add_wheel(
    stage,
    vehicle_path: str,
    side: str,
    wheel_pos: Gf.Vec3f,
    susp_frame_pos: Gf.Vec3f,
    cfg: dict,
    tire_friction_table_path: str,
) -> str:
    wheel_path = vehicle_path + "/" + side
    wheel = UsdGeom.Xform.Define(stage, wheel_path)
    wheel.AddTranslateOp(precision=UsdGeom.XformOp.PrecisionFloat).Set(wheel_pos)

    attachment_api = PhysxSchema.PhysxVehicleWheelAttachmentAPI.Apply(wheel.GetPrim())
    attachment_api.CreateCollisionGroupRel().AddTarget(COLLISION_GROUPS["ground_query"])
    attachment_api.CreateSuspensionTravelDirectionAttr(Gf.Vec3f(0.0, 0.0, -1.0))
    attachment_api.CreateSuspensionFramePositionAttr(susp_frame_pos)
    attachment_api.CreateIndexAttr(WHEEL_INDICES[side])

    wheel_api = PhysxSchema.PhysxVehicleWheelAPI.Apply(wheel.GetPrim())
    wheel_api.CreateRadiusAttr(float(cfg["vehicle"]["wheel"]["radius_m"]))
    wheel_api.CreateWidthAttr(float(cfg["vehicle"]["wheel"]["width_m"]))
    wheel_api.CreateMassAttr(float(cfg["vehicle"]["wheel"]["mass_kg"]))
    wheel_mass = float(cfg["vehicle"]["wheel"]["mass_kg"])
    wheel_radius = float(cfg["vehicle"]["wheel"]["radius_m"])
    wheel_api.CreateMoiAttr(0.5 * wheel_mass * wheel_radius * wheel_radius)
    wheel_api.CreateDampingRateAttr(0.25)

    mass = float(cfg["vehicle"]["mass_kg"])
    gravity = float(cfg["stage"]["gravity_mps2"])
    sprung_mass = mass / 4.0
    tire_rest_load = sprung_mass * gravity

    tire_api = PhysxSchema.PhysxVehicleTireAPI.Apply(wheel.GetPrim())
    tire_api.CreateLateralStiffnessGraphAttr(
        Gf.Vec2f(
            float(cfg["vehicle"]["tire"]["lateral_stiffness_x"]),
            float(cfg["vehicle"]["tire"]["lateral_stiffness_y"]) * tire_rest_load,
        )
    )
    tire_api.CreateLongitudinalStiffnessAttr(float(cfg["vehicle"]["tire"]["longitudinal_stiffness"]))
    tire_api.CreateCamberStiffnessAttr(float(cfg["vehicle"]["tire"]["camber_stiffness"]))
    tire_api.CreateFrictionVsSlipGraphAttr([
        Gf.Vec2f(0.0, 1.0),
        Gf.Vec2f(0.1, 1.0),
        Gf.Vec2f(1.0, 1.0),
    ])
    tire_api.CreateFrictionTableRel().AddTarget(tire_friction_table_path)

    susp_api = PhysxSchema.PhysxVehicleSuspensionAPI.Apply(wheel.GetPrim())
    susp_api.CreateSpringStrengthAttr(float(cfg["vehicle"]["suspension"]["spring_strength"]))
    susp_api.CreateSpringDamperRateAttr(float(cfg["vehicle"]["suspension"]["spring_damping"]))

    spring_strength = float(cfg["vehicle"]["suspension"]["spring_strength"])
    max_droop = (sprung_mass * gravity) / spring_strength
    susp_api.CreateTravelDistanceAttr(2.0 * max_droop)

    return wheel_path


def _add_wheel_collision_and_render(stage, wheel_path: str, cfg: dict) -> None:
    radius = float(cfg["vehicle"]["wheel"]["radius_m"])
    width = float(cfg["vehicle"]["wheel"]["width_m"])

    # Collision (cylinder, oriented around the wheel's local Y axis = lateral axis).
    coll_path = wheel_path + "/Collision"
    coll = UsdGeom.Cylinder.Define(stage, coll_path)
    coll.CreatePurposeAttr(UsdGeom.Tokens.guide)
    coll.CreateHeightAttr(width)
    coll.CreateRadiusAttr(radius)
    coll.CreateAxisAttr(UsdGeom.Tokens.y)
    cyl_extent = UsdGeom.Cylinder.ComputeExtentFromPlugins(coll, 0)
    coll.CreateExtentAttr(cyl_extent)
    UsdPhysics.CollisionAPI.Apply(coll.GetPrim())
    add_collision_to_collision_group(stage, coll_path, COLLISION_GROUPS["wheel"])

    physx_coll = PhysxSchema.PhysxCollisionAPI.Apply(coll.GetPrim())
    physx_coll.CreateRestOffsetAttr(0.0)
    physx_coll.CreateContactOffsetAttr(0.02)

    # Render mesh (a cylinder along the wheel's local X axis).
    render_path = wheel_path + "/Render"
    render = UsdGeom.Cylinder.Define(stage, render_path)
    render.CreateHeightAttr(width)
    render.CreateRadiusAttr(radius)
    render.CreateAxisAttr(UsdGeom.Tokens.x)
    render.CreateExtentAttr(cyl_extent)


def _add_chassis(stage, vehicle_path: str, cfg: dict) -> None:
    box = cfg["vehicle"]["chassis_box_dim_m"]
    half_extents = Gf.Vec3f(
        float(box["length"]) * 0.5,
        float(box["width"]) * 0.5,
        float(cfg["vehicle"]["chassis_half_height_m"]),
    )

    # Collision cube.
    chassis_coll_path = vehicle_path + "/ChassisCollision"
    chassis_coll = UsdGeom.Cube.Define(stage, chassis_coll_path)
    chassis_coll.CreatePurposeAttr(UsdGeom.Tokens.guide)
    chassis_coll.AddTranslateOp(precision=UsdGeom.XformOp.PrecisionFloat).Set(Gf.Vec3f(0.0, 0.0, 0.0))
    chassis_coll.AddScaleOp(precision=UsdGeom.XformOp.PrecisionFloat).Set(half_extents)

    UsdPhysics.CollisionAPI.Apply(chassis_coll.GetPrim())
    add_collision_to_collision_group(stage, chassis_coll.GetPrim().GetPrimPath(), COLLISION_GROUPS["chassis"])

    physx_coll = PhysxSchema.PhysxCollisionAPI.Apply(chassis_coll.GetPrim())
    physx_coll.CreateRestOffsetAttr(0.0)
    physx_coll.CreateContactOffsetAttr(0.02)

    # Render cube.
    chassis_render_path = vehicle_path + "/ChassisRender"
    chassis_render = UsdGeom.Cube.Define(stage, chassis_render_path)
    chassis_render.AddTranslateOp(precision=UsdGeom.XformOp.PrecisionFloat).Set(Gf.Vec3f(0.0, 0.0, 0.0))
    chassis_render.AddScaleOp(precision=UsdGeom.XformOp.PrecisionFloat).Set(half_extents)
    chassis_render.CreateDisplayColorAttr().Set([Gf.Vec3f(0.28, 0.65, 1.0)])


def setup_vehicle(cfg, tire_friction_table_path: str) -> str:
    """Create a 4-wheel PhysX-Vehicle with drive-basic at /World/Vehicle. Returns its path."""
    stage = omni.usd.get_context().get_stage()
    vehicle_path = cfg["vehicle"]["prim_path"]

    spawn_pos = cfg["vehicle"]["spawn_position_m"]
    spawn_quat = cfg["vehicle"]["spawn_orientation_quat"]

    vehicle = UsdGeom.Xform.Define(stage, vehicle_path)
    vehicle.AddTranslateOp(precision=UsdGeom.XformOp.PrecisionFloat).Set(
        Gf.Vec3f(float(spawn_pos[0]), float(spawn_pos[1]), float(spawn_pos[2]))
    )
    vehicle.AddOrientOp(precision=UsdGeom.XformOp.PrecisionFloat).Set(
        Gf.Quatf(float(spawn_quat[0]), float(spawn_quat[1]), float(spawn_quat[2]), float(spawn_quat[3]))
    )

    vehicle_prim = vehicle.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(vehicle_prim)

    # Mass and inertia.
    box = cfg["vehicle"]["chassis_box_dim_m"]
    bx = float(box["length"])
    by = float(box["width"])
    bz = float(box["height"])
    mass = float(cfg["vehicle"]["mass_kg"])
    chassis_half_height = float(cfg["vehicle"]["chassis_half_height_m"])
    chassis_clearance = float(cfg["vehicle"]["chassis_clearance_m"])
    chassis_center_to_ground = chassis_half_height + chassis_clearance
    com_to_ground = float(cfg["vehicle"]["com_height_to_ground_m"])
    com_offset = Gf.Vec3f(0.0, 0.0, com_to_ground - chassis_center_to_ground)

    mass_api = UsdPhysics.MassAPI.Apply(vehicle_prim)
    mass_api.CreateMassAttr(mass)
    mass_api.CreateCenterOfMassAttr(com_offset)
    mass_api.CreateDiagonalInertiaAttr(
        Gf.Vec3f(
            (by * by) + (bz * bz),
            (bx * bx) + (bz * bz),
            (bx * bx) + (by * by),
        )
        * (1.0 / 12.0)
        * mass
    )
    mass_api.CreatePrincipalAxesAttr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))

    physx_rb = PhysxSchema.PhysxRigidBodyAPI.Apply(vehicle_prim)
    physx_rb.CreateDisableGravityAttr(True)   # vehicle gravity is handled by the SDK

    # Vehicle settings.
    vehicle_api = PhysxSchema.PhysxVehicleAPI.Apply(vehicle_prim)
    vehicle_api.CreateVehicleEnabledAttr(True)
    vehicle_api.CreateSubStepThresholdLongitudinalSpeedAttr(5.0)
    vehicle_api.CreateLowForwardSpeedSubStepCountAttr(3)
    vehicle_api.CreateHighForwardSpeedSubStepCountAttr(1)
    vehicle_api.CreateMinPassiveLongitudinalSlipDenominatorAttr(4.0)
    vehicle_api.CreateMinActiveLongitudinalSlipDenominatorAttr(0.1)
    vehicle_api.CreateMinLateralSlipDenominatorAttr(1.0)
    set_custom_metadata(vehicle_prim, PhysxSchema.Tokens.referenceFrameIsCenterOfMass, False)

    # Brakes.
    brakes0 = PhysxSchema.PhysxVehicleBrakesAPI.Apply(vehicle_prim, PhysxSchema.Tokens.brakes0)
    brakes0.CreateMaxBrakeTorqueAttr(float(cfg["vehicle"]["max_brake_torque_Nm"]))

    brakes1 = PhysxSchema.PhysxVehicleBrakesAPI.Apply(vehicle_prim, PhysxSchema.Tokens.brakes1)
    brakes1.CreateWheelsAttr([WHEEL_INDICES["rear_left"], WHEEL_INDICES["rear_right"]])
    brakes1.CreateMaxBrakeTorqueAttr(float(cfg["vehicle"]["max_brake_torque_Nm"]) * 0.83)

    # Steering on the front wheels.
    steering = PhysxSchema.PhysxVehicleSteeringAPI.Apply(vehicle_prim)
    steering.CreateWheelsAttr([WHEEL_INDICES["front_left"], WHEEL_INDICES["front_right"]])
    steering.CreateMaxSteerAngleAttr(float(cfg["vehicle"]["max_steer_angle_rad"]))

    # Differential (rear-wheel-driven for our basic case).
    diff = PhysxSchema.PhysxVehicleMultiWheelDifferentialAPI.Apply(vehicle_prim)
    diff.CreateWheelsAttr([WHEEL_INDICES["rear_left"], WHEEL_INDICES["rear_right"]])
    diff.CreateTorqueRatiosAttr([0.5, 0.5])

    # Drive (basic).
    drive_api = PhysxSchema.PhysxVehicleDriveBasicAPI.Apply(vehicle_prim)
    drive_api.CreatePeakTorqueAttr(float(cfg["vehicle"]["drive_peak_torque_Nm"]))

    # Controller.
    controller = PhysxSchema.PhysxVehicleControllerAPI.Apply(vehicle_prim)
    controller.CreateAcceleratorAttr(0.0)
    controller.CreateBrake0Attr(0.0)
    controller.CreateBrake1Attr(0.0)
    controller.CreateSteerAttr(0.0)
    controller.CreateTargetGearAttr(1)  # drive_basic uses gear=1 for forward, see BasicSetup.py

    # Wheels.
    wheel_radius = float(cfg["vehicle"]["wheel"]["radius_m"])
    half_track = float(cfg["vehicle"]["track_half_m"])
    half_wb = float(cfg["vehicle"]["wheelbase_half_m"])
    chassis_center_to_ground = chassis_half_height + chassis_clearance
    wheel_rest_z = wheel_radius - chassis_center_to_ground

    sprung_mass = mass / 4.0
    spring_strength = float(cfg["vehicle"]["suspension"]["spring_strength"])
    max_droop = (sprung_mass * float(cfg["stage"]["gravity_mps2"])) / spring_strength
    travel_distance = 2.0 * max_droop
    wheel_rest_susp_length = travel_distance - max_droop
    suspension_frame_z = wheel_rest_z + wheel_rest_susp_length

    for side in WHEEL_INDICES.keys():
        wheel_pos = _wheel_position(side, half_track, half_wb, wheel_rest_z)
        susp_frame_pos = Gf.Vec3f(wheel_pos[0], wheel_pos[1], suspension_frame_z)
        wheel_path = _add_wheel(stage, vehicle_path, side, wheel_pos, susp_frame_pos, cfg, tire_friction_table_path)
        _add_wheel_collision_and_render(stage, wheel_path, cfg)

    # Chassis (collision + render).
    _add_chassis(stage, vehicle_path, cfg)

    return vehicle_path


def get_vehicle_controller_attrs(stage, vehicle_path: str):
    """Return the (accel_attr, steer_attr, brake0_attr) attributes for live control."""
    prim = stage.GetPrimAtPath(vehicle_path)
    controller = PhysxSchema.PhysxVehicleControllerAPI(prim)
    return (
        controller.GetAcceleratorAttr(),
        controller.GetSteerAttr(),
        controller.GetBrake0Attr(),
    )
