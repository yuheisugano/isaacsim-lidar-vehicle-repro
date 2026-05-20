"""Minimal reproduction for the RTX-Lidar "sliding-points" issue (PhysX Vehicle SDK).

A PhysX Vehicle SDK car drives forward through a continuous sine-wave steering
pattern past a row of cubes and cylinders, while an RTX lidar mounted on its
chassis publishes its point cloud through the ``DebugDrawPointCloud`` writer
(and, optionally, over ROS2). This lets us visually verify whether the lidar
returns stay glued to the actual landmark surfaces, or slide / smear behind them
as the vehicle moves.

Pipeline (``Sim.__init__`` is the master build script):
    1. SimulationApp is created before any Isaac Sim imports.
    2. The omni.physx.vehicle + isaacsim.util.debug_draw extensions are enabled
       (plus isaacsim.ros2.bridge when ros2.enabled is true).
    3. scene.py builds the stage, lights, physics scene, ground material, tire
       friction table, collision groups, and ground plane.
    4. vehicle.py builds the Vehicle SDK car; the lidar prim path is set to
       "<vehicle.prim_path>/Lidar".
    5. landmarks.py drops the cubes / cylinders.
    6. lidar.py creates the LidarRtx as a child of the vehicle chassis.
    7. world.reset() -- PhysX picks up the stage.
    8. lidar.py attaches the DebugDrawPointCloud writer + the point-cloud
       annotator (must come after reset).
    9. A physics callback drives the car with the open-loop steering pattern.
   10. When ros2.enabled is true, the ROS2 publishers are wired to their
       configured callback sites.

Run with:
    /isaac-sim/python.sh run.py
    /isaac-sim/python.sh run.py --config config/default.yaml

Press Ctrl+C to stop a Ctrl+C-driven run (duration_s == 0), or set
``sim_time.duration_s > 0`` in the YAML to auto-stop.
"""

import argparse
import os
import signal
import sys

import yaml

# --- SimulationApp must be created before importing any isaacsim / pxr modules. ---
from isaacsim import SimulationApp


def _load_config(config_path: str) -> dict:
    with open(config_path, "r") as f:
        return yaml.safe_load(f)


def _parse_args() -> argparse.Namespace:
    here = os.path.dirname(os.path.abspath(__file__))
    default_cfg = os.path.join(here, "config", "default.yaml")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=str, default=default_cfg, help="Path to YAML config file.")
    args, _ = parser.parse_known_args()
    return args


_args = _parse_args()
_cfg = _load_config(_args.config)

simulation_app = SimulationApp({
    "headless": bool(_cfg["simulation_app"]["headless"]),
    "enable_motion_bvh": bool(_cfg["simulation_app"]["enable_motion_bvh"]),},
    experience=f'{os.environ["EXP_PATH"]}/isaacsim.exp.base.zero_delay.kit')

# --- Now safe to import the rest of Isaac Sim. ---
from isaacsim.core.api import World                                   # noqa: E402
from isaacsim.core.utils.extensions import enable_extension           # noqa: E402

enable_extension("omni.physx.vehicle")
enable_extension("isaacsim.util.debug_draw")
# Enable the ROS2 bridge only when ros2.enabled == true so users without a ROS2
# environment can still run the harness with the bridge off (the sliding issue
# is visible directly in the debug-draw point cloud).
_ROS2_ENABLED = bool(_cfg.get("ros2", {}).get("enabled", False))
if _ROS2_ENABLED:
    enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

import omni.timeline                                                   # noqa: E402
import omni.usd                                                        # noqa: E402

# The pipeline modules live under src/; put it on sys.path so `lidar`,
# `ros2_publisher`, and the `vehicle` package are importable when this script is
# invoked directly (run.py itself stays at the repo root).
_SRC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "src")
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from vehicle.scene import (                                            # noqa: E402
    setup_stage,
    setup_lights,
    setup_physics_scene,
    setup_ground_material,
    setup_tire_friction_table,
    setup_collision_groups,
    setup_ground_plane,
)
from vehicle.vehicle import setup_vehicle, get_vehicle_controller_attrs  # noqa: E402
from vehicle.landmarks import setup_landmarks                          # noqa: E402
from vehicle.controller import SteeringPatternController              # noqa: E402
from lidar import setup_lidar, attach_visualization_and_annotators     # noqa: E402

# ROS2 publisher is optional; only imported when ros2.enabled is true so the
# harness does not require an rclpy environment when the bridge is off.
if _ROS2_ENABLED:
    from ros2_publisher import LidarSlidingTestRos2Publisher           # noqa: E402


class _VehicleSdkDriver:
    """Writes (accel, steer, brake) directly onto the Vehicle SDK controller
    attributes; PhysX integrates the drive-basic + tire model from there."""

    def __init__(self, vehicle_path: str):
        self._vehicle_path = vehicle_path
        self._accel_attr = None
        self._steer_attr = None
        self._brake_attr = None

    def initialize_after_reset(self):
        stage = omni.usd.get_context().get_stage()
        self._accel_attr, self._steer_attr, self._brake_attr = get_vehicle_controller_attrs(
            stage, self._vehicle_path
        )

    def apply_command(self, accel_cmd: float, steer_cmd: float, brake_cmd: float):
        self._accel_attr.Set(float(accel_cmd))
        self._steer_attr.Set(float(steer_cmd))
        self._brake_attr.Set(float(brake_cmd))


class Sim:
    """End-to-end pipeline owner.

    Construction does all of the scene building (stage + materials + groups +
    ground + car + landmarks + lidar) plus the ``world.reset()`` that hands the
    stage off to PhysX. ``play()`` then drives the physics callback until Ctrl+C
    or ``sim_time.duration_s`` is reached.
    """

    def __init__(self, cfg: dict):
        self._cfg = cfg
        self._stop_requested = False

        self._world = World(
            physics_dt=float(cfg["sim_time"]["physics_dt"]),
            rendering_dt=float(cfg["sim_time"]["rendering_dt"]),
            stage_units_in_meters=float(cfg["stage"]["meters_per_unit"]),
            physics_prim_path="/World/PhysicsScene",  # match scene.setup_physics_scene
            backend="numpy",
        )

        # Stage / scene. The Vehicle SDK always uses the tire friction table +
        # collision groups.
        setup_stage(cfg)
        setup_lights(cfg)
        setup_physics_scene(cfg)
        ground_material_path = setup_ground_material(cfg)
        tire_friction_table_path = setup_tire_friction_table(cfg, ground_material_path)
        setup_collision_groups()
        setup_ground_plane(cfg, ground_material_path)

        # Vehicle SDK car + its driver.
        self._vehicle_path = setup_vehicle(cfg, tire_friction_table_path)
        self._driver = _VehicleSdkDriver(self._vehicle_path)

        # The lidar rides on the vehicle chassis.
        cfg["lidar"]["prim_path"] = self._vehicle_path + "/Lidar"

        # Landmarks.
        setup_landmarks(cfg)

        # Lidar (created and registered with the World scene).
        self._lidar = setup_lidar(cfg, self._world)

        # Reset the world so PhysX picks up the vehicle / lidar.
        self._world.reset()

        # After reset, attach lidar annotators + the DebugDrawPointCloud writer,
        # and let the driver resolve its controller attributes.
        attach_visualization_and_annotators(self._lidar, cfg)
        self._driver.initialize_after_reset()

        ctrl_cfg = cfg["controller"]
        self._controller = SteeringPatternController(
            accelerator=float(ctrl_cfg["accelerator"]),
            pattern_period_s=float(ctrl_cfg["pattern_period_s"]),
            steer_amplitude=float(ctrl_cfg["steer_amplitude"]),
            warmup_s=float(ctrl_cfg["warmup_s"]),
            mode=str(ctrl_cfg.get("steering_mode", "sine")),
        )

        self._world.add_physics_callback("apply_drive_inputs", callback_fn=self._apply_drive_inputs)

        # ROS2 publisher (clock + lidar odometry + lidar point cloud). Must be
        # constructed *after* the annotators are attached, so the publisher can
        # immediately pull point-cloud data on its first tick. Each topic's
        # callback site is decided by `ros2.<topic>.callback`.
        self._ros2_publisher = None
        self._main_loop_publishers = []
        if _ROS2_ENABLED:
            self._ros2_publisher = LidarSlidingTestRos2Publisher(
                cfg=cfg,
                lidar=self._lidar,
                lidar_prim_path=cfg["lidar"]["prim_path"],
            )
            self._register_ros2_callbacks()

    # ------------------------------------------------------------------
    # ROS2 callback wiring (per-publisher placement)
    # ------------------------------------------------------------------
    def _register_ros2_callbacks(self) -> None:
        publisher = self._ros2_publisher
        if publisher is None:
            return

        # (enabled, site, step_method, callback_name)
        publisher_specs = (
            (publisher.clock_enabled, publisher.clock_callback_site,
             publisher.publish_clock_step, "ros2_publish_clock"),
            (publisher.odom_enabled, publisher.odom_callback_site,
             publisher.publish_odom_step, "ros2_publish_odom"),
            (publisher.point_cloud_enabled, publisher.point_cloud_callback_site,
             publisher.publish_point_cloud_step, "ros2_publish_point_cloud"),
        )
        for enabled, site, step_method, name in publisher_specs:
            if not enabled:
                continue
            if site == "physics_callback":
                # Physics callbacks receive a step_size argument; wrap so the
                # publisher's publish_*_step(sim_time_s) signature is satisfied.
                self._world.add_physics_callback(
                    name,
                    callback_fn=lambda step_size, fn=step_method: fn(self._world.current_time),
                )
            elif site == "render_callback":
                self._world.add_render_callback(
                    name,
                    callback_fn=lambda step_size, fn=step_method: fn(self._world.current_time),
                )
            else:  # "main_loop"
                self._main_loop_publishers.append(step_method)

    def _apply_drive_inputs(self, step_size: float):
        accel, steer, brake = self._controller.command(self._world.current_time)
        self._driver.apply_command(accel, steer, brake)

    def play(self):
        timeline = omni.timeline.get_timeline_interface()
        timeline.play()

        duration_s = float(self._cfg["sim_time"]["duration_s"])
        run_forever = duration_s <= 0.0

        while simulation_app.is_running() and not self._stop_requested:
            simulation_app.update()

            # Dispatch any publishers that asked for "main_loop" placement.
            sim_time = self._world.current_time
            for step_method in self._main_loop_publishers:
                step_method(sim_time)

            if not run_forever and self._world.current_time >= duration_s:
                break

        self._world.stop()

    def request_stop(self):
        self._stop_requested = True

    def shutdown(self):
        """Best-effort teardown of subsystems that own external resources."""
        if self._ros2_publisher is not None:
            try:
                self._ros2_publisher.shutdown()
            except Exception as exc:
                print(f"[run] ros2_publisher shutdown failed: {exc}")
            self._ros2_publisher = None


def _register_sigint_handler(sim: Sim):
    def handle_sigint(signum, frame):
        print("[INFO] Ctrl+C detected, requesting shutdown...")
        sim.request_stop()
    signal.signal(signal.SIGINT, handle_sigint)


def main():
    sim = Sim(_cfg)
    _register_sigint_handler(sim)
    try:
        sim.play()
    finally:
        sim.shutdown()
        simulation_app.close()


if __name__ == "__main__":
    main()
