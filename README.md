# RTX-Lidar sliding-points — minimal reproduction

A small, self-contained Isaac Sim pipeline that reproduces an RTX-Lidar issue:
a PhysX Vehicle SDK car drives through a continuous sine-wave steering pattern
past a row of cubes and cylinders, while an RTX lidar mounted on its chassis
emits its point cloud through the `DebugDrawPointCloud` writer (and, optionally,
over ROS2). When the sensor moves fast, the point cloud no longer matches the
stable landmark surfaces.

## 1. Problem Summary

RTX lidar point clouds become geometrically inconsistent when the sensor undergoes rapid motion.
The issue can be observed:
 - directly in the viewport using the debug-draw point cloud visualization, and/or
 - through ROS2 point cloud publication.

## 2. Environment

- **Isaac Sim version:** 5.1.0, 6.0-dev2
- **OS:** Ubuntu 24.04.3 LTS
- **GPU:** NVIDIA GeForce RTX 4090
- **GPU Driver and CUDA versions:** Driver Version: 580.159.03, CUDA Version: 13.0
- **ROS2:** Humble (5.1.0), Jazzy (6.0-dev2) — required only when publishing the
  point cloud over ROS2. The issue can also be observed directly via the
  debug-draw visualization of the point cloud (set `ros2.enabled: false`).

## 3. Expected Behavior

Point clouds should remain geometrically consistent with the static landmark surfaces across frames, even during rapid sensor motion.
Landmark surfaces should appear stable and spatially aligned in the lidar point cloud.

## 4. Actual Behavior

When the vehicle moves aggressively:
 - point clouds become spatially inconsistent,
 - points appear to slide relative to the landmark geometry

The issue becomes more visible at higher vehicle speed and steering amplitude.

## 5. Minimal Run Command

```bash
/isaac-sim/python.sh run.py
```

(Optionally pass a config: `/isaac-sim/python.sh run.py --config config/default.yaml`.)
Press `Ctrl+C` to stop, or set `sim_time.duration_s > 0` in the config to
auto-stop after that many seconds.

---

## Repository layout

```
isaacsim-lidar-vehicle-repro/
├── README.md                   # this file
├── run.py                      # entry point: SimulationApp, World, scene build, run loop
├── config/
│   └── default.yaml            # all simulation parameters
├── src/
│   ├── lidar.py                # LidarRtx + DebugDrawPointCloud writer + point-cloud annotator
│   ├── ros2_publisher.py       # ROS2 publisher: /clock, lidar odometry, lidar point cloud
│   └── vehicle/
│       ├── scene.py            # stage, lights, physics scene, materials, ground, collision groups
│       ├── vehicle.py          # PhysX Vehicle SDK car (drive basic), Z-up + X-longitudinal
│       ├── landmarks.py        # static cubes and cylinders to scan
│       └── controller.py       # open-loop sine/square steering pattern
├── logs/                       # run logs (e.g. captured console output / ROS2 bags)
└── media/                      # screenshots / recordings of the sliding artifact
```

## Knobs relevant to the issue (`config/default.yaml`)

- `simulation_app.enable_motion_bvh` — toggle motion BVH for the moving RTX sensor.
- `sim_time.physics_dt` / `sim_time.rendering_dt` — rendering should be at or
  faster than the lidar rotation rate (10 Hz by default).
- `controller.accelerator` / `controller.steer_amplitude` /
  `controller.pattern_period_s` — how fast/aggressively the sensor moves.
- `lidar.custom_attributes."omni:sensor:Core:outputMotionCompensationState"` —
  `COMPENSATED` vs `NONCOMPENSATED` motion compensation.
- `ros2.point_cloud.stamp_source` — `sim_time` vs `render_time`, used to probe the
  [rendering-frame-delay](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/python_scripting/util_snippets.html#rendering-frame-delay)
  effect.
- `ros2.enabled` — set `false` to run with only the debug-draw visualization and
  no ROS2 dependency.

## Running with ROS2

With `ros2.enabled: true`, from another shell with a ROS2 environment sourced:

```bash
ros2 topic list                              # /clock /ground_truth/odom/lidar /sim_lidar/point_cloud
ros2 topic hz /sim_lidar/point_cloud
ros2 bag record --use-sim-time /clock /ground_truth/odom/lidar /sim_lidar/point_cloud -o lidar_bag
```
