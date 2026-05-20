"""ROS2 publisher for the RTX-Lidar sliding-points minimal reproduction.

Publishes three sim-time-paced topics:

    * ``/clock``                 -- ``rosgraph_msgs/Clock`` of the sim time.
    * ``ros2.odom.topic``        -- ``nav_msgs/Odometry`` of the lidar pose in
                                    the world frame (pose only; twist is left
                                    at zero -- not needed for this test).
    * ``ros2.point_cloud.topic`` -- ``sensor_msgs/PointCloud2`` of the lidar
                                    returns as XYZ FLOAT32.

The publisher is intentionally minimal -- it publishes the *raw* annotator XYZ
and the *raw* USD world transform of the lidar prim, so the published data
reflects exactly what the RTX pipeline produced.

Each publisher fires from its own callback site
(``physics_callback`` | ``render_callback`` | ``main_loop``, chosen in
``ros2.<topic>.callback``) and is rate-gated by its own ``_SimRateTimer`` at
``ros2.publish_rate_hz`` of sim time.

The PointCloud2 ``header.stamp`` source is configurable via
``ros2.point_cloud.stamp_source``:

    "sim_time"    -- current sim time at publish (matches /clock + odom).
    "render_time" -- ``lidar.get_current_frame()["rendering_time"]``.

Used to investigate the rendering-frame-delay effect described in:
https://docs.isaacsim.omniverse.nvidia.com/5.1.0/python_scripting/util_snippets.html#rendering-frame-delay
"""

import numpy as np
import omni.usd
from pxr import UsdGeom

import rclpy
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField

from lidar import get_point_cloud_annotator_name

# Point step for an XYZ-only PointCloud2 payload (3 * sizeof(float32)).
_POINT_STEP_XYZ = 12

# Valid placement sites for each publisher.
SUPPORTED_CALLBACK_SITES = ("physics_callback", "render_callback", "main_loop")

# Valid values for ros2.point_cloud.stamp_source.
SUPPORTED_STAMP_SOURCES = ("sim_time", "render_time")


class _SimRateTimer:
    """Trigger once every ``tick_dt`` seconds of simulation time.

    ``tick_dt <= 0`` makes every call return True (publish every callback fire).
    """

    def __init__(self, tick_dt: float):
        self._tick_dt = float(tick_dt)
        self._last_tick_time = None

    def tick(self, sim_time: float) -> bool:
        if self._tick_dt <= 0.0:
            return True
        if self._last_tick_time is None or sim_time - self._last_tick_time >= self._tick_dt:
            if self._last_tick_time is None:
                self._last_tick_time = sim_time
            else:
                self._last_tick_time += self._tick_dt
            return True
        return False


def _ros_time_from_seconds(t_s: float):
    """Return an ``rclpy.time.Time`` from a floating-point seconds value."""
    sec = int(t_s)
    nanosec = int(round((t_s - sec) * 1.0e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    return rclpy.time.Time(seconds=sec, nanoseconds=nanosec)


def _world_pose_of_prim(prim) -> tuple:
    """Return ``(translation_xyz, quat_wxyz)`` of a prim in the world frame."""
    xformable = UsdGeom.Xformable(prim)
    world_xform = xformable.ComputeLocalToWorldTransform(0.0)
    translation = world_xform.ExtractTranslation()
    quat = world_xform.ExtractRotationQuat().GetNormalized()
    w = float(quat.GetReal())
    img = quat.GetImaginary()
    return (
        (float(translation[0]), float(translation[1]), float(translation[2])),
        (w, float(img[0]), float(img[1]), float(img[2])),
    )


class LidarSlidingTestRos2Publisher:
    """ROS2 publisher node for the sliding-points minimal reproduction.

    Owns the rclpy node + publishers and exposes three single-topic step
    methods that the harness wires into independent callback sites.
    """

    def __init__(self, cfg: dict, lidar, lidar_prim_path: str):
        self._cfg = cfg
        self._lidar = lidar
        self._lidar_prim_path = lidar_prim_path
        self._point_cloud_annotator_name = get_point_cloud_annotator_name(cfg)

        ros2_cfg = cfg["ros2"]
        self._publish_rate_hz = float(ros2_cfg.get("publish_rate_hz", 0.0))
        tick_dt = 1.0 / self._publish_rate_hz if self._publish_rate_hz > 0.0 else 0.0

        # Each publisher gets its own timer so clock / odom / point cloud ticks
        # stay independent even when they share the same publish_rate_hz.
        self._timer_clock = _SimRateTimer(tick_dt)
        self._timer_odom = _SimRateTimer(tick_dt)
        self._timer_pc = _SimRateTimer(tick_dt)

        if not rclpy.ok():
            rclpy.init()
        self._node = rclpy.create_node(str(ros2_cfg.get("node_name", "rtxlidar_sliding_test")))

        clock_cfg = ros2_cfg.get("clock", {}) or {}
        self._clock_enabled = bool(clock_cfg.get("enabled", True))
        self._clock_callback_site = self._validate_callback_site(
            "ros2.clock.callback", clock_cfg.get("callback", "physics_callback")
        )
        self._pub_clock = None
        if self._clock_enabled:
            self._pub_clock = self._node.create_publisher(
                Clock,
                str(clock_cfg.get("topic", "/clock")),
                int(clock_cfg.get("queue_size", 10)),
            )

        odom_cfg = ros2_cfg.get("odom", {}) or {}
        self._odom_enabled = bool(odom_cfg.get("enabled", True))
        self._odom_parent_frame = str(odom_cfg.get("parent_frame", "world"))
        self._odom_child_frame = str(odom_cfg.get("child_frame", "lidar"))
        self._odom_callback_site = self._validate_callback_site(
            "ros2.odom.callback", odom_cfg.get("callback", "physics_callback")
        )
        self._pub_odom = None
        if self._odom_enabled:
            self._pub_odom = self._node.create_publisher(
                Odometry,
                str(odom_cfg.get("topic", "/lidar/odom")),
                int(odom_cfg.get("queue_size", 10)),
            )

        pc_cfg = ros2_cfg.get("point_cloud", {}) or {}
        self._pc_enabled = bool(pc_cfg.get("enabled", True))
        self._pc_frame = str(pc_cfg.get("frame", self._odom_child_frame))
        self._pc_callback_site = self._validate_callback_site(
            "ros2.point_cloud.callback", pc_cfg.get("callback", "main_loop")
        )
        stamp_source = str(pc_cfg.get("stamp_source", "sim_time"))
        if stamp_source not in SUPPORTED_STAMP_SOURCES:
            raise ValueError(
                f"ros2.point_cloud.stamp_source={stamp_source!r} is not supported; "
                f"expected one of {list(SUPPORTED_STAMP_SOURCES)}"
            )
        self._pc_stamp_source = stamp_source
        self._pub_pc = None
        if self._pc_enabled:
            self._pub_pc = self._node.create_publisher(
                PointCloud2,
                str(pc_cfg.get("topic", "/lidar/points")),
                int(pc_cfg.get("queue_size", 10)),
            )

        self._stage = omni.usd.get_context().get_stage()
        self._lidar_prim = self._stage.GetPrimAtPath(self._lidar_prim_path)
        if not self._lidar_prim.IsValid():
            raise RuntimeError(
                f"LidarSlidingTestRos2Publisher: lidar prim {self._lidar_prim_path!r} "
                "is not valid -- did setup_lidar run before constructing the publisher?"
            )

        self._shutdown_done = False

    # ------------------------------------------------------------------
    # Static helpers
    # ------------------------------------------------------------------
    @staticmethod
    def _validate_callback_site(field_name: str, value: str) -> str:
        site = str(value)
        if site not in SUPPORTED_CALLBACK_SITES:
            raise ValueError(
                f"{field_name}={value!r} is not supported; "
                f"expected one of {list(SUPPORTED_CALLBACK_SITES)}"
            )
        return site

    # ------------------------------------------------------------------
    # Callback-site / enabled queries (used by run.py to wire callbacks)
    # ------------------------------------------------------------------
    @property
    def clock_callback_site(self) -> str:
        return self._clock_callback_site

    @property
    def odom_callback_site(self) -> str:
        return self._odom_callback_site

    @property
    def point_cloud_callback_site(self) -> str:
        return self._pc_callback_site

    @property
    def clock_enabled(self) -> bool:
        return self._clock_enabled

    @property
    def odom_enabled(self) -> bool:
        return self._odom_enabled

    @property
    def point_cloud_enabled(self) -> bool:
        return self._pc_enabled

    # ------------------------------------------------------------------
    # Public step entry points (one per topic)
    # ------------------------------------------------------------------
    def publish_clock_step(self, sim_time_s: float) -> None:
        if self._pub_clock is None or not self._timer_clock.tick(sim_time_s):
            return
        self._publish_clock(_ros_time_from_seconds(sim_time_s).to_msg())

    def publish_odom_step(self, sim_time_s: float) -> None:
        if self._pub_odom is None or not self._timer_odom.tick(sim_time_s):
            return
        self._publish_odom(_ros_time_from_seconds(sim_time_s).to_msg())

    def publish_point_cloud_step(self, sim_time_s: float) -> None:
        if self._pub_pc is None or not self._timer_pc.tick(sim_time_s):
            return
        self._publish_point_cloud(_ros_time_from_seconds(sim_time_s).to_msg(), sim_time_s)

    # ------------------------------------------------------------------
    # Per-message publishers
    # ------------------------------------------------------------------
    def _publish_clock(self, stamp) -> None:
        msg = Clock()
        msg.clock = stamp
        self._pub_clock.publish(msg)

    def _publish_odom(self, stamp) -> None:
        (tx, ty, tz), (qw, qx, qy, qz) = _world_pose_of_prim(self._lidar_prim)

        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self._odom_parent_frame
        msg.child_frame_id = self._odom_child_frame

        msg.pose.pose.position.x = tx
        msg.pose.pose.position.y = ty
        msg.pose.pose.position.z = tz
        msg.pose.pose.orientation.w = qw
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz

        # Linear / angular velocity are intentionally left at zero; the
        # sliding-points investigation only needs the pose.
        self._pub_odom.publish(msg)

    def _publish_point_cloud(self, stamp, sim_time_s: float) -> None:
        frame = self._lidar.get_current_frame()

        data = frame.get(self._point_cloud_annotator_name)
        if data is None:
            return

        points = data.get("data")
        if points is None or points.size == 0:
            return
        points = np.asarray(points, dtype=np.float32)
        if points.ndim != 2 or points.shape[1] < 3:
            return
        if points.shape[1] != 3:
            points = points[:, :3]
        if not points.flags["C_CONTIGUOUS"]:
            points = np.ascontiguousarray(points)

        num_points = int(points.shape[0])
        if num_points == 0:
            return

        rendering_time = frame.get("rendering_time") if isinstance(frame, dict) else None
        pc_stamp = self._resolve_point_cloud_stamp(rendering_time, stamp)

        msg = PointCloud2()
        msg.header.stamp = pc_stamp
        msg.header.frame_id = self._pc_frame
        msg.height = 1
        msg.width = num_points
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = _POINT_STEP_XYZ
        msg.row_step = _POINT_STEP_XYZ * num_points
        msg.data = points.tobytes()
        msg.is_dense = True

        self._pub_pc.publish(msg)

    def _resolve_point_cloud_stamp(self, rendering_time, fallback_stamp):
        """Translate ``point_cloud.stamp_source`` into a ROS ``Time.to_msg()``.

        ``fallback_stamp`` is the sim-time stamp pre-computed at publish; reused
        when the configured source is unavailable.
        """
        if self._pc_stamp_source == "sim_time":
            return fallback_stamp
        # "render_time"
        if rendering_time is None:
            return fallback_stamp
        return _ros_time_from_seconds(float(rendering_time)).to_msg()

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------
    def shutdown(self) -> None:
        """Tear down the rclpy node + context. Safe to call multiple times."""
        if self._shutdown_done:
            return
        self._shutdown_done = True
        try:
            if self._node is not None:
                self._node.destroy_node()
                self._node = None
            if rclpy.ok():
                rclpy.shutdown()
        except Exception as exc:
            print(f"[ros2_publisher] shutdown error: {exc}")
