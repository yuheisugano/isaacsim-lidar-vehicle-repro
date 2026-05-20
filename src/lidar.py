"""RTX-Lidar mounted on the vehicle, with DebugDrawPointCloud visualization.

The lidar prim is created as a *child* of the vehicle Xform, so it follows
whatever pose PhysX writes onto the vehicle each step.

Reference samples:
  /isaac-sim/standalone_examples/api/isaacsim.sensors.rtx/rotating_lidar_rtx.py
  /isaac-sim/standalone_examples/api/isaacsim.util.debug_draw/rtx_lidar.py

The point-cloud extraction annotator is selected via
``lidar.point_cloud_annotator`` in the YAML config. Both supported annotators
expose an Nx3 float32 XYZ buffer under ``data["data"]``; they differ only in
what slice of the scan is emitted each tick:

    "IsaacCreateRTXLidarScanBuffer"                -- accumulating; full scan rotation.
    "IsaacExtractRTXSensorPointCloudNoAccumulator" -- non-accumulating; per-tick batch.
"""

import numpy as np
import omni.usd

from isaacsim.sensors.rtx import LidarRtx

# The point-cloud annotators supported by this minimal reproduction. The extraction
# path in ``ros2_publisher.py`` reads ``data["data"]`` for both.
SUPPORTED_POINT_CLOUD_ANNOTATORS = (
    "IsaacCreateRTXLidarScanBuffer",
    "IsaacExtractRTXSensorPointCloudNoAccumulator",
)


def setup_lidar(cfg, world) -> LidarRtx:
    """Create and register a ``LidarRtx`` on the vehicle; return the LidarRtx instance.

    Any ``lidar.custom_attributes`` are applied to the lidar prim before
    ``world.reset()``. Names that don't map to a real attribute on the prim are
    reported with a warning (e.g. when running a config tuned for a different
    Isaac Sim version).
    """
    lidar_cfg = cfg["lidar"]

    translation = np.array(lidar_cfg["translation_m"], dtype=np.float32)
    orientation = np.array(lidar_cfg["orientation_quat"], dtype=np.float32)  # (w, x, y, z)

    kwargs = {}
    if lidar_cfg.get("variant"):
        kwargs["variant"] = lidar_cfg["variant"]

    lidar = world.scene.add(
        LidarRtx(
            prim_path=lidar_cfg["prim_path"],
            name="rtx_lidar",
            translation=translation,
            orientation=orientation,
            config_file_name=lidar_cfg.get("config_file_name", "Example_Rotary"),
            **kwargs,
        )
    )

    custom_attrs = lidar_cfg.get("custom_attributes") or {}
    if custom_attrs:
        stage = omni.usd.get_context().get_stage()
        lidar_prim = stage.GetPrimAtPath(lidar_cfg["prim_path"])
        for attr_name, attr_value in custom_attrs.items():
            attr = lidar_prim.GetAttribute(attr_name)
            if attr.IsValid():
                attr.Set(attr_value)
            else:
                print(f"[lidar] Warning: attribute {attr_name} not found on {lidar_cfg['prim_path']}")

    return lidar


def get_point_cloud_annotator_name(cfg) -> str:
    """Resolve and validate the lidar point-cloud annotator name from config."""
    name = str(cfg["lidar"].get("point_cloud_annotator", "IsaacCreateRTXLidarScanBuffer"))
    if name not in SUPPORTED_POINT_CLOUD_ANNOTATORS:
        raise ValueError(
            f"lidar.point_cloud_annotator={name!r} is not supported; "
            f"expected one of {list(SUPPORTED_POINT_CLOUD_ANNOTATORS)}"
        )
    return name


def attach_visualization_and_annotators(lidar: LidarRtx, cfg) -> None:
    """Attach the DebugDrawPointCloud writer + the point-cloud annotator.

    Must be called *after* ``world.reset()``, per Isaac Sim's lidar sample.
    """
    lidar_cfg = cfg["lidar"]
    if lidar_cfg.get("attach_point_cloud_annotator", True):
        lidar.attach_annotator(get_point_cloud_annotator_name(cfg))
    if lidar_cfg.get("enable_visualization", True):
        lidar.enable_visualization()
