"""
config.py — Configuration parameters for Lunabotics Autonomy Costmap, Planner,
Controller, AprilTag Localization, Navigation Supervisor & Zig Bridge.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

try:
    import pyzed.sl as sl
    _DEFAULT_RESOLUTION = sl.RESOLUTION.HD720
    _DEFAULT_DEPTH_MODE = sl.DEPTH_MODE.NEURAL
    _DEFAULT_REAR_DEPTH_MODE = sl.DEPTH_MODE.PERFORMANCE
except ImportError:
    sl = None  # type: ignore[assignment]
    _DEFAULT_RESOLUTION = None
    _DEFAULT_DEPTH_MODE = None
    _DEFAULT_REAR_DEPTH_MODE = None

CONFIG_PATH = Path(__file__).parent / "config.json"


def load_config(path: Path = CONFIG_PATH) -> dict[str, Any]:
    """Load JSON config if present, returning a dictionary."""
    if path.exists():
        with open(path) as f:
            return json.load(f)
    return {}


_RAW_CFG = load_config()
_ROBOT_DIMS = _RAW_CFG.get("robot_dimensions", {})
_PLANNER_CFG = _RAW_CFG.get("path_planner", {})
_ALEXBLOX_CFG = _RAW_CFG.get("alexblox", {})
_APRILTAG_CFG = _RAW_CFG.get("apriltag", {})
_SUPERVISOR_CFG = _RAW_CFG.get("supervisor", {})
_ZIG_BRIDGE_CFG = _RAW_CFG.get("zig_bridge", {})
_DRIVER_UI_CFG = _RAW_CFG.get("driver_ui", {})
_VIDEO_CFG = _RAW_CFG.get("video_stream", {})

_DEFAULT_WIDTH_M = float(_ROBOT_DIMS.get("width", 0.5))
_DEFAULT_LENGTH_M = float(_ROBOT_DIMS.get("length", 0.5))
_DEFAULT_HEIGHT_M = float(_ROBOT_DIMS.get("height", 0.5))
_DEFAULT_FOOTPRINT_RADIUS_M = round(0.5 * math.hypot(_DEFAULT_WIDTH_M, _DEFAULT_LENGTH_M), 3)


def _default_tag_layout() -> dict[int, dict[str, Any]]:
    raw_layout = _APRILTAG_CFG.get(
        "tag_layout",
        {"0": {"xyz": [0.0, 0.0, 0.0], "yaw_rad": 0.0}},
    )
    return {int(k): dict(v) for k, v in raw_layout.items()}


def _default_cam_to_base() -> tuple[float, float, float]:
    xyz = _APRILTAG_CFG.get("camera_to_base_xyz", [0.0, 0.0, 0.0])
    return (float(xyz[0]), float(xyz[1]), float(xyz[2]))


def _default_cam_mount_rpy() -> tuple[float, float, float]:
    rpy = _APRILTAG_CFG.get("camera_mount_rpy_rad", [0.0, 0.0, 0.0])
    return (float(rpy[0]), float(rpy[1]), float(rpy[2]))


_REAR_ZED_CFG = _APRILTAG_CFG.get("rear_zed", {})


def _default_rear_cam_to_base() -> tuple[float, float, float]:
    xyz = _REAR_ZED_CFG.get("camera_to_base_xyz", [-0.40, 0.0, 0.0])
    return (float(xyz[0]), float(xyz[1]), float(xyz[2]))


def _default_rear_cam_mount_rpy() -> tuple[float, float, float]:
    rpy = _REAR_ZED_CFG.get("camera_mount_rpy_rad", [0.0, 0.0, math.pi])
    return (float(rpy[0]), float(rpy[1]), float(rpy[2]))


@dataclass
class CostmapConfig:
    # --- ZED Camera ---
    resolution: Any = _DEFAULT_RESOLUTION
    depth_mode: Any = _DEFAULT_DEPTH_MODE
    min_depth_m: float = 0.30           # Reject near-lens dust & self-reflections
    max_depth_m: float = float(_ALEXBLOX_CFG.get("max_depth_m", 3.5))  # Cull noisy far-field stereo streaks
    confidence_threshold: int = 92      # ZED 0=strictest, 100=keep all; 92 keeps floor while dropping wild streaks

    # --- Robot Dimensions ---
    robot_width_m: float = _DEFAULT_WIDTH_M
    robot_length_m: float = _DEFAULT_LENGTH_M
    robot_height_m: float = _DEFAULT_HEIGHT_M
    robot_footprint_radius_m: float = _DEFAULT_FOOTPRINT_RADIUS_M

    # --- Point Cloud Accumulation & Progressive Denoising ---
    voxel_size_m: float = 0.05          # Voxel resolution in metres
    frame_subsample: int = 8            # Pixel subsample stride per incoming frame (~115k pts @ HD720)
    floor_z_min_m: float = -2.00        # Keep ground + deep negative-Z craters; drop extreme dropouts
    ceil_z_max_m: float = 2.00          # Drop points above ceiling / overhead lights

    # Per-frame pre-filtering (0 disables costly per-frame KD-tree; min_voxel_hits handles 1-frame noise)
    frame_ror_nb_points: int = 0        # Set to 3 to enable per-frame radius outlier removal
    frame_ror_radius_m: float = 0.13    # Search radius in metres (~2.5x voxel_size_m)

    # Temporal voxel filtering & dynamic obstacle clearing
    voxel_ema_alpha: float = 0.35       # EMA blend weight for progressive sub-voxel coordinate denoising
    min_voxel_hits: int = 2             # Multi-frame observations required to confirm a voxel
    max_voxel_hits: int = 12            # Cap on per-voxel hit confidence
    unconfirmed_ttl_frames: int = 25    # Prune unconfirmed transient voxels after N frames
    enable_ray_clearing: bool = True    # Clear transient obstacles/dust when rays pass through them
    ray_clearing_every_n_frames: int = 3  # Run ray clearing every N frames for high FPS
    ray_clearing_margin_m: float = 0.25 # Depth margin in front of measured background (protects grazing floor)
    ray_angular_res_rad: float = 0.018  # Angular bin width (~1 deg) for spherical depth-cone clearing
    ray_decay_step: int = 1             # Hit decrement when a ray passes through an existing voxel

    # Periodic global Statistical Outlier Removal (SOR)
    sor_nb_neighbors: int = 20          # k-nearest neighbours
    sor_std_ratio: float = 2.4          # Outlier threshold (mean + ratio * std); trims fringe streaks while keeping floor
    sor_every_n_frames: int = 60        # Run global SOR every N frames (~2-3s, avoids frame stutter)

    # --- 2.5D Terrain, Negative-Z Craters & Tri-State Occupancy Grid ---
    map_resolution_m: float = 0.05      # Metres per cell
    map_width_m: float = 20.0           # Total map width (X)
    map_height_m: float = 20.0          # Total map height (Y)
    map_origin_x_m: float = -10.0       # World X of cell (0, 0)
    map_origin_y_m: float = -10.0       # World Y of cell (0, 0)
    occupancy_density: int = 2          # Min points in an isolated cell to confirm obstacle without neighbours
    obstacle_height_thresh_m: float = float(_ALEXBLOX_CFG.get("obstacle_height_thresh_m", 0.25))
    crater_depth_thresh_m: float = float(_ALEXBLOX_CFG.get("crater_depth_thresh_m", 0.22))
    max_step_height_m: float = float(_ALEXBLOX_CFG.get("max_step_height_m", 0.24))
    max_terrain_slope: float = float(_ALEXBLOX_CFG.get("max_terrain_slope", 0.60))
    min_obstacle_cluster_cells: int = int(_ALEXBLOX_CFG.get("min_obstacle_cluster_cells", 4))
    ground_window_m: float = 2.5            # Window width for local ground surface estimation
    ground_gap_close_cells: int = 3         # Morphological closing radius (cells) on observed free ground
    unknown_cost: float = float(_ALEXBLOX_CFG.get("unknown_cost", 0.55))
    sdf_truncation_m: float = float(_ALEXBLOX_CFG.get("sdf_truncation_m", 2.0))

    # --- Gradient SDF ---
    gradient_scale: float = 1.0         # Multiplier for gradient magnitude

    # --- Global Path Planner (SDF-Weighted 8-Connected A*) ---
    planner_safety_margin_m: float = float(_PLANNER_CFG.get("safety_margin_m", 0.05))
    planner_cost_weight: float = float(_PLANNER_CFG.get("cost_weight", 4.0))
    planner_unknown_weight: float = float(_PLANNER_CFG.get("unknown_weight", 2.5))
    planner_allow_unknown: bool = bool(_PLANNER_CFG.get("allow_unknown", True))
    planner_waypoint_spacing_m: float = float(_PLANNER_CFG.get("waypoint_spacing_m", 0.15))
    planner_snap_radius_m: float = 0.65     # Max snap distance if start/goal falls inside inflation halo
    planner_replan_every_n_updates: int = 2 # Periodic replan cadence while tracking an active goal

    # --- Regulated Pure Pursuit Controller (Skid-Steer) ---
    max_speed_mps: float = float(_PLANNER_CFG.get("max_speed", 1.0))
    max_accel_mps2: float = float(_PLANNER_CFG.get("max_acceleration", 1.0))
    max_angular_speed_radps: float = float(_PLANNER_CFG.get("max_angular_speed", 1.5))
    lookahead_min_m: float = float(_PLANNER_CFG.get("lookahead_min_m", 0.40))
    lookahead_max_m: float = float(_PLANNER_CFG.get("lookahead_max_m", 1.00))
    lookahead_speed_gain: float = 0.45
    pivot_enter_angle_rad: float = 0.78     # ~45 deg: stop forward motion & pivot in place
    pivot_exit_angle_rad: float = 0.40      # ~23 deg: resume forward tracking (hysteresis)
    curvature_slowdown_gain: float = 1.2    # Speed reduction factor on tight turns
    obstacle_slow_sdf_m: float = 0.85       # Start scaling down speed when SDF < this distance
    goal_tolerance_m: float = float(_PLANNER_CFG.get("goal_tolerance_m", 0.15))
    goal_yaw_tolerance_rad: float = float(_PLANNER_CFG.get("goal_yaw_tolerance_rad", 0.09))

    # --- AprilTag Localization (US Letter 0.165 m + Multi-Tag Board Averaging) ---
    apriltag_family: str = str(_APRILTAG_CFG.get("family", "tag36h11"))
    apriltag_size_m: float = float(_APRILTAG_CFG.get("tag_size_m", 0.165))
    apriltag_quad_decimate: float = float(_APRILTAG_CFG.get("quad_decimate", 2.0))
    apriltag_nthreads: int = int(_APRILTAG_CFG.get("nthreads", 2))
    apriltag_min_margin: float = float(_APRILTAG_CFG.get("min_decision_margin", 35.0))
    apriltag_max_pose_err: float = float(_APRILTAG_CFG.get("max_pose_err", 0.002))
    apriltag_detect_every_n_frames: int = int(_APRILTAG_CFG.get("detect_every_n_frames", 3))
    apriltag_ema_alpha: float = float(_APRILTAG_CFG.get("anchor_ema_alpha", 0.25))
    apriltag_min_lock_obs: int = int(_APRILTAG_CFG.get("min_lock_observations", 2))
    apriltag_pose_jump_thresh_m: float = float(_APRILTAG_CFG.get("pose_jump_thresh_m", 0.40))
    camera_to_base_xyz: tuple[float, float, float] = field(default_factory=_default_cam_to_base)
    camera_mount_rpy_rad: tuple[float, float, float] = field(default_factory=_default_cam_mount_rpy)
    rear_zed_enabled: bool = bool(_REAR_ZED_CFG.get("enabled", False))
    front_zed_serial: Any = _REAR_ZED_CFG.get("front_serial", None)
    rear_zed_serial: Any = _REAR_ZED_CFG.get("rear_serial", None)
    rear_depth_mode: Any = _DEFAULT_REAR_DEPTH_MODE
    rear_camera_to_base_xyz: tuple[float, float, float] = field(default_factory=_default_rear_cam_to_base)
    rear_camera_mount_rpy_rad: tuple[float, float, float] = field(default_factory=_default_rear_cam_mount_rpy)
    rear_ingest_pointcloud: bool = bool(_REAR_ZED_CFG.get("ingest_pointcloud", True))
    apriltag_layout: dict[int, dict[str, Any]] = field(default_factory=_default_tag_layout)

    # --- Navigation Supervisor & Safety Fallbacks ---
    search_spin_radps: float = float(_SUPERVISOR_CFG.get("search_spin_radps", 0.35))
    search_max_angle_rad: float = float(_SUPERVISOR_CFG.get("search_max_angle_rad", 7.85))
    stall_window_s: float = float(_SUPERVISOR_CFG.get("stall_window_s", 3.5))
    stall_min_progress_m: float = float(_SUPERVISOR_CFG.get("stall_min_progress_m", 0.10))
    max_recovery_attempts: int = int(_SUPERVISOR_CFG.get("max_recovery_attempts", 3))
    backup_speed_mps: float = float(_SUPERVISOR_CFG.get("backup_speed_mps", -0.25))
    backup_duration_s: float = float(_SUPERVISOR_CFG.get("backup_duration_s", 1.5))
    rescan_duration_s: float = float(_SUPERVISOR_CFG.get("rescan_duration_s", 1.2))
    map_change_radius_m: float = float(_SUPERVISOR_CFG.get("map_change_radius_m", 2.5))
    map_change_flip_ratio: float = float(_SUPERVISOR_CFG.get("map_change_flip_ratio", 0.08))
    tracking_loss_timeout_s: float = float(_SUPERVISOR_CFG.get("tracking_loss_timeout_s", 0.30))

    # --- Zig Bridge (Single-Client Unix Socket IPC: Python <-> Zig MFR / CLI) ---
    zig_socket_path: str = str(_ZIG_BRIDGE_CFG.get("socket_path", "/tmp/lunabotics_autonomy.sock"))
    zig_publish_hz: float = float(_ZIG_BRIDGE_CFG.get("publish_hz", 25.0))

    # --- Driver Station Web UI (HTTP + MJPEG + On-Demand Pulls; separate from ZigBridge) ---
    driver_ui_enabled: bool = bool(_DRIVER_UI_CFG.get("enabled", True))
    driver_ui_host: str = str(_DRIVER_UI_CFG.get("host", "0.0.0.0"))
    driver_ui_port: int = int(_DRIVER_UI_CFG.get("port", 8080))
    driver_ui_stream_width: int = int(_DRIVER_UI_CFG.get("stream_width", 640))
    driver_ui_stream_fps: int = int(_DRIVER_UI_CFG.get("stream_fps", 10))
    driver_ui_stream_quality: int = int(_DRIVER_UI_CFG.get("stream_quality", 65))

    # --- GPU-Accelerated Foxglove Video Streaming (AV1 / H.264 NVENC) ---
    video_stream_enabled: bool = bool(_VIDEO_CFG.get("enabled", False))
    video_foxglove_host: str = str(_VIDEO_CFG.get("foxglove_host", "0.0.0.0"))
    video_foxglove_port: int = int(_VIDEO_CFG.get("foxglove_port", 8767))
    video_codec: str = str(_VIDEO_CFG.get("codec", "h264"))
    video_width: int = int(_VIDEO_CFG.get("width", 640))
    video_height: int = int(_VIDEO_CFG.get("height", 360))
    video_fps: int = int(_VIDEO_CFG.get("fps", 15))
    video_bitrate_kbps: int = int(_VIDEO_CFG.get("bitrate_kbps", 450))
    video_stream_zed_left: bool = bool(_VIDEO_CFG.get("stream_zed_left", True))
    video_usb_cameras: tuple[str, ...] = tuple(_VIDEO_CFG.get("usb_cameras", []))

    # --- Visualisation ---
    vis_update_every_n_frames: int = 5      # Frequency of costmap/RViz redraws
    vis_pv_update_every_n_frames: int = 5   # Frequency of 3D point cloud redraws
    vis_robot_size_m: float = _DEFAULT_FOOTPRINT_RADIUS_M
