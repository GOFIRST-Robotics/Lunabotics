"""
node.py — Top-level AutonomyNode orchestrating ZED SLAM / offline simulation,
multi-tag AprilTag localization, 2.5D SDF costmap updates, NavigationSupervisor
(A* planning + Pure Pursuit + safety fallbacks), Python JSON WebSocket server
for Zig MFR integration, and the 60-FPS unified RViz-style interactive visualizer.
"""

from __future__ import annotations

import math
import threading
import time
from typing import Any, Optional

import numpy as np

try:
    import pyzed.sl as sl
except ImportError:
    sl = None  # type: ignore[assignment]

try:
    import open3d as o3d
except ImportError:
    o3d = None  # type: ignore[assignment]

try:
    from .accumulator import PointCloudAccumulator
    from .alexblox import AlexBlox
    from .apriltag import AprilTagLocalizer
    from .camera_stream import FoxgloveVideoStreamer
    from .config import CostmapConfig
    from .controller import ControlCommand, PurePursuitController
    from .driver_ui import (
        DriverStationServer,
        serialize_costmap_snapshot,
        serialize_pointcloud_snapshot,
    )
    from .odometry import CameraPoseSample, DualOdometryFuser, build_extrinsic_se3
    from .planner import PathPlanner
    from .supervisor import NavigationSupervisor, NavState, SupervisorOutput
    from .visualizers import CostmapVisualizer, RvizVisualizer
    from .zig_bridge import ZigBridge
except ImportError:
    from accumulator import PointCloudAccumulator
    from alexblox import AlexBlox
    from apriltag import AprilTagLocalizer
    from camera_stream import FoxgloveVideoStreamer
    from config import CostmapConfig
    from controller import ControlCommand, PurePursuitController
    from driver_ui import (
        DriverStationServer,
        serialize_costmap_snapshot,
        serialize_pointcloud_snapshot,
    )
    from odometry import CameraPoseSample, DualOdometryFuser, build_extrinsic_se3
    from planner import PathPlanner
    from supervisor import NavigationSupervisor, NavState, SupervisorOutput
    from visualizers import CostmapVisualizer, RvizVisualizer
    from zig_bridge import ZigBridge


_ACTIVE_DRIVE_STATES = {
    NavState.SEARCHING_FOR_TAG,
    NavState.PIVOTING,
    NavState.TRACKING,
    NavState.ALIGNING_YAW,
    NavState.RECOVERING_BACKUP,
    NavState.RECOVERING_RESCAN,
}


def _build_T_cam_from_base(
    xyz: tuple[float, float, float],
    rpy: tuple[float, float, float],
) -> np.ndarray:
    """Inverse camera-mounting transform `T_cam_base = inv(T_base_cam)`."""
    T_bc = build_extrinsic_se3(xyz, rpy)
    R_bc = T_bc[:3, :3]
    t_bc = T_bc[:3, 3]
    T_cb = np.eye(4, dtype=np.float64)
    T_cb[:3, :3] = R_bc.T
    T_cb[:3, 3] = -(R_bc.T @ t_bc)
    return T_cb


class AutonomyNode:
    """
    Top-level autonomy orchestrator connecting:
      - ZED Camera (live or .svo2) OR offline simulation (--demo / --ply)
      - AprilTagLocalizer (compute-efficient pupil-apriltags + multi-tag averaging)
      - PointCloudAccumulator (spatial + temporal voxel denoising)
      - AlexBlox (2.5D negative-Z craters + tri-state occupancy + SDF)
      - NavigationSupervisor (spin-init + A* + Pure Pursuit + stall/map/tracking fallbacks)
      - ZigBridge (single-client Unix socket NDJSON bridge -> 25 Hz drive_cmd stream)
      - RvizVisualizer (60-FPS unified 3D viewer with click-to-set-goal)
    """

    def __init__(
        self,
        cfg: CostmapConfig,
        svo_path: Optional[str] = None,
        rear_svo_path: Optional[str] = None,
        visualize: bool = True,
        show_2d_panel: bool = False,
        demo_mode: bool = False,
        ply_path: Optional[str] = None,
        enable_zig_bridge: bool = True,
        enable_driver_ui: Optional[bool] = None,
        enable_rear_zed: Optional[bool] = None,
        enable_video_stream: Optional[bool] = None,
    ) -> None:
        self.cfg = cfg
        self.demo_mode = demo_mode or (ply_path is not None)
        self.ply_path = ply_path
        self.use_rear_zed = bool(cfg.rear_zed_enabled if enable_rear_zed is None else enable_rear_zed) or (rear_svo_path is not None)

        self.accum = PointCloudAccumulator(cfg)
        self.alexblox = AlexBlox(cfg)
        self.costmap = self.alexblox  # Convenience alias
        self.planner = PathPlanner(cfg)
        self.controller = PurePursuitController(cfg)
        self.localizer = AprilTagLocalizer(cfg)
        self.supervisor = NavigationSupervisor(cfg, self.planner, self.controller, self.localizer)

        T_base_front = build_extrinsic_se3(cfg.camera_to_base_xyz, cfg.camera_mount_rpy_rad)
        T_base_rear = (
            build_extrinsic_se3(cfg.rear_camera_to_base_xyz, cfg.rear_camera_mount_rpy_rad)
            if self.use_rear_zed
            else None
        )
        self.odom = DualOdometryFuser(T_base_front, T_base_rear)
        self._T_cam_base = _build_T_cam_from_base(cfg.camera_to_base_xyz, cfg.camera_mount_rpy_rad)

        # Thread-safe incoming command queue (from ZigBridge, DriverUI, or RViz threads)
        self._cmd_lock = threading.Lock()
        self._snapshot_lock = threading.Lock()
        self._pending_cmds: list[tuple[str, Any]] = []

        self._latest_out = SupervisorOutput(
            state=NavState.IDLE,
            reason="Ready",
            cmd=ControlCommand(mode="IDLE"),
            target_heading_rad=0.0,
            goal_world_xy=None,
            plan_result=None,
        )

        # Sequence counters so 30 Hz pose pushes never re-copy static clouds or costmaps
        self._cloud_seq: int = 0
        self._costmap_seq: int = 0
        self._plan_seq: int = 0
        self._costmap_updates: int = 0
        self._sim_ticks: int = 0

        self._robot_pos = np.zeros(3, dtype=np.float64)
        self._robot_heading: float = 0.0
        self._last_costmap_robot_xy: Optional[tuple[float, float]] = None
        self._last_step_time: float = time.perf_counter()

        # Zig Bridge (single-client Unix socket IPC: Python <-> Zig MFR / CLI)
        self.zig_bridge: Optional[ZigBridge] = None
        if enable_zig_bridge:
            self.zig_bridge = ZigBridge(
                socket_path=cfg.zig_socket_path,
                publish_hz=cfg.zig_publish_hz,
                on_set_goal=self._enqueue_set_goal,
                on_cancel_goal=self.clear_goal,
                on_localize=self.request_localize,
                on_set_enabled=self.set_enabled,
            )
            self.zig_bridge.start()

        # Driver Station Web UI (HTTP + MJPEG + on-demand pulls; separate from ZigBridge)
        self.driver_ui: Optional[DriverStationServer] = None
        use_driver_ui = bool(cfg.driver_ui_enabled if enable_driver_ui is None else enable_driver_ui)
        if use_driver_ui:
            self.driver_ui = DriverStationServer(
                host=cfg.driver_ui_host,
                port=cfg.driver_ui_port,
                stream_width=cfg.driver_ui_stream_width,
                stream_fps=cfg.driver_ui_stream_fps,
                stream_quality=cfg.driver_ui_stream_quality,
                get_telemetry=self._build_ui_telemetry,
                get_costmap=self._build_ui_costmap,
                get_pointcloud=self._build_ui_pointcloud,
                on_set_goal=self._enqueue_set_goal,
                on_cancel_goal=self.clear_goal,
                on_localize=self.request_localize,
                on_set_enabled=self.set_enabled,
            )
            if not self.driver_ui.start():
                self.driver_ui = None

        # Optional GPU-accelerated AV1/H.264 Foxglove Video Streamer (USB cams + ZED left cams)
        self.video_streamer: Optional[FoxgloveVideoStreamer] = None
        use_video = bool(cfg.video_stream_enabled if enable_video_stream is None else enable_video_stream)
        if use_video:
            self.video_streamer = FoxgloveVideoStreamer(
                host=cfg.video_foxglove_host,
                port=cfg.video_foxglove_port,
                codec=cfg.video_codec,
                width=cfg.video_width,
                height=cfg.video_height,
                fps=cfg.video_fps,
                bitrate_kbps=cfg.video_bitrate_kbps,
            )
            if not self.video_streamer.start():
                self.video_streamer = None

        # Visualizers
        self._rviz: Optional[RvizVisualizer] = None
        self._mp_vis: Optional[CostmapVisualizer] = None
        if visualize:
            self._rviz = RvizVisualizer(
                cfg,
                on_goal_selected=lambda gx, gy: self.set_goal(gx, gy, frame="world"),
                on_goal_cleared=self.clear_goal,
            )
            if show_2d_panel or (not self._rviz.is_alive):
                self._mp_vis = CostmapVisualizer(
                    cfg,
                    on_goal_selected=lambda gx, gy: self.set_goal(gx, gy, frame="world"),
                )

        # Simulation / PLY arena state
        self._sim_world_pts: Optional[np.ndarray] = None
        self._sim_world_cols: Optional[np.ndarray] = None
        self._sim_seen_mask: Optional[np.ndarray] = None
        self._sim_vis_pts: np.ndarray = np.empty((0, 3), dtype=np.float64)
        self._sim_vis_cols: Optional[np.ndarray] = None
        self._sim_tag_board_T: Optional[np.ndarray] = None

        # Front ZED handles
        self.zed = None
        self.runtime = None
        self._pc_mat = None
        self._img_mat = None
        self._pose = None
        self._camera_params: Optional[tuple[float, float, float, float]] = None

        # Optional Rear ZED handles (dual-VIO fusion + rear AprilTag + rear point cloud)
        self.rear_zed = None
        self._rear_runtime = None
        self._rear_pc_mat = None
        self._rear_img_mat = None
        self._rear_pose = None
        self._rear_camera_params: Optional[tuple[float, float, float, float]] = None

        try:
            if self.demo_mode:
                self._init_simulation(ply_path)
            else:
                self._init_zed(svo_path, rear_svo_path=rear_svo_path)
        except Exception:
            self._cleanup()
            raise

        # Attach USB webcams & register camera names after ZED claims its own V4L2 device(s)
        if self.video_streamer is not None:
            for dev in cfg.video_usb_cameras:
                self.video_streamer.add_usb_camera(dev, skip_zed=True)

        if self.driver_ui is not None:
            if self.demo_mode:
                self.driver_ui.register_camera("sim_front", "Simulated Front Camera")
            else:
                self.driver_ui.register_camera("zed_front_left", "ZED Front (Left)")
                if self.use_rear_zed and self.rear_zed is not None:
                    self.driver_ui.register_camera("zed_rear_left", "ZED Rear (Left)")
            for dev in cfg.video_usb_cameras:
                self.driver_ui.add_usb_camera(dev, skip_zed=True)

        self._running = False

    # ------------------------------------------------------------------ #
    #  Public Thread-Safe Command API                                    #
    # ------------------------------------------------------------------ #

    def _enqueue_set_goal(
        self,
        x_m: float,
        y_m: float,
        frame: str = "apriltag",
        tag_id: Optional[int] = None,
        yaw: Optional[float] = None,
    ) -> None:
        with self._cmd_lock:
            self._pending_cmds.append(("set_goal", (float(x_m), float(y_m), frame, tag_id, yaw)))

    def set_goal(
        self,
        x_m: float,
        y_m: float,
        frame: str = "world",
        tag_id: Optional[int] = None,
        yaw: Optional[float] = None,
    ) -> None:
        """Thread-safely set a navigation goal in 'apriltag' or 'world' coordinates."""
        self._enqueue_set_goal(x_m, y_m, frame=frame, tag_id=tag_id, yaw=yaw)

    def clear_goal(self) -> None:
        """Thread-safely cancel active navigation and zero drive commands."""
        with self._cmd_lock:
            self._pending_cmds.append(("cancel_goal", None))

    def request_localize(self, reset_existing: bool = False) -> None:
        """Thread-safely trigger spin-in-place AprilTag initialization."""
        with self._cmd_lock:
            self._pending_cmds.append(("localize", bool(reset_existing)))

    def set_enabled(self, enabled: bool) -> None:
        """Thread-safely enable or pause autonomous motion."""
        with self._cmd_lock:
            self._pending_cmds.append(("set_enabled", bool(enabled)))

    def get_costmap(self) -> np.ndarray:
        return self.costmap.cost

    def get_control_command(self) -> ControlCommand:
        return self._latest_out.cmd

    def get_supervisor_output(self) -> SupervisorOutput:
        return self._latest_out

    def run(self) -> None:
        """Main autonomy loop. Ctrl-C to stop."""
        self._running = True
        mode_label = f"PLY ({self.ply_path})" if self.ply_path else ("DEMO SIM" if self.demo_mode else "LIVE ZED")
        zig_label = f"unix://{self.zig_bridge.socket_path}" if (self.zig_bridge and self.zig_bridge.is_running) else "off"
        ui_label = f"http://{self.cfg.driver_ui_host}:{self.driver_ui.bound_port}" if (self.driver_ui and self.driver_ui.is_running) else "off"
        print(
            f"Autonomy node running [mode={mode_label}, zig_bridge={zig_label}, driver_ui={ui_label}]. "
            f"Open Driver UI in a browser, click RViz costmap, or send NDJSON via ZigBridge!"
        )
        try:
            while self._running:
                if self.demo_mode:
                    self._step_simulation()
                    time.sleep(0.03)
                else:
                    self._step_zed()
        except KeyboardInterrupt:
            print("\nShutting down.")
        finally:
            self._cleanup()

    # ------------------------------------------------------------------ #
    #  Sensor & Simulation Initialization                                #
    # ------------------------------------------------------------------ #

    def _open_single_zed(
        self,
        depth_mode: Any,
        svo_path: Optional[str],
        serial: Optional[int],
        camera_id: int,
    ) -> tuple[Any, Any, Any, Any, Any, tuple[float, float, float, float]]:
        cfg = self.cfg
        init_params = sl.InitParameters()
        init_params.camera_resolution = cfg.resolution
        init_params.depth_mode = depth_mode
        init_params.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Z_UP_X_FWD
        init_params.coordinate_units = sl.UNIT.METER
        init_params.depth_maximum_distance = cfg.max_depth_m

        if svo_path:
            init_params.set_from_svo_file(svo_path)
        elif serial is not None:
            init_params.set_from_serial_number(int(serial))
        else:
            init_params.set_from_camera_id(int(camera_id))

        cam = sl.Camera()
        err = cam.open(init_params)
        if err != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"ZED (id={camera_id}, serial={serial}) open failed: {err}")

        tracking_params = sl.PositionalTrackingParameters()
        tracking_params.enable_area_memory = True
        tracking_params.set_gravity_as_origin = True
        err = cam.enable_positional_tracking(tracking_params)
        if err != sl.ERROR_CODE.SUCCESS:
            cam.close()
            raise RuntimeError(f"ZED (id={camera_id}) positional tracking failed: {err}")

        left_cam = cam.get_camera_information().camera_configuration.calibration_parameters.left_cam
        cam_params = (
            float(left_cam.fx),
            float(left_cam.fy),
            float(left_cam.cx),
            float(left_cam.cy),
        )
        runtime = sl.RuntimeParameters()
        runtime.confidence_threshold = cfg.confidence_threshold
        return cam, runtime, sl.Mat(), sl.Mat(), sl.Pose(), cam_params

    def _init_zed(
        self,
        svo_path: Optional[str],
        rear_svo_path: Optional[str] = None,
    ) -> None:
        if sl is None:
            raise RuntimeError(
                "pyzed.sl is not installed. Run inside the ZED container or use `--demo` / `--ply FILE`."
            )
        (
            self.zed,
            self.runtime,
            self._pc_mat,
            self._img_mat,
            self._pose,
            self._camera_params,
        ) = self._open_single_zed(
            depth_mode=self.cfg.depth_mode,
            svo_path=svo_path,
            serial=self.cfg.front_zed_serial,
            camera_id=0,
        )

        if self.use_rear_zed:
            try:
                (
                    self.rear_zed,
                    self._rear_runtime,
                    self._rear_pc_mat,
                    self._rear_img_mat,
                    self._rear_pose,
                    self._rear_camera_params,
                ) = self._open_single_zed(
                    depth_mode=self.cfg.rear_depth_mode or self.cfg.depth_mode,
                    svo_path=rear_svo_path,
                    serial=self.cfg.rear_zed_serial,
                    camera_id=1,
                )
                print("[AutonomyNode] Rear ZED enabled (dual-VIO fusion + rear AprilTag + rear mapping)")
            except Exception as exc:
                print(f"[AutonomyNode] Rear ZED unavailable ({exc}); continuing with front ZED only.")
                self.rear_zed = None

    def _init_simulation(self, ply_path: Optional[str]) -> None:
        # Simulated AprilTag board placed on the rear wall at (-4.5, -2.5, 0.45) facing +X into the arena
        T_tag = np.eye(4, dtype=np.float64)
        T_tag[:3, 3] = [-4.5, -2.5, 0.45]
        self._sim_tag_board_T = T_tag

        if ply_path is not None:
            pts, cols = self._load_ply_points(ply_path)
            self._sim_world_pts = pts
            self._sim_world_cols = cols
            self._sim_vis_pts = pts
            self._sim_vis_cols = cols
            self.costmap.update(pts, robot_pos=self._robot_pos)
            self.localizer.inject_board_anchor(T_tag, detected_ids=[0, 1, 2], force_lock=True)
            self._cloud_seq = 1
            self._costmap_seq = 1
            return

        rng = np.random.default_rng(7)
        xs = np.arange(-8.0, 8.0, 0.06)
        ys = np.arange(-8.0, 8.0, 0.06)
        Xg, Yg = np.meshgrid(xs, ys)
        xf = Xg.ravel()
        yf = Yg.ravel()
        zf = rng.normal(0.0, 0.012, size=xf.shape)

        cols = np.column_stack([
            np.full(xf.size, 0.62),
            np.full(xf.size, 0.58),
            np.full(xf.size, 0.52),
        ]) + rng.normal(0.0, 0.02, size=(xf.size, 3))

        boulders = [
            (2.2, 0.6, 0.35, 0.32),
            (3.8, -1.2, 0.42, 0.38),
            (1.6, -2.0, 0.30, 0.26),
            (5.2, 1.5, 0.45, 0.40),
            (-1.8, 2.4, 0.38, 0.34),
            (-3.2, -1.8, 0.40, 0.35),
        ]
        for bx, by, brad, bh in boulders:
            d2 = (xf - bx) ** 2 + (yf - by) ** 2
            mask = d2 <= (brad ** 2)
            profile = np.sqrt(np.maximum(0.0, 1.0 - d2[mask] / (brad ** 2)))
            zf[mask] = bh * profile
            cols[mask] = [0.78, 0.45, 0.32]

        craters = [
            (2.8, -0.5, 0.45, 0.20),
            (4.5, 0.3, 0.50, 0.22),
            (0.9, 1.8, 0.40, 0.18),
            (-2.2, -0.4, 0.48, 0.21),
        ]
        for cx, cy, crad, cdepth in craters:
            d2 = (xf - cx) ** 2 + (yf - cy) ** 2
            mask = d2 <= (crad ** 2)
            profile = 1.0 - (d2[mask] / (crad ** 2))
            zf[mask] = -cdepth * profile
            cols[mask] = [0.35, 0.32, 0.48]

        wall = (np.abs(xf) > 7.85) | (np.abs(yf) > 7.85)
        zf[wall] = 0.45
        cols[wall] = [0.82, 0.82, 0.86]

        self._sim_world_pts = np.column_stack([xf, yf, zf])
        self._sim_world_cols = np.clip(cols, 0.0, 1.0)
        self._sim_seen_mask = np.zeros(len(self._sim_world_pts), dtype=bool)
        self._robot_pos = np.array([-2.5, -2.5, 0.0], dtype=np.float64)
        self._robot_heading = 0.45

    @staticmethod
    def _load_ply_points(ply_path: str) -> tuple[np.ndarray, np.ndarray]:
        if o3d is not None:
            pcd = o3d.io.read_point_cloud(ply_path)
            pts = np.asarray(pcd.points, dtype=np.float64)
            cols = (
                np.asarray(pcd.colors, dtype=np.float64)
                if pcd.has_colors()
                else np.full((len(pts), 3), 0.75, dtype=np.float64)
            )
            return pts, cols
        raise RuntimeError("open3d is required to load .ply files")

    # ------------------------------------------------------------------ #
    #  Command Drain, Supervisor Step & WebSocket Broadcast              #
    # ------------------------------------------------------------------ #

    def _drain_commands(self) -> None:
        if self._rviz is not None:
            if self._rviz.pop_goal_cleared():
                self.clear_goal()
            g = self._rviz.pop_pending_goal()
            if g is not None:
                self.set_goal(g[0], g[1], frame="world")
        if self._mp_vis is not None:
            g2 = self._mp_vis.pop_pending_goal()
            if g2 is not None:
                self.set_goal(g2[0], g2[1], frame="world")

        with self._cmd_lock:
            cmds = list(self._pending_cmds)
            self._pending_cmds.clear()

        for kind, arg in cmds:
            if kind == "set_goal":
                gx, gy, frame, tag_id, yaw = arg
                self.supervisor.set_goal(gx, gy, frame=frame, tag_id=tag_id, yaw=yaw)
            elif kind == "cancel_goal":
                self.supervisor.cancel_goal()
                self._plan_seq += 1
            elif kind == "localize":
                self.supervisor.request_localize(reset_existing=bool(arg))
            elif kind == "set_enabled":
                self.supervisor.set_enabled(bool(arg))

    def _step_supervisor_and_broadcast(
        self,
        dt: float,
        costmap_updated: bool,
        tracking_ok: bool,
        apriltag_pose_jump_m: float,
    ) -> SupervisorOutput:
        self._drain_commands()

        prev_state = self._latest_out.state
        out = self.supervisor.step(
            costmap=self.costmap,
            robot_pos=self._robot_pos,
            robot_heading=self._robot_heading,
            dt=dt,
            costmap_updated=costmap_updated,
            tracking_ok=tracking_ok,
            apriltag_pose_jump_m=apriltag_pose_jump_m,
        )
        self._latest_out = out
        if out.replanned:
            self._plan_seq += 1

        if self.zig_bridge is not None and self.zig_bridge.is_running:
            tag_pose = self.localizer.world_to_tag_pose(self._robot_pos, self._robot_heading)
            cmd = out.cmd
            payload = {
                "state": out.state.value,
                "reason": out.reason,
                "enabled": self.supervisor.enabled,
                "drive_active": out.state in _ACTIVE_DRIVE_STATES,
                "target_heading_rad": round(float(out.target_heading_rad), 4),
                "heading_error_rad": round(float(cmd.heading_error_rad), 4),
                "linear_vel_mps": round(float(cmd.linear_vel_mps), 4),
                "angular_vel_radps": round(float(cmd.angular_vel_radps), 4),
                "left_vel_mps": round(float(cmd.left_vel_mps), 4),
                "right_vel_mps": round(float(cmd.right_vel_mps), 4),
                "dist_to_goal_m": round(float(cmd.dist_to_goal_m), 4),
                "tag_locked": self.localizer.is_locked,
                "detected_tags": self.localizer.last_detected_ids,
                "recovery_count": out.recovery_count,
                "robot_x_tag": round(tag_pose[0], 4) if tag_pose is not None else None,
                "robot_y_tag": round(tag_pose[1], 4) if tag_pose is not None else None,
                "robot_yaw_tag": round(tag_pose[2], 4) if tag_pose is not None else None,
            }
            # Force immediate frame on any state transition (e.g. HOLD_REPLAN / STALLED / GOAL_REACHED)
            self.zig_bridge.publish_drive_cmd(payload, force=(out.state != prev_state))

        return out

    def _push_visualizers(
        self,
        cloud_source: object,
        cloud_colors: Optional[np.ndarray],
        frame_count: int,
        push_2d: bool = False,
    ) -> None:
        out = self._latest_out
        zig_conn = self.zig_bridge.is_connected if self.zig_bridge is not None else False

        if self._rviz is not None and self._rviz.is_alive:
            self._rviz.push(
                cloud_source=cloud_source,
                costmap=self.costmap,
                robot_pos=self._robot_pos,
                robot_heading=self._robot_heading,
                plan_result=out.plan_result,
                control_cmd=out.cmd,
                goal_xy=out.goal_world_xy,
                cloud_colors=cloud_colors,
                frame_count=frame_count,
                cloud_seq=self._cloud_seq,
                costmap_seq=self._costmap_seq,
                plan_seq=self._plan_seq,
                nav_state=out.state.value,
                nav_reason=out.reason,
                tag_locked=self.localizer.is_locked,
                tag_board_T=self.localizer.T_zed_board,
                zig_connected=zig_conn,
                target_heading_rad=out.target_heading_rad,
            )

        if self._mp_vis is not None and push_2d:
            self._mp_vis.push(
                self.costmap,
                self._robot_pos,
                self._robot_heading,
                plan_result=out.plan_result,
                control_cmd=out.cmd,
                goal_xy=out.goal_world_xy,
            )

    # ------------------------------------------------------------------ #
    #  Main Step Loops                                                   #
    # ------------------------------------------------------------------ #

    def _step_zed(self) -> None:
        assert self.zed is not None
        now = time.perf_counter()
        dt = min(max(now - self._last_step_time, 1e-3), 0.25)

        front_grabbed = self.zed.grab(self.runtime) == sl.ERROR_CODE.SUCCESS
        rear_grabbed = (
            self.rear_zed is not None
            and self.rear_zed.grab(self._rear_runtime) == sl.ERROR_CODE.SUCCESS
        )

        if (not front_grabbed) and (not rear_grabbed):
            self._last_step_time = now
            out = self._step_supervisor_and_broadcast(dt, costmap_updated=False, tracking_ok=True, apriltag_pose_jump_m=0.0)
            if out.replanned:
                self._push_visualizers(self.accum.points, self.accum.colors, self.accum.frame_count, push_2d=True)
            return

        self._last_step_time = now

        # 1. Collect VIO pose samples from front (and optional rear) ZED & fuse into base_link
        samples: list[CameraPoseSample] = []
        front_track_ok = False
        if front_grabbed:
            f_state = self.zed.get_position(self._pose, sl.REFERENCE_FRAME.WORLD)
            front_track_ok = f_state == sl.POSITIONAL_TRACKING_STATE.OK
            samples.append(CameraPoseSample(
                name="front",
                tracking_ok=front_track_ok,
                pose_matrix=self._pose.pose_data().m if front_track_ok else None,
                confidence=float(getattr(self._pose, "pose_confidence", 100.0)),
            ))

        rear_track_ok = False
        if rear_grabbed and self.rear_zed is not None:
            r_state = self.rear_zed.get_position(self._rear_pose, sl.REFERENCE_FRAME.WORLD)
            rear_track_ok = r_state == sl.POSITIONAL_TRACKING_STATE.OK
            samples.append(CameraPoseSample(
                name="rear",
                tracking_ok=rear_track_ok,
                pose_matrix=self._rear_pose.pose_data().m if rear_track_ok else None,
                confidence=float(getattr(self._rear_pose, "pose_confidence", 100.0)),
            ))

        fused = self.odom.update(samples)
        if not fused.tracking_ok:
            self._step_supervisor_and_broadcast(dt, costmap_updated=False, tracking_ok=False, apriltag_pose_jump_m=0.0)
            self._push_visualizers(self.accum.points, self.accum.colors, self.accum.frame_count, push_2d=False)
            return

        self._robot_pos = fused.robot_pos
        self._robot_heading = fused.robot_heading

        # 2. Left RGB image retrieval -> AprilTag detection + optional Foxglove AV1/H.264 streaming
        pose_jump_m = 0.0
        force_det = self.supervisor.state == NavState.SEARCHING_FOR_TAG
        run_tag_tick = force_det or (self.accum.frame_count % max(1, self.cfg.apriltag_detect_every_n_frames) == 0)
        stream_zed = (
            self.video_streamer is not None
            and self.video_streamer.is_running
            and self.cfg.video_stream_zed_left
        )
        ui_front_cam = (
            self.driver_ui is not None
            and self.driver_ui.is_running
            and (self.driver_ui.has_camera_viewers("zed_front_left") or (self.accum.frame_count % 10 == 0))
        )
        ui_rear_cam = (
            self.driver_ui is not None
            and self.driver_ui.is_running
            and (self.driver_ui.has_camera_viewers("zed_rear_left") or (self.accum.frame_count % 10 == 0))
        )

        if front_grabbed and self._img_mat is not None and (run_tag_tick or stream_zed or ui_front_cam):
            self.zed.retrieve_image(self._img_mat, sl.VIEW.LEFT)
            front_img = self._img_mat.get_data()
            if stream_zed:
                self.video_streamer.push_frame("zed_front_left", front_img)
            if ui_front_cam and self.driver_ui is not None:
                self.driver_ui.push_camera_frame("zed_front_left", front_img, label="ZED Front (Left)")
            if run_tag_tick and self._camera_params is not None:
                tag_upd = self.localizer.update(
                    front_img,
                    self._camera_params,
                    self.odom.get_camera_world_pose("front"),
                    force_detect=True,
                )
                pose_jump_m = max(pose_jump_m, tag_upd.pose_jump_m)

        if rear_grabbed and self.rear_zed is not None and self._rear_img_mat is not None and (run_tag_tick or stream_zed or ui_rear_cam):
            self.rear_zed.retrieve_image(self._rear_img_mat, sl.VIEW.LEFT)
            rear_img = self._rear_img_mat.get_data()
            if stream_zed:
                self.video_streamer.push_frame("zed_rear_left", rear_img)
            if ui_rear_cam and self.driver_ui is not None:
                self.driver_ui.push_camera_frame("zed_rear_left", rear_img, label="ZED Rear (Left)")
            if run_tag_tick and self._rear_camera_params is not None:
                tag_upd_r = self.localizer.update(
                    rear_img,
                    self._rear_camera_params,
                    self.odom.get_camera_world_pose("rear"),
                    force_detect=True,
                )
                pose_jump_m = max(pose_jump_m, tag_upd_r.pose_jump_m)

        # 3. Point cloud accumulation & denoising (front + optional rear)
        if front_grabbed and self._pc_mat is not None:
            self.zed.retrieve_measure(self._pc_mat, sl.MEASURE.XYZRGBA)
            with self._snapshot_lock:
                self.accum.ingest_frame(self._pc_mat.get_data(), self.odom.get_camera_world_pose("front"))

        if rear_grabbed and self.rear_zed is not None and self.cfg.rear_ingest_pointcloud and self._rear_pc_mat is not None:
            self.rear_zed.retrieve_measure(self._rear_pc_mat, sl.MEASURE.XYZRGBA)
            with self._snapshot_lock:
                self.accum.ingest_frame(self._rear_pc_mat.get_data(), self.odom.get_camera_world_pose("rear"))

        costmap_updated = False
        if self.accum.frame_count % self.cfg.vis_update_every_n_frames == 0:
            with self._snapshot_lock:
                pts = self.accum.points
                if len(pts) > 0:
                    self.alexblox.update(pts, robot_pos=self._robot_pos)
                    self._costmap_updates += 1
                    self._costmap_seq += 1
                    self._cloud_seq += 1
                    costmap_updated = True
            if costmap_updated:
                self._log_status()

        out = self._step_supervisor_and_broadcast(
            dt,
            costmap_updated=costmap_updated,
            tracking_ok=True,
            apriltag_pose_jump_m=pose_jump_m,
        )
        self._push_visualizers(
            self.accum.points,
            self.accum.colors,
            self.accum.frame_count,
            push_2d=(costmap_updated or out.replanned),
        )

    def _step_simulation(self) -> None:
        assert self._sim_world_pts is not None
        now = time.perf_counter()
        dt = min(max(now - self._last_step_time, 1e-3), 0.15)
        self._last_step_time = now
        self._sim_ticks += 1

        # Simulate AprilTag sighting whenever the front (or optional rear) camera cone sees the tag board
        pose_jump_m = 0.0
        if self._sim_tag_board_T is not None:
            tx, ty = float(self._sim_tag_board_T[0, 3]), float(self._sim_tag_board_T[1, 3])
            dx_t = tx - float(self._robot_pos[0])
            dy_t = ty - float(self._robot_pos[1])
            dist_t = math.hypot(dx_t, dy_t)
            if 0.4 <= dist_t <= 6.5:
                ang_t = math.atan2(dy_t, dx_t)
                cam_yaws = [self._robot_heading]
                if self.use_rear_zed:
                    cam_yaws.append(self._robot_heading + math.pi)
                for cyaw in cam_yaws:
                    rel_t = math.atan2(math.sin(ang_t - cyaw), math.cos(ang_t - cyaw))
                    if abs(rel_t) <= 0.78:  # ~45 deg half-FOV
                        upd = self.localizer.inject_board_anchor(self._sim_tag_board_T, detected_ids=[0, 1, 2])
                        pose_jump_m = max(pose_jump_m, upd.pose_jump_m)
                        break

        costmap_updated = False
        if self.ply_path is None and self._sim_seen_mask is not None:
            if self._sim_ticks == 1 or (self._sim_ticks % 6 == 0):
                unseen_idx = np.flatnonzero(~self._sim_seen_mask)
                newly_discovered = False
                if len(unseen_idx) > 0:
                    rx, ry = float(self._robot_pos[0]), float(self._robot_pos[1])
                    fov_range = 6.0
                    sub = self._sim_world_pts[unseen_idx]
                    dx = sub[:, 0] - rx
                    dy = sub[:, 1] - ry
                    in_box = (np.abs(dx) <= fov_range) & (np.abs(dy) <= fov_range)
                    if np.any(in_box):
                        box_idx = unseen_idx[in_box]
                        dxb = dx[in_box]
                        dyb = dy[in_box]
                        d2 = dxb * dxb + dyb * dyb
                        in_r = (d2 >= self.cfg.min_depth_m ** 2) & (d2 <= fov_range ** 2)
                        if np.any(in_r):
                            r_idx = box_idx[in_r]
                            dxr = dxb[in_r]
                            dyr = dyb[in_r]
                            dist = np.sqrt(d2[in_r])
                            fwd_x = math.cos(self._robot_heading)
                            fwd_y = math.sin(self._robot_heading)
                            dot = dxr * fwd_x + dyr * fwd_y
                            in_cone = dot >= (0.66 * dist)
                            if self.use_rear_zed:
                                in_cone |= (-dot) >= (0.66 * dist)
                            if np.any(in_cone):
                                self._sim_seen_mask[r_idx[in_cone]] = True
                                newly_discovered = True

                rx, ry = float(self._robot_pos[0]), float(self._robot_pos[1])
                moved_far = (
                    self._last_costmap_robot_xy is None
                    or math.hypot(rx - self._last_costmap_robot_xy[0], ry - self._last_costmap_robot_xy[1]) >= 0.20
                )

                if newly_discovered:
                    self._sim_vis_pts = self._sim_world_pts[self._sim_seen_mask]
                    self._sim_vis_cols = (
                        self._sim_world_cols[self._sim_seen_mask]
                        if self._sim_world_cols is not None
                        else None
                    )
                    self._cloud_seq += 1

                if newly_discovered or moved_far:
                    with self._snapshot_lock:
                        self.alexblox.update(
                            self._sim_vis_pts,
                            robot_pos=self._robot_pos,
                        )
                    self._last_costmap_robot_xy = (rx, ry)
                    self._costmap_updates += 1
                    self._costmap_seq += 1
                    costmap_updated = True

        out = self._step_supervisor_and_broadcast(
            dt,
            costmap_updated=costmap_updated,
            tracking_ok=True,
            apriltag_pose_jump_m=pose_jump_m,
        )

        # Integrate skid-steer kinematics
        cmd = out.cmd
        if abs(cmd.linear_vel_mps) > 1e-5 or abs(cmd.angular_vel_radps) > 1e-5:
            self._robot_pos[0] += cmd.linear_vel_mps * math.cos(self._robot_heading) * dt
            self._robot_pos[1] += cmd.linear_vel_mps * math.sin(self._robot_heading) * dt
            self._robot_heading = math.atan2(
                math.sin(self._robot_heading + cmd.angular_vel_radps * dt),
                math.cos(self._robot_heading + cmd.angular_vel_radps * dt),
            )

        self._push_visualizers(
            self._sim_vis_pts,
            self._sim_vis_cols,
            frame_count=self._sim_ticks,
            push_2d=(costmap_updated or out.replanned),
        )

        # Push a lightweight synthetic preview frame in demo mode when Driver UI wants a frame
        if self.driver_ui is not None and self.driver_ui.is_running:
            if self._sim_ticks == 1 or (self.driver_ui.has_camera_viewers("sim_front") and (self._sim_ticks % 4 == 0)):
                self.driver_ui.push_camera_frame("sim_front", self._render_sim_camera_frame(), label="Simulated Front Camera")

        if self._rviz is not None and (not self._rviz.is_alive) and self._mp_vis is None:
            self._running = False

    # ------------------------------------------------------------------ #
    #  Driver Station UI On-Demand Snapshot Builders                     #
    # ------------------------------------------------------------------ #

    def _build_ui_telemetry(self) -> dict[str, Any]:
        with self._snapshot_lock:
            out = self._latest_out
            cmd = out.cmd
            rpos = self._robot_pos.copy()
            ryaw = float(self._robot_heading)
            tag_locked = self.localizer.is_locked
            tag_ids = list(self.localizer.last_detected_ids)
            tag_T = self.localizer.T_zed_board.copy() if self.localizer.T_zed_board is not None else None
            tag_pose = self.localizer.world_to_tag_pose(rpos, ryaw)
            n_pts = len(self._sim_vis_pts) if self.demo_mode else len(self.accum.points)
            occ = self.costmap.occupancy
            free_n = int(np.count_nonzero(occ == 0))
            occ_n = int(np.count_nonzero(occ == 1))
            crater_n = int(np.count_nonzero(self.costmap.crater_mask))
            f_count = self._sim_ticks if self.demo_mode else self.accum.frame_count

        tag_board = None
        if tag_T is not None:
            tyaw = float(math.atan2(tag_T[1, 0], tag_T[0, 0]))
            tag_board = {
                "x": round(float(tag_T[0, 3]), 4),
                "y": round(float(tag_T[1, 3]), 4),
                "z": round(float(tag_T[2, 3]), 4),
                "yaw_rad": round(tyaw, 4),
                "yaw_deg": round(math.degrees(tyaw), 1),
            }

        robot_tag = None
        if tag_pose is not None:
            robot_tag = {
                "x": round(float(tag_pose[0]), 4),
                "y": round(float(tag_pose[1]), 4),
                "yaw_rad": round(float(tag_pose[2]), 4),
                "yaw_deg": round(math.degrees(float(tag_pose[2])), 1),
            }

        return {
            "ts_ms": int(time.time() * 1000),
            "state": out.state.value,
            "reason": out.reason,
            "enabled": self.supervisor.enabled,
            "drive_active": out.state in _ACTIVE_DRIVE_STATES,
            "recovery_count": out.recovery_count,
            "zig_connected": bool(self.zig_bridge is not None and self.zig_bridge.is_connected),
            "frame_count": int(f_count),
            "point_count": int(n_pts),
            "robot_world": {
                "x": round(float(rpos[0]), 4),
                "y": round(float(rpos[1]), 4),
                "z": round(float(rpos[2]), 4),
                "yaw_rad": round(ryaw, 4),
                "yaw_deg": round(math.degrees(ryaw), 1),
            },
            "robot_tag": robot_tag,
            "tag_locked": bool(tag_locked),
            "detected_tags": tag_ids,
            "tag_board": tag_board,
            "goal_world_xy": (
                [round(float(out.goal_world_xy[0]), 4), round(float(out.goal_world_xy[1]), 4)]
                if out.goal_world_xy is not None
                else None
            ),
            "cmd": {
                "mode": cmd.mode,
                "linear_vel_mps": round(float(cmd.linear_vel_mps), 4),
                "angular_vel_radps": round(float(cmd.angular_vel_radps), 4),
                "left_vel_mps": round(float(cmd.left_vel_mps), 4),
                "right_vel_mps": round(float(cmd.right_vel_mps), 4),
                "dist_to_goal_m": round(float(cmd.dist_to_goal_m), 4),
                "target_heading_rad": round(float(out.target_heading_rad), 4),
                "heading_error_rad": round(float(cmd.heading_error_rad), 4),
            },
            "map_stats": {
                "free_cells": free_n,
                "occupied_cells": occ_n,
                "crater_cells": crater_n,
            },
        }

    def _build_ui_costmap(self) -> dict[str, Any]:
        with self._snapshot_lock:
            out = self._latest_out
            return serialize_costmap_snapshot(
                costmap=self.costmap,
                robot_pos=self._robot_pos.copy(),
                robot_heading=float(self._robot_heading),
                goal_world_xy=out.goal_world_xy,
                plan_result=out.plan_result,
                tag_board_T=self.localizer.T_zed_board.copy() if self.localizer.T_zed_board is not None else None,
                tag_locked=self.localizer.is_locked,
            )

    def _build_ui_pointcloud(self, max_points: int = 20000) -> dict[str, Any]:
        with self._snapshot_lock:
            out = self._latest_out
            pts = self._sim_vis_pts.copy() if self.demo_mode else self.accum.points.copy()
            cols = (
                self._sim_vis_cols.copy()
                if (self.demo_mode and self._sim_vis_cols is not None)
                else (None if self.demo_mode else self.accum.colors.copy())
            )
            return serialize_pointcloud_snapshot(
                points=pts,
                colors=cols,
                robot_pos=self._robot_pos.copy(),
                robot_heading=float(self._robot_heading),
                goal_world_xy=out.goal_world_xy,
                tag_board_T=self.localizer.T_zed_board.copy() if self.localizer.T_zed_board is not None else None,
                max_points=max_points,
            )

    def _render_sim_camera_frame(self) -> np.ndarray:
        """Synthesize a lightweight 320x180 first-person RGB preview in --demo mode."""
        h, w = 180, 320
        img = np.zeros((h, w, 3), dtype=np.uint8)
        # Sky / regolith horizon gradient
        img[: h // 2, :, :] = (24, 30, 42)
        img[h // 2 :, :, :] = (78, 72, 65)
        if self._sim_world_pts is not None and len(self._sim_world_pts) > 0:
            pts = self._sim_world_pts[::6]
            cols = self._sim_world_cols[::6] if self._sim_world_cols is not None else None
            dx = pts[:, 0] - self._robot_pos[0]
            dy = pts[:, 1] - self._robot_pos[1]
            dz = pts[:, 2] - (self._robot_pos[2] + 0.45)
            cy, sy = math.cos(self._robot_heading), math.sin(self._robot_heading)
            fwd = dx * cy + dy * sy
            left = -dx * sy + dy * cy
            mask = (fwd > 0.35) & (fwd < 8.0)
            if np.any(mask):
                f = fwd[mask]
                u = (w * 0.5 - (left[mask] / f) * 190.0).astype(np.int32)
                v = (h * 0.5 - (dz[mask] / f) * 190.0).astype(np.int32)
                ok = (u >= 0) & (u < w) & (v >= 0) & (v < h)
                if np.any(ok):
                    u_ok, v_ok = u[ok], v[ok]
                    if cols is not None:
                        c_ok = np.clip(cols[mask][ok] * 255.0, 0, 255).astype(np.uint8)
                        img[v_ok, u_ok] = c_ok
                    else:
                        img[v_ok, u_ok] = (180, 175, 165)
        return img

    def _log_status(self) -> None:
        n_pts = len(self.accum.points)
        occ = int(self.costmap.occupied_mask.sum())
        craters = int(self.costmap.crater_mask.sum())
        free = int(self.costmap.free_mask.sum())
        out = self._latest_out
        cmd = out.cmd
        print(
            f"[frame {self.accum.frame_count:05d}]  "
            f"cloud={n_pts:>7,} pts  obs={occ:>5} (craters={craters:>4})  free={free:>6}  "
            f"tag={'LOCK' if self.localizer.is_locked else 'NONE'}  "
            f"state={out.state.value} (v={cmd.linear_vel_mps:+.2f}, w={cmd.angular_vel_radps:+.2f})"
        )

    def _cleanup(self) -> None:
        if self.driver_ui is not None:
            try:
                self.driver_ui.stop()
            except Exception:
                pass
        if self.video_streamer is not None:
            try:
                self.video_streamer.stop()
            except Exception:
                pass
        if self.zig_bridge is not None:
            try:
                self.zig_bridge.stop()
            except Exception:
                pass
        if self._rviz is not None:
            try:
                self._rviz.close()
            except Exception:
                pass
        if self._mp_vis is not None:
            try:
                self._mp_vis.close()
            except Exception:
                pass
        for mat in (self._pc_mat, self._img_mat, self._rear_pc_mat, self._rear_img_mat):
            if mat is not None:
                try:
                    mat.free()
                except Exception:
                    pass
        for cam in (self.zed, self.rear_zed):
            if cam is not None:
                try:
                    cam.disable_positional_tracking()
                except Exception:
                    pass
                try:
                    cam.close()
                except Exception:
                    pass
