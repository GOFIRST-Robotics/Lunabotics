"""
costmap.py — Entrypoint and public interface for the Lunabotics autonomy stack:
  - Progressive 3D point cloud denoising (accumulator.py)
  - AlexBlox 2.5D negative-Z crater & tri-state SDF costmap (alexblox.py)
  - Multi-tag AprilTag localization & board averaging (apriltag.py)
  - SDF-weighted A* path planner (planner.py) + Pure Pursuit controller (controller.py)
  - Navigation Supervisor with spin-init & safety fallbacks (supervisor.py)
  - Python JSON WebSocket server for Zig MFR integration (ws_bridge.py)
  - 60-FPS unified RViz-style 3D visualizer with click-to-set-goal (visualizers.py)
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

_MODULE_DIR = str(Path(__file__).resolve().parent)
if _MODULE_DIR not in sys.path:
    sys.path.insert(0, _MODULE_DIR)

try:
    from .accumulator import PointCloudAccumulator
    from .alexblox import CELL_FREE, CELL_OCCUPIED, CELL_UNKNOWN, AlexBlox
    from .apriltag import AprilTagLocalizer, AprilTagUpdate
    from .camera_stream import EncoderSpec, FoxgloveVideoStreamer
    from .config import CostmapConfig, load_config
    from .controller import ControlCommand, PurePursuitController
    from .node import AutonomyNode
    from .odometry import CameraPoseSample, DualOdometryFuser, FusedOdometryResult
    from .planner import PathPlanner, PlanResult
    from .supervisor import GoalRequest, NavigationSupervisor, NavState, SupervisorOutput
    from .visualizers import CostmapVisualizer, PointCloudVisualizer, RvizVisualizer
    from .ws_bridge import AutonomyWebSocketServer
except ImportError:
    from accumulator import PointCloudAccumulator
    from alexblox import CELL_FREE, CELL_OCCUPIED, CELL_UNKNOWN, AlexBlox
    from apriltag import AprilTagLocalizer, AprilTagUpdate
    from camera_stream import EncoderSpec, FoxgloveVideoStreamer
    from config import CostmapConfig, load_config
    from controller import ControlCommand, PurePursuitController
    from node import AutonomyNode
    from odometry import CameraPoseSample, DualOdometryFuser, FusedOdometryResult
    from planner import PathPlanner, PlanResult
    from supervisor import GoalRequest, NavigationSupervisor, NavState, SupervisorOutput
    from visualizers import CostmapVisualizer, PointCloudVisualizer, RvizVisualizer
    from ws_bridge import AutonomyWebSocketServer

__all__ = [
    "CELL_UNKNOWN",
    "CELL_FREE",
    "CELL_OCCUPIED",
    "CostmapConfig",
    "load_config",
    "PointCloudAccumulator",
    "AprilTagLocalizer",
    "AprilTagUpdate",
    "AlexBlox",
    "PathPlanner",
    "PlanResult",
    "PurePursuitController",
    "ControlCommand",
    "GoalRequest",
    "NavState",
    "SupervisorOutput",
    "NavigationSupervisor",
    "AutonomyWebSocketServer",
    "RvizVisualizer",
    "PointCloudVisualizer",
    "CostmapVisualizer",
    "AutonomyNode",
    "main",
]


def main() -> None:
    parser = argparse.ArgumentParser(description="Lunabotics Autonomy Node (SLAM + AprilTag + Planner + WebSocket)")
    parser.add_argument("--svo",       type=str,   default=None,   help="Path to front .svo2 file (replay mode)")
    parser.add_argument("--rear-svo",  type=str,   default=None,   help="Optional path to rear .svo2 file (enables dual-ZED)")
    parser.add_argument("--rear-zed",  action="store_true",        help="Enable optional rear ZED camera for dual-VIO fusion, rear AprilTag & rear mapping")
    parser.add_argument("--front-serial", type=int, default=None,  help="Optional ZED serial number for front camera")
    parser.add_argument("--rear-serial",  type=int, default=None,  help="Optional ZED serial number for rear camera")
    parser.add_argument("--ply",       type=str,   default=None,   help="Path to .ply point cloud for interactive sim")
    parser.add_argument("--demo",      action="store_true",        help="Run interactive boulder/crater + AprilTag sim without ZED")
    parser.add_argument("--voxel",     type=float, default=0.05,   help="Voxel size in metres (default: 0.05)")
    parser.add_argument("--max-depth", type=float, default=None,   help="Maximum ZED depth in metres (default from config.json)")
    parser.add_argument("--map-res",   type=float, default=0.05,   help="Costmap resolution in metres per cell")
    parser.add_argument("--tag-size",  type=float, default=None,   help="Physical AprilTag edge length in metres (default: 0.165)")
    parser.add_argument("--ws-host",   type=str,   default=None,   help="WebSocket bind host (default from config.json)")
    parser.add_argument("--ws-port",   type=int,   default=None,   help="WebSocket bind port (default: 8766)")
    parser.add_argument("--no-ws",     action="store_true",        help="Disable WebSocket server")
    parser.add_argument("--stream-foxglove", action="store_true",  help="Enable GPU-accelerated AV1/H.264 Foxglove video server (:8767)")
    parser.add_argument("--usb-cams",  nargs="*",  default=None,   help="USB webcam V4L2 devices to stream (e.g. /dev/video0 /dev/video2)")
    parser.add_argument("--video-codec", type=str, choices=("av1", "h264"), default=None, help="Preferred GPU video codec (default: h264)")
    parser.add_argument("--video-port",  type=int, default=None,   help="Foxglove video WebSocket port (default: 8767)")
    parser.add_argument("--video-bitrate", type=int, default=None, help="Target bitrate per camera in kbps (default: 450)")
    parser.add_argument("--localize",  action="store_true",        help="Spin in place at startup until AprilTag locks")
    parser.add_argument("--show-2d",   action="store_true",        help="Also open the 2D 4-panel Matplotlib costmap window")
    parser.add_argument("--no-vis",    action="store_true",        help="Disable all visualizers (headless mode)")
    parser.add_argument("--goal",      type=float, nargs=2, metavar=("X", "Y"), default=None, help="Optional initial goal (X, Y) in metres")
    parser.add_argument("--goal-frame", type=str,  choices=("world", "apriltag"), default="world", help="Coordinate frame for --goal")
    args = parser.parse_args()

    cfg = CostmapConfig(
        voxel_size_m=args.voxel,
        map_resolution_m=args.map_res,
    )
    if args.max_depth is not None:
        cfg.max_depth_m = args.max_depth
    if args.tag_size is not None:
        cfg.apriltag_size_m = args.tag_size
    if args.ws_host is not None:
        cfg.ws_host = args.ws_host
    if args.ws_port is not None:
        cfg.ws_port = args.ws_port
    if args.front_serial is not None:
        cfg.front_zed_serial = args.front_serial
    if args.rear_serial is not None:
        cfg.rear_zed_serial = args.rear_serial
    if args.usb_cams is not None:
        cfg.video_usb_cameras = tuple(args.usb_cams)
    if args.video_codec is not None:
        cfg.video_codec = args.video_codec
    if args.video_port is not None:
        cfg.video_foxglove_port = args.video_port
    if args.video_bitrate is not None:
        cfg.video_bitrate_kbps = args.video_bitrate

    want_video = True if (args.stream_foxglove or (args.usb_cams is not None and len(args.usb_cams) > 0)) else None

    node = AutonomyNode(
        cfg,
        svo_path=args.svo,
        rear_svo_path=args.rear_svo,
        visualize=not args.no_vis,
        show_2d_panel=args.show_2d,
        demo_mode=args.demo,
        ply_path=args.ply,
        enable_ws=not args.no_ws,
        enable_rear_zed=True if (args.rear_zed or args.rear_svo is not None) else None,
        enable_video_stream=want_video,
    )
    if args.localize:
        node.request_localize(reset_existing=True)
    if args.goal is not None:
        node.set_goal(args.goal[0], args.goal[1], frame=args.goal_frame)

    node.run()


if __name__ == "__main__":
    main()
