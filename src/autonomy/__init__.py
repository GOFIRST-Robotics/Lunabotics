"""
Autonomy module for Lunabotics (AlexBlox 2.5D costmap, AprilTag localization,
A* planner, Regulated Pure Pursuit controller, safety supervisor & WebSocket bridge).
"""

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

__all__ = [
    "CELL_UNKNOWN",
    "CELL_FREE",
    "CELL_OCCUPIED",
    "CostmapConfig",
    "load_config",
    "PointCloudAccumulator",
    "AlexBlox",
    "AprilTagLocalizer",
    "AprilTagUpdate",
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
]
