"""
supervisor.py — Navigation Supervisor & Safety Fallbacks wrapping AprilTagLocalizer,
PathPlanner, and PurePursuitController.

Handles:
  - Spin-in-place AprilTag initialization (`SEARCHING_FOR_TAG`) until board lock
  - AprilTag-relative goal resolution & live drift re-anchoring
  - Drastic map-change / pose-jump detection -> immediate zero-velocity `HOLD_REPLAN`
  - Unsafe-path invalidation -> replan or `RECOVERING_RESCAN` yaw sweep -> `BLOCKED`
  - No-progress / stall detection -> replan -> controlled `RECOVERING_BACKUP` -> `STALLED`
  - ZED positional tracking loss & software enable/disable safety gates
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from enum import Enum
from typing import Optional

import numpy as np

try:
    from .alexblox import CELL_FREE, CELL_OCCUPIED, CELL_UNKNOWN, AlexBlox
    from .apriltag import AprilTagLocalizer
    from .config import CostmapConfig
    from .controller import ControlCommand, PurePursuitController
    from .planner import PathPlanner, PlanResult
except ImportError:
    from alexblox import CELL_FREE, CELL_OCCUPIED, CELL_UNKNOWN, AlexBlox
    from apriltag import AprilTagLocalizer
    from config import CostmapConfig
    from controller import ControlCommand, PurePursuitController
    from planner import PathPlanner, PlanResult


class NavState(str, Enum):
    IDLE = "IDLE"
    DISABLED = "DISABLED"
    SEARCHING_FOR_TAG = "SEARCHING_FOR_TAG"
    TAG_NOT_FOUND = "TAG_NOT_FOUND"
    HOLD_REPLAN = "HOLD_REPLAN"
    PIVOTING = "PIVOTING"
    TRACKING = "TRACKING"
    ALIGNING_YAW = "ALIGNING_YAW"
    RECOVERING_BACKUP = "RECOVERING_BACKUP"
    RECOVERING_RESCAN = "RECOVERING_RESCAN"
    GOAL_REACHED = "GOAL_REACHED"
    STALLED = "STALLED"
    BLOCKED = "BLOCKED"
    TRACKING_LOST = "TRACKING_LOST"


@dataclass
class GoalRequest:
    """Goal specified either relative to the AprilTag board or in world coordinates."""
    frame: str                   # "apriltag" | "world"
    x: float
    y: float
    tag_id: Optional[int] = None
    yaw: Optional[float] = None


@dataclass
class SupervisorOutput:
    """Single-tick navigation decision ready for WebSocket broadcast and RViz display."""
    state: NavState
    reason: str
    cmd: ControlCommand
    target_heading_rad: float
    goal_world_xy: Optional[tuple[float, float]]
    plan_result: Optional[PlanResult]
    replanned: bool = False
    recovery_count: int = 0
    map_flip_ratio: float = 0.0


def _wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class NavigationSupervisor:
    """
    Coordinates AprilTag spin-initialization, dynamic replanning, Pure Pursuit
    tracking, and fault/recovery fallbacks.
    """

    def __init__(
        self,
        cfg: CostmapConfig,
        planner: PathPlanner,
        controller: PurePursuitController,
        localizer: AprilTagLocalizer,
    ) -> None:
        self.cfg = cfg
        self.planner = planner
        self.controller = controller
        self.localizer = localizer

        self._enabled: bool = True
        self._state: NavState = NavState.IDLE
        self._reason: str = "Ready"

        self._goal_req: Optional[GoalRequest] = None
        self._goal_world_xy: Optional[tuple[float, float]] = None
        self._goal_dirty: bool = False
        self._localize_only: bool = False

        self._latest_plan: Optional[PlanResult] = None
        self._costmap_updates: int = 0
        self._prev_occ: Optional[np.ndarray] = None

        # Spin-search state
        self._search_swept_rad: float = 0.0
        self._search_last_yaw: Optional[float] = None

        # Stall / progress monitor: deque of (sim_time_s, x, y)
        self._elapsed_s: float = 0.0
        self._progress_hist: deque[tuple[float, float, float]] = deque()
        self._recovery_attempts: int = 0

        # Active recovery timer
        self._recovery_timer_s: float = 0.0
        self._recovery_dir: float = 1.0

        # Tracking loss timer
        self._tracking_lost_s: float = 0.0

    # ------------------------------------------------------------------ #
    #  External Commands (from WebSocket or RViz UI)                     #
    # ------------------------------------------------------------------ #

    @property
    def state(self) -> NavState:
        return self._state

    @property
    def enabled(self) -> bool:
        return self._enabled

    @property
    def goal_world_xy(self) -> Optional[tuple[float, float]]:
        return self._goal_world_xy

    @property
    def latest_plan(self) -> Optional[PlanResult]:
        return self._latest_plan

    def set_enabled(self, enabled: bool) -> None:
        self._enabled = bool(enabled)
        if not self._enabled:
            self._state = NavState.DISABLED
            self._reason = "Disabled by operator/Zig"

    def request_localize(self, reset_existing: bool = False) -> None:
        """Command the rover to spin in place until the AprilTag board locks."""
        if reset_existing:
            self.localizer.reset_lock()
        self._localize_only = True
        self._search_swept_rad = 0.0
        self._search_last_yaw = None
        if not self.localizer.is_locked:
            self._state = NavState.SEARCHING_FOR_TAG
            self._reason = "Spinning in place to locate AprilTag"
        else:
            self._localize_only = False
            self._state = NavState.IDLE
            self._reason = "AprilTag already locked"

    def set_goal(
        self,
        x: float,
        y: float,
        frame: str = "world",
        tag_id: Optional[int] = None,
        yaw: Optional[float] = None,
    ) -> None:
        """Accept a new goal in either 'apriltag' or 'world' coordinates."""
        frame_norm = frame.lower().strip()
        if frame_norm not in ("apriltag", "world"):
            frame_norm = "world"

        self._goal_req = GoalRequest(
            frame=frame_norm,
            x=float(x),
            y=float(y),
            tag_id=tag_id,
            yaw=float(yaw) if yaw is not None else None,
        )
        self._goal_dirty = True
        self._localize_only = False
        self._recovery_attempts = 0
        self._progress_hist.clear()
        self._search_swept_rad = 0.0
        self._search_last_yaw = None
        self._recovery_timer_s = 0.0

        if frame_norm == "world":
            self._goal_world_xy = (float(x), float(y))
        else:
            self._goal_world_xy = self.localizer.tag_to_world_xy(x, y, tag_id=tag_id)

    def cancel_goal(self) -> None:
        """Cancel active goal / localization and return safely to IDLE."""
        self._goal_req = None
        self._goal_world_xy = None
        self._goal_dirty = False
        self._localize_only = False
        self._latest_plan = None
        self._recovery_attempts = 0
        self._progress_hist.clear()
        self.controller.clear_path()
        self._state = NavState.IDLE if self._enabled else NavState.DISABLED
        self._reason = "Goal cancelled"

    # ------------------------------------------------------------------ #
    #  Main Supervisor Step                                              #
    # ------------------------------------------------------------------ #

    def step(
        self,
        costmap: AlexBlox,
        robot_pos: np.ndarray,
        robot_heading: float,
        dt: float,
        costmap_updated: bool = False,
        tracking_ok: bool = True,
        apriltag_pose_jump_m: float = 0.0,
    ) -> SupervisorOutput:
        """Advance supervisor state machine by `dt` seconds and return safe drive command."""
        dt = max(float(dt), 1e-3)
        self._elapsed_s += dt
        rx, ry = float(robot_pos[0]), float(robot_pos[1])
        yaw = float(robot_heading)

        # 1. Software enable gate
        if not self._enabled:
            self._state = NavState.DISABLED
            self._reason = "Autonomy disabled"
            return self._stopped_output(yaw, "Autonomy disabled")

        # 2. ZED positional tracking health gate
        if not tracking_ok:
            self._tracking_lost_s += dt
            if self._tracking_lost_s >= self.cfg.tracking_loss_timeout_s:
                self._state = NavState.TRACKING_LOST
                self._reason = f"ZED tracking lost ({self._tracking_lost_s:.2f}s)"
                return self._stopped_output(yaw, self._reason)
        else:
            self._tracking_lost_s = 0.0

        # 3. Drastic local map-change measurement when costmap updates
        map_flip_ratio = 0.0
        drastic_map_change = False
        if costmap_updated:
            self._costmap_updates += 1
            map_flip_ratio = self._measure_local_map_flip(costmap, rx, ry)
            drastic_map_change = map_flip_ratio >= self.cfg.map_change_flip_ratio

        # 4. Spin-in-place AprilTag search (explicit localize OR apriltag-frame goal before lock)
        needs_tag_lock = self._localize_only or (
            self._goal_req is not None and self._goal_req.frame == "apriltag"
        )
        if needs_tag_lock and (not self.localizer.is_locked):
            return self._step_tag_search(yaw, dt)

        if self._localize_only and self.localizer.is_locked:
            self._localize_only = False
            self._state = NavState.IDLE
            self._reason = f"AprilTag locked (tags={self.localizer.last_detected_ids})"
            return self._stopped_output(yaw, self._reason)

        # 5. No active goal -> IDLE
        if self._goal_req is None:
            self._state = NavState.IDLE
            self._reason = "Awaiting goal"
            return self._stopped_output(yaw, self._reason)

        # Resolve AprilTag-relative goal into current ZED world coordinates
        if self._goal_req.frame == "apriltag":
            resolved = self.localizer.tag_to_world_xy(
                self._goal_req.x,
                self._goal_req.y,
                tag_id=self._goal_req.tag_id,
            )
            if resolved is None:
                return self._step_tag_search(yaw, dt)
            if self._goal_world_xy is None or math.hypot(
                resolved[0] - self._goal_world_xy[0], resolved[1] - self._goal_world_xy[1]
            ) > 0.12:
                self._goal_dirty = True
            self._goal_world_xy = resolved

        assert self._goal_world_xy is not None

        # Terminal states hold stopped until a new goal arrives
        if self._state in (NavState.GOAL_REACHED, NavState.STALLED, NavState.BLOCKED, NavState.TAG_NOT_FOUND):
            if not self._goal_dirty:
                return self._stopped_output(yaw, self._reason)

        # 6. Execute active recovery maneuver (backup or rescan) before resuming tracking
        if self._state == NavState.RECOVERING_BACKUP:
            return self._step_backup_recovery(costmap, robot_pos, yaw, dt)

        if self._state == NavState.RECOVERING_RESCAN:
            return self._step_rescan_recovery(costmap, robot_pos, yaw, dt)

        # 7. Check for drastic map change, AprilTag pose jump, or unsafe path -> HOLD_REPLAN!
        pose_jumped = apriltag_pose_jump_m >= self.cfg.apriltag_pose_jump_thresh_m
        path_unsafe = (
            self.controller.has_active_path
            and costmap_updated
            and (not self.planner.is_path_valid(costmap, self.controller.waypoints, from_xy=(rx, ry)))
        )

        need_replan = self._goal_dirty or pose_jumped or drastic_map_change or path_unsafe
        if (not need_replan) and costmap_updated and (self._costmap_updates % 8 == 0):
            if self._path_crosses_unknown(costmap, self.controller.waypoints):
                need_replan = True

        replanned = False
        if need_replan:
            res = self.planner.plan(costmap, (rx, ry), self._goal_world_xy)
            self._latest_plan = res
            self._goal_dirty = False
            replanned = True

            if res.success:
                self.controller.set_path(res.waypoints_world, robot_pos=robot_pos)
                self._progress_hist.clear()
                # If triggered by a drastic shift or unsafe path, emit a 1-tick zero-vel HOLD_REPLAN
                if drastic_map_change or pose_jumped or path_unsafe:
                    cause = (
                        f"pose jump {apriltag_pose_jump_m:.2f}m"
                        if pose_jumped
                        else (f"map delta {map_flip_ratio*100:.1f}%" if drastic_map_change else "path obstructed")
                    )
                    self._state = NavState.HOLD_REPLAN
                    self._reason = f"Safety hold & replanned ({cause})"
                    return SupervisorOutput(
                        state=self._state,
                        reason=self._reason,
                        cmd=ControlCommand(mode="HOLD_REPLAN", dist_to_goal_m=res.path_length_m),
                        target_heading_rad=yaw,
                        goal_world_xy=self._goal_world_xy,
                        plan_result=res,
                        replanned=True,
                        recovery_count=self._recovery_attempts,
                        map_flip_ratio=map_flip_ratio,
                    )
            else:
                self.controller.clear_path()
                return self._trigger_blocked_recovery(yaw, res.status, map_flip_ratio)

        # 8. Step Pure Pursuit controller
        cmd = self.controller.compute_command(robot_pos, yaw, costmap=costmap, dt=dt)

        if cmd.at_goal:
            # Optional terminal heading alignment when goal.yaw was specified
            if self._goal_req.yaw is not None:
                target_yaw_w = (
                    self.localizer.tag_to_world_yaw(self._goal_req.yaw, tag_id=self._goal_req.tag_id)
                    if self._goal_req.frame == "apriltag"
                    else float(self._goal_req.yaw)
                )
                if target_yaw_w is not None:
                    yaw_err = _wrap_angle(target_yaw_w - yaw)
                    if abs(yaw_err) > self.cfg.goal_yaw_tolerance_rad:
                        omega = max(
                            -self.cfg.max_angular_speed_radps,
                            min(self.cfg.max_angular_speed_radps, 2.0 * yaw_err),
                        )
                        half_w = 0.5 * max(self.cfg.robot_width_m, 0.1)
                        align_cmd = ControlCommand(
                            linear_vel_mps=0.0,
                            angular_vel_radps=omega,
                            left_vel_mps=-half_w * omega,
                            right_vel_mps=half_w * omega,
                            lookahead_point=cmd.lookahead_point,
                            heading_error_rad=yaw_err,
                            dist_to_goal_m=cmd.dist_to_goal_m,
                            at_goal=False,
                            mode="ALIGNING_YAW",
                        )
                        self._state = NavState.ALIGNING_YAW
                        self._reason = f"Aligning final heading ({math.degrees(yaw_err):+.1f} deg)"
                        return SupervisorOutput(
                            state=self._state,
                            reason=self._reason,
                            cmd=align_cmd,
                            target_heading_rad=target_yaw_w,
                            goal_world_xy=self._goal_world_xy,
                            plan_result=self._latest_plan,
                            replanned=replanned,
                            recovery_count=self._recovery_attempts,
                            map_flip_ratio=map_flip_ratio,
                        )

            self._state = NavState.GOAL_REACHED
            self._reason = f"Arrived within {cmd.dist_to_goal_m:.2f} m"
            return SupervisorOutput(
                state=self._state,
                reason=self._reason,
                cmd=cmd,
                target_heading_rad=yaw,
                goal_world_xy=self._goal_world_xy,
                plan_result=self._latest_plan,
                replanned=replanned,
                recovery_count=self._recovery_attempts,
                map_flip_ratio=map_flip_ratio,
            )

        if cmd.mode == "E_STOP_OBSTACLE":
            return self._trigger_stall_or_backup(yaw, "Imminent obstacle E-STOP", map_flip_ratio)

        # 9. No-progress / stall watchdog while actively commanding motion
        if self._check_stalled(rx, ry, cmd):
            return self._trigger_stall_or_backup(
                yaw,
                f"No progress (<{self.cfg.stall_min_progress_m:.2f}m in {self.cfg.stall_window_s:.1f}s)",
                map_flip_ratio,
            )

        self._state = NavState.PIVOTING if cmd.mode == "PIVOT" else NavState.TRACKING
        self._reason = "Tracking trajectory" if self._state == NavState.TRACKING else "Pivoting toward path"
        target_heading = _wrap_angle(yaw + cmd.heading_error_rad)

        return SupervisorOutput(
            state=self._state,
            reason=self._reason,
            cmd=cmd,
            target_heading_rad=target_heading,
            goal_world_xy=self._goal_world_xy,
            plan_result=self._latest_plan,
            replanned=replanned,
            recovery_count=self._recovery_attempts,
            map_flip_ratio=map_flip_ratio,
        )

    # ------------------------------------------------------------------ #
    #  Fallback Behaviors                                                #
    # ------------------------------------------------------------------ #

    def _step_tag_search(self, yaw: float, dt: float) -> SupervisorOutput:
        """Slow blur-free spin in place until AprilTag locks or max sweep angle exceeded."""
        if self._search_last_yaw is not None:
            dyaw = abs(_wrap_angle(yaw - self._search_last_yaw))
            # Count commanded sweep even in static tests if yaw isn't changing fast
            self._search_swept_rad += max(dyaw, abs(self.cfg.search_spin_radps) * dt * 0.5)
        self._search_last_yaw = yaw

        if self._search_swept_rad >= self.cfg.search_max_angle_rad:
            self._state = NavState.TAG_NOT_FOUND
            self._reason = "Full spin completed without locking AprilTag"
            self._localize_only = False
            return self._stopped_output(yaw, self._reason)

        omega = float(self.cfg.search_spin_radps)
        half_w = 0.5 * max(self.cfg.robot_width_m, 0.1)
        cmd = ControlCommand(
            linear_vel_mps=0.0,
            angular_vel_radps=omega,
            left_vel_mps=-half_w * omega,
            right_vel_mps=half_w * omega,
            mode="SEARCHING_FOR_TAG",
        )
        self._state = NavState.SEARCHING_FOR_TAG
        deg = math.degrees(self._search_swept_rad)
        self._reason = f"Spinning in place to find AprilTag ({deg:.0f} deg swept)"
        return SupervisorOutput(
            state=self._state,
            reason=self._reason,
            cmd=cmd,
            target_heading_rad=_wrap_angle(yaw + 0.5),
            goal_world_xy=self._goal_world_xy,
            plan_result=self._latest_plan,
            recovery_count=self._recovery_attempts,
        )

    def _trigger_stall_or_backup(
        self,
        yaw: float,
        cause: str,
        map_flip_ratio: float,
    ) -> SupervisorOutput:
        self._recovery_attempts += 1
        self._progress_hist.clear()

        if self._recovery_attempts > self.cfg.max_recovery_attempts:
            self._state = NavState.STALLED
            self._reason = f"Stalled after {self.cfg.max_recovery_attempts} recoveries ({cause})"
            self.controller.clear_path()
            return self._stopped_output(yaw, self._reason, map_flip_ratio)

        self._state = NavState.RECOVERING_BACKUP
        self._recovery_timer_s = float(self.cfg.backup_duration_s)
        self._recovery_dir = 1.0 if (self._recovery_attempts % 2 == 1) else -1.0
        self._reason = f"Recovery {self._recovery_attempts}/{self.cfg.max_recovery_attempts}: backing up ({cause})"
        return self._stopped_output(yaw, self._reason, map_flip_ratio)

    def _step_backup_recovery(
        self,
        costmap: AlexBlox,
        robot_pos: np.ndarray,
        yaw: float,
        dt: float,
    ) -> SupervisorOutput:
        self._recovery_timer_s -= dt
        rx, ry = float(robot_pos[0]), float(robot_pos[1])

        # Verify cell 0.35 m behind robot is not a known obstacle before backing up
        bx = rx - 0.35 * math.cos(yaw)
        by = ry - 0.35 * math.sin(yaw)
        br, bc = costmap.world_to_cell(bx, by)
        rear_blocked = (
            0 <= br < costmap.rows
            and 0 <= bc < costmap.cols
            and costmap.occupancy[br, bc] == CELL_OCCUPIED
        )

        if self._recovery_timer_s <= 0.0 or rear_blocked:
            # Done backing up -> force fresh replan
            self._goal_dirty = True
            self._state = NavState.HOLD_REPLAN
            self._reason = "Backup recovery complete; replanning"
            return self._stopped_output(yaw, self._reason)

        v = float(self.cfg.backup_speed_mps)
        omega = 0.25 * self._recovery_dir
        half_w = 0.5 * max(self.cfg.robot_width_m, 0.1)
        cmd = ControlCommand(
            linear_vel_mps=v,
            angular_vel_radps=omega,
            left_vel_mps=v - half_w * omega,
            right_vel_mps=v + half_w * omega,
            mode="RECOVERING_BACKUP",
        )
        return SupervisorOutput(
            state=self._state,
            reason=self._reason,
            cmd=cmd,
            target_heading_rad=yaw,
            goal_world_xy=self._goal_world_xy,
            plan_result=self._latest_plan,
            recovery_count=self._recovery_attempts,
        )

    def _trigger_blocked_recovery(
        self,
        yaw: float,
        plan_err: str,
        map_flip_ratio: float,
    ) -> SupervisorOutput:
        self._recovery_attempts += 1
        if self._recovery_attempts > self.cfg.max_recovery_attempts:
            self._state = NavState.BLOCKED
            self._reason = f"Path blocked after {self.cfg.max_recovery_attempts} rescans ({plan_err})"
            return self._stopped_output(yaw, self._reason, map_flip_ratio)

        self._state = NavState.RECOVERING_RESCAN
        self._recovery_timer_s = float(self.cfg.rescan_duration_s)
        self._recovery_dir = 1.0 if (self._recovery_attempts % 2 == 1) else -1.0
        self._reason = f"Rescan recovery {self._recovery_attempts}/{self.cfg.max_recovery_attempts} ({plan_err})"
        return self._stopped_output(yaw, self._reason, map_flip_ratio)

    def _step_rescan_recovery(
        self,
        costmap: AlexBlox,
        robot_pos: np.ndarray,
        yaw: float,
        dt: float,
    ) -> SupervisorOutput:
        self._recovery_timer_s -= dt
        if self._recovery_timer_s <= 0.0:
            self._goal_dirty = True
            self._state = NavState.HOLD_REPLAN
            self._reason = "Rescan complete; retrying path planner"
            return self._stopped_output(yaw, self._reason)

        omega = 0.25 * self._recovery_dir
        half_w = 0.5 * max(self.cfg.robot_width_m, 0.1)
        cmd = ControlCommand(
            linear_vel_mps=0.0,
            angular_vel_radps=omega,
            left_vel_mps=-half_w * omega,
            right_vel_mps=half_w * omega,
            mode="RECOVERING_RESCAN",
        )
        return SupervisorOutput(
            state=self._state,
            reason=self._reason,
            cmd=cmd,
            target_heading_rad=_wrap_angle(yaw + 0.3 * self._recovery_dir),
            goal_world_xy=self._goal_world_xy,
            plan_result=self._latest_plan,
            recovery_count=self._recovery_attempts,
        )

    # ------------------------------------------------------------------ #
    #  Internal Diagnostics                                              #
    # ------------------------------------------------------------------ #

    def _check_stalled(self, rx: float, ry: float, cmd: ControlCommand) -> bool:
        if abs(cmd.linear_vel_mps) < 0.05 and abs(cmd.angular_vel_radps) < 0.15:
            self._progress_hist.clear()
            return False

        self._progress_hist.append((self._elapsed_s, rx, ry))
        window = float(self.cfg.stall_window_s)
        while len(self._progress_hist) > 1 and (self._elapsed_s - self._progress_hist[0][0]) > window:
            self._progress_hist.popleft()

        if len(self._progress_hist) < 2:
            return False
        t0, x0, y0 = self._progress_hist[0]
        if (self._elapsed_s - t0) < (window * 0.90):
            return False

        # Only flag linear stall when robot is trying to drive forward (not pure pivoting)
        if cmd.mode == "PIVOT":
            return False

        moved = math.hypot(rx - x0, ry - y0)
        return moved < self.cfg.stall_min_progress_m

    def _measure_local_map_flip(self, costmap: AlexBlox, rx: float, ry: float) -> float:
        """Compute fraction of cells within map_change_radius_m that flipped FREE -> OCCUPIED."""
        curr_occ = costmap.occupancy
        if self._prev_occ is None or self._prev_occ.shape != curr_occ.shape:
            self._prev_occ = curr_occ.copy()
            return 0.0

        r0, c0 = costmap.world_to_cell(rx, ry)
        rad = max(1, int(round(self.cfg.map_change_radius_m / costmap.cfg.map_resolution_m)))
        r_lo, r_hi = max(0, r0 - rad), min(costmap.rows, r0 + rad + 1)
        c_lo, c_hi = max(0, c0 - rad), min(costmap.cols, c0 + rad + 1)

        prev_sub = self._prev_occ[r_lo:r_hi, c_lo:c_hi]
        curr_sub = curr_occ[r_lo:r_hi, c_lo:c_hi]

        was_free = prev_sub == CELL_FREE
        n_free = int(np.count_nonzero(was_free))
        flipped = int(np.count_nonzero(was_free & (curr_sub == CELL_OCCUPIED)))

        self._prev_occ = curr_occ.copy()
        if n_free < 20:
            return 0.0
        return flipped / float(n_free)

    @staticmethod
    def _path_crosses_unknown(costmap: AlexBlox, waypoints: Optional[np.ndarray]) -> bool:
        if waypoints is None or len(waypoints) == 0:
            return False
        cols = np.clip(
            np.floor((waypoints[:, 0] - costmap.cfg.map_origin_x_m) / costmap.cfg.map_resolution_m).astype(np.int32),
            0,
            costmap.cols - 1,
        )
        rows = np.clip(
            np.floor((waypoints[:, 1] - costmap.cfg.map_origin_y_m) / costmap.cfg.map_resolution_m).astype(np.int32),
            0,
            costmap.rows - 1,
        )
        return bool(np.any(costmap.occupancy[rows, cols] == CELL_UNKNOWN))

    def _stopped_output(
        self,
        yaw: float,
        reason: str,
        map_flip_ratio: float = 0.0,
    ) -> SupervisorOutput:
        return SupervisorOutput(
            state=self._state,
            reason=reason,
            cmd=ControlCommand(mode=self._state.value),
            target_heading_rad=yaw,
            goal_world_xy=self._goal_world_xy,
            plan_result=self._latest_plan,
            recovery_count=self._recovery_attempts,
            map_flip_ratio=map_flip_ratio,
        )
