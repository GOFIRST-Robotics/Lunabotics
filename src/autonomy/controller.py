"""
controller.py — Regulated Pure Pursuit trajectory controller for a skid-steer
Lunabotics rover, featuring turn-in-place pivoting, curvature & obstacle-SDF
speed regulation, smooth goal braking, and curvature-preserving wheel saturation.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

try:
    from .alexblox import AlexBlox
    from .config import CostmapConfig
except ImportError:
    from alexblox import AlexBlox
    from config import CostmapConfig


def _wrap_angle(angle_rad: float) -> float:
    """Wrap angle into [-pi, pi]."""
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


@dataclass
class ControlCommand:
    """Velocity and diagnostic output from PurePursuitController."""
    linear_vel_mps: float = 0.0
    angular_vel_radps: float = 0.0
    left_vel_mps: float = 0.0
    right_vel_mps: float = 0.0
    lookahead_point: Optional[tuple[float, float]] = None
    heading_error_rad: float = 0.0
    dist_to_goal_m: float = 0.0
    at_goal: bool = False
    mode: str = "IDLE"   # IDLE | PIVOT | TRACK | GOAL_REACHED | E_STOP_OBSTACLE


class PurePursuitController:
    """
    Regulated Pure Pursuit local path follower tailored for skid-steer rovers.
    """

    def __init__(self, cfg: CostmapConfig) -> None:
        self.cfg = cfg
        self._waypoints: Optional[np.ndarray] = None
        self._progress_idx: int = 0
        self._pivoting: bool = False
        self._at_goal: bool = False
        self._last_v: float = 0.0

    @property
    def has_active_path(self) -> bool:
        return self._waypoints is not None and len(self._waypoints) >= 2 and (not self._at_goal)

    @property
    def waypoints(self) -> Optional[np.ndarray]:
        return self._waypoints

    def set_path(
        self,
        waypoints_world: np.ndarray,
        robot_pos: Optional[np.ndarray] = None,
    ) -> None:
        """Load a new or replanned world-frame (M, 2) path without velocity stutter."""
        if waypoints_world is None or len(waypoints_world) == 0:
            self.clear_path()
            return

        pts = np.asarray(waypoints_world[:, :2], dtype=np.float64)
        if len(pts) == 1:
            pts = np.vstack([pts[0], pts[0]])

        self._waypoints = pts
        self._at_goal = False

        if robot_pos is not None:
            d2 = (pts[:, 0] - float(robot_pos[0])) ** 2 + (pts[:, 1] - float(robot_pos[1])) ** 2
            self._progress_idx = int(np.argmin(d2))
        else:
            self._progress_idx = 0

    def clear_path(self) -> None:
        """Cancel active trajectory and bring controller to IDLE."""
        self._waypoints = None
        self._progress_idx = 0
        self._pivoting = False
        self._at_goal = False
        self._last_v = 0.0

    def compute_command(
        self,
        robot_pos: np.ndarray,
        robot_heading: float,
        costmap: Optional[AlexBlox] = None,
        dt: float = 0.05,
    ) -> ControlCommand:
        """
        Compute next (v, omega) and differential wheel velocities toward the active path.
        """
        cfg = self.cfg
        if self._waypoints is None or len(self._waypoints) < 2:
            self._last_v = 0.0
            return ControlCommand(mode="IDLE")

        rx = float(robot_pos[0])
        ry = float(robot_pos[1])
        goal_x, goal_y = float(self._waypoints[-1, 0]), float(self._waypoints[-1, 1])
        dist_to_goal = math.hypot(goal_x - rx, goal_y - ry)

        # 1. Goal arrival check
        if self._at_goal or dist_to_goal <= cfg.goal_tolerance_m:
            self._at_goal = True
            self._pivoting = False
            self._last_v = 0.0
            return ControlCommand(
                lookahead_point=(goal_x, goal_y),
                dist_to_goal_m=dist_to_goal,
                at_goal=True,
                mode="GOAL_REACHED",
            )

        # 2. Emergency obstacle proximity check via SDF
        obstacle_scale = 1.0
        if costmap is not None:
            r_cell, c_cell = costmap.world_to_cell(rx, ry)
            if 0 <= r_cell < costmap.rows and 0 <= c_cell < costmap.cols:
                local_sdf = float(costmap.sdf[r_cell, c_cell])
                hard_stop_sdf = max(0.05, cfg.robot_footprint_radius_m * 0.80)
                if local_sdf <= hard_stop_sdf:
                    self._last_v = 0.0
                    return ControlCommand(
                        lookahead_point=(goal_x, goal_y),
                        dist_to_goal_m=dist_to_goal,
                        mode="E_STOP_OBSTACLE",
                    )
                if local_sdf < cfg.obstacle_slow_sdf_m:
                    span = max(cfg.obstacle_slow_sdf_m - hard_stop_sdf, 1e-3)
                    frac = (local_sdf - hard_stop_sdf) / span
                    obstacle_scale = 0.25 + 0.75 * min(max(frac, 0.0), 1.0)

        # 3. Advance progress index monotonically within local search window
        pts = self._waypoints
        search_end = min(len(pts), self._progress_idx + 25)
        sub = pts[self._progress_idx:search_end]
        d2 = (sub[:, 0] - rx) ** 2 + (sub[:, 1] - ry) ** 2
        self._progress_idx += int(np.argmin(d2))

        # 4. Adaptive lookahead distance & continuous polyline target
        ld = min(
            max(cfg.lookahead_min_m + cfg.lookahead_speed_gain * abs(self._last_v), cfg.lookahead_min_m),
            cfg.lookahead_max_m,
        )
        lx, ly = self._interpolate_lookahead(rx, ry, ld)
        actual_ld = max(math.hypot(lx - rx, ly - ry), 1e-3)

        target_yaw = math.atan2(ly - ry, lx - rx)
        alpha = _wrap_angle(target_yaw - float(robot_heading))

        # 5. Hysteretic skid-steer turn-in-place pivot mode
        if self._pivoting:
            if abs(alpha) <= cfg.pivot_exit_angle_rad:
                self._pivoting = False
        else:
            if abs(alpha) >= cfg.pivot_enter_angle_rad:
                self._pivoting = True

        if self._pivoting:
            # Decelerate linear speed smoothly to zero while pivoting in place
            v_cmd = max(0.0, self._last_v - 2.0 * cfg.max_accel_mps2 * max(dt, 1e-3))
            self._last_v = v_cmd
            kp_yaw = 2.2
            omega_cmd = max(-cfg.max_angular_speed_radps, min(cfg.max_angular_speed_radps, kp_yaw * alpha))
            left_v, right_v = self._to_wheel_speeds(v_cmd, omega_cmd)
            return ControlCommand(
                linear_vel_mps=v_cmd,
                angular_vel_radps=omega_cmd,
                left_vel_mps=left_v,
                right_vel_mps=right_v,
                lookahead_point=(lx, ly),
                heading_error_rad=alpha,
                dist_to_goal_m=dist_to_goal,
                mode="PIVOT",
            )

        # 6. Regulated Pure Pursuit curvature & velocity scaling
        curvature = (2.0 * math.sin(alpha)) / max(actual_ld, 0.15)
        curv_scale = 1.0 / (1.0 + cfg.curvature_slowdown_gain * abs(curvature))
        v_goal_brake = math.sqrt(max(0.0, 2.0 * cfg.max_accel_mps2 * dist_to_goal))

        v_target = min(cfg.max_speed_mps * curv_scale * obstacle_scale, v_goal_brake)
        v_target = max(0.05, min(cfg.max_speed_mps, v_target))

        # Acceleration slew-rate limit
        max_dv = cfg.max_accel_mps2 * max(dt, 1e-3)
        if v_target > self._last_v + max_dv:
            v_cmd = self._last_v + max_dv
        elif v_target < self._last_v - 1.5 * max_dv:
            v_cmd = max(0.0, self._last_v - 1.5 * max_dv)
        else:
            v_cmd = v_target

        omega_cmd = v_cmd * curvature
        # Preserve path curvature if angular or wheel speed hits hardware limit
        if abs(omega_cmd) > cfg.max_angular_speed_radps:
            scale = cfg.max_angular_speed_radps / abs(omega_cmd)
            omega_cmd *= scale
            v_cmd *= scale

        v_cmd, omega_cmd, left_v, right_v = self._saturate_preserving_curvature(v_cmd, omega_cmd)
        self._last_v = v_cmd

        return ControlCommand(
            linear_vel_mps=v_cmd,
            angular_vel_radps=omega_cmd,
            left_vel_mps=left_v,
            right_vel_mps=right_v,
            lookahead_point=(lx, ly),
            heading_error_rad=alpha,
            dist_to_goal_m=dist_to_goal,
            mode="TRACK",
        )

    # ------------------------------------------------------------------ #
    #  Internal Helpers                                                  #
    # ------------------------------------------------------------------ #

    def _interpolate_lookahead(self, rx: float, ry: float, ld: float) -> tuple[float, float]:
        """Find the first point forward along _waypoints at distance >= ld from (rx, ry)."""
        assert self._waypoints is not None
        pts = self._waypoints
        for i in range(self._progress_idx, len(pts) - 1):
            p0 = pts[i]
            p1 = pts[i + 1]
            d1 = math.hypot(p1[0] - rx, p1[1] - ry)
            if d1 >= ld:
                d0 = math.hypot(p0[0] - rx, p0[1] - ry)
                denom = max(d1 - d0, 1e-6)
                t = min(max((ld - d0) / denom, 0.0), 1.0)
                return (
                    float(p0[0] + t * (p1[0] - p0[0])),
                    float(p0[1] + t * (p1[1] - p0[1])),
                )
        return float(pts[-1, 0]), float(pts[-1, 1])

    def _to_wheel_speeds(self, v: float, omega: float) -> tuple[float, float]:
        half_track = 0.5 * max(self.cfg.robot_width_m, 0.1)
        left = v - half_track * omega
        right = v + half_track * omega
        return left, right

    def _saturate_preserving_curvature(
        self,
        v: float,
        omega: float,
    ) -> tuple[float, float, float, float]:
        left, right = self._to_wheel_speeds(v, omega)
        peak = max(abs(left), abs(right))
        vmax = max(self.cfg.max_speed_mps, 1e-3)
        if peak > vmax:
            s = vmax / peak
            v *= s
            omega *= s
            left *= s
            right *= s
        return v, omega, left, right
