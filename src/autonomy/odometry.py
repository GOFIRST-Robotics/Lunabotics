"""
odometry.py — Confidence-weighted dual-ZED relative-delta SE(3) odometry fusion
with automatic single-camera failover and outlier rejection.

Why relative-delta fusion instead of averaging raw global poses?
  Two independent ZED cameras start in separate VIO world frames and slowly
  accumulate different drift. Converting each camera's pose into `base_link`,
  computing its frame-to-frame body delta `dT_k = inv(prev_T_k) @ curr_T_k`,
  and fusing those deltas weighted by each ZED's `pose_confidence` (0..100):
    1. Eliminates frame-alignment jumps when one camera drops out & recovers.
    2. Gives seamless failover when the front camera is blinded by digging dust
       while the rear camera still sees high-contrast arena walls.
    3. Rejects single-camera tracking glitches via cross-camera disagreement checks.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

try:
    from .apriltag import _invert_se3, _make_se3, _weighted_se3_average
except ImportError:
    from apriltag import _invert_se3, _make_se3, _weighted_se3_average


def build_extrinsic_se3(
    xyz: tuple[float, float, float],
    rpy: tuple[float, float, float],
) -> np.ndarray:
    """Build 4x4 `T_base_cam` transform from camera position `xyz` and ZYX Euler `rpy` in `base_link`."""
    r, p, y = float(rpy[0]), float(rpy[1]), float(rpy[2])
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    R = np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )
    return _make_se3(R, np.asarray(xyz, dtype=np.float64))


@dataclass
class CameraPoseSample:
    """Single camera VIO measurement on the current frame."""
    name: str                        # "front" | "rear"
    tracking_ok: bool
    pose_matrix: Optional[np.ndarray]  # (4, 4) T_camworld_cam
    confidence: float = 100.0        # ZED pose_confidence in [0, 100]


@dataclass
class FusedOdometryResult:
    """Fused `base_link` pose and per-camera tracking diagnostics."""
    tracking_ok: bool
    T_world_base: np.ndarray         # (4, 4) fused robot base_link pose in world frame
    robot_pos: np.ndarray            # (3,) world xyz
    robot_heading: float             # yaw in radians
    active_cameras: list[str]
    fused_confidence: float


class DualOdometryFuser:
    """
    Fuses 1 or 2 ZED cameras' VIO poses into a single drift-resistant `base_link`
    trajectory with automatic failover when either camera loses tracking.
    """

    def __init__(
        self,
        T_base_cam_front: np.ndarray,
        T_base_cam_rear: Optional[np.ndarray] = None,
        max_step_jump_m: float = 0.75,
        disagreement_thresh_m: float = 0.25,
    ) -> None:
        self._T_base_cam: dict[str, np.ndarray] = {"front": np.asarray(T_base_cam_front, dtype=np.float64)}
        self._T_cam_base: dict[str, np.ndarray] = {"front": _invert_se3(self._T_base_cam["front"])}

        if T_base_cam_rear is not None:
            self._T_base_cam["rear"] = np.asarray(T_base_cam_rear, dtype=np.float64)
            self._T_cam_base["rear"] = _invert_se3(self._T_base_cam["rear"])

        self.max_step_jump_m = float(max_step_jump_m)
        self.disagreement_thresh_m = float(disagreement_thresh_m)

        self._T_world_base: np.ndarray = np.eye(4, dtype=np.float64)
        self._initialized: bool = False
        self._prev_base_by_cam: dict[str, Optional[np.ndarray]] = {k: None for k in self._T_base_cam}

    @property
    def T_world_base(self) -> np.ndarray:
        return self._T_world_base.copy()

    def get_camera_world_pose(self, name: str) -> np.ndarray:
        """Return `T_world_cam` for camera `name` consistent with the fused `base_link` pose."""
        return self._T_world_base @ self._T_base_cam[name]

    def update(self, samples: list[CameraPoseSample]) -> FusedOdometryResult:
        """
        Fuse one or more camera pose samples into the unified `T_world_base` pose.
        """
        deltas: list[np.ndarray] = []
        weights: list[float] = []
        active: list[str] = []
        raw_confs: list[float] = []

        for s in samples:
            if s.name not in self._T_cam_base:
                continue
            if (not s.tracking_ok) or (s.pose_matrix is None):
                # Reset this camera's previous pose so recovery produces zero jump!
                self._prev_base_by_cam[s.name] = None
                continue

            T_cam_base = self._T_cam_base[s.name]
            T_base_curr = np.asarray(s.pose_matrix, dtype=np.float64) @ T_cam_base

            if not self._initialized:
                self._T_world_base = T_base_curr.copy()
                self._initialized = True
                self._prev_base_by_cam[s.name] = T_base_curr.copy()
                active.append(s.name)
                raw_confs.append(float(s.confidence))
                continue

            prev_T = self._prev_base_by_cam[s.name]
            self._prev_base_by_cam[s.name] = T_base_curr.copy()

            if prev_T is None:
                # First frame after startup or camera recovery: anchor prev_T without jumping
                active.append(s.name)
                raw_confs.append(float(s.confidence))
                continue

            dT = _invert_se3(prev_T) @ T_base_curr
            step_norm = float(np.linalg.norm(dT[:3, 3]))
            if step_norm > self.max_step_jump_m:
                # Reject single-camera VIO teleport glitch
                continue

            deltas.append(dT)
            weights.append(max(float(s.confidence), 5.0))
            active.append(s.name)
            raw_confs.append(float(s.confidence))

        if not active:
            pos = self._T_world_base[:3, 3].copy()
            yaw = float(math.atan2(self._T_world_base[1, 0], self._T_world_base[0, 0]))
            return FusedOdometryResult(
                tracking_ok=False,
                T_world_base=self._T_world_base.copy(),
                robot_pos=pos,
                robot_heading=yaw,
                active_cameras=[],
                fused_confidence=0.0,
            )

        if len(deltas) == 1:
            self._T_world_base = self._T_world_base @ deltas[0]
        elif len(deltas) >= 2:
            # Cross-camera disagreement guard: if deltas diverge sharply, trust the higher-confidence camera
            diff_m = float(np.linalg.norm(deltas[0][:3, 3] - deltas[1][:3, 3]))
            if diff_m > self.disagreement_thresh_m:
                best_idx = int(np.argmax(weights))
                dT_fused = deltas[best_idx]
            else:
                dT_fused = _weighted_se3_average(deltas, weights)
            self._T_world_base = self._T_world_base @ dT_fused

        pos = self._T_world_base[:3, 3].copy()
        yaw = float(math.atan2(self._T_world_base[1, 0], self._T_world_base[0, 0]))
        return FusedOdometryResult(
            tracking_ok=True,
            T_world_base=self._T_world_base.copy(),
            robot_pos=pos,
            robot_heading=yaw,
            active_cameras=active,
            fused_confidence=float(max(raw_confs)) if raw_confs else 0.0,
        )
