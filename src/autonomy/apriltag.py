"""
apriltag.py — Compute-efficient AprilTag 3D localization and multi-tag board
averaging using native C-backed `pupil-apriltags` (`apriltag3`).

Coordinate conventions (all robotics frames are Right-Handed Z-Up, metres):
  - `zed_world` : ZED positional tracking world frame
  - `cam_zup`   : ZED camera frame (+X forward, +Y left, +Z up)
  - `cam_opt`   : Pinhole optical frame used by pupil-apriltags (+X right, +Y down, +Z forward)
  - `board`     : Shared AprilTag board / arena origin (+X pointing out from the printed page
                  into the arena, +Y left along the board, +Z up)

Multiple printed US-Letter tags (default 0.165 m) listed in `cfg.apriltag_layout`
are fused per frame via confidence-weighted SE(3) averaging (translation mean +
SO(3) SVD rotation projection) and smoothed into a persistent `T_zed_board` anchor.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any, Optional

import numpy as np

try:
    from pupil_apriltags import Detector as _AprilTagDetector
    _HAS_PUPIL_APRILTAGS = True
except ImportError:
    _AprilTagDetector = None  # type: ignore[assignment]
    _HAS_PUPIL_APRILTAGS = False

try:
    from .config import CostmapConfig
except ImportError:
    from config import CostmapConfig


# Optical camera (+X right, +Y down, +Z forward) -> ZED camera (+X forward, +Y left, +Z up)
_R_CAM_FROM_OPT = np.array(
    [
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
    ],
    dtype=np.float64,
)

# Robotics tag Z-up (+X out of page, +Y left, +Z up) -> pupil-apriltags tag optical (+X right, +Y down, +Z into page)
_R_TAGOPT_FROM_TAGZUP = np.array(
    [
        [0.0, 1.0, 0.0],
        [0.0, 0.0, -1.0],
        [-1.0, 0.0, 0.0],
    ],
    dtype=np.float64,
)


def _make_se3(rot: np.ndarray, trans: np.ndarray) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = rot
    T[:3, 3] = np.asarray(trans, dtype=np.float64).reshape(3)
    return T


def _invert_se3(T: np.ndarray) -> np.ndarray:
    R = T[:3, :3]
    t = T[:3, 3]
    inv = np.eye(4, dtype=np.float64)
    inv[:3, :3] = R.T
    inv[:3, 3] = -(R.T @ t)
    return inv


def _rot_z(yaw_rad: float) -> np.ndarray:
    c = math.cos(yaw_rad)
    s = math.sin(yaw_rad)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def _project_so3(M: np.ndarray) -> np.ndarray:
    """Project a 3x3 weighted rotation sum onto the nearest proper rotation in SO(3)."""
    U, _, Vt = np.linalg.svd(M)
    R = U @ Vt
    if np.linalg.det(R) < 0.0:
        U[:, -1] *= -1.0
        R = U @ Vt
    return R


def _weighted_se3_average(transforms: list[np.ndarray], weights: list[float]) -> np.ndarray:
    """Compute confidence-weighted SE(3) average (weighted translation + SO(3) SVD mean)."""
    w_arr = np.asarray(weights, dtype=np.float64)
    w_sum = float(w_arr.sum())
    if w_sum <= 1e-12:
        return transforms[0].copy()
    w_norm = w_arr / w_sum

    t_mean = np.zeros(3, dtype=np.float64)
    R_sum = np.zeros((3, 3), dtype=np.float64)
    for T, w in zip(transforms, w_norm):
        t_mean += w * T[:3, 3]
        R_sum += w * T[:3, :3]

    return _make_se3(_project_so3(R_sum), t_mean)


def _to_grayscale_u8(image: np.ndarray) -> np.ndarray:
    """Fast integer luma conversion (no OpenCV required)."""
    if image.ndim == 2:
        return np.ascontiguousarray(image, dtype=np.uint8)
    # ZED BGRA / RGBA (H, W, 4) or RGB (H, W, 3): approximate luma using channels 0..2
    c0 = image[:, :, 0].astype(np.uint16)
    c1 = image[:, :, 1].astype(np.uint16)
    c2 = image[:, :, 2].astype(np.uint16)
    gray = ((29 * c0 + 150 * c1 + 77 * c2) >> 8).astype(np.uint8)
    return np.ascontiguousarray(gray)


@dataclass
class TagDetectionInfo:
    """Single detected AprilTag in ZED camera and world frames."""
    tag_id: int
    decision_margin: float
    pose_err: float
    distance_m: float
    T_cam_tag: np.ndarray
    T_zed_board: np.ndarray


@dataclass
class AprilTagUpdate:
    """Result returned by AprilTagLocalizer.update()."""
    detected_ids: list[int] = field(default_factory=list)
    tag_locked: bool = False
    lock_observations: int = 0
    pose_jump_m: float = 0.0
    T_zed_board: Optional[np.ndarray] = None
    last_seen_age_s: float = float("inf")


class AprilTagLocalizer:
    """
    Detects one or more AprilTags from a camera frame, fuses all visible layout
    tags into a common Board/Arena frame (`T_zed_board`), and provides coordinate
    conversions between the AprilTag frame and the live ZED world frame.
    """

    def __init__(self, cfg: CostmapConfig) -> None:
        self.cfg = cfg
        self._detector = None
        if _HAS_PUPIL_APRILTAGS:
            self._detector = _AprilTagDetector(
                families=cfg.apriltag_family,
                nthreads=max(1, int(cfg.apriltag_nthreads)),
                quad_decimate=float(cfg.apriltag_quad_decimate),
                quad_sigma=0.0,
                refine_edges=1,
                decode_sharpening=0.25,
            )

        # Precompute T_board_tag and its inverse for every configured tag in the board layout
        self._tag_in_board: dict[int, np.ndarray] = {}
        self._tag_in_board_inv: dict[int, np.ndarray] = {}
        for tid, spec in cfg.apriltag_layout.items():
            xyz = spec.get("xyz", [0.0, 0.0, 0.0])
            yaw = float(spec.get("yaw_rad", 0.0))
            T_bt = _make_se3(_rot_z(yaw), xyz)
            self._tag_in_board[int(tid)] = T_bt
            self._tag_in_board_inv[int(tid)] = _invert_se3(T_bt)

        # Persistent board anchor in ZED world frame
        self._T_zed_board: Optional[np.ndarray] = None
        self._T_board_zed: Optional[np.ndarray] = None
        self._obs_count: int = 0
        self._last_seen_time: Optional[float] = None
        self._last_detected_ids: list[int] = []
        self._frame_idx: int = 0

    @property
    def backend_available(self) -> bool:
        return self._detector is not None

    @property
    def is_locked(self) -> bool:
        """True once the board anchor has been observed >= apriltag_min_lock_obs times."""
        return (
            self._T_zed_board is not None
            and self._obs_count >= max(1, int(self.cfg.apriltag_min_lock_obs))
        )

    @property
    def T_zed_board(self) -> Optional[np.ndarray]:
        return self._T_zed_board.copy() if self._T_zed_board is not None else None

    @property
    def T_board_zed(self) -> Optional[np.ndarray]:
        return self._T_board_zed.copy() if self._T_board_zed is not None else None

    @property
    def last_detected_ids(self) -> list[int]:
        return list(self._last_detected_ids)

    def reset_lock(self) -> None:
        """Clear current AprilTag anchor (e.g. to force fresh spin-in-place re-localization)."""
        self._T_zed_board = None
        self._T_board_zed = None
        self._obs_count = 0
        self._last_seen_time = None
        self._last_detected_ids = []

    def inject_board_anchor(
        self,
        T_zed_board: np.ndarray,
        detected_ids: Optional[list[int]] = None,
        force_lock: bool = False,
    ) -> AprilTagUpdate:
        """
        Update the anchor directly from an external or simulated board observation
        (used by `--demo` simulation and unit tests).
        """
        obs_T = np.asarray(T_zed_board, dtype=np.float64)
        ids = list(detected_ids) if detected_ids is not None else [0]
        pose_jump = self._fuse_board_observation(obs_T, ids)
        if force_lock and self._obs_count < self.cfg.apriltag_min_lock_obs:
            self._obs_count = int(self.cfg.apriltag_min_lock_obs)
        return self._make_update(ids, pose_jump)

    def update(
        self,
        image: np.ndarray,
        camera_params: tuple[float, float, float, float],   # (fx, fy, cx, cy)
        T_zed_cam: np.ndarray,
        force_detect: bool = False,
    ) -> AprilTagUpdate:
        """
        Run AprilTag detection on an incoming camera frame and fuse all valid
        layout tags into `T_zed_board`.
        """
        self._frame_idx += 1
        every_n = max(1, int(self.cfg.apriltag_detect_every_n_frames))
        if (not force_detect) and (self._frame_idx % every_n != 0) and self.is_locked:
            return self._make_update([], 0.0)

        if self._detector is None or image is None or image.size == 0:
            return self._make_update([], 0.0)

        gray = _to_grayscale_u8(image)
        detections = self._detector.detect(
            gray,
            estimate_tag_pose=True,
            camera_params=camera_params,
            tag_size=float(self.cfg.apriltag_size_m),
        )
        if not detections:
            return self._make_update([], 0.0)

        board_hypotheses: list[np.ndarray] = []
        weights: list[float] = []
        used_ids: list[int] = []

        for det in detections:
            tid = int(det.tag_id)
            margin = float(det.decision_margin)
            pose_err = float(det.pose_err) if det.pose_err is not None else 0.0

            if margin < self.cfg.apriltag_min_margin:
                continue
            if self.cfg.apriltag_max_pose_err > 0.0 and pose_err > self.cfg.apriltag_max_pose_err:
                continue
            if det.pose_R is None or det.pose_t is None:
                continue

            # If tag_layout is configured, only average tags with known board coordinates
            if self._tag_in_board_inv and (tid not in self._tag_in_board_inv):
                continue

            R_opt = np.asarray(det.pose_R, dtype=np.float64).reshape(3, 3)
            t_opt = np.asarray(det.pose_t, dtype=np.float64).reshape(3)
            dist = float(np.linalg.norm(t_opt))
            if dist < 0.15 or dist > max(self.cfg.max_depth_m, 8.0):
                continue

            # Convert optical tag pose -> ZED Z-up camera frame
            R_cam_tag = _R_CAM_FROM_OPT @ R_opt @ _R_TAGOPT_FROM_TAGZUP
            t_cam_tag = _R_CAM_FROM_OPT @ t_opt
            T_cam_tag = _make_se3(R_cam_tag, t_cam_tag)

            T_tag_inv = self._tag_in_board_inv.get(tid, np.eye(4, dtype=np.float64))
            T_zed_board_i = T_zed_cam @ T_cam_tag @ T_tag_inv

            # Closer, sharper tags contribute more strongly to the multi-tag average
            weight = margin / max(dist * dist, 0.25)
            board_hypotheses.append(T_zed_board_i)
            weights.append(weight)
            used_ids.append(tid)

        if not board_hypotheses:
            return self._make_update([], 0.0)

        T_zed_board_obs = (
            board_hypotheses[0]
            if len(board_hypotheses) == 1
            else _weighted_se3_average(board_hypotheses, weights)
        )
        pose_jump = self._fuse_board_observation(T_zed_board_obs, used_ids)
        return self._make_update(used_ids, pose_jump)

    # ------------------------------------------------------------------ #
    #  Coordinate Conversions (Board / Tag Frame <-> ZED World Frame)    #
    # ------------------------------------------------------------------ #

    def tag_to_world_xy(
        self,
        x_tag: float,
        y_tag: float,
        tag_id: Optional[int] = None,
    ) -> Optional[tuple[float, float]]:
        """
        Convert a 2D goal `(x_tag, y_tag)` specified relative to the AprilTag board
        (or a specific `tag_id` in `apriltag_layout`) into ZED world `(x, y)` metres.
        """
        if self._T_zed_board is None:
            return None

        p_local = np.array([float(x_tag), float(y_tag), 0.0, 1.0], dtype=np.float64)
        if tag_id is not None and int(tag_id) in self._tag_in_board:
            p_board = self._tag_in_board[int(tag_id)] @ p_local
        else:
            p_board = p_local

        p_zed = self._T_zed_board @ p_board
        return (float(p_zed[0]), float(p_zed[1]))

    def tag_to_world_yaw(
        self,
        yaw_tag: float,
        tag_id: Optional[int] = None,
    ) -> Optional[float]:
        """Convert a desired yaw angle in the AprilTag board frame into ZED world yaw."""
        if self._T_zed_board is None:
            return None
        T_ref = self._T_zed_board
        if tag_id is not None and int(tag_id) in self._tag_in_board:
            T_ref = T_ref @ self._tag_in_board[int(tag_id)]
        ref_yaw = math.atan2(float(T_ref[1, 0]), float(T_ref[0, 0]))
        ang = ref_yaw + float(yaw_tag)
        return float(math.atan2(math.sin(ang), math.cos(ang)))

    def world_to_tag_pose(
        self,
        robot_pos_world: np.ndarray,
        robot_yaw_world: float,
        tag_id: Optional[int] = None,
    ) -> Optional[tuple[float, float, float]]:
        """
        Express the robot's current world pose `(x, y, yaw)` in the AprilTag board
        frame (or relative to `tag_id`). Returns `(x_tag, y_tag, yaw_tag)` or None.
        """
        if self._T_board_zed is None:
            return None

        T_zed_robot = _make_se3(_rot_z(float(robot_yaw_world)), robot_pos_world)
        T_ref_zed = self._T_board_zed
        if tag_id is not None and int(tag_id) in self._tag_in_board_inv:
            T_ref_zed = self._tag_in_board_inv[int(tag_id)] @ T_ref_zed

        T_ref_robot = T_ref_zed @ T_zed_robot
        x_t = float(T_ref_robot[0, 3])
        y_t = float(T_ref_robot[1, 3])
        yaw_t = float(math.atan2(T_ref_robot[1, 0], T_ref_robot[0, 0]))
        return (x_t, y_t, yaw_t)

    # ------------------------------------------------------------------ #
    #  Internal Helpers                                                  #
    # ------------------------------------------------------------------ #

    def _fuse_board_observation(self, T_obs: np.ndarray, detected_ids: list[int]) -> float:
        """Blend new board pose observation into persistent anchor and return jump distance."""
        self._last_seen_time = time.perf_counter()
        self._last_detected_ids = list(detected_ids)
        self._obs_count += 1

        if self._T_zed_board is None:
            self._T_zed_board = T_obs.copy()
            self._T_board_zed = _invert_se3(self._T_zed_board)
            return 0.0

        jump_m = float(np.linalg.norm(T_obs[:3, 3] - self._T_zed_board[:3, 3]))
        alpha = float(self.cfg.apriltag_ema_alpha)
        # During initial lock-in (first few frames), blend faster for crisp startup
        if self._obs_count <= self.cfg.apriltag_min_lock_obs:
            alpha = max(alpha, 0.50)

        self._T_zed_board = _weighted_se3_average([self._T_zed_board, T_obs], [1.0 - alpha, alpha])
        self._T_board_zed = _invert_se3(self._T_zed_board)
        return jump_m

    def _make_update(self, detected_ids: list[int], pose_jump_m: float) -> AprilTagUpdate:
        age = (
            (time.perf_counter() - self._last_seen_time)
            if self._last_seen_time is not None
            else float("inf")
        )
        return AprilTagUpdate(
            detected_ids=list(detected_ids),
            tag_locked=self.is_locked,
            lock_observations=self._obs_count,
            pose_jump_m=pose_jump_m,
            T_zed_board=self.T_zed_board,
            last_seen_age_s=age,
        )
