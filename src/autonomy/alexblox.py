"""
alexblox.py — AlexBlox 2.5D Terrain Elevation, Tri-State Occupancy Grid,
and Gradient SDF Costmap.
"""

from __future__ import annotations

from typing import Optional

import numpy as np
from scipy.ndimage import (
    binary_closing,
    distance_transform_edt,
    gaussian_filter,
    sobel,
    uniform_filter,
)

try:
    from .config import CostmapConfig
except ImportError:
    from config import CostmapConfig


CELL_UNKNOWN: int = -1
CELL_FREE: int = 0
CELL_OCCUPIED: int = 1


class AlexBlox:
    """
    AlexBlox: Projects a 3D world point cloud onto a 2.5D elevation & tri-state
    occupancy grid:

        occupancy == -1 (CELL_UNKNOWN)  : Unobserved / unmapped space
        occupancy ==  0 (CELL_FREE)     : Observed traversable ground
        occupancy ==  1 (CELL_OCCUPIED) : Positive obstacle (boulder/wall),
                                          negative-Z obstacle (crater/pit),
                                          or untraversable steep slope

    Then computes:
        SDF(cell)  = Euclidean distance to nearest CELL_OCCUPIED cell (metres)
        grad(SDF)  = Spatial Sobel gradient of the SDF
        cost(cell) = Smooth obstacle proximity in [0, 1], with unobserved cells
                     floored at `cfg.unknown_cost` and occupied cells at `1.0`.
    """

    CELL_UNKNOWN = CELL_UNKNOWN
    CELL_FREE = CELL_FREE
    CELL_OCCUPIED = CELL_OCCUPIED

    def __init__(self, cfg: CostmapConfig) -> None:
        self.cfg = cfg

        # Grid dimensions
        self.cols = int(round(cfg.map_width_m / cfg.map_resolution_m))
        self.rows = int(round(cfg.map_height_m / cfg.map_resolution_m))

        # Persistent grids (before observations arrive, the map is UNKNOWN, not free!)
        self._grid_state: np.ndarray = np.full((self.rows, self.cols), CELL_UNKNOWN, dtype=np.int8)
        self._crater_mask: np.ndarray = np.zeros((self.rows, self.cols), dtype=bool)
        self._traversed_free: np.ndarray = np.zeros((self.rows, self.cols), dtype=bool)
        self._elevation: np.ndarray = np.full((self.rows, self.cols), np.nan, dtype=np.float64)
        self._ground_est: np.ndarray = np.zeros((self.rows, self.cols), dtype=np.float64)

        self._sdf: np.ndarray = np.full(
            (self.rows, self.cols), cfg.sdf_truncation_m, dtype=np.float64
        )
        self._grad_x: np.ndarray = np.zeros((self.rows, self.cols), dtype=np.float64)
        self._grad_y: np.ndarray = np.zeros((self.rows, self.cols), dtype=np.float64)
        self._cost: np.ndarray = np.full(
            (self.rows, self.cols), float(cfg.unknown_cost), dtype=np.float64
        )

    # ------------------------------------------------------------------ #
    #  Public API                                                        #
    # ------------------------------------------------------------------ #

    def update(
        self,
        points_world: np.ndarray,
        robot_pos: Optional[np.ndarray] = None,
    ) -> None:
        """
        Rebuild 2.5D terrain & tri-state occupancy from accumulated world points
        (including ground and negative-Z craters), then update SDF and gradient costmap.
        """
        if robot_pos is not None:
            self._mark_robot_footprint(float(robot_pos[0]), float(robot_pos[1]))

        self._build_occupancy(points_world, robot_pos=robot_pos)
        self._compute_sdf()
        self._compute_gradient()

    @property
    def occupancy(self) -> np.ndarray:
        """Tri-state int8 grid: -1 = unknown, 0 = verified free ground, 1 = obstacle/crater."""
        return self._grid_state

    @property
    def occupied_mask(self) -> np.ndarray:
        """Boolean mask of confirmed obstacles (boulders, walls, craters, steep slopes)."""
        return self._grid_state == CELL_OCCUPIED

    @property
    def free_mask(self) -> np.ndarray:
        """Boolean mask of verified traversable free ground."""
        return self._grid_state == CELL_FREE

    @property
    def unknown_mask(self) -> np.ndarray:
        """Boolean mask of unobserved / unmapped cells."""
        return self._grid_state == CELL_UNKNOWN

    @property
    def crater_mask(self) -> np.ndarray:
        """Boolean mask of negative-Z crater / drop-off obstacle cells."""
        return self._crater_mask

    @property
    def elevation(self) -> np.ndarray:
        """2.5D mean Z elevation grid in metres (NaN where unobserved)."""
        return self._elevation

    @property
    def ground_elevation(self) -> np.ndarray:
        """Estimated smooth local ground reference surface in metres."""
        return self._ground_est

    @property
    def sdf(self) -> np.ndarray:
        """Signed Distance Field in metres (distance to nearest occupied cell)."""
        return self._sdf

    @property
    def gradient_x(self) -> np.ndarray:
        return self._grad_x

    @property
    def gradient_y(self) -> np.ndarray:
        return self._grad_y

    @property
    def cost(self) -> np.ndarray:
        """Composite AlexBlox costmap in range [0, 1] for path planning."""
        return self._cost

    def world_to_cell(self, x_m: float, y_m: float) -> tuple[int, int]:
        """Convert world coordinates (x, y) in metres -> (row, col) grid indices."""
        cfg = self.cfg
        col = int(np.floor((x_m - cfg.map_origin_x_m) / cfg.map_resolution_m))
        row = int(np.floor((y_m - cfg.map_origin_y_m) / cfg.map_resolution_m))
        return row, col

    def cell_to_world(self, row: int, col: int) -> tuple[float, float]:
        """Convert (row, col) grid indices -> world cell-centre coordinates (x, y) in metres."""
        cfg = self.cfg
        x = (col + 0.5) * cfg.map_resolution_m + cfg.map_origin_x_m
        y = (row + 0.5) * cfg.map_resolution_m + cfg.map_origin_y_m
        return x, y

    # ------------------------------------------------------------------ #
    #  Internal Helpers                                                  #
    # ------------------------------------------------------------------ #

    def _mark_robot_footprint(self, rx_m: float, ry_m: float) -> None:
        """Mark the ground directly underneath the robot chassis as traversed/observed."""
        cfg = self.cfg
        rad_cells = int(np.ceil(cfg.robot_footprint_radius_m / cfg.map_resolution_m))
        if rad_cells <= 0:
            return

        r0, c0 = self.world_to_cell(rx_m, ry_m)
        r_lo = max(0, r0 - rad_cells)
        r_hi = min(self.rows, r0 + rad_cells + 1)
        c_lo = max(0, c0 - rad_cells)
        c_hi = min(self.cols, c0 + rad_cells + 1)
        if r_lo >= r_hi or c_lo >= c_hi:
            return

        rr, cc = np.ogrid[r_lo:r_hi, c_lo:c_hi]
        dist_sq = ((rr - r0) ** 2 + (cc - c0) ** 2) * (cfg.map_resolution_m ** 2)
        self._traversed_free[r_lo:r_hi, c_lo:c_hi] |= (
            dist_sq <= (cfg.robot_footprint_radius_m ** 2)
        )

    def _build_occupancy(
        self,
        points: np.ndarray,
        robot_pos: Optional[np.ndarray] = None,
    ) -> None:
        """
        Project 3D world points into a 2.5D elevation grid and classify cells into
        CELL_UNKNOWN (-1), CELL_FREE (0), and CELL_OCCUPIED (1).
        """
        cfg = self.cfg
        grid_state = np.full((self.rows, self.cols), CELL_UNKNOWN, dtype=np.int8)

        if points is None or len(points) == 0:
            grid_state[self._traversed_free] = CELL_FREE
            self._grid_state = grid_state
            self._crater_mask.fill(False)
            self._elevation.fill(np.nan)
            return

        cols = np.floor((points[:, 0] - cfg.map_origin_x_m) / cfg.map_resolution_m).astype(np.int32)
        rows = np.floor((points[:, 1] - cfg.map_origin_y_m) / cfg.map_resolution_m).astype(np.int32)

        in_bounds = (
            (rows >= 0) & (rows < self.rows)
            & (cols >= 0) & (cols < self.cols)
        )
        rows = rows[in_bounds]
        cols = cols[in_bounds]
        z_vals = points[in_bounds, 2]

        if len(z_vals) == 0:
            grid_state[self._traversed_free] = CELL_FREE
            self._grid_state = grid_state
            self._crater_mask.fill(False)
            self._elevation.fill(np.nan)
            return

        # Per-cell 2.5D statistics
        count = np.zeros((self.rows, self.cols), dtype=np.int32)
        z_sum = np.zeros((self.rows, self.cols), dtype=np.float64)
        z_min = np.full((self.rows, self.cols), np.inf, dtype=np.float64)
        z_max = np.full((self.rows, self.cols), -np.inf, dtype=np.float64)

        np.add.at(count, (rows, cols), 1)
        np.add.at(z_sum, (rows, cols), z_vals)
        np.minimum.at(z_min, (rows, cols), z_vals)
        np.maximum.at(z_max, (rows, cols), z_vals)

        has_points = count >= 1
        z_mean = np.where(has_points, z_sum / np.maximum(count, 1), np.nan)
        cell_relief = np.where(has_points, z_max - z_min, 0.0)
        self._elevation = z_mean

        # Two-pass local ground surface estimation (immune to boulders, walls, and craters)
        ground_est = self._estimate_ground_surface(
            has_points=has_points,
            z_min=z_min,
            z_max=z_max,
            z_mean=z_mean,
            cell_relief=cell_relief,
            robot_pos=robot_pos,
        )
        self._ground_est = ground_est

        # 1. Positive obstacles: boulders, walls, berms, or sharp vertical steps.
        #    Require mean elevation support near the threshold so single noisy floor points
        #    cannot flag a cell, while still catching tall walls/overhangs unconditionally.
        height_above = z_max - ground_est
        mean_above = z_mean - ground_est
        depth_below = ground_est - z_min
        mean_below = ground_est - z_mean

        is_positive_obs = has_points & (
            (
                (height_above > cfg.obstacle_height_thresh_m)
                & (mean_above > 0.5 * cfg.obstacle_height_thresh_m)
            )
            | (height_above > (cfg.obstacle_height_thresh_m + 0.10))
            | (
                (cell_relief > cfg.max_step_height_m)
                & (
                    (height_above > 0.6 * cfg.obstacle_height_thresh_m)
                    | (depth_below > 0.6 * cfg.crater_depth_thresh_m)
                )
            )
        )

        # 2. Negative-Z obstacles: craters, pits, and drop-offs below local ground.
        #    Require mean depression support near the threshold to ignore single-point dips.
        is_negative_obs = has_points & (
            (
                (depth_below > cfg.crater_depth_thresh_m)
                & (mean_below > 0.5 * cfg.crater_depth_thresh_m)
            )
            | (depth_below > (cfg.crater_depth_thresh_m + 0.10))
        )

        # 3. Steep terrain slopes via FOV-boundary-safe normalized Gaussian smoothing (float32).
        #    Use a wider sigma (2.5 cells = 12.5 cm) and require real vertical departure from
        #    the local ground plane so minor floor ripples never trigger false slope obstacles.
        obs_w = has_points.astype(np.float32)
        obs_z = np.where(has_points, z_mean, 0.0).astype(np.float32)
        g_num = gaussian_filter(obs_z, sigma=2.5, mode="nearest")
        g_den = gaussian_filter(obs_w, sigma=2.5, mode="nearest")
        z_smooth = np.where(g_den > 1e-4, g_num / np.maximum(g_den, np.float32(1e-6)), ground_est)

        dz_dy, dz_dx = np.gradient(z_smooth, np.float32(cfg.map_resolution_m))
        slope_mag = np.hypot(dz_dx, dz_dy)
        local_obs_coverage = uniform_filter(obs_w, size=3, mode="constant")
        min_slope_dev = 0.45 * min(cfg.obstacle_height_thresh_m, cfg.crater_depth_thresh_m)
        is_steep_slope = (
            has_points
            & (local_obs_coverage >= 0.65)
            & (slope_mag > cfg.max_terrain_slope)
            & (np.abs(z_smooth - ground_est) > min_slope_dev)
        )

        # Require spatial cluster support in the 3x3 neighbourhood so single/pair noisy
        # floor readings can never spawn a 2 m red SDF halo across the map.
        raw_obs = is_positive_obs | is_negative_obs | is_steep_slope
        obs_neighbours = uniform_filter(raw_obs.astype(np.float32), size=3, mode="constant") * np.float32(9.0)
        min_cluster = max(1, int(cfg.min_obstacle_cluster_cells))
        occupied_mask = raw_obs & (obs_neighbours >= (min_cluster - 0.1))

        # Observed non-obstacle ground + robot's traversed footprint
        raw_free = (has_points | self._traversed_free) & (~occupied_mask)

        # Close 1-cell perspective scanline / voxel-aliasing gaps inside observed ground
        gap_r = int(cfg.ground_gap_close_cells)
        if gap_r > 0 and np.any(raw_free):
            k = 2 * gap_r + 1
            closed_free = binary_closing(raw_free, structure=np.ones((k, k), dtype=bool))
            free_mask = closed_free & (~occupied_mask)
        else:
            free_mask = raw_free

        grid_state[free_mask] = CELL_FREE
        grid_state[occupied_mask] = CELL_OCCUPIED

        self._grid_state = grid_state
        self._crater_mask = occupied_mask & is_negative_obs

    @staticmethod
    def _find_floor_datum(z_vals: np.ndarray) -> float:
        """
        Find the dominant flat floor elevation using a 5 cm histogram peak in the
        lower 65% of smooth surface elevations. Immune to desks/tables/walls above
        the floor (which pull a simple median upward) and small craters below it.
        """
        if len(z_vals) < 16:
            return float(np.percentile(z_vals, 25))
        z_hi = float(np.percentile(z_vals, 65))
        z_lo = float(np.percentile(z_vals, 2))
        lower = z_vals[(z_vals >= z_lo) & (z_vals <= z_hi)]
        if len(lower) < 8 or (z_hi - z_lo) < 0.06:
            return float(np.median(lower)) if len(lower) > 0 else float(np.median(z_vals))
        n_bins = max(4, min(80, int(np.ceil((z_hi - z_lo) / 0.05))))
        hist, edges = np.histogram(lower, bins=n_bins, range=(z_lo, z_hi))
        peak_bin = int(np.argmax(hist))
        in_peak = lower[(lower >= edges[peak_bin]) & (lower <= edges[peak_bin + 1])]
        return float(np.median(in_peak)) if len(in_peak) > 0 else float(0.5 * (edges[peak_bin] + edges[peak_bin + 1]))

    def _estimate_ground_surface(
        self,
        has_points: np.ndarray,
        z_min: np.ndarray,
        z_max: np.ndarray,
        z_mean: np.ndarray,
        cell_relief: np.ndarray,
        robot_pos: Optional[np.ndarray],
    ) -> np.ndarray:
        """
        Two-pass ground elevation estimator:
          Pass 1: Dominant lower-surface floor datum (immune to desks/walls above and craters below).
          Pass 2: Wide-window normalized box filter over ground inliers so boulders/walls do not
                  pull the ground reference up and craters do not pull it down.
        """
        cfg = self.cfg
        smooth_cells = has_points & (cell_relief < cfg.max_step_height_m)
        if not np.any(smooth_cells):
            z_datum = self._find_floor_datum(z_mean[has_points])
            return np.full((self.rows, self.cols), z_datum, dtype=np.float64)

        z_datum = self._find_floor_datum(z_mean[smooth_cells])

        ground_inliers = (
            smooth_cells
            & (z_mean >= z_datum - cfg.crater_depth_thresh_m * 0.9)
            & (z_mean <= z_datum + max(cfg.obstacle_height_thresh_m * 1.5, 0.20))
        )
        if not np.any(ground_inliers):
            return np.full((self.rows, self.cols), z_datum, dtype=np.float64)

        win_cells = max(3, int(round(cfg.ground_window_m / cfg.map_resolution_m)) | 1)
        inlier_w = ground_inliers.astype(np.float32)
        inlier_z = np.where(ground_inliers, z_mean, 0.0).astype(np.float32)

        num = uniform_filter(inlier_z, size=win_cells, mode="nearest")
        den = uniform_filter(inlier_w, size=win_cells, mode="nearest")
        return np.where(den > 1e-3, num / np.maximum(den, np.float32(1e-6)), z_datum).astype(np.float64)

    def _compute_sdf(self) -> None:
        """Compute Euclidean Distance Transform from confirmed obstacles in metres."""
        occupied = self._grid_state == CELL_OCCUPIED
        if not np.any(occupied):
            self._sdf = np.full(
                (self.rows, self.cols), self.cfg.sdf_truncation_m, dtype=np.float64
            )
            return

        dist_px = distance_transform_edt(~occupied)
        dist_m = dist_px * self.cfg.map_resolution_m
        self._sdf = np.minimum(dist_m, self.cfg.sdf_truncation_m)

    def _compute_gradient(self) -> None:
        """
        Compute physical Sobel spatial gradient of the SDF (pointing away from obstacles)
        and smooth exponential proximity cost in [0, 1]:
          - occupied cells (CELL_OCCUPIED) = 1.0
          - verified free cells (CELL_FREE) decay smoothly from 1.0 at SDF=0 to 0.0 at SDF=sdf_truncation_m
          - unknown cells (CELL_UNKNOWN) are floored at cfg.unknown_cost
        """
        sdf = self._sdf
        denom = max(8.0 * self.cfg.map_resolution_m, 1e-9)
        gx = (sobel(sdf, axis=1) / denom) * self.cfg.gradient_scale
        gy = (sobel(sdf, axis=0) / denom) * self.cfg.gradient_scale

        self._grad_x = gx
        self._grad_y = gy

        occupied = self._grid_state == CELL_OCCUPIED
        unknown = self._grid_state == CELL_UNKNOWN

        if np.any(occupied):
            d_max = max(float(self.cfg.sdf_truncation_m), 1e-6)
            alpha = 3.0 / d_max
            exp_min = np.exp(-alpha * d_max)
            proximity = (np.exp(-alpha * sdf) - exp_min) / max(1.0 - exp_min, 1e-9)
            cost = np.clip(proximity, 0.0, 1.0)
        else:
            cost = np.zeros((self.rows, self.cols), dtype=np.float64)

        cost = np.where(unknown, np.maximum(cost, float(self.cfg.unknown_cost)), cost)
        cost[occupied] = 1.0
        self._cost = cost
