"""
accumulator.py — Point cloud accumulation with spatial + temporal voxel denoising.
"""

from __future__ import annotations

from typing import Optional

import numpy as np
from scipy.ndimage import minimum_filter
from scipy.spatial import cKDTree

try:
    import open3d as o3d
except ImportError:
    o3d = None  # type: ignore[assignment]

try:
    from .config import CostmapConfig
except ImportError:
    from config import CostmapConfig


# 21-bit signed coordinate bias for packing (ix, iy, iz) into a single non-negative int64 key.
# Supports +/- 1,048,575 voxels per axis (+/- 52 km at 5 cm resolution).
_VOXEL_AXIS_BIAS = 1 << 20
_VOXEL_AXIS_MASK = (1 << 21) - 1


class PointCloudAccumulator:
    """
    Maintains a globally-consistent, progressively-denoised 3D voxel map.

    Each captured frame goes through:
      1. Sensor-space finite & depth-band filtering [min_depth_m, max_depth_m]
      2. Subsampling, RGBA unpacking, and per-frame voxelisation
      3. Per-frame Radius Outlier Removal (strips stereo flying-pixel fringes)
      4. Transform into world frame & Z-band gate [floor_z_min_m, ceil_z_max_m]
         (retaining ground and negative-Z craters!)
      5. Spherical depth-cone ray clearing of dynamic/transient obstacles
      6. Temporal voxel fusion:
           - Exponential moving average (EMA) sub-voxel coordinate & colour denoising
           - Multi-frame hit confirmation (rejects 1-frame stereo/dust glitches)
           - TTL expiry for unconfirmed transient voxels
      7. Periodic global Statistical Outlier Removal (SOR)
    """

    def __init__(self, cfg: CostmapConfig) -> None:
        self.cfg = cfg
        self._frame_count = 0

        # Sorted voxel table (sorted ascending by _keys)
        self._keys = np.empty(0, dtype=np.int64)
        self._xyz = np.empty((0, 3), dtype=np.float64)
        self._rgb = np.empty((0, 3), dtype=np.float64)
        self._hits = np.empty(0, dtype=np.int32)
        self._last_seen = np.empty(0, dtype=np.int32)

        # Cached Open3D point cloud of confirmed voxels (rebuilt lazily)
        self._pcd_dirty = True
        self._cached_pcd = o3d.geometry.PointCloud() if o3d is not None else None

    # ------------------------------------------------------------------ #
    #  Public API                                                        #
    # ------------------------------------------------------------------ #

    def ingest_frame(
        self,
        pc_np: np.ndarray,          # (H, W, 4) XYZRGBA from ZED in camera frame
        pose_matrix: np.ndarray,    # (4, 4) camera -> world transform
    ) -> None:
        """Denoise and fuse one ZED point-cloud frame into the global voxel map."""
        pts_cam, rgb_cam = self._extract_camera_points(pc_np)
        if len(pts_cam) == 0:
            return

        self._frame_count += 1

        # Optional dynamic free-space clearing (throttled every N frames for real-time speed)
        ray_every = max(1, int(getattr(self.cfg, "ray_clearing_every_n_frames", 1)))
        if self.cfg.enable_ray_clearing and len(self._keys) > 0 and (self._frame_count % ray_every == 0):
            self._clear_free_space_rays(pts_cam, pose_matrix)

        # Downsample current frame to voxel resolution and strip isolated flying pixels
        pts_cam_ds, rgb_cam_ds = self._downsample_and_filter_frame(pts_cam, rgb_cam)
        if len(pts_cam_ds) == 0:
            self._prune_voxels()
            self._pcd_dirty = True
            return

        # Transform camera -> world: p_world = p_cam @ R^T + t
        rot = pose_matrix[:3, :3]
        trans = pose_matrix[:3, 3]
        pts_world = pts_cam_ds @ rot.T + trans

        # World Z gate: preserves ground (z ~ 0) AND negative-Z craters (down to floor_z_min_m)
        z_mask = (
            (pts_world[:, 2] >= self.cfg.floor_z_min_m)
            & (pts_world[:, 2] <= self.cfg.ceil_z_max_m)
        )
        pts_world = pts_world[z_mask]
        rgb_world = rgb_cam_ds[z_mask]

        if len(pts_world) > 0:
            self._fuse_world_points(pts_world, rgb_world)

        # Garbage-collect decayed or stale unconfirmed voxels
        self._prune_voxels()

        # Periodic global Statistical Outlier Removal on confirmed geometry
        if self.cfg.sor_every_n_frames > 0 and (self._frame_count % self.cfg.sor_every_n_frames == 0):
            self._denoise()

        self._pcd_dirty = True

    @property
    def points(self) -> np.ndarray:
        """Return (N, 3) numpy array of confirmed, denoised world points."""
        mask = self._confirmed_mask()
        return self._xyz[mask]

    @property
    def colors(self) -> np.ndarray:
        """Return (N, 3) float64 RGB array in [0, 1] for confirmed world points."""
        mask = self._confirmed_mask()
        return self._rgb[mask]

    @property
    def global_pcd(self):
        """Return Open3D PointCloud of confirmed, denoised world points."""
        if o3d is None:
            raise RuntimeError("open3d is not installed in this Python environment")
        if self._pcd_dirty or self._cached_pcd is None:
            pcd = o3d.geometry.PointCloud()
            mask = self._confirmed_mask()
            if np.any(mask):
                pcd.points = o3d.utility.Vector3dVector(self._xyz[mask])
                pcd.colors = o3d.utility.Vector3dVector(np.clip(self._rgb[mask], 0.0, 1.0))
            self._cached_pcd = pcd
            self._pcd_dirty = False
        return self._cached_pcd

    @property
    def frame_count(self) -> int:
        return self._frame_count

    # ------------------------------------------------------------------ #
    #  Internal Helpers                                                  #
    # ------------------------------------------------------------------ #

    def _confirmed_mask(self) -> np.ndarray:
        if len(self._hits) == 0:
            return np.zeros(0, dtype=bool)
        min_hits = min(self.cfg.min_voxel_hits, max(1, self._frame_count))
        return self._hits >= min_hits

    @staticmethod
    def _pack_voxel_keys(pts: np.ndarray, voxel_size: float) -> np.ndarray:
        """Hash (N, 3) coordinates into unique non-negative int64 voxel keys."""
        ijk = np.floor(pts / voxel_size).astype(np.int64)
        ux = (ijk[:, 0] + _VOXEL_AXIS_BIAS) & _VOXEL_AXIS_MASK
        uy = (ijk[:, 1] + _VOXEL_AXIS_BIAS) & _VOXEL_AXIS_MASK
        uz = (ijk[:, 2] + _VOXEL_AXIS_BIAS) & _VOXEL_AXIS_MASK
        return (ux << 42) | (uy << 21) | uz

    @staticmethod
    def _aggregate_by_key(
        keys: np.ndarray,
        pts: np.ndarray,
        rgb: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Group points sharing a voxel key and return (unique_keys, mean_pts, mean_rgb)."""
        unique_keys, inv, counts = np.unique(keys, return_inverse=True, return_counts=True)
        inv_counts = 1.0 / counts
        mean_pts = np.column_stack([
            np.bincount(inv, weights=pts[:, 0]) * inv_counts,
            np.bincount(inv, weights=pts[:, 1]) * inv_counts,
            np.bincount(inv, weights=pts[:, 2]) * inv_counts,
        ])
        mean_rgb = np.column_stack([
            np.bincount(inv, weights=rgb[:, 0]) * inv_counts,
            np.bincount(inv, weights=rgb[:, 1]) * inv_counts,
            np.bincount(inv, weights=rgb[:, 2]) * inv_counts,
        ])
        return unique_keys, mean_pts, mean_rgb

    def _extract_camera_points(self, pc_np: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Extract finite, range-gated XYZ and float RGB in the camera frame."""
        cfg = self.cfg
        points = pc_np[:, :, :3].reshape(-1, 3)
        colors_raw = pc_np[:, :, 3].reshape(-1)

        # Subsample early to keep per-frame CPU work small
        stride = max(1, int(cfg.frame_subsample))
        if stride > 1:
            points = points[::stride]
            colors_raw = colors_raw[::stride]

        # Finite check
        valid = np.isfinite(points).all(axis=1)
        if not np.any(valid):
            return np.empty((0, 3), dtype=np.float64), np.empty((0, 3), dtype=np.float64)

        points = points[valid].astype(np.float64, copy=False)
        colors_raw = colors_raw[valid]

        # Sensor depth range check [min_depth_m, max_depth_m]
        dist_sq = np.einsum("ij,ij->i", points, points)
        min_d2 = cfg.min_depth_m * cfg.min_depth_m
        max_d2 = cfg.max_depth_m * cfg.max_depth_m
        in_range = (dist_sq >= min_d2) & (dist_sq <= max_d2)
        if not np.any(in_range):
            return np.empty((0, 3), dtype=np.float64), np.empty((0, 3), dtype=np.float64)

        points = points[in_range]
        colors_raw = colors_raw[in_range]

        # Decode packed float32 RGBA -> float64 RGB in [0, 1]
        if colors_raw.dtype != np.float32:
            colors_raw = colors_raw.astype(np.float32)
        rgba = np.ascontiguousarray(colors_raw).view(np.uint32)
        r = (rgba & 0x000000FF).astype(np.float64) * (1.0 / 255.0)
        g = ((rgba & 0x0000FF00) >> 8).astype(np.float64) * (1.0 / 255.0)
        b = ((rgba & 0x00FF0000) >> 16).astype(np.float64) * (1.0 / 255.0)
        rgb = np.column_stack([r, g, b])

        return points, rgb

    def _downsample_and_filter_frame(
        self,
        pts_cam: np.ndarray,
        rgb_cam: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Voxel-downsample a single frame and reject isolated flying-pixel outliers."""
        cfg = self.cfg
        keys = self._pack_voxel_keys(pts_cam, cfg.voxel_size_m)
        _, pts_ds, rgb_ds = self._aggregate_by_key(keys, pts_cam, rgb_cam)

        min_nb = int(cfg.frame_ror_nb_points)
        radius = float(cfg.frame_ror_radius_m)
        if min_nb > 0 and radius > 0.0 and len(pts_ds) > min_nb:
            if o3d is not None:
                pcd = o3d.geometry.PointCloud()
                pcd.points = o3d.utility.Vector3dVector(pts_ds)
                _, ind = pcd.remove_radius_outlier(nb_points=min_nb, radius=radius)
                keep = np.asarray(ind, dtype=np.intp)
            else:
                tree = cKDTree(pts_ds)
                # query_ball_point includes the point itself, so require >= min_nb + 1
                counts = tree.query_ball_point(pts_ds, r=radius, return_length=True)
                keep = np.flatnonzero(counts >= (min_nb + 1))

            pts_ds = pts_ds[keep]
            rgb_ds = rgb_ds[keep]

        return pts_ds, rgb_ds

    def _fuse_world_points(self, pts_world: np.ndarray, rgb_world: np.ndarray) -> None:
        """Merge world-frame points into the sorted voxel table with EMA coordinate smoothing."""
        cfg = self.cfg
        keys = self._pack_voxel_keys(pts_world, cfg.voxel_size_m)
        u_keys, u_xyz, u_rgb = self._aggregate_by_key(keys, pts_world, rgb_world)

        if len(self._keys) == 0:
            self._keys = u_keys
            self._xyz = u_xyz
            self._rgb = u_rgb
            self._hits = np.ones(len(u_keys), dtype=np.int32)
            self._last_seen = np.full(len(u_keys), self._frame_count, dtype=np.int32)
            return

        # Binary-search existing sorted keys
        idx = np.searchsorted(self._keys, u_keys)
        in_bounds = idx < len(self._keys)
        matched = np.zeros(len(u_keys), dtype=bool)
        matched[in_bounds] = self._keys[idx[in_bounds]] == u_keys[in_bounds]

        # Progressive EMA denoising & hit increment for existing voxels
        if np.any(matched):
            hit_idx = idx[matched]
            alpha = float(cfg.voxel_ema_alpha)
            self._xyz[hit_idx] = (1.0 - alpha) * self._xyz[hit_idx] + alpha * u_xyz[matched]
            self._rgb[hit_idx] = (1.0 - alpha) * self._rgb[hit_idx] + alpha * u_rgb[matched]
            self._hits[hit_idx] = np.minimum(self._hits[hit_idx] + 1, int(cfg.max_voxel_hits))
            self._last_seen[hit_idx] = self._frame_count

        # Insert newly discovered voxels and restore key sort order
        new_mask = ~matched
        if np.any(new_mask):
            n_new = int(np.count_nonzero(new_mask))
            self._keys = np.concatenate([self._keys, u_keys[new_mask]])
            self._xyz = np.vstack([self._xyz, u_xyz[new_mask]])
            self._rgb = np.vstack([self._rgb, u_rgb[new_mask]])
            self._hits = np.concatenate([self._hits, np.ones(n_new, dtype=np.int32)])
            self._last_seen = np.concatenate([
                self._last_seen,
                np.full(n_new, self._frame_count, dtype=np.int32),
            ])

            order = np.argsort(self._keys)
            self._keys = self._keys[order]
            self._xyz = self._xyz[order]
            self._rgb = self._rgb[order]
            self._hits = self._hits[order]
            self._last_seen = self._last_seen[order]

    def _clear_free_space_rays(
        self,
        pts_cam: np.ndarray,
        pose_matrix: np.ndarray,
    ) -> None:
        """
        Intrinsic-free spherical depth-cone clearing.
        Any stored voxel lying strictly closer to the camera than the conservatively
        dilated background surface along the same spherical ray cone has its hit count decayed.
        """
        cfg = self.cfg
        ang_res = max(float(cfg.ray_angular_res_rad), 1e-3)
        n_az = int(np.ceil(2.0 * np.pi / ang_res))
        n_el = int(np.ceil(np.pi / ang_res))

        # Build spherical min-range buffer for the incoming frame
        r_obs = np.linalg.norm(pts_cam, axis=1)
        valid_r = r_obs > 1e-6
        if not np.any(valid_r):
            return
        pts_c = pts_cam[valid_r]
        r_obs = r_obs[valid_r]

        az_obs = np.clip(
            ((np.arctan2(pts_c[:, 1], pts_c[:, 0]) + np.pi) / ang_res).astype(np.int32),
            0,
            n_az - 1,
        )
        el_obs = np.clip(
            ((np.arcsin(np.clip(pts_c[:, 2] / r_obs, -1.0, 1.0)) + 0.5 * np.pi) / ang_res).astype(np.int32),
            0,
            n_el - 1,
        )

        range_buf = np.full((n_az, n_el), np.inf, dtype=np.float64)
        np.minimum.at(range_buf, (az_obs, el_obs), r_obs)

        # 3x3 conservative foreground dilation protects obstacle silhouettes from subsampling jitter
        safe_range_buf = minimum_filter(range_buf, size=3, mode="nearest")

        # Transform candidate world voxels within sensor radius into camera frame
        rot = pose_matrix[:3, :3]
        cam_pos = pose_matrix[:3, 3]
        delta = self._xyz - cam_pos
        dist_sq = np.einsum("ij,ij->i", delta, delta)
        near_idx = np.flatnonzero(
            (dist_sq >= cfg.min_depth_m * cfg.min_depth_m)
            & (dist_sq <= cfg.max_depth_m * cfg.max_depth_m)
        )
        if len(near_idx) == 0:
            return

        vox_cam = delta[near_idx] @ rot  # R^T @ (p_world - t)
        r_vox = np.sqrt(dist_sq[near_idx])

        az_vox = np.clip(
            ((np.arctan2(vox_cam[:, 1], vox_cam[:, 0]) + np.pi) / ang_res).astype(np.int32),
            0,
            n_az - 1,
        )
        el_vox = np.clip(
            ((np.arcsin(np.clip(vox_cam[:, 2] / r_vox, -1.0, 1.0)) + 0.5 * np.pi) / ang_res).astype(np.int32),
            0,
            n_el - 1,
        )

        # Only clear rays where the actual bin saw a background surface (not NaN/sky holes)
        has_bg_ray = np.isfinite(range_buf[az_vox, el_vox])
        bg_safe_dist = safe_range_buf[az_vox, el_vox]
        passed_through = has_bg_ray & (r_vox < (bg_safe_dist - cfg.ray_clearing_margin_m))

        if np.any(passed_through):
            clear_idx = near_idx[passed_through]
            self._hits[clear_idx] -= int(cfg.ray_decay_step)

    def _prune_voxels(self) -> None:
        """Drop ray-cleared voxels (hits <= 0) and stale unconfirmed transient voxels."""
        if len(self._keys) == 0:
            return
        age = self._frame_count - self._last_seen
        stale_unconfirmed = (
            (self._hits < self.cfg.min_voxel_hits)
            & (age > self.cfg.unconfirmed_ttl_frames)
        )
        keep = (self._hits > 0) & (~stale_unconfirmed)
        if not np.all(keep):
            self._filter_table(keep)

    def _filter_table(self, keep: np.ndarray) -> None:
        self._keys = self._keys[keep]
        self._xyz = self._xyz[keep]
        self._rgb = self._rgb[keep]
        self._hits = self._hits[keep]
        self._last_seen = self._last_seen[keep]

    def _denoise(self) -> None:
        """
        Periodic global Statistical Outlier Removal on confirmed voxels.
        Points whose mean distance to k-neighbours exceeds
        (global_mean + std_ratio * global_std) are removed from the voxel map.
        """
        confirmed_idx = np.flatnonzero(self._confirmed_mask())
        k = int(self.cfg.sor_nb_neighbors)
        if len(confirmed_idx) <= k + 1:
            return

        pts = self._xyz[confirmed_idx]
        if o3d is not None:
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(pts)
            _, inlier_ind = pcd.remove_statistical_outlier(
                nb_neighbors=k,
                std_ratio=float(self.cfg.sor_std_ratio),
            )
            inlier_local = np.asarray(inlier_ind, dtype=np.intp)
        else:
            tree = cKDTree(pts)
            dists, _ = tree.query(pts, k=k + 1)
            mean_d = dists[:, 1:].mean(axis=1)
            thresh = mean_d.mean() + float(self.cfg.sor_std_ratio) * mean_d.std()
            inlier_local = np.flatnonzero(mean_d <= thresh)

        if len(inlier_local) < len(confirmed_idx):
            keep = np.ones(len(self._keys), dtype=bool)
            keep[confirmed_idx] = False
            keep[confirmed_idx[inlier_local]] = True
            self._filter_table(keep)
