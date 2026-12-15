"""
visualizers.py — High-FPS unified RViz-style 3D interactive visualizer (3D point cloud +
2-triangle GPU-textured 2D costmap + persistent in-place robot/path/goal actors +
ray-cast click-to-set-goal), plus standalone PointCloudVisualizer and CostmapVisualizer.
"""

from __future__ import annotations

import math
import os
import threading
import time
from typing import Any, Callable, Optional

import matplotlib
if not os.environ.get("DISPLAY"):
    matplotlib.use("Agg")
else:
    for _backend in ("TkAgg", "QtAgg"):
        try:
            matplotlib.use(_backend)
            break
        except Exception:
            pass

import matplotlib.colors as mcolors
import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
import numpy as np

try:
    import open3d as o3d
except ImportError:
    o3d = None  # type: ignore[assignment]

try:
    import pyvista as pv
except ImportError:
    pv = None  # type: ignore[assignment]

try:
    from .alexblox import CELL_FREE, CELL_OCCUPIED, CELL_UNKNOWN, AlexBlox
    from .config import CostmapConfig
    from .controller import ControlCommand
    from .planner import PlanResult
except ImportError:
    from alexblox import CELL_FREE, CELL_OCCUPIED, CELL_UNKNOWN, AlexBlox
    from config import CostmapConfig
    from controller import ControlCommand
    from planner import PlanResult


GoalCallback = Callable[[float, float], None]

_MAX_DISPLAY_POINTS = 5_000


def _extract_points_and_colors(
    cloud_source: Any,
    fallback_colors: Optional[np.ndarray] = None,
    max_points: int = _MAX_DISPLAY_POINTS,
) -> tuple[np.ndarray, np.ndarray]:
    """Extract (N, 3) points & colours from Open3D PointCloud or ndarray, strided for fast GPU upload."""
    if cloud_source is None:
        return np.empty((0, 3), dtype=np.float32), np.empty((0, 3), dtype=np.float32)
    if hasattr(cloud_source, "points"):
        pts = np.asarray(cloud_source.points)
        cols = (
            np.asarray(cloud_source.colors)
            if (hasattr(cloud_source, "has_colors") and cloud_source.has_colors())
            else None
        )
    else:
        pts = np.asarray(cloud_source)
        cols = np.asarray(fallback_colors) if fallback_colors is not None else None

    n = len(pts)
    if n == 0:
        return np.empty((0, 3), dtype=np.float32), np.empty((0, 3), dtype=np.float32)

    stride = max(1, n // max_points) if max_points > 0 else 1
    pts_out = np.ascontiguousarray(pts[::stride], dtype=np.float32)
    if cols is not None and len(cols) == n:
        cols_out = np.ascontiguousarray(cols[::stride], dtype=np.float32)
    else:
        cols_out = np.full((len(pts_out), 3), 0.85, dtype=np.float32)
    return pts_out, cols_out


class RvizVisualizer:
    """
    60-FPS unified RViz-style interactive 3D viewer:
      - 2-triangle GPU-textured ground plane for Costmap / Occupancy+Crater / SDF (press 'M')
      - Persistent 3D point cloud actor updated only when cloud_seq increments (press 'P')
      - Hardware-matrix-transformed 3D Robot chassis, safety ring, heading arrow, and carrot
      - Persistent Planned Path polyline & 3D Goal Beacon updated only when plan_seq changes
      - Direct 60 Hz X11 event pumping (bypasses PyVista StillUpdateRate=0.0001 freeze!)
      - Ray-plane Click-to-Set-Goal:
          * Right-Click anywhere on the costmap, OR
          * Press 'G' (or click top-left 2D Nav Goal button) + Left-Click
          * Press 'C' to clear goal | 'T' for 2D Top-Down / 3D Orbit | 'F' to focus robot
    """

    _MAP_MODES = ("cost", "occupancy", "sdf", "off")

    def __init__(
        self,
        cfg: CostmapConfig,
        on_goal_selected: Optional[GoalCallback] = None,
        on_goal_cleared: Optional[Callable[[], None]] = None,
    ) -> None:
        self.cfg = cfg
        self._on_goal_selected = on_goal_selected
        self._on_goal_cleared = on_goal_cleared

        self._lock = threading.Lock()
        self._alive = True
        self._init_failed = False
        self._ready_evt = threading.Event()

        # Sequence-gated payloads so pose ticks never copy 100k points or 400x400 grids
        self._pushed_cloud_seq: int = -1
        self._cloud_pts: np.ndarray = np.empty((0, 3), dtype=np.float32)
        self._cloud_rgb_u8: np.ndarray = np.empty((0, 3), dtype=np.uint8)

        self._pushed_costmap_seq: int = -1
        self._occ_snap: Optional[np.ndarray] = None
        self._crater_snap: Optional[np.ndarray] = None
        self._sdf_snap: Optional[np.ndarray] = None
        self._cost_snap: Optional[np.ndarray] = None
        self._ground_z: float = 0.0

        self._pushed_plan_seq: int = -1
        self._waypoints_snap: Optional[np.ndarray] = None
        self._raw_path_snap: Optional[np.ndarray] = None
        self._plan_status: str = "Right-click costmap to set goal"
        self._plan_ok: bool = True
        self._path_len_m: float = 0.0
        self._plan_ms: float = 0.0

        self._robot_pos: np.ndarray = np.zeros(3, dtype=np.float64)
        self._robot_heading: float = 0.0
        self._target_heading: Optional[float] = None
        self._goal_xy: Optional[tuple[float, float]] = None
        self._cmd_snap: Optional[ControlCommand] = None
        self._nav_state: str = "IDLE"
        self._nav_reason: str = "Ready"
        self._tag_locked: bool = False
        self._tag_board_T: Optional[np.ndarray] = None
        self._zig_connected: bool = False
        self._frame_count: int = 0
        self._pose_dirty: bool = False
        self._ui_dirty: bool = True

        # Interactive picking & camera flags
        self._pending_goal: Optional[tuple[float, float]] = None
        self._goal_clear_requested: bool = False
        self._clicked_goal_preview: Optional[tuple[float, float]] = None
        self._goal_pick_mode: bool = False
        self._map_mode_idx: int = 0
        self._show_point_cloud: bool = True
        self._top_down_ortho: bool = False
        self._plane_z: float = -0.02
        self._rpress_pos: Optional[tuple[int, int]] = None

        # Pre-baked 256-entry uint8 colormaps for sub-millisecond LUT indexing (zero float64 overhead!)
        lut_x = np.linspace(0.0, 1.0, 256)
        self._cost_lut = (plt.get_cmap("RdYlGn_r")(lut_x)[:, :3] * 255.0).astype(np.uint8)
        self._sdf_lut = (plt.get_cmap("plasma")(lut_x)[:, :3] * 255.0).astype(np.uint8)

        self._thread = threading.Thread(target=self._render_loop, daemon=True)
        self._thread.start()
        self._ready_evt.wait(timeout=4.0)

    @property
    def is_alive(self) -> bool:
        return self._alive and (not self._init_failed)

    def pop_pending_goal(self) -> Optional[tuple[float, float]]:
        with self._lock:
            goal = self._pending_goal
            self._pending_goal = None
            return goal

    def pop_goal_cleared(self) -> bool:
        with self._lock:
            flag = self._goal_clear_requested
            self._goal_clear_requested = False
            return flag

    def push(
        self,
        cloud_source: Any,
        costmap: AlexBlox,
        robot_pos: np.ndarray,
        robot_heading: float,
        plan_result: Optional[PlanResult] = None,
        control_cmd: Optional[ControlCommand] = None,
        goal_xy: Optional[tuple[float, float]] = None,
        cloud_colors: Optional[np.ndarray] = None,
        frame_count: int = 0,
        cloud_seq: int = 1,
        costmap_seq: int = 1,
        plan_seq: int = 0,
        nav_state: str = "",
        nav_reason: str = "",
        tag_locked: bool = False,
        tag_board_T: Optional[np.ndarray] = None,
        zig_connected: bool = False,
        target_heading_rad: Optional[float] = None,
    ) -> None:
        """
        Sequence-aware non-blocking state handoff.
        Heavy arrays (point cloud & costmap grids) are only copied when their sequence ID advances!
        """
        if not self._alive:
            return

        need_cloud = self._show_point_cloud and (cloud_seq != self._pushed_cloud_seq)
        need_cm = costmap_seq != self._pushed_costmap_seq
        need_plan = plan_seq != self._pushed_plan_seq

        new_pts = None
        new_rgb_u8 = None
        if need_cloud:
            pts, cols = _extract_points_and_colors(cloud_source, fallback_colors=cloud_colors)
            new_pts = pts
            new_rgb_u8 = (np.clip(cols, 0.0, 1.0) * 255.0).astype(np.uint8)

        new_occ = new_crater = new_sdf = new_cost = None
        new_gz = self._ground_z
        if need_cm:
            new_occ = costmap.occupancy.copy()
            new_crater = costmap.crater_mask.copy()
            new_sdf = costmap.sdf.astype(np.float32, copy=True)
            new_cost = costmap.cost.astype(np.float32, copy=True)
            obs_g = costmap.ground_elevation
            gz = float(np.nanmedian(obs_g)) if obs_g.size > 0 else 0.0
            new_gz = gz if math.isfinite(gz) else 0.0

        with self._lock:
            if need_cloud and new_pts is not None and new_rgb_u8 is not None:
                self._cloud_pts = new_pts
                self._cloud_rgb_u8 = new_rgb_u8
                self._pushed_cloud_seq = cloud_seq

            if need_cm and new_occ is not None:
                self._occ_snap = new_occ
                self._crater_snap = new_crater
                self._sdf_snap = new_sdf
                self._cost_snap = new_cost
                self._ground_z = new_gz
                self._pushed_costmap_seq = costmap_seq

            if need_plan:
                self._waypoints_snap = (
                    plan_result.waypoints_world.copy()
                    if (plan_result is not None and len(plan_result.waypoints_world) > 0)
                    else None
                )
                self._raw_path_snap = (
                    plan_result.raw_path_world.copy()
                    if (plan_result is not None and len(plan_result.raw_path_world) > 0)
                    else None
                )
                self._plan_status = plan_result.status if plan_result is not None else "Right-click costmap to set goal"
                self._plan_ok = plan_result.success if plan_result is not None else True
                self._path_len_m = plan_result.path_length_m if plan_result is not None else 0.0
                self._plan_ms = plan_result.plan_time_ms if plan_result is not None else 0.0
                self._pushed_plan_seq = plan_seq

            if goal_xy is not None:
                self._clicked_goal_preview = (float(goal_xy[0]), float(goal_xy[1]))
            elif plan_result is None:
                self._clicked_goal_preview = None

            self._robot_pos = np.asarray(robot_pos, dtype=np.float64).copy()
            self._robot_heading = float(robot_heading)
            self._target_heading = float(target_heading_rad) if target_heading_rad is not None else None
            self._goal_xy = goal_xy
            self._cmd_snap = control_cmd
            if nav_state:
                self._nav_state = str(nav_state)
            if nav_reason:
                self._nav_reason = str(nav_reason)
            self._tag_locked = bool(tag_locked)
            self._tag_board_T = tag_board_T.copy() if tag_board_T is not None else None
            self._zig_connected = bool(zig_connected)
            self._frame_count = int(frame_count)
            self._pose_dirty = True

    def close(self) -> None:
        self._alive = False

    # ------------------------------------------------------------------ #
    #  Fast LUT Colorization & Ray-Plane Picking                         #
    # ------------------------------------------------------------------ #

    def _emit_goal(self, gx: float, gy: float) -> None:
        with self._lock:
            self._pending_goal = (gx, gy)
            self._clicked_goal_preview = (gx, gy)
            self._ui_dirty = True
        print(f"[RViz] Goal selected at world ({gx:.2f} m, {gy:.2f} m)")
        if self._on_goal_selected is not None:
            try:
                self._on_goal_selected(gx, gy)
            except Exception as exc:
                print(f"[RViz] Goal callback error: {exc}")

    def _emit_clear_goal(self) -> None:
        with self._lock:
            self._pending_goal = None
            self._clicked_goal_preview = None
            self._goal_clear_requested = True
            self._ui_dirty = True
        print("[RViz] Active goal cleared")
        if self._on_goal_cleared is not None:
            try:
                self._on_goal_cleared()
            except Exception as exc:
                print(f"[RViz] Clear-goal callback error: {exc}")

    def _screen_to_costmap_xy(self, pl: Any, px: int, py: int) -> Optional[tuple[float, float]]:
        ren = pl.renderer
        ren.SetDisplayPoint(float(px), float(py), 0.0)
        ren.DisplayToWorld()
        wp0 = ren.GetWorldPoint()

        ren.SetDisplayPoint(float(px), float(py), 1.0)
        ren.DisplayToWorld()
        wp1 = ren.GetWorldPoint()

        if abs(wp0[3]) < 1e-9 or abs(wp1[3]) < 1e-9:
            return None

        p0 = np.array(wp0[:3], dtype=np.float64) / wp0[3]
        p1 = np.array(wp1[:3], dtype=np.float64) / wp1[3]
        ray = p1 - p0
        if abs(ray[2]) < 1e-8:
            return None

        t = (self._plane_z - p0[2]) / ray[2]
        if t < 0.0:
            return None

        hx = float(p0[0] + t * ray[0])
        hy = float(p0[1] + t * ray[1])

        x_min = self.cfg.map_origin_x_m
        x_max = x_min + self.cfg.map_width_m
        y_min = self.cfg.map_origin_y_m
        y_max = y_min + self.cfg.map_height_m
        if x_min <= hx <= x_max and y_min <= hy <= y_max:
            return (hx, hy)
        return None

    def _build_costmap_rgb_texture(
        self,
        mode: str,
        occ: np.ndarray,
        crater_mask: np.ndarray,
        sdf: np.ndarray,
        cost: np.ndarray,
    ) -> Any:
        """
        Convert 2D map grids into a crisp opaque (rows, cols, 3) uint8 RGB GPU texture
        in < 0.8 ms using integer 256-entry LUT indexing (zero translucent triangle overhead!).
        """
        rows, cols = occ.shape
        unk = occ == CELL_UNKNOWN
        obs = (occ == CELL_OCCUPIED) & (~crater_mask)

        if mode == "occupancy":
            rgb = np.empty((rows, cols, 3), dtype=np.uint8)
            rgb[:] = [188, 200, 214]       # Free ground
            rgb[unk] = [34, 37, 48]        # Unobserved dark RViz slate
            rgb[obs] = [239, 35, 60]       # Positive obstacle / boulder
            rgb[crater_mask] = [157, 78, 221]  # Negative-Z crater
        elif mode == "sdf":
            idx = np.clip((sdf * (255.0 / max(self.cfg.sdf_truncation_m, 1e-6))), 0, 255).astype(np.uint8)
            rgb = self._sdf_lut[idx]
            rgb[unk] = (rgb[unk].astype(np.uint16) * 35 // 100).astype(np.uint8)
        else:  # "cost"
            idx = np.clip(cost * 255.0, 0, 255).astype(np.uint8)
            mapped = self._cost_lut[idx].astype(np.uint16)
            # Blend free space subtly with dark slate (#1b1d24 = [27, 29, 36]) so 3D point cloud pops
            bg = np.array([27, 29, 36], dtype=np.uint16)
            rgb = ((mapped * 68 + bg * 32) // 100).astype(np.uint8)
            rgb[unk] = [34, 37, 48]
            rgb[obs] = [239, 35, 60]
            rgb[crater_mask] = [157, 78, 221]

        tex = pv.numpy_to_texture(np.ascontiguousarray(np.flipud(rgb)))
        tex.interpolate = False
        return tex

    @staticmethod
    def _build_reference_grid(cfg: CostmapConfig, z_level: float) -> Any:
        x0 = math.floor(cfg.map_origin_x_m)
        x1 = math.ceil(cfg.map_origin_x_m + cfg.map_width_m)
        y0 = math.floor(cfg.map_origin_y_m)
        y1 = math.ceil(cfg.map_origin_y_m + cfg.map_height_m)

        xs = np.arange(x0, x1 + 1e-6, 1.0)
        ys = np.arange(y0, y1 + 1e-6, 1.0)

        pts = []
        lines = []
        idx = 0
        for x in xs:
            pts.append([x, y0, z_level])
            pts.append([x, y1, z_level])
            lines.extend([2, idx, idx + 1])
            idx += 2
        for y in ys:
            pts.append([x0, y, z_level])
            pts.append([x1, y, z_level])
            lines.extend([2, idx, idx + 1])
            idx += 2

        poly = pv.PolyData(np.asarray(pts, dtype=np.float32))
        poly.lines = np.asarray(lines, dtype=np.intp)
        return poly

    @staticmethod
    def _update_polyline_inplace(mesh: Any, xy: np.ndarray, z_level: float) -> None:
        pts3 = np.column_stack([
            xy[:, 0],
            xy[:, 1],
            np.full(len(xy), z_level, dtype=np.float32),
        ]).astype(np.float32, copy=False)
        n = len(pts3)
        conn = np.empty(n + 1, dtype=np.intp)
        conn[0] = n
        conn[1:] = np.arange(n, dtype=np.intp)
        mesh.points = pts3
        mesh.lines = conn
        mesh.Modified()

    @staticmethod
    def _make_circle_local(radius: float, n_seg: int = 48) -> Any:
        angles = np.linspace(0.0, 2.0 * math.pi, n_seg + 1)
        pts3 = np.column_stack([
            radius * np.cos(angles),
            radius * np.sin(angles),
            np.zeros(n_seg + 1),
        ]).astype(np.float32)
        poly = pv.PolyData(pts3)
        conn = np.empty(n_seg + 2, dtype=np.intp)
        conn[0] = n_seg + 1
        conn[1:] = np.arange(n_seg + 1, dtype=np.intp)
        poly.lines = conn
        return poly

    # ------------------------------------------------------------------ #
    #  60-FPS Persistent-Actor Render Loop                               #
    # ------------------------------------------------------------------ #

    def _render_loop(self) -> None:
        if pv is None or (not os.environ.get("DISPLAY")):
            print("[RvizVisualizer] PyVista or DISPLAY unavailable; 3D RViz window disabled.")
            self._init_failed = True
            self._alive = False
            self._ready_evt.set()
            return

        try:
            pl = pv.Plotter(
                window_size=(1440, 900),
                title="Lunabotics RViz — 3D PointCloud + Costmap + Path Planner",
            )
            pl.set_background("#1b1d24", top="#121318")
            pl.show_axes()

            # 1. 2-Triangle GPU-Textured Costmap Ground Plane (replaces 160,000-cell ImageData!)
            cx = self.cfg.map_origin_x_m + 0.5 * self.cfg.map_width_m
            cy = self.cfg.map_origin_y_m + 0.5 * self.cfg.map_height_m
            costmap_plane = pv.Plane(
                center=(cx, cy, 0.0),
                direction=(0.0, 0.0, 1.0),
                i_size=self.cfg.map_width_m,
                j_size=self.cfg.map_height_m,
                i_resolution=1,
                j_resolution=1,
            )
            init_tex = pv.numpy_to_texture(np.full((16, 16, 3), [34, 37, 48], dtype=np.uint8))
            init_tex.interpolate = False
            costmap_actor = pl.add_mesh(
                costmap_plane,
                texture=init_tex,
                lighting=False,
                pickable=True,
                reset_camera=False,
            )
            costmap_actor.SetPosition(0.0, 0.0, self._plane_z)

            # 2. Wireframe 1m RViz reference grid + XYZ origin axes
            ref_grid_mesh = self._build_reference_grid(self.cfg, 0.0)
            ref_grid_actor = pl.add_mesh(
                ref_grid_mesh,
                color="#3e445e",
                line_width=1,
                lighting=False,
                pickable=False,
                reset_camera=False,
            )
            ref_grid_actor.SetPosition(0.0, 0.0, self._plane_z + 0.003)

            for axis_vec, axis_col in (
                ((0.7, 0.0, 0.0), "#ff4d4d"),
                ((0.0, 0.7, 0.0), "#38d39f"),
                ((0.0, 0.0, 0.7), "#4da6ff"),
            ):
                pl.add_mesh(
                    pv.Arrow(start=(0.0, 0.0, 0.0), direction=axis_vec, scale=0.7),
                    color=axis_col,
                    pickable=False,
                    reset_camera=False,
                )

            # 3. Persistent 3D Point Cloud Actor
            cloud_mesh = pv.PolyData(np.zeros((1, 3), dtype=np.float32))
            cloud_mesh.point_data["RGB"] = np.array([[200, 200, 200]], dtype=np.uint8)
            cloud_actor = pl.add_mesh(
                cloud_mesh,
                scalars="RGB",
                rgb=True,
                point_size=8.0,
                render_points_as_spheres=False,
                lighting=False,
                pickable=False,
                reset_camera=False,
            )
            cloud_actor.SetVisibility(0)

            # 4. Persistent Robot Chassis, Safety Ring, and Heading Arrow (moved via GPU matrix!)
            L, W, H = self.cfg.robot_length_m, self.cfg.robot_width_m, self.cfg.robot_height_m
            robot_box_mesh = pv.Box(bounds=(-0.5 * L, 0.5 * L, -0.5 * W, 0.5 * W, 0.0, H))
            robot_box_actor = pl.add_mesh(
                robot_box_mesh,
                color="#0096c7",
                show_edges=True,
                edge_color="#90e0ef",
                pickable=False,
                reset_camera=False,
            )

            clear_rad = self.cfg.robot_footprint_radius_m + self.cfg.planner_safety_margin_m
            robot_ring_mesh = self._make_circle_local(clear_rad)
            robot_ring_actor = pl.add_mesh(
                robot_ring_mesh,
                color="#00f5d4",
                line_width=2.5,
                lighting=False,
                pickable=False,
                reset_camera=False,
            )

            arrow_scale = max(0.55, L * 1.25)
            robot_arrow_mesh = pv.Arrow(start=(0.0, 0.0, 0.0), direction=(1.0, 0.0, 0.0), scale=arrow_scale)
            robot_arrow_actor = pl.add_mesh(
                robot_arrow_mesh,
                color="#fee440",
                pickable=False,
                reset_camera=False,
            )

            # Commanded Zig target-heading arrow (neon green-cyan, slightly longer & above robot)
            zig_arrow_mesh = pv.Arrow(start=(0.0, 0.0, 0.0), direction=(1.0, 0.0, 0.0), scale=arrow_scale * 1.25)
            zig_arrow_actor = pl.add_mesh(
                zig_arrow_mesh,
                color="#00f59b",
                pickable=False,
                reset_camera=False,
            )
            zig_arrow_actor.SetVisibility(0)

            # 5. Persistent Planned Path & Raw A* Polylines
            raw_path_mesh = pv.PolyData(np.array([[0.0, 0.0, 0.0], [0.01, 0.0, 0.0]], dtype=np.float32))
            raw_path_mesh.lines = np.array([2, 0, 1], dtype=np.intp)
            raw_path_actor = pl.add_mesh(
                raw_path_mesh,
                color="#8ecae6",
                line_width=2,
                lighting=False,
                pickable=False,
                reset_camera=False,
            )
            raw_path_actor.SetVisibility(0)

            smooth_path_mesh = pv.PolyData(np.array([[0.0, 0.0, 0.0], [0.01, 0.0, 0.0]], dtype=np.float32))
            smooth_path_mesh.lines = np.array([2, 0, 1], dtype=np.intp)
            smooth_path_actor = pl.add_mesh(
                smooth_path_mesh,
                color="#00f59b",
                line_width=5,
                lighting=False,
                pickable=False,
                reset_camera=False,
            )
            smooth_path_actor.SetVisibility(0)

            waypoints_mesh = pv.PolyData(np.zeros((1, 3), dtype=np.float32))
            waypoints_actor = pl.add_mesh(
                waypoints_mesh,
                color="#ffffff",
                point_size=6,
                render_points_as_spheres=False,
                lighting=False,
                pickable=False,
                reset_camera=False,
            )
            waypoints_actor.SetVisibility(0)

            # 6. Persistent Pure-Pursuit Lookahead Carrot & Tether
            carrot_mesh = pv.Sphere(radius=0.08, center=(0.0, 0.0, 0.0), theta_resolution=16, phi_resolution=16)
            carrot_actor = pl.add_mesh(carrot_mesh, color="#ff007f", pickable=False, reset_camera=False)
            carrot_actor.SetVisibility(0)

            carrot_line_mesh = pv.PolyData(np.array([[0.0, 0.0, 0.0], [0.1, 0.0, 0.0]], dtype=np.float32))
            carrot_line_mesh.lines = np.array([2, 0, 1], dtype=np.intp)
            carrot_line_actor = pl.add_mesh(
                carrot_line_mesh,
                color="#ff007f",
                line_width=2,
                lighting=False,
                pickable=False,
                reset_camera=False,
            )
            carrot_line_actor.SetVisibility(0)

            # 7. Persistent 3D Goal Beacon (Pole + Sphere + Tolerance Ring)
            pole_h = 0.70
            goal_pole_mesh = pv.Cylinder(
                center=(0.0, 0.0, 0.5 * pole_h),
                direction=(0.0, 0.0, 1.0),
                radius=0.03,
                height=pole_h,
                resolution=16,
            )
            goal_head_mesh = pv.Sphere(radius=0.10, center=(0.0, 0.0, pole_h), theta_resolution=16, phi_resolution=16)
            goal_ring_mesh = self._make_circle_local(max(0.15, self.cfg.goal_tolerance_m))

            goal_pole_actor = pl.add_mesh(goal_pole_mesh, color="#ffd166", pickable=False, reset_camera=False)
            goal_head_actor = pl.add_mesh(goal_head_mesh, color="#ffd166", pickable=False, reset_camera=False)
            goal_ring_actor = pl.add_mesh(
                goal_ring_mesh, color="#ffd166", line_width=3, lighting=False, pickable=False, reset_camera=False
            )
            goal_pole_actor.SetVisibility(0)
            goal_head_actor.SetVisibility(0)
            goal_ring_actor.SetVisibility(0)

            # 7b. Persistent 3D AprilTag Board Marker (plaque + +X normal arrow into arena)
            tag_plaque_mesh = pv.Box(bounds=(-0.015, 0.015, -0.35, 0.35, -0.14, 0.14))
            tag_plaque_actor = pl.add_mesh(
                tag_plaque_mesh,
                color="#f8f9fa",
                show_edges=True,
                edge_color="#ff9f1c",
                pickable=False,
                reset_camera=False,
            )
            tag_arrow_mesh = pv.Arrow(start=(0.0, 0.0, 0.0), direction=(1.0, 0.0, 0.0), scale=0.65)
            tag_arrow_actor = pl.add_mesh(
                tag_arrow_mesh,
                color="#ff9f1c",
                pickable=False,
                reset_camera=False,
            )
            tag_plaque_actor.SetVisibility(0)
            tag_arrow_actor.SetVisibility(0)

            # 8. Persistent HUD Text Actor (mutated via SetInput() — zero font texture rebuilds!)
            hud_actor = pl.add_text(
                "Initializing Lunabotics RViz...",
                position="upper_right",
                font_size=9,
                color="#edf2f4",
                name="rviz_hud",
            )
            pl.add_text(
                "[Right-Click] or [G + Left-Click]: Set Goal   |   [C]: Clear Goal   |   "
                "[M]: Cycle Map (Cost/Occ/SDF)   |   [T]: Top-Down / 3D   |   [P]: PointCloud   |   [F]: Focus Robot",
                position="lower_left",
                font_size=8,
                color="#b8c1ec",
                name="controls_bar",
            )

            goal_checkbox_widget = None

            def _toggle_goal_mode(flag: Optional[bool] = None) -> None:
                self._goal_pick_mode = (not self._goal_pick_mode) if flag is None else bool(flag)
                with self._lock:
                    self._ui_dirty = True

            def _cycle_map_mode() -> None:
                self._map_mode_idx = (self._map_mode_idx + 1) % len(self._MAP_MODES)
                with self._lock:
                    self._ui_dirty = True

            def _toggle_cloud() -> None:
                self._show_point_cloud = not self._show_point_cloud
                with self._lock:
                    self._ui_dirty = True

            def _toggle_top_down() -> None:
                self._top_down_ortho = not self._top_down_ortho
                if self._top_down_ortho:
                    pl.view_xy()
                    pl.enable_parallel_projection()
                else:
                    pl.disable_parallel_projection()
                    pl.camera.elevation = -35.0
                with self._lock:
                    self._ui_dirty = True

            def _focus_robot() -> None:
                with self._lock:
                    rx_f, ry_f = float(self._robot_pos[0]), float(self._robot_pos[1])
                pl.camera.focal_point = (rx_f, ry_f, float(self._plane_z))
                with self._lock:
                    self._ui_dirty = True

            pl.add_key_event("g", lambda: _toggle_goal_mode())
            pl.add_key_event("c", self._emit_clear_goal)
            pl.add_key_event("m", _cycle_map_mode)
            pl.add_key_event("p", _toggle_cloud)
            pl.add_key_event("t", _toggle_top_down)
            pl.add_key_event("f", _focus_robot)

            try:
                goal_checkbox_widget = pl.add_checkbox_button_widget(
                    callback=_toggle_goal_mode,
                    value=False,
                    position=(16.0, 845.0),
                    size=26,
                    border_size=2,
                    color_on="#00f5d4",
                    color_off="#2b2d42",
                    background_color="#1b1d24",
                )
                pl.add_text(
                    "2D Nav Goal (G)",
                    position=(50, 848),
                    font_size=9,
                    color="#00f5d4",
                    name="goal_btn_label",
                )
            except Exception:
                pass

            pl.show(auto_close=False, interactive_update=True)

            pl.camera.position = (-6.5, -6.5, 7.5)
            pl.camera.focal_point = (0.5, 0.0, 0.0)
            pl.camera.up = (0.0, 0.0, 1.0)

            iren = getattr(pl.iren, "interactor", pl.iren)
            # CRITICAL FIX for PyVista 0.49+: prevent VTK StillUpdateRate=0.0001 from starving ProcessEvents!
            try:
                iren.SetStillUpdateRate(60.0)
                iren.SetDesiredUpdateRate(60.0)
            except Exception:
                pass

            def _on_right_press(obj: Any, event: str) -> None:
                self._rpress_pos = obj.GetEventPosition()

            def _on_right_release(obj: Any, event: str) -> None:
                pos = obj.GetEventPosition()
                if self._rpress_pos is not None:
                    if math.hypot(pos[0] - self._rpress_pos[0], pos[1] - self._rpress_pos[1]) <= 6.0:
                        hit = self._screen_to_costmap_xy(pl, pos[0], pos[1])
                        if hit is not None:
                            self._emit_goal(hit[0], hit[1])
                self._rpress_pos = None

            def _on_left_press(obj: Any, event: str) -> None:
                if not self._goal_pick_mode:
                    return
                pos = obj.GetEventPosition()
                if pos[0] < 60 and pos[1] > (pl.window_size[1] - 80):
                    return
                hit = self._screen_to_costmap_xy(pl, pos[0], pos[1])
                if hit is not None:
                    self._goal_pick_mode = False
                    if goal_checkbox_widget is not None:
                        try:
                            goal_checkbox_widget.GetRepresentation().SetState(0)
                        except Exception:
                            pass
                    self._emit_goal(hit[0], hit[1])

            iren.AddObserver("RightButtonPressEvent", _on_right_press)
            iren.AddObserver("RightButtonReleaseEvent", _on_right_release)
            iren.AddObserver("LeftButtonPressEvent", _on_left_press, 1.0)

            self._ready_evt.set()
        except Exception as exc:
            print(f"[RvizVisualizer] Failed to initialize 3D RViz display: {exc}")
            self._init_failed = True
            self._alive = False
            self._ready_evt.set()
            return

        rendered_cloud_seq = -1
        rendered_costmap_seq = -1
        rendered_plan_seq = -1
        rendered_map_mode = -1
        rendered_show_cloud = True
        last_hud_time = 0.0
        n_display_pts = 0

        try:
            while self._alive and (not pl.render_window.GetInteractor().GetDone()):
                # 1. Always pump X11/OpenGL mouse & keyboard events directly at 60 Hz!
                pl.iren.process_events()

                # 2. Check which sequence counters actually advanced
                with self._lock:
                    cloud_changed = (self._pushed_cloud_seq != rendered_cloud_seq) and (self._pushed_cloud_seq >= 0)
                    cm_changed = (
                        (self._pushed_costmap_seq != rendered_costmap_seq)
                        or (self._map_mode_idx != rendered_map_mode)
                    ) and (self._pushed_costmap_seq >= 0)
                    plan_changed = (self._pushed_plan_seq != rendered_plan_seq) and (self._pushed_plan_seq >= 0)
                    cloud_vis_changed = self._show_point_cloud != rendered_show_cloud
                    pose_changed = self._pose_dirty
                    ui_changed = self._ui_dirty

                    need_render = cloud_changed or cm_changed or plan_changed or cloud_vis_changed or pose_changed or ui_changed

                    if need_render:
                        pts = self._cloud_pts if cloud_changed else None
                        rgb_u8 = self._cloud_rgb_u8 if cloud_changed else None
                        c_seq = self._pushed_cloud_seq

                        occ = self._occ_snap if cm_changed else None
                        crater = self._crater_snap if cm_changed else None
                        sdf = self._sdf_snap if cm_changed else None
                        cost = self._cost_snap if cm_changed else None
                        cm_seq = self._pushed_costmap_seq
                        ground_z = self._ground_z

                        waypoints = self._waypoints_snap if plan_changed else None
                        raw_path = self._raw_path_snap if plan_changed else None
                        p_seq = self._pushed_plan_seq
                        plan_ok = self._plan_ok
                        plan_status = self._plan_status
                        path_len_m = self._path_len_m
                        plan_ms = self._plan_ms

                        rpos = self._robot_pos.copy()
                        yaw = self._robot_heading
                        target_hdg = self._target_heading
                        goal_xy = self._goal_xy if self._goal_xy is not None else self._clicked_goal_preview
                        cmd = self._cmd_snap
                        nav_state = self._nav_state
                        nav_reason = self._nav_reason
                        tag_locked = self._tag_locked
                        tag_T = self._tag_board_T.copy() if self._tag_board_T is not None else None
                        zig_connected = self._zig_connected
                        f_count = self._frame_count
                        map_mode_i = self._map_mode_idx
                        show_cloud = self._show_point_cloud

                        self._pose_dirty = False
                        self._ui_dirty = False

                if need_render:
                    new_plane_z = ground_z - 0.02
                    if abs(new_plane_z - self._plane_z) > 1e-3:
                        self._plane_z = new_plane_z
                        costmap_actor.SetPosition(0.0, 0.0, self._plane_z)
                        ref_grid_actor.SetPosition(0.0, 0.0, self._plane_z + 0.003)

                    # A. Update 2-triangle GPU costmap texture ONLY when costmap_seq or mode changed
                    map_mode = self._MAP_MODES[map_mode_i]
                    if cm_changed and occ is not None:
                        if map_mode == "off":
                            costmap_actor.SetVisibility(0)
                        else:
                            costmap_actor.SetVisibility(1)
                            costmap_actor.texture = self._build_costmap_rgb_texture(
                                map_mode, occ, crater, sdf, cost
                            )
                        rendered_costmap_seq = cm_seq
                        rendered_map_mode = map_mode_i
                    elif map_mode == "off":
                        costmap_actor.SetVisibility(0)

                    # B. Update 3D point cloud ONLY when cloud_seq changed
                    if cloud_changed and pts is not None and rgb_u8 is not None:
                        n_display_pts = len(pts)
                        if n_display_pts > 0:
                            verts = np.empty(n_display_pts + 1, dtype=np.intp)
                            verts[0] = n_display_pts
                            verts[1:] = np.arange(n_display_pts, dtype=np.intp)
                            cloud_mesh.points = pts
                            cloud_mesh.verts = verts
                            cloud_mesh.point_data["RGB"] = rgb_u8
                            cloud_mesh.Modified()
                        rendered_cloud_seq = c_seq

                    rendered_show_cloud = show_cloud
                    cloud_actor.SetVisibility(1 if (show_cloud and n_display_pts > 0) else 0)

                    # C. Update planned path polylines ONLY when plan_seq changed
                    if plan_changed:
                        if raw_path is not None and len(raw_path) >= 2:
                            self._update_polyline_inplace(raw_path_mesh, raw_path, ground_z + 0.028)
                            raw_path_actor.SetVisibility(1)
                        else:
                            raw_path_actor.SetVisibility(0)

                        if waypoints is not None and len(waypoints) >= 2:
                            self._update_polyline_inplace(smooth_path_mesh, waypoints, ground_z + 0.045)
                            if plan_ok:
                                smooth_path_actor.GetProperty().SetColor(0.0, 0.96, 0.61)
                            else:
                                smooth_path_actor.GetProperty().SetColor(1.0, 0.35, 0.37)
                            smooth_path_actor.SetVisibility(1)

                            n_wp = len(waypoints)
                            wp_verts = np.empty(n_wp + 1, dtype=np.intp)
                            wp_verts[0] = n_wp
                            wp_verts[1:] = np.arange(n_wp, dtype=np.intp)
                            waypoints_mesh.points = np.column_stack([
                                waypoints[:, 0],
                                waypoints[:, 1],
                                np.full(n_wp, ground_z + 0.048),
                            ]).astype(np.float32)
                            waypoints_mesh.verts = wp_verts
                            waypoints_mesh.Modified()
                            waypoints_actor.SetVisibility(1)
                        else:
                            smooth_path_actor.SetVisibility(0)
                            waypoints_actor.SetVisibility(0)

                        rendered_plan_seq = p_seq

                    # D. Hardware GPU matrix updates for Robot, Carrot, and Goal (< 0.01 ms!)
                    rx, ry = float(rpos[0]), float(rpos[1])
                    yaw_deg = math.degrees(yaw)
                    robot_box_actor.SetPosition(rx, ry, ground_z)
                    robot_box_actor.SetOrientation(0.0, 0.0, yaw_deg)
                    robot_ring_actor.SetPosition(rx, ry, ground_z + 0.025)
                    robot_arrow_actor.SetPosition(rx, ry, ground_z + 0.5 * H)
                    robot_arrow_actor.SetOrientation(0.0, 0.0, yaw_deg)

                    if target_hdg is not None and nav_state not in ("IDLE", "DISABLED", "GOAL_REACHED"):
                        zig_arrow_actor.SetPosition(rx, ry, ground_z + H + 0.06)
                        zig_arrow_actor.SetOrientation(0.0, 0.0, math.degrees(target_hdg))
                        zig_arrow_actor.SetVisibility(1)
                    else:
                        zig_arrow_actor.SetVisibility(0)

                    if cmd is not None and cmd.lookahead_point is not None and (not cmd.at_goal) and cmd.mode != "IDLE":
                        lx, ly = cmd.lookahead_point
                        carrot_actor.SetPosition(lx, ly, ground_z + 0.08)
                        carrot_actor.SetVisibility(1)
                        carrot_line_mesh.points[0] = [rx, ry, ground_z + 0.07]
                        carrot_line_mesh.points[1] = [lx, ly, ground_z + 0.07]
                        carrot_line_mesh.Modified()
                        carrot_line_actor.SetVisibility(1)
                    else:
                        carrot_actor.SetVisibility(0)
                        carrot_line_actor.SetVisibility(0)

                    if goal_xy is not None:
                        gx, gy = float(goal_xy[0]), float(goal_xy[1])
                        g_rgb = (0.0, 0.96, 0.61) if (cmd is not None and cmd.at_goal) else (1.0, 0.82, 0.40)
                        for g_act, gz_off in (
                            (goal_pole_actor, ground_z),
                            (goal_head_actor, ground_z),
                            (goal_ring_actor, ground_z + 0.035),
                        ):
                            g_act.SetPosition(gx, gy, gz_off)
                            g_act.GetProperty().SetColor(*g_rgb)
                            g_act.SetVisibility(1)
                    else:
                        goal_pole_actor.SetVisibility(0)
                        goal_head_actor.SetVisibility(0)
                        goal_ring_actor.SetVisibility(0)

                    # D2. Update 3D AprilTag Board Marker when locked
                    if tag_T is not None:
                        tx, ty, tz = float(tag_T[0, 3]), float(tag_T[1, 3]), float(tag_T[2, 3])
                        tag_yaw_deg = math.degrees(math.atan2(float(tag_T[1, 0]), float(tag_T[0, 0])))
                        tag_plaque_actor.SetPosition(tx, ty, tz)
                        tag_plaque_actor.SetOrientation(0.0, 0.0, tag_yaw_deg)
                        tag_plaque_actor.SetVisibility(1)
                        tag_arrow_actor.SetPosition(tx, ty, tz)
                        tag_arrow_actor.SetOrientation(0.0, 0.0, tag_yaw_deg)
                        tag_arrow_actor.SetVisibility(1)
                    else:
                        tag_plaque_actor.SetVisibility(0)
                        tag_arrow_actor.SetVisibility(0)

                    # E. Update HUD text string in-place at most 10 Hz (or immediately on UI toggle)
                    now = time.perf_counter()
                    if ui_changed or plan_changed or (now - last_hud_time >= 0.10):
                        last_hud_time = now
                        goal_str = f"({goal_xy[0]:+.2f}, {goal_xy[1]:+.2f}) m" if goal_xy is not None else "None"
                        cmd_str = (
                            f"{cmd.mode} | v={cmd.linear_vel_mps:+.2f} m/s  w={cmd.angular_vel_radps:+.2f} rad/s "
                            f"(L={cmd.left_vel_mps:+.2f}, R={cmd.right_vel_mps:+.2f})  dist={cmd.dist_to_goal_m:.2f} m"
                            if cmd is not None
                            else "IDLE"
                        )
                        banner = (
                            ">>> CLICK COSTMAP TO SET GOAL <<<"
                            if self._goal_pick_mode
                            else f"{'Top-Down 2D' if self._top_down_ortho else '3D Orbit'} | Map:{map_mode.upper()} | Zig:{'ON' if zig_connected else 'OFF'}"
                        )
                        tag_str = "LOCKED" if tag_locked else "UNLOCKED"
                        zig_hdg_str = (
                            f"{math.degrees(target_hdg):+.1f} deg (err {math.degrees(cmd.heading_error_rad):+.1f})"
                            if (target_hdg is not None and cmd is not None)
                            else "N/A"
                        )
                        cmd_short = (
                            f"{cmd.mode} v={cmd.linear_vel_mps:+.2f} w={cmd.angular_vel_radps:+.2f} d={cmd.dist_to_goal_m:.2f}m"
                            if cmd is not None
                            else "IDLE"
                        )
                        hud_lines = (
                            f"{banner}\n"
                            f"State: {nav_state} ({nav_reason})\n"
                            f"Tag: {tag_str} | Frm: {f_count:05d} | Pts: {n_display_pts:,}\n"
                            f"Robot: ({rx:+.2f}, {ry:+.2f})m yaw={yaw_deg:+.1f} deg\n"
                            f"Zig->: {zig_hdg_str}\n"
                            f"Goal: {goal_str} | Path: {path_len_m:.2f}m\n"
                            f"Ctrl: {cmd_short}"
                        )
                        if hasattr(hud_actor, "set_text"):
                            hud_actor.set_text("upper_right", hud_lines)
                        elif hasattr(hud_actor, "SetText"):
                            hud_actor.SetText(3, hud_lines)
                        else:
                            hud_actor.SetInput(hud_lines)

                    pl.render()

                time.sleep(0.014)
        except Exception as exc:
            print(f"[RvizVisualizer] 3D render loop stopped: {exc}")
        finally:
            try:
                pl.close()
            except Exception:
                pass
            self._alive = False


class PointCloudVisualizer:
    """Standalone PyVista 3D live point cloud viewer."""

    def __init__(self, cfg: CostmapConfig) -> None:
        self.cfg = cfg
        self._lock = threading.Lock()
        self._pts: Optional[np.ndarray] = None
        self._cols: Optional[np.ndarray] = None
        self._robot_pos: Optional[np.ndarray] = None
        self._robot_heading: float = 0.0
        self._dirty = False
        self._alive = True

        self._thread = threading.Thread(target=self._render_loop, daemon=True)
        self._thread.start()

    def push(self, pcd: Any, robot_pos: np.ndarray, robot_heading: float) -> None:
        if not self._alive:
            return
        pts, cols = _extract_points_and_colors(pcd)
        with self._lock:
            self._pts = pts
            self._cols = cols
            self._robot_pos = robot_pos.copy()
            self._robot_heading = robot_heading
            self._dirty = True

    def close(self) -> None:
        self._alive = False

    def _render_loop(self) -> None:
        if pv is None:
            self._alive = False
            return
        try:
            pl = pv.Plotter(title="Lunabotics — Point Cloud (3-D)")
            pl.set_background("black")
            pl.show_axes()
            pl.show(auto_close=False, interactive_update=True)
            iren = getattr(pl.iren, "interactor", pl.iren)
            iren.SetStillUpdateRate(60.0)
            iren.SetDesiredUpdateRate(60.0)
        except Exception as e:
            print(f"[PointCloudVisualizer] Failed to initialize 3D display: {e}")
            self._alive = False
            return

        cloud_actor = None
        try:
            while self._alive and not pl.render_window.GetInteractor().GetDone():
                pl.iren.process_events()
                with self._lock:
                    dirty = self._dirty
                    pts = self._pts if dirty else None
                    cols = self._cols if dirty else None
                    self._dirty = False

                if dirty and pts is not None and len(pts) > 0:
                    cloud = pv.PolyData(pts)
                    cloud.point_data["RGB"] = (np.clip(cols, 0, 1) * 255).astype(np.uint8)
                    if cloud_actor is not None:
                        pl.remove_actor(cloud_actor, render=False)
                    cloud_actor = pl.add_mesh(cloud, scalars="RGB", rgb=True, point_size=3, render=False)
                    pl.render()

                time.sleep(0.02)
        except Exception as e:
            print(f"[PointCloudVisualizer] 3D display event error: {e}")
        finally:
            try:
                pl.close()
            except Exception:
                pass
            self._alive = False


class CostmapVisualizer:
    """Matplotlib 2D 4-panel costmap viewer + interactive click-to-set-goal."""

    _OCC_CMAP = mcolors.ListedColormap(["#2b2d42", "#edf2f4", "#ef233c", "#9d4edd"])

    _CMAPS = {
        "occupancy": _OCC_CMAP,
        "sdf": "plasma",
        "grad": "inferno",
        "cost": "RdYlGn_r",
    }

    def __init__(
        self,
        cfg: CostmapConfig,
        on_goal_selected: Optional[GoalCallback] = None,
    ) -> None:
        self.cfg = cfg
        self._on_goal_selected = on_goal_selected
        self._lock = threading.Lock()
        self._data: Optional[dict[str, Any]] = None
        self._pending_goal: Optional[tuple[float, float]] = None
        self._dirty = False
        self._alive = True

        self._thread = threading.Thread(target=self._render_loop, daemon=True)
        self._thread.start()

    def pop_pending_goal(self) -> Optional[tuple[float, float]]:
        with self._lock:
            g = self._pending_goal
            self._pending_goal = None
            return g

    def push(
        self,
        costmap: AlexBlox,
        robot_pos_world: np.ndarray,
        robot_heading: float,
        plan_result: Optional[PlanResult] = None,
        control_cmd: Optional[ControlCommand] = None,
        goal_xy: Optional[tuple[float, float]] = None,
    ) -> None:
        if not self._alive:
            return
        rx, ry = float(robot_pos_world[0]), float(robot_pos_world[1])
        row, col = costmap.world_to_cell(rx, ry)
        grad_mag = np.sqrt(costmap.gradient_x**2 + costmap.gradient_y**2)
        occ_vis = costmap.occupancy.astype(np.float32).copy()
        occ_vis[costmap.crater_mask] = 2.0

        waypoints = (
            plan_result.waypoints_world.copy()
            if (plan_result is not None and len(plan_result.waypoints_world) > 0)
            else None
        )
        raw_path = (
            plan_result.raw_path_world.copy()
            if (plan_result is not None and len(plan_result.raw_path_world) > 0)
            else None
        )
        carrot = control_cmd.lookahead_point if control_cmd is not None else None

        with self._lock:
            self._data = {
                "occupancy": occ_vis,
                "sdf": costmap.sdf.copy(),
                "grad_mag": grad_mag.copy(),
                "cost": costmap.cost.copy(),
                "grad_x": costmap.gradient_x.copy(),
                "grad_y": costmap.gradient_y.copy(),
                "robot_x": rx,
                "robot_y": ry,
                "robot_row": row,
                "robot_col": col,
                "robot_heading": robot_heading,
                "waypoints": waypoints,
                "raw_path": raw_path,
                "goal_xy": goal_xy,
                "carrot": carrot,
                "map_origin_x": costmap.cfg.map_origin_x_m,
                "map_origin_y": costmap.cfg.map_origin_y_m,
                "map_res": costmap.cfg.map_resolution_m,
                "sdf_max": costmap.cfg.sdf_truncation_m,
            }
            self._dirty = True

    def close(self) -> None:
        self._alive = False

    def _handle_mpl_click(self, event: Any, ax_list: list[Any], fig: Any) -> None:
        if event.inaxes not in ax_list or event.xdata is None or event.ydata is None:
            return
        toolbar = getattr(fig.canvas, "toolbar", None)
        if event.button == 1 and toolbar is not None and getattr(toolbar, "mode", ""):
            return
        gx, gy = float(event.xdata), float(event.ydata)
        with self._lock:
            self._pending_goal = (gx, gy)
        print(f"[CostmapVisualizer] Goal clicked at ({gx:.2f} m, {gy:.2f} m)")
        if self._on_goal_selected is not None:
            try:
                self._on_goal_selected(gx, gy)
            except Exception:
                pass

    def _render_loop(self) -> None:
        is_headless = False
        try:
            plt.ion()
            fig, axes = plt.subplots(2, 2, figsize=(13, 10), facecolor="#1a1a2e")
            if fig.canvas.manager is not None:
                fig.canvas.manager.set_window_title("Lunabotics — Costmap & Planner (Click to Set Goal)")
            fig.suptitle(
                "AlexBlox Costmap & Planned Path  [Click any panel to set goal]",
                color="white",
                fontsize=13,
                fontweight="bold",
            )

            titles = ["Occupancy & Craters", "SDF (m)", "∇SDF Magnitude", "Cost + Planned Path"]
            cmaps = [self._CMAPS[k] for k in ("occupancy", "sdf", "grad", "cost")]

            ax_list: list[plt.Axes] = [axes[0, 0], axes[0, 1], axes[1, 0], axes[1, 1]]
            imgs: list[plt.AxesImage] = []
            quiver_plots: list = [None] * 4
            overlay_artists: list = []

            for idx, (ax, title, cmap) in enumerate(zip(ax_list, titles, cmaps)):
                ax.set_facecolor("#0d0d1a")
                ax.set_title(title, color="white", fontsize=11)
                ax.tick_params(colors="gray", labelsize=7)
                for spine in ax.spines.values():
                    spine.set_edgecolor("#444")
                img = ax.imshow(
                    np.zeros((10, 10)),
                    cmap=cmap,
                    origin="lower",
                    interpolation="nearest",
                    aspect="auto",
                )
                imgs.append(img)
                cb = fig.colorbar(img, ax=ax, fraction=0.046, pad=0.04)
                if idx == 0:
                    img.set_clim(-1.5, 2.5)
                    cb.set_ticks([-1.0, 0.0, 1.0, 2.0])
                    cb.set_ticklabels(["Unk", "Free", "Obs", "Crater"])
                cb.ax.tick_params(colors="gray", labelsize=7)
                cb.outline.set_edgecolor("#444")

            fig.canvas.mpl_connect(
                "button_press_event",
                lambda ev: self._handle_mpl_click(ev, ax_list, fig),
            )
            fig.tight_layout(rect=(0, 0, 1, 0.95))
            if matplotlib.get_backend().lower() == "agg":
                is_headless = True
            else:
                plt.pause(0.01)
        except Exception as e:
            print(f"[CostmapVisualizer] GUI window unavailable ({e}). Falling back to headless saving: costmap_latest.png")
            try:
                matplotlib.use("Agg", force=True)
                fig, axes = plt.subplots(2, 2, figsize=(13, 10), facecolor="#1a1a2e")
                fig.suptitle("AlexBlox Costmap & Planned Path", color="white", fontsize=14, fontweight="bold")
                titles = ["Occupancy & Craters", "SDF (m)", "∇SDF Magnitude", "Cost + Planned Path"]
                cmaps = [self._CMAPS[k] for k in ("occupancy", "sdf", "grad", "cost")]
                ax_list = [axes[0, 0], axes[0, 1], axes[1, 0], axes[1, 1]]
                imgs = []
                quiver_plots = [None] * 4
                overlay_artists = []
                for idx, (ax, title, cmap) in enumerate(zip(ax_list, titles, cmaps)):
                    ax.set_facecolor("#0d0d1a")
                    ax.set_title(title, color="white", fontsize=11)
                    ax.tick_params(colors="gray", labelsize=7)
                    img = ax.imshow(np.zeros((10, 10)), cmap=cmap, origin="lower", interpolation="nearest", aspect="auto")
                    imgs.append(img)
                    cb = fig.colorbar(img, ax=ax, fraction=0.046, pad=0.04)
                    if idx == 0:
                        img.set_clim(-1.5, 2.5)
                        cb.set_ticks([-1.0, 0.0, 1.0, 2.0])
                        cb.set_ticklabels(["Unk", "Free", "Obs", "Crater"])
                    cb.ax.tick_params(colors="gray", labelsize=7)
                fig.tight_layout(rect=(0, 0, 1, 0.95))
                is_headless = True
            except Exception as e2:
                print(f"[CostmapVisualizer] Failed to initialize fallback costmap: {e2}")
                self._alive = False
                return

        try:
            while self._alive and (is_headless or plt.fignum_exists(fig.number)):
                with self._lock:
                    dirty = self._dirty
                    if dirty and self._data is not None:
                        d = dict(self._data)
                        self._dirty = False
                    else:
                        d = None

                if dirty and d is not None:
                    grids = [d["occupancy"], d["sdf"], d["grad_mag"], d["cost"]]
                    vmins = [-1.5, 0.0, 0.0, 0.0]
                    vmaxes = [2.5, d["sdf_max"], d["grad_mag"].max() + 1e-9, 1.0]

                    for img, grid, vmin, vmax in zip(imgs, grids, vmins, vmaxes):
                        img.set_data(grid)
                        img.set_clim(vmin, vmax)
                        img.set_extent([
                            d["map_origin_x"],
                            d["map_origin_x"] + grid.shape[1] * d["map_res"],
                            d["map_origin_y"],
                            d["map_origin_y"] + grid.shape[0] * d["map_res"],
                        ])

                    if quiver_plots[3] is not None:
                        try:
                            quiver_plots[3].remove()
                        except Exception:
                            pass
                    stride = max(1, int(0.5 / d["map_res"]))
                    gx = d["grad_x"][::stride, ::stride]
                    gy = d["grad_y"][::stride, ::stride]
                    rows_q = np.arange(0, d["grad_x"].shape[0], stride)
                    cols_q = np.arange(0, d["grad_x"].shape[1], stride)
                    xq = cols_q * d["map_res"] + d["map_origin_x"]
                    yq = rows_q * d["map_res"] + d["map_origin_y"]
                    Xq, Yq = np.meshgrid(xq, yq)
                    quiver_plots[3] = ax_list[3].quiver(
                        Xq, Yq, gx, gy,
                        color="white", alpha=0.22,
                        scale=None, scale_units="xy",
                        width=0.002,
                    )

                    for art in overlay_artists:
                        try:
                            art.remove()
                        except Exception:
                            pass
                    overlay_artists.clear()

                    rx = d["robot_x"]
                    ry = d["robot_y"]
                    r = self.cfg.vis_robot_size_m
                    heading = d["robot_heading"]
                    arrow_dx = np.cos(heading) * r * 2.5
                    arrow_dy = np.sin(heading) * r * 2.5

                    raw_path = d["raw_path"]
                    waypoints = d["waypoints"]
                    goal_xy = d["goal_xy"]
                    carrot = d["carrot"]

                    for ax in ax_list:
                        circ = mpatches.Circle(
                            (rx, ry), radius=r,
                            linewidth=1.5, edgecolor="cyan",
                            facecolor="none", zorder=5,
                        )
                        arr = mpatches.FancyArrow(
                            rx, ry, arrow_dx, arrow_dy,
                            width=r * 0.3,
                            head_width=r * 0.6,
                            head_length=r * 0.4,
                            color="yellow", zorder=6,
                        )
                        ax.add_patch(circ)
                        ax.add_patch(arr)
                        overlay_artists.extend([circ, arr])

                        if raw_path is not None and len(raw_path) >= 2:
                            (ln_raw,) = ax.plot(
                                raw_path[:, 0], raw_path[:, 1],
                                linestyle="--", linewidth=1.1, color="#8ecae6", alpha=0.65, zorder=7,
                            )
                            overlay_artists.append(ln_raw)

                        if waypoints is not None and len(waypoints) >= 2:
                            (ln_wp,) = ax.plot(
                                waypoints[:, 0], waypoints[:, 1],
                                linewidth=2.4, color="#00f59b", zorder=8,
                            )
                            overlay_artists.append(ln_wp)

                        if carrot is not None:
                            (pt_c,) = ax.plot(
                                [carrot[0]], [carrot[1]],
                                marker="o", markersize=6, color="#ff007f", zorder=9,
                            )
                            overlay_artists.append(pt_c)

                        if goal_xy is not None:
                            (pt_g,) = ax.plot(
                                [goal_xy[0]], [goal_xy[1]],
                                marker="*", markersize=12, color="#ffd166", markeredgecolor="black", zorder=10,
                            )
                            overlay_artists.append(pt_g)

                    try:
                        fig.savefig("costmap_latest.png", dpi=100)
                    except Exception:
                        pass

                    if not is_headless:
                        fig.canvas.draw_idle()

                if is_headless:
                    time.sleep(0.2)
                else:
                    plt.pause(0.08)
        except Exception as e:
            print(f"[CostmapVisualizer] 2D render loop stopped: {e}")
        finally:
            try:
                pl.close()  # type: ignore[name-defined]
            except Exception:
                pass
            try:
                plt.close(fig)
            except Exception:
                pass
            self._alive = False
