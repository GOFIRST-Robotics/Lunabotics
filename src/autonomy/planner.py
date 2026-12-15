"""
planner.py — Footprint-aware 8-connected SDF-weighted A* global path planner
with start/goal inflation recovery, cost-aware string pulling, Chaikin corner
rounding, and uniform waypoint resampling.
"""

from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass
from typing import Optional

import numpy as np

try:
    from numba import njit
    _HAS_NUMBA = True
except ImportError:
    njit = None  # type: ignore[assignment]
    _HAS_NUMBA = False

try:
    from .alexblox import CELL_OCCUPIED, CELL_UNKNOWN, AlexBlox
    from .config import CostmapConfig
except ImportError:
    from alexblox import CELL_OCCUPIED, CELL_UNKNOWN, AlexBlox
    from config import CostmapConfig


_SQRT2 = math.sqrt(2.0)
_OCTILE_DIAG_DIFF = _SQRT2 - 1.0


@dataclass
class PlanResult:
    """Result returned by PathPlanner.plan()."""
    success: bool
    status: str
    waypoints_world: np.ndarray          # (M, 2) smoothed world (x, y) trajectory
    raw_path_world: np.ndarray           # (K, 2) raw grid A* world (x, y) path
    path_length_m: float
    plan_time_ms: float
    requested_goal_world: tuple[float, float]
    snapped_goal_world: tuple[float, float]


if _HAS_NUMBA:
    @njit(cache=True)
    def _astar_numba(
        traversable: np.ndarray,
        penalty: np.ndarray,
        start_r: int,
        start_c: int,
        goal_r: int,
        goal_c: int,
        res: float,
    ) -> np.ndarray:
        rows, cols = traversable.shape
        n_cells = rows * cols
        g_score = np.full(n_cells, 1e30, dtype=np.float64)
        came_from = np.full(n_cells, -1, dtype=np.int32)
        closed = np.zeros(n_cells, dtype=np.uint8)

        start_idx = start_r * cols + start_c
        goal_idx = goal_r * cols + goal_c
        g_score[start_idx] = 0.0

        dr_start = abs(start_r - goal_r)
        dc_start = abs(start_c - goal_c)
        h0 = res * (max(dr_start, dc_start) + _OCTILE_DIAG_DIFF * min(dr_start, dc_start))

        # Numba typed heap of (f_score, flat_index)
        heap = [(h0, start_idx)]

        drs = (-1, -1, -1, 0, 0, 1, 1, 1)
        dcs = (-1, 0, 1, -1, 1, -1, 0, 1)
        step_dists = (
            _SQRT2 * res, res, _SQRT2 * res,
            res, res,
            _SQRT2 * res, res, _SQRT2 * res,
        )

        found = False
        while len(heap) > 0:
            f_curr, curr = heapq.heappop(heap)
            if closed[curr]:
                continue
            if curr == goal_idx:
                found = True
                break
            closed[curr] = 1

            r = curr // cols
            c = curr - r * cols
            g_curr = g_score[curr]

            for k in range(8):
                dr = drs[k]
                dc = dcs[k]
                nr = r + dr
                nc = c + dc
                if nr < 0 or nr >= rows or nc < 0 or nc >= cols:
                    continue
                if not traversable[nr, nc]:
                    continue
                # Prevent diagonal corner-cutting between adjacent blocked cells
                if dr != 0 and dc != 0:
                    if (not traversable[r + dr, c]) or (not traversable[r, c + dc]):
                        continue

                n_idx = nr * cols + nc
                if closed[n_idx]:
                    continue

                tentative_g = g_curr + step_dists[k] * penalty[nr, nc]
                if tentative_g < g_score[n_idx]:
                    g_score[n_idx] = tentative_g
                    came_from[n_idx] = curr
                    adr = abs(nr - goal_r)
                    adc = abs(nc - goal_c)
                    h = res * (max(adr, adc) + _OCTILE_DIAG_DIFF * min(adr, adc))
                    heapq.heappush(heap, (tentative_g + h, n_idx))

        if not found:
            return np.empty((0, 2), dtype=np.int32)

        # Count & reconstruct path
        count = 1
        cur = goal_idx
        while cur != start_idx:
            cur = came_from[cur]
            count += 1

        out = np.empty((count, 2), dtype=np.int32)
        cur = goal_idx
        for i in range(count - 1, -1, -1):
            rr = cur // cols
            cc = cur - rr * cols
            out[i, 0] = rr
            out[i, 1] = cc
            cur = came_from[cur]
        return out


def _astar_python_fast(
    traversable: np.ndarray,
    penalty: np.ndarray,
    start_r: int,
    start_c: int,
    goal_r: int,
    goal_c: int,
    res: float,
    h_scale: float = 1.25,
) -> np.ndarray:
    """
    Fast pure-Python 8-connected weighted-A* using pre-flattened Python lists to avoid
    NumPy per-element scalar boxing inside the inner loop.
    """
    rows, cols = traversable.shape
    n_cells = rows * cols

    trav_list: list[bool] = traversable.ravel().tolist()
    pen_list: list[float] = penalty.ravel().tolist()

    inf = float("inf")
    g_score: list[float] = [inf] * n_cells
    came_from: list[int] = [-1] * n_cells
    closed = bytearray(n_cells)

    start_idx = start_r * cols + start_c
    goal_idx = goal_r * cols + goal_c
    g_score[start_idx] = 0.0

    hw_res = res * h_scale
    adr0 = abs(start_r - goal_r)
    adc0 = abs(start_c - goal_c)
    h0 = hw_res * (adr0 + _OCTILE_DIAG_DIFF * adc0 if adr0 >= adc0 else adc0 + _OCTILE_DIAG_DIFF * adr0)

    open_heap: list[tuple[float, int]] = [(h0, start_idx)]
    heappop = heapq.heappop
    heappush = heapq.heappush
    diag_step = _SQRT2 * res
    oct_diff = _OCTILE_DIAG_DIFF

    found = False
    while open_heap:
        _, curr = heappop(open_heap)
        if closed[curr]:
            continue
        if curr == goal_idx:
            found = True
            break
        closed[curr] = 1

        r = curr // cols
        c = curr - r * cols
        g_curr = g_score[curr]

        # Cardinal neighbours
        # Up
        if r > 0:
            ni = curr - cols
            if (not closed[ni]) and trav_list[ni]:
                ng = g_curr + res * pen_list[ni]
                if ng < g_score[ni]:
                    g_score[ni] = ng
                    came_from[ni] = curr
                    adr = abs((r - 1) - goal_r)
                    adc = abs(c - goal_c)
                    h = hw_res * (adr + oct_diff * adc if adr >= adc else adc + oct_diff * adr)
                    heappush(open_heap, (ng + h, ni))
        # Down
        if r + 1 < rows:
            ni = curr + cols
            if (not closed[ni]) and trav_list[ni]:
                ng = g_curr + res * pen_list[ni]
                if ng < g_score[ni]:
                    g_score[ni] = ng
                    came_from[ni] = curr
                    adr = abs((r + 1) - goal_r)
                    adc = abs(c - goal_c)
                    h = hw_res * (adr + oct_diff * adc if adr >= adc else adc + oct_diff * adr)
                    heappush(open_heap, (ng + h, ni))
        # Left
        if c > 0:
            ni = curr - 1
            if (not closed[ni]) and trav_list[ni]:
                ng = g_curr + res * pen_list[ni]
                if ng < g_score[ni]:
                    g_score[ni] = ng
                    came_from[ni] = curr
                    adr = abs(r - goal_r)
                    adc = abs((c - 1) - goal_c)
                    h = hw_res * (adr + oct_diff * adc if adr >= adc else adc + oct_diff * adr)
                    heappush(open_heap, (ng + h, ni))
        # Right
        if c + 1 < cols:
            ni = curr + 1
            if (not closed[ni]) and trav_list[ni]:
                ng = g_curr + res * pen_list[ni]
                if ng < g_score[ni]:
                    g_score[ni] = ng
                    came_from[ni] = curr
                    adr = abs(r - goal_r)
                    adc = abs((c + 1) - goal_c)
                    h = hw_res * (adr + oct_diff * adc if adr >= adc else adc + oct_diff * adr)
                    heappush(open_heap, (ng + h, ni))

        # Diagonal neighbours (with strict no-corner-cutting check)
        # Up-Left
        if r > 0 and c > 0 and trav_list[curr - cols] and trav_list[curr - 1]:
            ni = curr - cols - 1
            if (not closed[ni]) and trav_list[ni]:
                ng = g_curr + diag_step * pen_list[ni]
                if ng < g_score[ni]:
                    g_score[ni] = ng
                    came_from[ni] = curr
                    adr = abs((r - 1) - goal_r)
                    adc = abs((c - 1) - goal_c)
                    h = hw_res * (adr + oct_diff * adc if adr >= adc else adc + oct_diff * adr)
                    heappush(open_heap, (ng + h, ni))
        # Up-Right
        if r > 0 and c + 1 < cols and trav_list[curr - cols] and trav_list[curr + 1]:
            ni = curr - cols + 1
            if (not closed[ni]) and trav_list[ni]:
                ng = g_curr + diag_step * pen_list[ni]
                if ng < g_score[ni]:
                    g_score[ni] = ng
                    came_from[ni] = curr
                    adr = abs((r - 1) - goal_r)
                    adc = abs((c + 1) - goal_c)
                    h = hw_res * (adr + oct_diff * adc if adr >= adc else adc + oct_diff * adr)
                    heappush(open_heap, (ng + h, ni))
        # Down-Left
        if r + 1 < rows and c > 0 and trav_list[curr + cols] and trav_list[curr - 1]:
            ni = curr + cols - 1
            if (not closed[ni]) and trav_list[ni]:
                ng = g_curr + diag_step * pen_list[ni]
                if ng < g_score[ni]:
                    g_score[ni] = ng
                    came_from[ni] = curr
                    adr = abs((r + 1) - goal_r)
                    adc = abs((c - 1) - goal_c)
                    h = hw_res * (adr + oct_diff * adc if adr >= adc else adc + oct_diff * adr)
                    heappush(open_heap, (ng + h, ni))
        # Down-Right
        if r + 1 < rows and c + 1 < cols and trav_list[curr + cols] and trav_list[curr + 1]:
            ni = curr + cols + 1
            if (not closed[ni]) and trav_list[ni]:
                ng = g_curr + diag_step * pen_list[ni]
                if ng < g_score[ni]:
                    g_score[ni] = ng
                    came_from[ni] = curr
                    adr = abs((r + 1) - goal_r)
                    adc = abs((c + 1) - goal_c)
                    h = hw_res * (adr + oct_diff * adc if adr >= adc else adc + oct_diff * adr)
                    heappush(open_heap, (ng + h, ni))

    if not found:
        return np.empty((0, 2), dtype=np.int32)

    path_rc: list[tuple[int, int]] = []
    cur = goal_idx
    while cur != -1:
        rr = cur // cols
        cc = cur - rr * cols
        path_rc.append((rr, cc))
        if cur == start_idx:
            break
        cur = came_from[cur]
    path_rc.reverse()
    return np.asarray(path_rc, dtype=np.int32)


class PathPlanner:
    """
    Global SDF-weighted 8-connected A* planner + trajectory smoother.
    """

    def __init__(self, cfg: CostmapConfig) -> None:
        self.cfg = cfg

    @property
    def clearance_radius_m(self) -> float:
        """Minimum required SDF obstacle clearance (footprint radius + safety margin)."""
        return float(self.cfg.robot_footprint_radius_m + self.cfg.planner_safety_margin_m)

    def plan(
        self,
        costmap: AlexBlox,
        start_xy: tuple[float, float],
        goal_xy: tuple[float, float],
    ) -> PlanResult:
        """
        Plan a collision-free, smoothed world-frame trajectory from start_xy to goal_xy.
        """
        t0 = time.perf_counter()
        traversable, penalty = self._build_planning_grids(costmap)

        sr, sc = costmap.world_to_cell(float(start_xy[0]), float(start_xy[1]))
        gr, gc = costmap.world_to_cell(float(goal_xy[0]), float(goal_xy[1]))

        snapped_start = self._snap_to_traversable(costmap, traversable, sr, sc)
        if snapped_start is None:
            return self._fail_result(
                "Robot start pose is completely surrounded by obstacles",
                goal_xy,
                t0,
            )

        snapped_goal = self._snap_to_traversable(costmap, traversable, gr, gc)
        if snapped_goal is None:
            return self._fail_result(
                "Clicked goal lies inside an obstacle or outside map bounds",
                goal_xy,
                t0,
            )

        sr_ok, sc_ok = snapped_start
        gr_ok, gc_ok = snapped_goal
        snapped_goal_xy = (
            costmap.cell_to_world(gr_ok, gc_ok)
            if (gr_ok, gc_ok) != (gr, gc)
            else (float(goal_xy[0]), float(goal_xy[1]))
        )

        # Trivial case: already at goal cell
        if sr_ok == gr_ok and sc_ok == gc_ok:
            pts = np.array(
                [[float(start_xy[0]), float(start_xy[1])], [snapped_goal_xy[0], snapped_goal_xy[1]]],
                dtype=np.float64,
            )
            length = float(np.linalg.norm(pts[1] - pts[0]))
            dt_ms = (time.perf_counter() - t0) * 1000.0
            return PlanResult(
                success=True,
                status="At goal",
                waypoints_world=pts,
                raw_path_world=pts.copy(),
                path_length_m=length,
                plan_time_ms=dt_ms,
                requested_goal_world=(float(goal_xy[0]), float(goal_xy[1])),
                snapped_goal_world=snapped_goal_xy,
            )

        res = float(costmap.cfg.map_resolution_m)
        min_pen = float(penalty[traversable].min()) if np.any(traversable) else 1.0
        h_scale = max(1.0, min_pen) * 1.35
        if _HAS_NUMBA:
            raw_rc = _astar_numba(traversable, penalty, sr_ok, sc_ok, gr_ok, gc_ok, res)
        else:
            raw_rc = _astar_python_fast(traversable, penalty, sr_ok, sc_ok, gr_ok, gc_ok, res, h_scale=h_scale)

        if len(raw_rc) == 0:
            return self._fail_result("No collision-free path found to goal", goal_xy, t0)

        # Convert grid (row, col) -> cell-centre world (x, y)
        raw_world = self._cells_to_world_array(costmap, raw_rc)
        raw_world[0] = [float(start_xy[0]), float(start_xy[1])]
        raw_world[-1] = [snapped_goal_xy[0], snapped_goal_xy[1]]

        # String-pull, smooth corners, and uniformly resample
        smooth_world = self._smooth_and_resample(costmap, traversable, penalty, raw_world)
        seg_diffs = np.diff(smooth_world, axis=0)
        path_len = float(np.hypot(seg_diffs[:, 0], seg_diffs[:, 1]).sum()) if len(seg_diffs) > 0 else 0.0
        dt_ms = (time.perf_counter() - t0) * 1000.0

        status = "Path planned"
        if (gr_ok, gc_ok) != (gr, gc):
            status = "Path planned (goal snapped to safe clearance)"

        return PlanResult(
            success=True,
            status=status,
            waypoints_world=smooth_world,
            raw_path_world=raw_world,
            path_length_m=path_len,
            plan_time_ms=dt_ms,
            requested_goal_world=(float(goal_xy[0]), float(goal_xy[1])),
            snapped_goal_world=snapped_goal_xy,
        )

    def is_path_valid(
        self,
        costmap: AlexBlox,
        waypoints_world: Optional[np.ndarray],
        from_xy: Optional[tuple[float, float]] = None,
    ) -> bool:
        """
        Check whether the remaining planned path is still collision-free against
        the latest costmap (used to trigger immediate replanning when new boulders
        or craters appear along the trajectory).
        """
        if waypoints_world is None or len(waypoints_world) < 2:
            return False

        start_idx = 0
        if from_xy is not None:
            d2 = (waypoints_world[:, 0] - from_xy[0]) ** 2 + (waypoints_world[:, 1] - from_xy[1]) ** 2
            start_idx = int(np.argmin(d2))

        rem = waypoints_world[start_idx:]
        if len(rem) < 2:
            return True

        # Check hard physical collision threshold (robot footprint radius)
        min_safe_sdf = float(self.cfg.robot_footprint_radius_m)
        occ = costmap.occupancy
        sdf = costmap.sdf
        step = 0.5 * costmap.cfg.map_resolution_m

        for i in range(len(rem) - 1):
            p0 = rem[i]
            p1 = rem[i + 1]
            dist = float(np.hypot(p1[0] - p0[0], p1[1] - p0[1]))
            n_samples = max(2, int(math.ceil(dist / step)) + 1)
            ts = np.linspace(0.0, 1.0, n_samples)
            xs = p0[0] + ts * (p1[0] - p0[0])
            ys = p0[1] + ts * (p1[1] - p0[1])
            cols = np.floor((xs - costmap.cfg.map_origin_x_m) / costmap.cfg.map_resolution_m).astype(np.int32)
            rows = np.floor((ys - costmap.cfg.map_origin_y_m) / costmap.cfg.map_resolution_m).astype(np.int32)

            if np.any((rows < 0) | (rows >= costmap.rows) | (cols < 0) | (cols >= costmap.cols)):
                return False
            if np.any(occ[rows, cols] == CELL_OCCUPIED):
                return False
            if np.any(sdf[rows, cols] < min_safe_sdf):
                return False
            if (not self.cfg.planner_allow_unknown) and np.any(occ[rows, cols] == CELL_UNKNOWN):
                return False

        return True

    # ------------------------------------------------------------------ #
    #  Internal Helpers                                                  #
    # ------------------------------------------------------------------ #

    def _build_planning_grids(
        self,
        costmap: AlexBlox,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Construct boolean traversability mask and continuous step-cost multiplier."""
        cfg = self.cfg
        occ = costmap.occupancy
        sdf = costmap.sdf
        cost = costmap.cost

        traversable = (occ != CELL_OCCUPIED) & (sdf >= self.clearance_radius_m)
        if not cfg.planner_allow_unknown:
            traversable &= (occ != CELL_UNKNOWN)

        penalty = 1.0 + float(cfg.planner_cost_weight) * cost
        if cfg.planner_allow_unknown and cfg.planner_unknown_weight > 0.0:
            penalty = np.where(
                occ == CELL_UNKNOWN,
                penalty + float(cfg.planner_unknown_weight),
                penalty,
            )
        return np.ascontiguousarray(traversable), np.ascontiguousarray(penalty, dtype=np.float64)

    def _snap_to_traversable(
        self,
        costmap: AlexBlox,
        traversable: np.ndarray,
        row: int,
        col: int,
    ) -> Optional[tuple[int, int]]:
        """
        If (row, col) is already traversable, return it immediately.
        Otherwise search radially up to planner_snap_radius_m for the nearest
        valid cell (tie-breaking toward higher SDF clearance).
        """
        rows, cols = traversable.shape
        r_clamped = min(max(row, 0), rows - 1)
        c_clamped = min(max(col, 0), cols - 1)
        if 0 <= row < rows and 0 <= col < cols and traversable[row, col]:
            return (row, col)

        max_rad_cells = max(1, int(math.ceil(self.cfg.planner_snap_radius_m / costmap.cfg.map_resolution_m)))
        r_lo = max(0, r_clamped - max_rad_cells)
        r_hi = min(rows, r_clamped + max_rad_cells + 1)
        c_lo = max(0, c_clamped - max_rad_cells + 1)
        c_hi = min(cols, c_clamped + max_rad_cells + 1)
        c_lo = max(0, c_clamped - max_rad_cells)

        sub_trav = traversable[r_lo:r_hi, c_lo:c_hi]
        if not np.any(sub_trav):
            return None

        cand_r, cand_c = np.nonzero(sub_trav)
        abs_r = cand_r + r_lo
        abs_c = cand_c + c_lo
        dist_m = np.hypot(abs_r - row, abs_c - col) * costmap.cfg.map_resolution_m
        within = dist_m <= self.cfg.planner_snap_radius_m
        if not np.any(within):
            return None

        abs_r = abs_r[within]
        abs_c = abs_c[within]
        dist_m = dist_m[within]
        cand_sdf = costmap.sdf[abs_r, abs_c]

        # Score: minimize distance first, slightly prefer higher SDF clearance
        score = dist_m - 0.05 * cand_sdf
        best = int(np.argmin(score))
        return (int(abs_r[best]), int(abs_c[best]))

    @staticmethod
    def _cells_to_world_array(costmap: AlexBlox, rc: np.ndarray) -> np.ndarray:
        res = costmap.cfg.map_resolution_m
        xs = (rc[:, 1].astype(np.float64) + 0.5) * res + costmap.cfg.map_origin_x_m
        ys = (rc[:, 0].astype(np.float64) + 0.5) * res + costmap.cfg.map_origin_y_m
        return np.column_stack([xs, ys])

    def _segment_valid_and_max_penalty(
        self,
        costmap: AlexBlox,
        traversable: np.ndarray,
        penalty: np.ndarray,
        p0: np.ndarray,
        p1: np.ndarray,
    ) -> tuple[bool, float]:
        """Check line-of-sight traversability and peak penalty between world points p0 and p1."""
        dist = float(np.hypot(p1[0] - p0[0], p1[1] - p0[1]))
        step = 0.5 * costmap.cfg.map_resolution_m
        n = max(2, int(math.ceil(dist / step)) + 1)
        ts = np.linspace(0.0, 1.0, n)
        xs = p0[0] + ts * (p1[0] - p0[0])
        ys = p0[1] + ts * (p1[1] - p0[1])

        cols = np.floor((xs - costmap.cfg.map_origin_x_m) / costmap.cfg.map_resolution_m).astype(np.int32)
        rows = np.floor((ys - costmap.cfg.map_origin_y_m) / costmap.cfg.map_resolution_m).astype(np.int32)

        if np.any((rows < 0) | (rows >= costmap.rows) | (cols < 0) | (cols >= costmap.cols)):
            return False, float("inf")
        # Exclude exact start point index 0 if robot started inside snap recovery halo
        check_rows = rows[1:]
        check_cols = cols[1:]
        if len(check_rows) > 0 and (not np.all(traversable[check_rows, check_cols])):
            return False, float("inf")

        return True, float(penalty[rows, cols].max())

    def _smooth_and_resample(
        self,
        costmap: AlexBlox,
        traversable: np.ndarray,
        penalty: np.ndarray,
        raw_world: np.ndarray,
    ) -> np.ndarray:
        """
        1. Cost-aware line-of-sight string pulling (eliminates grid staircases without hugging boulders)
        2. Two-pass SDF-checked Chaikin corner rounding
        3. Uniform arc-length resampling at planner_waypoint_spacing_m
        """
        if len(raw_world) <= 2:
            return self._resample_polyline(raw_world, self.cfg.planner_waypoint_spacing_m)

        # Precompute per-vertex penalty along the raw path
        raw_cols = np.clip(
            np.floor((raw_world[:, 0] - costmap.cfg.map_origin_x_m) / costmap.cfg.map_resolution_m).astype(np.int32),
            0,
            costmap.cols - 1,
        )
        raw_rows = np.clip(
            np.floor((raw_world[:, 1] - costmap.cfg.map_origin_y_m) / costmap.cfg.map_resolution_m).astype(np.int32),
            0,
            costmap.rows - 1,
        )
        vertex_pen = penalty[raw_rows, raw_cols]

        # 1. Cost-aware string pulling
        pruned = [raw_world[0]]
        i = 0
        n_pts = len(raw_world)
        while i < n_pts - 1:
            best_j = i + 1
            # Stride check from furthest candidate backward for speed
            j = min(n_pts - 1, i + 80)
            while j > i + 1:
                sub_max_pen = float(vertex_pen[i:j + 1].max())
                ok, seg_max_pen = self._segment_valid_and_max_penalty(
                    costmap, traversable, penalty, raw_world[i], raw_world[j]
                )
                if ok and seg_max_pen <= (sub_max_pen * 1.12 + 0.30):
                    best_j = j
                    break
                j -= 1
            pruned.append(raw_world[best_j])
            i = best_j

        poly = np.asarray(pruned, dtype=np.float64)

        # 2. Subdivide long straight chords before Chaikin rounding so corners round smoothly
        poly = self._subdivide_long_segments(poly, max_seg_m=0.40)

        for _ in range(3):
            if len(poly) < 3:
                break
            next_pts = [poly[0]]
            for k in range(len(poly) - 1):
                p0, p1 = poly[k], poly[k + 1]
                q = 0.75 * p0 + 0.25 * p1
                r = 0.25 * p0 + 0.75 * p1
                if k == 0:
                    next_pts.append(r)
                elif k == len(poly) - 2:
                    next_pts.append(q)
                else:
                    next_pts.extend([q, r])
            next_pts.append(poly[-1])
            candidate = np.asarray(next_pts, dtype=np.float64)

            # Verify rounded curve never violates clearance
            if self._polyline_traversable(costmap, traversable, candidate):
                poly = candidate
            else:
                break

        # 3. Uniform arc-length resampling + gentle clearance-checked Laplacian polish
        resampled = self._resample_polyline(poly, self.cfg.planner_waypoint_spacing_m)
        if len(resampled) >= 4:
            for _ in range(3):
                cand = resampled.copy()
                cand[1:-1] = 0.25 * resampled[:-2] + 0.50 * resampled[1:-1] + 0.25 * resampled[2:]
                if self._polyline_traversable(costmap, traversable, cand):
                    resampled = cand
                else:
                    break
        return resampled

    @staticmethod
    def _subdivide_long_segments(poly: np.ndarray, max_seg_m: float) -> np.ndarray:
        out = [poly[0]]
        for i in range(len(poly) - 1):
            p0, p1 = poly[i], poly[i + 1]
            d = float(np.hypot(p1[0] - p0[0], p1[1] - p0[1]))
            if d > max_seg_m:
                n = int(math.ceil(d / max_seg_m))
                for s in range(1, n):
                    out.append(p0 + (s / n) * (p1 - p0))
            out.append(p1)
        return np.asarray(out, dtype=np.float64)

    @staticmethod
    def _polyline_traversable(
        costmap: AlexBlox,
        traversable: np.ndarray,
        poly: np.ndarray,
    ) -> bool:
        cols = np.floor((poly[1:, 0] - costmap.cfg.map_origin_x_m) / costmap.cfg.map_resolution_m).astype(np.int32)
        rows = np.floor((poly[1:, 1] - costmap.cfg.map_origin_y_m) / costmap.cfg.map_resolution_m).astype(np.int32)
        if np.any((rows < 0) | (rows >= costmap.rows) | (cols < 0) | (cols >= costmap.cols)):
            return False
        return bool(np.all(traversable[rows, cols]))

    @staticmethod
    def _resample_polyline(poly: np.ndarray, spacing_m: float) -> np.ndarray:
        if len(poly) < 2 or spacing_m <= 0.0:
            return poly.copy()

        diffs = np.diff(poly, axis=0)
        seg_lens = np.hypot(diffs[:, 0], diffs[:, 1])
        keep = np.concatenate([[True], seg_lens > 1e-6])
        poly = poly[keep]
        if len(poly) < 2:
            return np.vstack([poly[0], poly[0]])

        diffs = np.diff(poly, axis=0)
        seg_lens = np.hypot(diffs[:, 0], diffs[:, 1])
        cum = np.concatenate([[0.0], np.cumsum(seg_lens)])
        total = float(cum[-1])
        if total <= spacing_m:
            return np.vstack([poly[0], poly[-1]])

        n_steps = max(2, int(round(total / spacing_m)) + 1)
        s_targets = np.linspace(0.0, total, n_steps)
        xs = np.interp(s_targets, cum, poly[:, 0])
        ys = np.interp(s_targets, cum, poly[:, 1])
        resampled = np.column_stack([xs, ys])
        resampled[0] = poly[0]
        resampled[-1] = poly[-1]
        return resampled

    @staticmethod
    def _fail_result(
        msg: str,
        goal_xy: tuple[float, float],
        t0: float,
    ) -> PlanResult:
        dt_ms = (time.perf_counter() - t0) * 1000.0
        g = (float(goal_xy[0]), float(goal_xy[1]))
        return PlanResult(
            success=False,
            status=msg,
            waypoints_world=np.empty((0, 2), dtype=np.float64),
            raw_path_world=np.empty((0, 2), dtype=np.float64),
            path_length_m=0.0,
            plan_time_ms=dt_ms,
            requested_goal_world=g,
            snapped_goal_world=g,
        )
