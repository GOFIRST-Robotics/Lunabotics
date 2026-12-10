"""
tests/test_autonomy.py — Unified verification suite for the Lunabotics autonomy stack:
  - AlexBlox 2.5D negative-Z crater detection, tri-state occupancy & virtual arena fence
  - PointCloudAccumulator per-frame ROR, multi-frame EMA confirmation & spherical ray clearing
  - AprilTagLocalizer SO(3) transforms, multi-tag averaging & pose-jump detection
  - PathPlanner footprint-aware 8-connected A*, goal snapping & dynamic invalidation
  - PurePursuitController turn-in-place pivot, wheel saturation & closed-loop tracking
  - NavigationSupervisor spin-init, ALIGNING_YAW, stall/backup, map-change hold & tracking loss
  - AutonomyNode 6-DoF camera extrinsics & end-to-end --demo simulation
  - AutonomyWebSocketServer JSON protocol dispatch

Run directly:
    uv run python tests/test_autonomy.py
Or with pytest:
    uv run pytest tests/test_autonomy.py -v
"""

from __future__ import annotations

import asyncio
import io
import json
import math
import struct
import sys
import time
from pathlib import Path

import numpy as np

_AUTONOMY_DIR = str(Path(__file__).resolve().parents[1] / "src" / "autonomy")
if _AUTONOMY_DIR not in sys.path:
    sys.path.insert(0, _AUTONOMY_DIR)

from accumulator import PointCloudAccumulator
from alexblox import CELL_FREE, CELL_OCCUPIED, CELL_UNKNOWN, AlexBlox
from apriltag import (
    AprilTagLocalizer,
    _R_CAM_FROM_OPT,
    _R_TAGOPT_FROM_TAGZUP,
    _make_se3,
    _rot_z,
    _weighted_se3_average,
)
from camera_stream import (
    _RawFrameWorker,
    iter_annexb_access_units,
    iter_ivf_frames,
    select_encoder,
)
from config import CostmapConfig
from controller import PurePursuitController
from node import AutonomyNode, _build_T_cam_from_base
from odometry import CameraPoseSample, DualOdometryFuser, build_extrinsic_se3
from planner import PathPlanner
from supervisor import NavigationSupervisor, NavState
from ws_bridge import AutonomyWebSocketServer


def _make_pc_frame(pts_cam: np.ndarray, rgb_u8=(180, 180, 180)) -> np.ndarray:
    n = len(pts_cam)
    frame = np.zeros((1, n, 4), dtype=np.float32)
    frame[0, :, :3] = pts_cam.astype(np.float32)
    rgba_u32 = np.uint32(rgb_u8[0] | (rgb_u8[1] << 8) | (rgb_u8[2] << 16) | (255 << 24))
    frame[0, :, 3] = np.array([rgba_u32], dtype=np.uint32).view(np.float32)[0]
    return frame


def test_alexblox_craters_boulders_and_unknown() -> None:
    cfg = CostmapConfig(
        map_width_m=10.0,
        map_height_m=10.0,
        map_origin_x_m=-5.0,
        map_origin_y_m=-5.0,
        map_resolution_m=0.05,
        unknown_cost=0.55,
    )
    ab = AlexBlox(cfg)

    assert np.all(ab.occupancy == CELL_UNKNOWN)
    assert np.allclose(ab.cost, cfg.unknown_cost)

    rng = np.random.default_rng(42)
    xs = np.arange(0.5, 4.5, 0.04)
    ys = np.arange(-2.0, 2.0, 0.04)
    Xg, Yg = np.meshgrid(xs, ys)
    xf, yf = Xg.ravel(), Yg.ravel()
    zf = -0.40 + rng.normal(0.0, 0.012, size=xf.shape)

    in_crater = ((xf - 2.0) ** 2 + (yf - (-0.8)) ** 2) <= (0.35 ** 2)
    zf[in_crater] = -0.62

    in_boulder = ((xf - 2.5) ** 2 + (yf - 0.9) ** 2) <= (0.25 ** 2)
    zf[in_boulder] = -0.10

    pts = np.column_stack([xf, yf, zf])
    ab.update(pts, robot_pos=np.array([0.0, 0.0, 0.0]))

    # Robot underfoot blind spot -> FREE
    r_rob, c_rob = ab.world_to_cell(0.0, 0.0)
    assert ab.occupancy[r_rob, c_rob] == CELL_FREE

    # Unobserved area -> UNKNOWN with cost >= unknown_cost
    r_unk, c_unk = ab.world_to_cell(-4.0, -4.0)
    assert ab.occupancy[r_unk, c_unk] == CELL_UNKNOWN
    assert ab.cost[r_unk, c_unk] >= cfg.unknown_cost

    # Clear observed ground -> FREE with low cost
    r_free, c_free = ab.world_to_cell(1.2, 0.0)
    assert ab.occupancy[r_free, c_free] == CELL_FREE
    assert ab.cost[r_free, c_free] < cfg.unknown_cost

    # Negative-Z crater -> OCCUPIED + crater_mask
    r_cr, c_cr = ab.world_to_cell(2.0, -0.8)
    assert ab.occupancy[r_cr, c_cr] == CELL_OCCUPIED
    assert ab.crater_mask[r_cr, c_cr]
    assert ab.cost[r_cr, c_cr] == 1.0

    # Positive-Z boulder -> OCCUPIED
    r_bo, c_bo = ab.world_to_cell(2.5, 0.9)
    assert ab.occupancy[r_bo, c_bo] == CELL_OCCUPIED
    assert ab.cost[r_bo, c_bo] == 1.0


def test_accumulator_denoising_and_ray_clearing() -> None:
    cfg = CostmapConfig(
        frame_subsample=1,
        voxel_size_m=0.05,
        min_voxel_hits=2,
        frame_ror_nb_points=3,
        ray_clearing_every_n_frames=1,
        ray_decay_step=2,
        sor_every_n_frames=5,
    )
    acc = PointCloudAccumulator(cfg)
    pose = np.eye(4)

    gx, gy = np.meshgrid(np.arange(1.0, 4.0, 0.04), np.arange(-1.0, 1.0, 0.04))
    gz = np.where(((gx - 2.5) ** 2 + gy ** 2) < 0.09, -0.55, -0.30)
    static_pts = np.column_stack([gx.ravel(), gy.ravel(), gz.ravel()])

    wy, wz = np.meshgrid(np.arange(-0.8, 0.8, 0.04), np.arange(-0.2, 1.3, 0.04))
    wall_pts = np.column_stack([np.full(wy.size, 3.8), wy.ravel(), wz.ravel()])

    dy, dz = np.meshgrid(np.arange(-0.2, 0.2, 0.04), np.arange(0.0, 0.5, 0.04))
    dyn_pts = np.column_stack([np.full(dy.size, 1.8), dy.ravel(), dz.ravel()])

    flying_outliers = np.array([[1.5, 0.8, 0.9], [2.2, -0.9, 1.1], [0.10, 0.0, 0.0]])

    for _ in range(3):
        acc.ingest_frame(_make_pc_frame(np.vstack([static_pts, dyn_pts, flying_outliers])), pose)

    pts_mid = acc.points
    assert np.any(pts_mid[:, 2] < -0.50)
    assert not np.any(pts_mid[:, 2] > 0.75)
    assert np.any((np.abs(pts_mid[:, 0] - 1.8) < 0.1) & (pts_mid[:, 2] > 0.1))

    # 1-frame transient blob must not appear in confirmed points
    by, bz = np.meshgrid(np.arange(0.45, 0.60, 0.04), np.arange(0.35, 0.50, 0.04))
    one_frame_blob = np.column_stack([np.full(by.size, 2.8), by.ravel(), bz.ravel()])
    acc.ingest_frame(_make_pc_frame(np.vstack([static_pts, wall_pts, one_frame_blob])), pose)
    assert not np.any((np.abs(acc.points[:, 0] - 2.8) < 0.1) & (acc.points[:, 2] > 0.25))

    # Dynamic obstacle cleared once background wall rays pass through it
    for _ in range(3):
        acc.ingest_frame(_make_pc_frame(np.vstack([static_pts, wall_pts])), pose)

    pts_final = acc.points
    assert not np.any((np.abs(pts_final[:, 0] - 1.8) < 0.12) & (pts_final[:, 2] > 0.1))
    assert np.any(np.abs(pts_final[:, 0] - 3.8) < 0.1)
    assert np.any(pts_final[:, 2] < -0.50)


def test_apriltag_multitag_averaging_and_yaw_transform() -> None:
    for R in (_R_CAM_FROM_OPT, _R_TAGOPT_FROM_TAGZUP):
        assert np.allclose(R.T @ R, np.eye(3), atol=1e-12)
        assert abs(np.linalg.det(R) - 1.0) < 1e-12

    T_true = _make_se3(_rot_z(0.6), np.array([2.0, -1.0, 0.5]))
    T1 = _make_se3(_rot_z(0.64), np.array([2.03, -0.98, 0.51]))
    T2 = _make_se3(_rot_z(0.56), np.array([1.97, -1.02, 0.49]))
    T_avg = _weighted_se3_average([T1, T2], [1.0, 1.0])
    assert np.allclose(T_avg, T_true, atol=1e-6)

    cfg = CostmapConfig()
    loc = AprilTagLocalizer(cfg)
    assert not loc.is_locked
    loc.inject_board_anchor(T_true, detected_ids=[0, 1])
    assert not loc.is_locked
    upd = loc.inject_board_anchor(T_true, detected_ids=[0, 1, 2])
    assert upd.tag_locked

    wx, wy = loc.tag_to_world_xy(3.0, 0.5)
    wyaw = loc.tag_to_world_yaw(0.25)
    assert wyaw is not None and abs(wyaw - 0.85) < 1e-6
    tx, ty, tyaw = loc.world_to_tag_pose(np.array([wx, wy, 0.5]), wyaw)
    assert abs(tx - 3.0) < 1e-5 and abs(ty - 0.5) < 1e-5 and abs(tyaw - 0.25) < 1e-5

    T_jumped = _make_se3(_rot_z(0.6), np.array([2.8, -1.0, 0.5]))
    upd_j = loc.inject_board_anchor(T_jumped, detected_ids=[0])
    assert upd_j.pose_jump_m > cfg.apriltag_pose_jump_thresh_m


def test_camera_6dof_extrinsics() -> None:
    # Camera mounted 0.30 m forward and pitched downward 20 deg (pitch = +0.35 rad about +Y)
    pitch = 0.35
    T_cb = _build_T_cam_from_base((0.30, 0.0, 0.40), (0.0, pitch, 0.0))
    # Simulate robot at world (1.0, 2.0, 0.0) with yaw = pi/2
    cp, sp = math.cos(pitch), math.sin(pitch)
    R_bc = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    T_bc = _make_se3(R_bc, np.array([0.30, 0.0, 0.40]))
    T_world_base_true = _make_se3(_rot_z(math.pi / 2.0), np.array([1.0, 2.0, 0.0]))
    T_world_cam = T_world_base_true @ T_bc

    T_world_base_est = T_world_cam @ T_cb
    assert np.allclose(T_world_base_est, T_world_base_true, atol=1e-9)


def test_supervisor_spin_init_align_yaw_and_fallbacks() -> None:
    cfg = CostmapConfig(stall_window_s=0.6, backup_duration_s=0.3, rescan_duration_s=0.2, max_recovery_attempts=2)
    ab = AlexBlox(cfg)
    xs, ys = np.meshgrid(np.arange(-4.0, 5.0, 0.08), np.arange(-3.0, 3.0, 0.08))
    flat_pts = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    ab.update(flat_pts, robot_pos=np.array([0.0, 0.0, 0.0]))

    planner = PathPlanner(cfg)
    ctrl = PurePursuitController(cfg)
    loc = AprilTagLocalizer(cfg)
    sup = NavigationSupervisor(cfg, planner, ctrl, loc)

    pos = np.array([0.0, 0.0, 0.0])
    yaw = 0.0

    # 1. Spin-in-place AprilTag init -> timeout into TAG_NOT_FOUND
    sup.set_goal(3.0, 0.0, frame="apriltag")
    out = sup.step(ab, pos, yaw, dt=0.05)
    assert out.state == NavState.SEARCHING_FOR_TAG and out.cmd.linear_vel_mps == 0.0
    for _ in range(500):
        yaw = math.atan2(math.sin(yaw + out.cmd.angular_vel_radps * 0.05), math.cos(yaw + out.cmd.angular_vel_radps * 0.05))
        out = sup.step(ab, pos, yaw, dt=0.05)
        if out.state == NavState.TAG_NOT_FOUND:
            break
    assert out.state == NavState.TAG_NOT_FOUND

    # 2. ALIGNING_YAW terminal heading alignment when goal.yaw is requested
    loc.inject_board_anchor(np.eye(4), detected_ids=[0, 1], force_lock=True)
    sup.set_goal(0.05, 0.0, frame="apriltag", yaw=math.pi / 2.0)
    yaw = 0.0
    saw_align = False
    for _ in range(100):
        out = sup.step(ab, pos, yaw, dt=0.05)
        if out.state == NavState.ALIGNING_YAW:
            saw_align = True
            assert out.cmd.linear_vel_mps == 0.0 and out.cmd.angular_vel_radps > 0.0
            yaw = math.atan2(math.sin(yaw + out.cmd.angular_vel_radps * 0.05), math.cos(yaw + out.cmd.angular_vel_radps * 0.05))
        elif out.state == NavState.GOAL_REACHED:
            break
    assert saw_align and out.state == NavState.GOAL_REACHED
    assert abs(math.atan2(math.sin(yaw - math.pi / 2.0), math.cos(yaw - math.pi / 2.0))) <= cfg.goal_yaw_tolerance_rad + 1e-3

    # 3. Stall -> RECOVERING_BACKUP -> STALLED
    sup.set_goal(3.5, 0.0, frame="apriltag")
    yaw = 0.0
    saw_backup = False
    saw_stalled = False
    for _ in range(120):
        out = sup.step(ab, pos, yaw, dt=0.05)
        if out.state == NavState.RECOVERING_BACKUP and out.cmd.linear_vel_mps < 0.0:
            saw_backup = True
        if out.state == NavState.STALLED:
            saw_stalled = True
            break
    assert saw_backup and saw_stalled

    # 4. Sudden boulder wall across path -> immediate HOLD_REPLAN
    sup.set_goal(3.5, 0.0, frame="apriltag")
    assert sup.step(ab, pos, yaw, dt=0.05).state == NavState.TRACKING
    bx, by = np.meshgrid(np.arange(1.3, 1.7, 0.05), np.arange(-0.6, 0.6, 0.05))
    boulder = np.column_stack([bx.ravel(), by.ravel(), np.full(bx.size, 0.35)])
    ab.update(np.vstack([flat_pts, boulder]), robot_pos=pos)
    out_hold = sup.step(ab, pos, yaw, dt=0.05, costmap_updated=True)
    assert out_hold.state == NavState.HOLD_REPLAN and out_hold.cmd.linear_vel_mps == 0.0 and out_hold.replanned

    # 5. Tracking loss -> TRACKING_LOST
    for _ in range(10):
        out_lost = sup.step(ab, pos, yaw, dt=0.05, tracking_ok=False)
    assert out_lost.state == NavState.TRACKING_LOST and out_lost.cmd.linear_vel_mps == 0.0


def test_autonomy_node_demo_apriltag_spin_navigate_and_align() -> None:
    cfg = CostmapConfig()
    node = AutonomyNode(cfg, visualize=False, demo_mode=True, enable_ws=False)
    node.set_goal(8.5, 1.5, frame="apriltag", yaw=math.pi / 2.0)

    saw_search = False
    saw_align = False
    reached = False
    for _ in range(800):
        node._last_step_time -= 0.05
        node._step_simulation()
        st = node.get_supervisor_output().state
        if st == NavState.SEARCHING_FOR_TAG:
            saw_search = True
        elif st == NavState.ALIGNING_YAW:
            saw_align = True
        elif st == NavState.GOAL_REACHED:
            reached = True
            break

    assert saw_search and node.localizer.is_locked and saw_align and reached


def test_ws_json_protocol_dispatch() -> None:
    events = []
    srv = AutonomyWebSocketServer(
        host="127.0.0.1",
        port=0,
        on_set_goal=lambda x, y, f, tid, yaw: events.append(("set_goal", x, y, f, tid, yaw)),
        on_cancel_goal=lambda: events.append(("cancel_goal",)),
        on_localize=lambda r: events.append(("localize", r)),
        on_set_enabled=lambda e: events.append(("set_enabled", e)),
    )

    class _FakeWS:
        def __init__(self) -> None:
            self.sent: list[dict] = []

        async def send(self, msg: str) -> None:
            self.sent.append(json.loads(msg))

    async def _run() -> list[dict]:
        ws = _FakeWS()
        await srv._dispatch_message(ws, json.dumps({"type": "set_goal", "frame": "apriltag", "x": 4.2, "y": -0.5, "tag_id": 0, "yaw": 1.57}))
        await srv._dispatch_message(ws, json.dumps({"type": "localize", "reset": True}))
        await srv._dispatch_message(ws, json.dumps({"type": "set_enabled", "enabled": False}))
        await srv._dispatch_message(ws, json.dumps({"type": "cancel_goal"}))
        await srv._dispatch_message(ws, json.dumps({"type": "ping", "ts_ms": 999}))
        await srv._dispatch_message(ws, "{bad json")
        return ws.sent

    replies = asyncio.run(_run())
    assert events[0] == ("set_goal", 4.2, -0.5, "apriltag", 0, 1.57)
    assert events[1] == ("localize", True)
    assert events[2] == ("set_enabled", False)
    assert events[3] == ("cancel_goal",)
    assert replies[0]["ok"] is True
    assert replies[4]["type"] == "pong" and replies[4]["ts_ms"] == 999
    assert replies[5]["ok"] is False


def test_dual_zed_odometry_fusion_and_failover() -> None:
    T_bc_front = build_extrinsic_se3((0.20, 0.0, 0.30), (0.0, 0.0, 0.0))
    T_bc_rear = build_extrinsic_se3((-0.25, 0.0, 0.30), (0.0, 0.0, math.pi))
    fuser = DualOdometryFuser(T_bc_front, T_bc_rear)

    # True robot starts at origin, moves +0.10 m/tick along +X
    T_true = np.eye(4, dtype=np.float64)
    # Rear camera starts in an arbitrary shifted VIO world frame (e.g. offset by +5 m!)
    T_rear_offset = _make_se3(_rot_z(0.5), np.array([5.0, -3.0, 0.0]))

    def _samples(T_base: np.ndarray, f_ok: bool = True, r_ok: bool = True, f_noise: float = 0.0, f_conf: float = 90.0, r_conf: float = 90.0):
        T_f = T_base @ T_bc_front
        if f_noise != 0.0:
            T_f = T_f.copy()
            T_f[0, 3] += f_noise
        T_r = T_rear_offset @ T_base @ T_bc_rear
        return [
            CameraPoseSample("front", f_ok, T_f if f_ok else None, f_conf),
            CameraPoseSample("rear", r_ok, T_r if r_ok else None, r_conf),
        ]

    # Tick 0: initialize both cameras
    res0 = fuser.update(_samples(T_true))
    assert res0.tracking_ok and set(res0.active_cameras) == {"front", "rear"}

    # Tick 1: both cameras agree on +0.10 m move
    T_true[0, 3] += 0.10
    res1 = fuser.update(_samples(T_true))
    assert abs(res1.robot_pos[0] - 0.10) < 1e-6

    # Tick 2: front camera blinded by digging dust -> seamless failover to rear camera!
    T_true[0, 3] += 0.10
    res2 = fuser.update(_samples(T_true, f_ok=False, r_ok=True))
    assert res2.tracking_ok and res2.active_cameras == ["rear"]
    assert abs(res2.robot_pos[0] - 0.20) < 1e-6

    # Tick 3: front camera recovers (must NOT cause any pose jump!)
    T_true[0, 3] += 0.10
    res3 = fuser.update(_samples(T_true, f_ok=True, r_ok=True))
    assert res3.tracking_ok and abs(res3.robot_pos[0] - 0.30) < 1e-6

    # Tick 4: front camera has a 0.40 m low-confidence glitch -> disagreement guard trusts rear camera!
    T_true[0, 3] += 0.10
    res4 = fuser.update(_samples(T_true, f_ok=True, r_ok=True, f_noise=0.40, f_conf=20.0, r_conf=95.0))
    assert res4.tracking_ok and abs(res4.robot_pos[0] - 0.40) < 1e-6

    # Verify --demo with enable_rear_zed=True immediately sees the rear AprilTag board without spinning!
    cfg = CostmapConfig()
    node = AutonomyNode(cfg, visualize=False, demo_mode=True, enable_ws=False, enable_rear_zed=True)
    for _ in range(3):
        node._last_step_time -= 0.05
        node._step_simulation()
    assert node.localizer.is_locked, "Rear ZED in --demo should lock onto rear AprilTag board immediately"


def test_video_streamer_ivf_annexb_and_raw_pipe() -> None:
    # 1. Verify exact IVF AV1 frame demuxing
    ivf_hdr = b"DKIF" + b"\x00" * 28
    f1 = b"\x12\x00\xAA\xBB\xCC"
    f2 = b"\x12\x00\x11\x22"
    raw_ivf = ivf_hdr + struct.pack("<IQ", len(f1), 0) + f1 + struct.pack("<IQ", len(f2), 1) + f2
    frames = list(iter_ivf_frames(io.BytesIO(raw_ivf)))
    assert frames == [f1, f2]

    # 2. Verify H.264 Annex-B Access Unit grouping (SPS+PPS+IDR -> AU1, P-slice -> AU2)
    sps = b"\x00\x00\x00\x01\x67\x42\x00\x1e"
    pps = b"\x00\x00\x00\x01\x68\xce\x3c\x80"
    idr = b"\x00\x00\x00\x01\x65\x88\x84\x21"
    psl = b"\x00\x00\x00\x01\x41\x9a\x22\x11"
    aus = list(iter_annexb_access_units(io.BytesIO(sps + pps + idr + psl)))
    assert len(aus) == 2 and aus[0] == (sps + pps + idr) and aus[1] == psl

    # 3. Verify live ffmpeg raw BGRA frame encoder pipeline emits compressed packets
    spec = select_encoder("av1")
    received: list[tuple[str, int, str]] = []
    worker = _RawFrameWorker(
        name="zed_front_left",
        spec=spec,
        out_width=160,
        out_height=96,
        fps=30,
        bitrate_kbps=250,
        on_frame=lambda name, data, fmt: received.append((name, len(data), fmt)),
    )
    try:
        dummy = np.zeros((96, 160, 4), dtype=np.uint8)
        for i in range(8):
            dummy[:, :, 1] = (i * 30) % 255
            worker._last_push_ts = 0.0  # bypass rate limit in test
            worker.push(dummy)
            time.sleep(0.03)
        # Wait briefly for ffmpeg to flush at least 1 encoded frame
        deadline = time.perf_counter() + 2.0
        while not received and time.perf_counter() < deadline:
            time.sleep(0.05)
    finally:
        worker.stop()

    assert len(received) >= 1, f"Expected encoded frames from {spec.encoder}, got none"
    assert received[0][0] == "zed_front_left" and received[0][1] > 0


if __name__ == "__main__":
    tests = [
        test_alexblox_craters_boulders_and_unknown,
        test_accumulator_denoising_and_ray_clearing,
        test_apriltag_multitag_averaging_and_yaw_transform,
        test_camera_6dof_extrinsics,
        test_supervisor_spin_init_align_yaw_and_fallbacks,
        test_autonomy_node_demo_apriltag_spin_navigate_and_align,
        test_ws_json_protocol_dispatch,
        test_dual_zed_odometry_fusion_and_failover,
        test_video_streamer_ivf_annexb_and_raw_pipe,
    ]
    for fn in tests:
        fn()
        print(f"[PASS] {fn.__name__}")
    print(f"ALL {len(tests)} AUTONOMY TESTS PASSED!")
