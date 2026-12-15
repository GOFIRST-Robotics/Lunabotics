# Lunabotics Autonomy Stack (`src/autonomy`)

Standalone Python autonomy stack for the UMN Lunabotics rover. It consumes ZED stereo RGB-D + VIO odometry, builds a denoised 2.5D terrain & crater costmap, localizes against one or more printed AprilTags, plans footprint-safe trajectories, manages stall/obstacle recovery fallbacks, and streams real-time drive headings over a **single-client Unix domain socket (NDJSON)** to the Zig `MFR` motor-control runtime (or a CLI client).

```mermaid
flowchart LR
    ZED["ZED Camera\n(Left RGB + XYZRGBA + VIO)"]
    AT["AprilTagLocalizer\n(apriltag.py)"]
    ACC["PointCloudAccumulator\n(accumulator.py)"]
    CM["AlexBlox\n(alexblox.py)"]
    SUP["NavigationSupervisor\n(supervisor.py)\nA* + Pure Pursuit + Fallbacks"]
    ZB["ZigBridge\n(zig_bridge.py AF_UNIX)"]
    ZIG["Zig MFR Runtime / CLI\n(CAN / VESC Drive)"]
    UI["DriverStationServer\n(driver_ui.py :8080)"]
    LAPTOP["Driver Laptop Browser\n(Cameras + Pull + Goals)"]
    RVIZ["RvizVisualizer\n(visualizers.py)"]

    ZED --> AT
    ZED --> ACC
    ACC --> CM
    AT -- "T_zed_board" --> SUP
    CM -- "Occ + SDF + Cost" --> SUP
    ZIG -- "NDJSON: set_goal / localize / cancel" --> ZB
    ZB --> SUP
    SUP -- "25 Hz NDJSON: drive_cmd" --> ZB
    ZB --> ZIG
    ZED -. "On-demand MJPEG" .-> UI
    CM -. "Pull Costmap" .-> UI
    ACC -. "Pull Point Cloud" .-> UI
    SUP <--> UI
    UI <--> LAPTOP
    SUP --> RVIZ
    CM --> RVIZ
```

---

## Quick Start

### 1. Interactive Demo (No ZED Camera Required)
Runs a simulated boulder + negative-$Z$ crater arena with a virtual AprilTag board behind the rover, live `ZigBridge` Unix socket at `/tmp/lunabotics_autonomy.sock`, the **Driver Station Web UI** at `http://localhost:8080`, and the 60 FPS RViz-style 3D viewer:
```bash
uv run python src/autonomy/costmap.py --demo
```
* To run **headless with only the Driver Station Web UI** (no local desktop 3D window):
  ```bash
  uv run python src/autonomy/costmap.py --demo --no-vis
  ```
* To test **spin-in-place AprilTag initialization** + AprilTag-frame goal navigation immediately:
  ```bash
  uv run python src/autonomy/costmap.py --demo --goal 7.0 1.2 --goal-frame apriltag
  ```

### 2. Live ZED Camera (Inside GPU Container or Host ZED Venv)
```bash
./scripts/enter_dev_container.sh -g         # Auto-activates /usr/local/zed/venv and forwards :8080 & :8767
python src/autonomy/costmap.py              # Single front ZED + Driver UI (:8080) + RViz + ZigBridge
python src/autonomy/costmap.py --no-vis     # Headless Jetson deployment mode (Driver UI :8080 stays active)
python src/autonomy/costmap.py --no-vis --usb-cams /dev/video0 /dev/video2  # ZED + USB webcams in Driver UI
python src/autonomy/costmap.py --rear-zed   # Dual front + rear ZED (fused VIO + dual AprilTag + rear mapping)
python src/autonomy/costmap.py --ui-port 8081  # Change Driver UI port (or pass --no-ui to disable it)
python src/autonomy/costmap.py --rear-zed --stream-foxglove --usb-cams /dev/video0 /dev/video2  # Optional Foxglove video (:8767)
python src/autonomy/costmap.py --svo run.svo2
python src/autonomy/costmap.py --ply room_scan.ply
```

---

## Driver Station Web UI (`driver_ui.py`)

A self-contained, offline-ready browser UI served directly from the rover on port **`8080`** (completely separate from `ZigBridge`). No Python packages or tools need to be installed on the driver laptop — just open:

* Local machine / Docker: **`http://localhost:8080`**
* Remote driver laptop over Wi-Fi: **`http://<rover-ip>:8080`**

### Features & Bandwidth Design
* **Live Cameras (Paused by Default)**: Lists ZED Front/Rear left feeds plus any `--usb-cams` (`/dev/video*`, auto-skipping ZED V4L2 devices). Each camera tile has **`Stream`**, **`Pause`**, and **`Snap`** (single JPEG frame) buttons along with adjustable **FPS** (`5 / 10 / 15`) and **JPEG quality** (`40% / 65% / 85%`). USB `ffmpeg` capture starts lazily on demand and stops automatically when idle.
* **On-Demand Pull Buttons** (zero background costmap/pointcloud streaming):
  * **`Pull Costmap`**: Fetches the AlexBlox grid cropped to observed bounds (`Cost` / `Occ & Craters` / `SDF` layers) with pan/zoom, live hover readout, planned path, robot footprint, and AprilTag marker.
  * **`Pull Point Cloud`**: Fetches a quantized (`int16` mm + `uint8` RGB) snapshot (`5k / 15k / 30k` pts) into an interactive 3D orbit/pan/zoom viewer.
  * **`Pull Pose / Tag`** (plus optional **`Auto 2 Hz`** toggle): Fetches estimated robot pose in both `world` and `apriltag` frames, AprilTag lock status, detected tag IDs, tag board world pose, supervisor state, and drive command.
  * **`Pull All`**: Fetches Pose/Tag, Costmap, and Point Cloud together and logs exact KB transferred.
* **Goal & Testing Controls**:
  * **Right-Click** anywhere on the 2D Costmap (or toggle **`Click Goal: ON`** and left-click) to send a `world`-frame goal directly to the rover.
  * Use the sidebar form to send numeric goals in either **`world`** or **`apriltag`** frame (with optional Tag ID and target Yaw), or click **`Cancel / Stop`**, **`Localize (Spin)`**, and **`Pause / Resume Autonomy`**.

### Configuration & CLI Flags
Configured under `"driver_ui"` in [config.json](file:///home/alex/Lunabotics/src/autonomy/config.json):
```json
"driver_ui": {
    "enabled": true,
    "host": "0.0.0.0",
    "port": 8080,
    "stream_width": 640,
    "stream_fps": 10,
    "stream_quality": 65
}
```
* `--ui-port PORT`: Override HTTP port (default `8080`).
* `--no-ui`: Disable the Driver Station Web UI server.
* `--usb-cams /dev/video0 ...`: Expose additional USB webcams in the camera grid.

### HTTP Endpoints
| Method & Path | Purpose |
|---|---|
| `GET /` | Driver Station Web UI ([driver_ui.html](file:///home/alex/Lunabotics/src/autonomy/driver_ui.html)) |
| `GET /api/cameras` | List registered camera feeds (`zed` / `usb`) |
| `GET /stream/<cam>?fps=10&q=65` | Live MJPEG stream for `<cam>` |
| `GET /api/camera/<cam>.jpg?q=65` | Single JPEG snapshot for `<cam>` |
| `GET /api/telemetry` | On-demand robot pose, AprilTag lock/board pose, and supervisor status |
| `GET /api/costmap` | On-demand cropped AlexBlox costmap, occupancy/craters, SDF & planned path |
| `GET /api/pointcloud?max_points=15000` | On-demand quantized 3D point cloud snapshot |
| `POST /api/goal` | Set goal: `{"x": 2.0, "y": 0.5, "frame": "world"\|"apriltag", "tag_id": null, "yaw_deg": null}` |
| `POST /api/cancel` | Cancel active goal and stop robot |
| `POST /api/localize` | Trigger spin-in-place AprilTag localization (`{"reset": false}`) |
| `POST /api/enabled` | Toggle software autonomy enable (`{"enabled": true}`) |

### RViz 3D Viewer Controls
| Input | Action |
|---|---|
| **`Right-Click`** on costmap | Set a navigation goal at the clicked world `(x, y)` |
| **`G`** + **`Left-Click`** (or top-left checkbox) | RViz-style `2D Nav Goal` click mode |
| **`C`** | Cancel active goal and stop robot |
| **`M`** | Cycle ground map layer: `Costmap` $\to$ `Occupancy + Craters` $\to$ `SDF` $\to$ `Hidden` |
| **`T`** | Toggle between **3D Perspective Orbit** and **2D Top-Down Orthographic** |
| **`P`** | Toggle 3D point cloud visibility |
| **`F`** | Focus camera on robot |

---

## Module Architecture

| File | Responsibility |
|---|---|
| [costmap.py](file:///home/alex/Lunabotics/src/autonomy/costmap.py) | CLI entrypoint and public exports |
| [config.py](file:///home/alex/Lunabotics/src/autonomy/config.py) & [config.json](file:///home/alex/Lunabotics/src/autonomy/config.json) | Dataclass + JSON parameters for robot dimensions, ZED, denoising, costmap, AprilTag board, planner, Pure Pursuit, supervisor fallbacks, and ZigBridge |
| [accumulator.py](file:///home/alex/Lunabotics/src/autonomy/accumulator.py) | 64-bit sorted voxel map with range gating, per-frame flying-pixel ROR, EMA sub-voxel smoothing, multi-frame hit confirmation, spherical depth-cone ray clearing of dynamic dust/obstacles, and periodic global SOR |
| [alexblox.py](file:///home/alex/Lunabotics/src/autonomy/alexblox.py) | **AlexBlox**: 2.5D elevation grid and two-pass local ground surface estimator classifying **positive boulders**, **negative-$Z$ craters**, and **steep slopes** into a tri-state grid (`-1` Unknown, `0` Verified Free, `1` Occupied) plus Euclidean SDF & gradient cost |
| [apriltag.py](file:///home/alex/Lunabotics/src/autonomy/apriltag.py) | Native C-backed `pupil-apriltags` (`apriltag3`) detector with `quad_decimate=2.0`, optical $\to$ ZED Z-up conversion, and confidence-weighted SE(3) averaging across multiple printed board tags |
| [planner.py](file:///home/alex/Lunabotics/src/autonomy/planner.py) | Footprint-aware 8-connected SDF-weighted A\* (`@numba.njit` when available, fast flat-list fallback), start/goal inflation snapping, cost-bounded string pulling, Chaikin corner smoothing, and `is_path_valid` collision checks |
| [controller.py](file:///home/alex/Lunabotics/src/autonomy/controller.py) | Regulated Pure Pursuit skid-steer follower with hysteretic turn-in-place pivoting (`PIVOT`), curvature & SDF speed scaling, smooth braking, and curvature-preserving left/right wheel saturation |
| [supervisor.py](file:///home/alex/Lunabotics/src/autonomy/supervisor.py) | Top-level navigation state machine & safety fallbacks (spin-to-find-tag, stall backup, drastic map-change safety hold, rescan sweep, tracking-loss stop) |
| [zig_bridge.py](file:///home/alex/Lunabotics/src/autonomy/zig_bridge.py) | Background `asyncio` single-client Unix socket (NDJSON) bridge accepting Zig/CLI requests and streaming `drive_cmd` at 25 Hz |
| [driver_ui.py](file:///home/alex/Lunabotics/src/autonomy/driver_ui.py) & [driver_ui.html](file:///home/alex/Lunabotics/src/autonomy/driver_ui.html) | Standalone HTTP + MJPEG Driver Station Web UI (`:8080`) for live cameras, on-demand costmap/pointcloud/pose/AprilTag pulls, and goal testing |
| [camera_stream.py](file:///home/alex/Lunabotics/src/autonomy/camera_stream.py) | Optional GPU-accelerated H.264/AV1 Foxglove video server (`:8767`) for ZED and USB webcams |
| [visualizers.py](file:///home/alex/Lunabotics/src/autonomy/visualizers.py) | 60 FPS PyVista 3D RViz viewer (2-triangle GPU-textured costmap + persistent in-place actors + ray-plane goal picking) and optional 2D 4-panel Matplotlib inspector |
| [node.py](file:///home/alex/Lunabotics/src/autonomy/node.py) | Top-level `AutonomyNode` orchestrator (live ZED, `.svo2`, `--ply`, and `--demo` simulation) |

---

## Coordinate Frames & Multi-Tag Board Setup

All navigation frames are **Right-Handed Z-Up** in metres:
* **`zed_world`**: ZED VIO tracking frame (origin where camera boots).
* **`apriltag` / Board Frame**:
  * **`+X`**: Points straight **out of the printed tag wall** into the arena.
  * **`+Y`**: Points **left** when standing at the tag facing into the arena.
  * **`+Z`**: Points **up**.
* **Printing on US Letter (`8.5 × 11 in`) Paper**:
  * Default tag family is **`tag36h11`** with physical black-border edge length **`0.165 m`** (`16.5 cm` / `6.5 in`, leaving a clean white quiet zone on standard letter paper).
  * To improve yaw & position accuracy, print 2–3 tags (`ID 0, 1, 2`) and tape them side-by-side at known offsets in `apriltag.tag_layout` inside [config.json](file:///home/alex/Lunabotics/src/autonomy/config.json):
    ```json
    "tag_layout": {
        "0": {"xyz": [0.0,  0.00, 0.0], "yaw_rad": 0.0},
        "1": {"xyz": [0.0,  0.28, 0.0], "yaw_rad": 0.0},
        "2": {"xyz": [0.0, -0.28, 0.0], "yaw_rad": 0.0}
    }
    ```
  * Whenever multiple tags are visible, `AprilTagLocalizer` fuses them via confidence-weighted SE(3) averaging ($\text{weight} = \text{margin} / d^2$) into one `T_zed_board` anchor.

---

## Navigation State Machine & Safety Fallbacks

| State | Motion | Behavior / Trigger |
|---|---|---|
| `IDLE` / `DISABLED` | Stopped (`0, 0`) | Waiting for goal or software-disabled by Zig |
| `SEARCHING_FOR_TAG` | Slow spin (`v=0, ω=0.35 rad/s`) | Automatically entered on `localize` or an `apriltag`-frame goal before tag lock; times out into `TAG_NOT_FOUND` after `450°` |
| `PIVOTING` | Turn in place (`v=0`) | Heading error to lookahead exceeds `45°` (exits below `23°`) |
| `TRACKING` | Pure Pursuit `(v, ω)` | Following smoothed AlexBlox SDF-safe trajectory |
| `ALIGNING_YAW` | Turn in place (`v=0`) | Aligning to requested final `goal.yaw` within `~5°` before latching `GOAL_REACHED` |
| `HOLD_REPLAN` | Stopped (`0, 0`) | Triggered immediately if `> 8%` of local free cells flip occupied, AprilTag anchor jumps `> 0.40 m`, or `is_path_valid` fails |
| `RECOVERING_BACKUP` | Reverse (`-0.25 m/s` for `1.5 s`) | Triggered when robot makes `< 0.10 m` progress over `3.5 s` (checks rear clearance first, then replans; escalates to `STALLED` after 3 retries) |
| `RECOVERING_RESCAN` | Gentle yaw sweep (`±0.25 rad/s`) | Triggered when planner cannot find a path (allows temporal ray-clearing to clear dust/noise; escalates to `BLOCKED` after 3 retries) |
| `TRACKING_LOST` | Stopped (`0, 0`) | ZED VIO tracking left `OK` for `> 0.30 s` |
| `GOAL_REACHED` | Stopped (`0, 0`) | Within `goal_tolerance_m` (`0.15 m`) of target |

---

## ZigBridge NDJSON API (Python Server $\leftrightarrow$ Zig / CLI Client)

Default endpoint: **`/tmp/lunabotics_autonomy.sock`** (configurable via `config.json` or `--zig-socket`).
Only **one client** may be connected at a time (either the Zig runtime or a CLI tool); extra connections receive a busy `ack` error and are closed immediately.

### Zig $\to$ Python (Requests)
```json
// 1. Navigate to (x, y) relative to the AprilTag board (spins to find tag first if unlocked!)
{"type": "set_goal", "frame": "apriltag", "x": 6.5, "y": 1.0, "tag_id": 0, "yaw": 0.0}

// 2. Spin in place until AprilTag locks (without driving to a goal yet)
{"type": "localize", "reset": false}

// 3. Cancel active navigation and stop motors
{"type": "cancel_goal"}

// 4. Software enable / pause gate
{"type": "set_enabled", "enabled": true}

// 5. Heartbeat / latency check -> replies with {"type": "pong", ...}
{"type": "ping", "ts_ms": 1733684000000}
```

### Python $\to$ Zig (25 Hz `drive_cmd` Stream)
Flat JSON object designed for zero-hassle parsing in Zig with `std.json.parseFromSlice`:
```json
{
  "type": "drive_cmd",
  "seq": 142,
  "ts_ms": 1733684000120,
  "state": "TRACKING",
  "reason": "Tracking trajectory",
  "enabled": true,
  "drive_active": true,
  "target_heading_rad": 0.4215,
  "heading_error_rad": 0.0812,
  "linear_vel_mps": 0.65,
  "angular_vel_radps": 0.24,
  "left_vel_mps": 0.59,
  "right_vel_mps": 0.71,
  "dist_to_goal_m": 2.34,
  "tag_locked": true,
  "detected_tags": [0, 1],
  "recovery_count": 0,
  "robot_x_tag": 1.85,
  "robot_y_tag": -0.12,
  "robot_yaw_tag": 0.34
}
```

> **Zig Safety Watchdog Contract**: Zig should command `0` velocity to the VESCs whenever `(now_ms - last_drive_cmd.ts_ms) > 250` OR `drive_active == false`.

### Example Zig Struct (`std.json.parseFromSlice`)
```zig
pub const DriveCmd = struct {
    type: []const u8,
    seq: u64,
    ts_ms: i64,
    state: []const u8,
    reason: []const u8,
    enabled: bool,
    drive_active: bool,
    target_heading_rad: f64,
    heading_error_rad: f64,
    linear_vel_mps: f64,
    angular_vel_radps: f64,
    left_vel_mps: f64,
    right_vel_mps: f64,
    dist_to_goal_m: f64,
    tag_locked: bool,
    recovery_count: u32,
    robot_x_tag: ?f64 = null,
    robot_y_tag: ?f64 = null,
    robot_yaw_tag: ?f64 = null,
};
```

### Quick CLI Test from Terminal
While `uv run python src/autonomy/costmap.py --demo` is running, send an AprilTag-frame goal from a second terminal:
```bash
python3 -c '
import json, socket
with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
    s.connect("/tmp/lunabotics_autonomy.sock")
    f = s.makefile("rw", encoding="utf-8", newline="\n")
    f.write(json.dumps({"type": "set_goal", "frame": "apriltag", "x": 7.0, "y": 1.2}) + "\n")
    f.flush()
    for _ in range(10):
        print(f.readline().strip())
'
```
