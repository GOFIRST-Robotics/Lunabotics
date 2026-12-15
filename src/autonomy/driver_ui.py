"""
driver_ui.py — Driver Station Web UI Server (HTTP + MJPEG + On-Demand Snapshots).

Completely separate from `ZigBridge` (which is the single-client Unix socket IPC
for Zig MFR / CLI control). This server runs in its own daemon thread so a
driver laptop on Wi-Fi can open `http://<rover-ip>:8080` in any browser to:

  - View live low-bandwidth camera feeds (ZED left cams + USB webcams) with
    per-camera Stream / Pause / Single-Snap controls and adjustable FPS/quality.
  - Pull the latest 2.5D AlexBlox Costmap (cropped to observed bounds) on demand.
  - Pull the latest denoised 3D Point Cloud (quantized int16 mm + uint8 RGB) on demand.
  - Pull the latest estimated Robot Pose + AprilTag board state & telemetry on demand.
  - Set goal points (click on costmap or numeric World / AprilTag form), trigger
    spin-in-place localization, cancel/stop, or toggle autonomy enable for testing.

Zero heavy background streaming: costmap & point cloud bytes are only serialized
and sent over the network when the operator explicitly clicks a Pull button.
"""

from __future__ import annotations

import base64
import io
import json
import math
import shutil
import subprocess
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable, Optional
from urllib.parse import parse_qs, urlparse

import numpy as np

try:
    from PIL import Image as _PILImage
    _HAS_PIL = True
except ImportError:
    _PILImage = None  # type: ignore[assignment]
    _HAS_PIL = False


TelemetryProvider = Callable[[], dict[str, Any]]
CostmapProvider = Callable[[], dict[str, Any]]
PointCloudProvider = Callable[[int], dict[str, Any]]
SetGoalHandler = Callable[[float, float, str, Optional[int], Optional[float]], None]
CancelHandler = Callable[[], None]
LocalizeHandler = Callable[[bool], None]
EnableHandler = Callable[[bool], None]

_UI_HTML_PATH = Path(__file__).parent / "driver_ui.html"


def _encode_jpeg(frame: np.ndarray, max_width: int = 640, quality: int = 65) -> Optional[bytes]:
    """Encode an HxWx(3|4) uint8 BGRA/BGR/RGB image to JPEG bytes."""
    if frame is None or frame.ndim < 2 or frame.size == 0:
        return None

    arr = frame
    if arr.dtype != np.uint8:
        arr = np.clip(arr, 0, 255).astype(np.uint8)

    # ZED retrieve_image returns BGRA (4 channels); convert to RGB
    if arr.ndim == 3 and arr.shape[2] == 4:
        rgb = arr[:, :, 2::-1]
    elif arr.ndim == 3 and arr.shape[2] == 3:
        rgb = arr
    else:
        rgb = np.stack([arr, arr, arr], axis=-1) if arr.ndim == 2 else arr[:, :, :3]

    h, w = rgb.shape[:2]
    if max_width > 0 and w > max_width:
        stride = max(1, int(round(w / max_width)))
        if stride > 1:
            rgb = rgb[::stride, ::stride]

    if _HAS_PIL and _PILImage is not None:
        img = _PILImage.fromarray(rgb)
        if max_width > 0 and img.width > max_width:
            new_h = max(2, int(round(img.height * (max_width / img.width))))
            img = img.resize((max_width, new_h))
        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=max(15, min(95, int(quality))))
        return buf.getvalue()

    return None


def _v4l2_device_name(device_path: str) -> str:
    dev_name = device_path.rstrip("/").rsplit("/", 1)[-1]
    sysfs = f"/sys/class/video4linux/{dev_name}/name"
    try:
        with open(sysfs, "r", encoding="utf-8", errors="replace") as f:
            return f.read().strip()
    except OSError:
        return ""


class _UsbMjpegCapture:
    """
    Lazy on-demand V4L2 -> MJPEG capture via ffmpeg.
    Starts only when a browser requests frames and auto-stops after idle_timeout_s
    so unused USB cameras consume zero CPU and zero USB bandwidth.
    """

    def __init__(
        self,
        device_path: str,
        name: str,
        width: int = 640,
        height: int = 360,
        fps: int = 12,
        idle_timeout_s: float = 15.0,
    ) -> None:
        self.device_path = device_path
        self.name = name
        self.width = int(width)
        self.height = int(height)
        self.fps = int(fps)
        self.idle_timeout_s = float(idle_timeout_s)

        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._latest_jpg: Optional[bytes] = None
        self._seq: int = 0
        self._last_access: float = 0.0
        self._running = False
        self._proc: Optional[subprocess.Popen] = None
        self._thread: Optional[threading.Thread] = None

    def get_frame(self, last_seq: int = -1, timeout: float = 1.5) -> tuple[Optional[bytes], int]:
        with self._lock:
            self._last_access = time.monotonic()
            if not self._running:
                self._start_locked()
            if self._seq == last_seq:
                self._cond.wait(timeout=timeout)
            return self._latest_jpg, self._seq

    def _start_locked(self) -> None:
        if self._running or shutil.which("ffmpeg") is None:
            return
        self._running = True
        self._thread = threading.Thread(
            target=self._run,
            name=f"ui-mjpeg-{self.name}",
            daemon=True,
        )
        self._thread.start()

    def _run(self) -> None:
        cmd = [
            "ffmpeg", "-hide_banner", "-loglevel", "error",
            "-f", "v4l2",
            "-framerate", str(self.fps),
            "-video_size", f"{self.width}x{self.height}",
            "-i", self.device_path,
            "-vf", f"scale={self.width}:{self.height}",
            "-r", str(self.fps),
            "-q:v", "6",
            "-f", "mjpeg",
            "pipe:1",
        ]
        try:
            self._proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                bufsize=0,
            )
            assert self._proc.stdout is not None
            buf = bytearray()
            while self._running:
                if (time.monotonic() - self._last_access) > self.idle_timeout_s:
                    break
                chunk = self._proc.stdout.read(16384)
                if not chunk:
                    break
                buf.extend(chunk)
                # Extract complete JPEG frames bounded by SOI (FFD8) .. EOI (FFD9)
                while True:
                    soi = buf.find(b"\xff\xd8")
                    if soi < 0:
                        buf.clear()
                        break
                    if soi > 0:
                        del buf[:soi]
                    eoi = buf.find(b"\xff\xd9", 2)
                    if eoi < 0:
                        if len(buf) > 2_000_000:
                            buf.clear()
                        break
                    jpg = bytes(buf[: eoi + 2])
                    del buf[: eoi + 2]
                    with self._lock:
                        self._latest_jpg = jpg
                        self._seq += 1
                        self._cond.notify_all()
        except Exception as exc:
            print(f"[DriverUI] USB camera '{self.name}' ({self.device_path}) capture ended: {exc}")
        finally:
            self.stop()

    def stop(self) -> None:
        self._running = False
        proc = self._proc
        self._proc = None
        if proc is not None:
            try:
                proc.terminate()
                proc.wait(timeout=1.0)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass
        with self._lock:
            self._cond.notify_all()


class _ThreadedHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class DriverStationServer:
    """
    Standalone HTTP + MJPEG Driver Station UI server.
    Runs completely independently from `ZigBridge`.
    """

    def __init__(
        self,
        host: str = "0.0.0.0",
        port: int = 8080,
        stream_width: int = 640,
        stream_fps: int = 10,
        stream_quality: int = 65,
        get_telemetry: Optional[TelemetryProvider] = None,
        get_costmap: Optional[CostmapProvider] = None,
        get_pointcloud: Optional[PointCloudProvider] = None,
        on_set_goal: Optional[SetGoalHandler] = None,
        on_cancel_goal: Optional[CancelHandler] = None,
        on_localize: Optional[LocalizeHandler] = None,
        on_set_enabled: Optional[EnableHandler] = None,
    ) -> None:
        self.host = str(host)
        self.port = int(port)
        self.stream_width = int(stream_width)
        self.stream_fps = max(1, int(stream_fps))
        self.stream_quality = max(15, min(95, int(stream_quality)))

        self._get_telemetry = get_telemetry
        self._get_costmap = get_costmap
        self._get_pointcloud = get_pointcloud
        self._on_set_goal = on_set_goal
        self._on_cancel_goal = on_cancel_goal
        self._on_localize = on_localize
        self._on_set_enabled = on_set_enabled

        # Live camera frame buffers (in-process ZED or demo cameras)
        self._cam_lock = threading.Lock()
        self._cam_cond = threading.Condition(self._cam_lock)
        self._cam_frames: dict[str, np.ndarray] = {}
        self._cam_seqs: dict[str, int] = {}
        self._cam_labels: dict[str, str] = {}
        self._cam_active_viewers: dict[str, int] = {}
        self._usb_cams: dict[str, _UsbMjpegCapture] = {}

        self._httpd: Optional[_ThreadedHTTPServer] = None
        self._thread: Optional[threading.Thread] = None
        self._alive = False
        self._bound_port: int = self.port

    @property
    def is_running(self) -> bool:
        return self._alive

    @property
    def bound_port(self) -> int:
        return self._bound_port

    def has_camera_viewers(self, name: Optional[str] = None) -> bool:
        """True if any browser is currently viewing MJPEG camera streams."""
        with self._cam_lock:
            if name is not None:
                return self._cam_active_viewers.get(name, 0) > 0
            return any(v > 0 for v in self._cam_active_viewers.values())

    def register_camera(self, name: str, label: Optional[str] = None) -> None:
        """Pre-register an in-process camera name so it appears in the UI immediately."""
        with self._cam_lock:
            self._cam_labels[name] = label or name
            self._cam_seqs.setdefault(name, 0)

    def push_camera_frame(self, name: str, frame: np.ndarray, label: Optional[str] = None) -> None:
        """Store latest camera frame (non-blocking; JPEG encoding only happens when viewed)."""
        if not self._alive:
            return
        with self._cam_lock:
            self._cam_frames[name] = frame.copy()
            self._cam_seqs[name] = self._cam_seqs.get(name, 0) + 1
            if label is not None or name not in self._cam_labels:
                self._cam_labels[name] = label or name
            self._cam_cond.notify_all()

    def add_usb_camera(
        self,
        device_path: str,
        name: Optional[str] = None,
        skip_zed: bool = True,
    ) -> None:
        """Register a `/dev/videoN` USB webcam for on-demand MJPEG streaming."""
        if skip_zed:
            card = _v4l2_device_name(device_path)
            if "zed" in card.lower() or "stereolabs" in card.lower():
                print(
                    f"[DriverUI] Skipping '{device_path}' ({card}) — "
                    f"reserved for ZED SDK"
                )
                return
        cam_name = name or device_path.strip("/").replace("/", "_")
        card = _v4l2_device_name(device_path)
        label = f"{cam_name} ({card})" if card else f"{cam_name} ({device_path})"
        with self._cam_lock:
            self._usb_cams[cam_name] = _UsbMjpegCapture(
                device_path=device_path,
                name=cam_name,
                width=self.stream_width,
                height=max(2, int(round(self.stream_width * 9 / 16))),
                fps=self.stream_fps,
            )
            self._cam_labels[cam_name] = label
        print(f"[DriverUI] Registered USB webcam '{device_path}' -> /stream/{cam_name}")

    def list_cameras(self) -> list[dict[str, Any]]:
        with self._cam_lock:
            names = list(self._cam_labels.keys())
            return [
                {
                    "name": n,
                    "label": self._cam_labels.get(n, n),
                    "source": "usb" if n in self._usb_cams else "zed",
                    "has_frame": (n in self._usb_cams) or (n in self._cam_frames),
                }
                for n in names
            ]

    def get_camera_jpeg(
        self,
        name: str,
        last_seq: int = -1,
        quality: Optional[int] = None,
        timeout: float = 1.0,
    ) -> tuple[Optional[bytes], int]:
        with self._cam_lock:
            usb = self._usb_cams.get(name)
        if usb is not None:
            return usb.get_frame(last_seq=last_seq, timeout=timeout)

        with self._cam_lock:
            if self._cam_seqs.get(name, 0) == last_seq:
                self._cam_cond.wait(timeout=timeout)
            frame = self._cam_frames.get(name)
            seq = self._cam_seqs.get(name, 0)

        if frame is None:
            return None, seq
        q = self.stream_quality if quality is None else quality
        return _encode_jpeg(frame, max_width=self.stream_width, quality=q), seq

    def start(self) -> bool:
        """Start the Driver Station HTTP server in a daemon thread."""
        if self._alive:
            return True

        server_ref = self

        class _Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                # Silence noisy per-request HTTP logs
                return

            def _send_bytes(
                self,
                data: bytes,
                content_type: str,
                status: int = HTTPStatus.OK,
            ) -> None:
                self.send_response(status)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(data)

            def _send_json(self, obj: dict[str, Any], status: int = HTTPStatus.OK) -> None:
                raw = json.dumps(obj, separators=(",", ":")).encode("utf-8")
                self._send_bytes(raw, "application/json; charset=utf-8", status=status)

            def _read_json_body(self) -> Optional[dict[str, Any]]:
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                except ValueError:
                    return None
                if length <= 0 or length > 1_000_000:
                    return {}
                try:
                    raw = self.rfile.read(length)
                    data = json.loads(raw.decode("utf-8"))
                    return data if isinstance(data, dict) else None
                except Exception:
                    return None

            def do_OPTIONS(self) -> None:
                self.send_response(HTTPStatus.NO_CONTENT)
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
                self.send_header("Access-Control-Allow-Headers", "Content-Type")
                self.send_header("Content-Length", "0")
                self.end_headers()

            def do_GET(self) -> None:
                parsed = urlparse(self.path)
                path = parsed.path
                qs = parse_qs(parsed.query)

                if path in ("/", "/index.html"):
                    try:
                        html = _UI_HTML_PATH.read_bytes()
                    except OSError as exc:
                        self._send_json({"ok": False, "error": f"UI file missing: {exc}"}, HTTPStatus.INTERNAL_SERVER_ERROR)
                        return
                    self._send_bytes(html, "text/html; charset=utf-8")
                    return

                if path == "/api/cameras":
                    self._send_json({"cameras": server_ref.list_cameras()})
                    return

                if path == "/api/telemetry":
                    if server_ref._get_telemetry is None:
                        self._send_json({"ok": False, "error": "Telemetry unavailable"}, HTTPStatus.SERVICE_UNAVAILABLE)
                        return
                    try:
                        data = server_ref._get_telemetry()
                        data["cameras"] = server_ref.list_cameras()
                        self._send_json(data)
                    except Exception as exc:
                        self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.INTERNAL_SERVER_ERROR)
                    return

                if path == "/api/costmap":
                    if server_ref._get_costmap is None:
                        self._send_json({"ok": False, "error": "Costmap unavailable"}, HTTPStatus.SERVICE_UNAVAILABLE)
                        return
                    try:
                        self._send_json(server_ref._get_costmap())
                    except Exception as exc:
                        self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.INTERNAL_SERVER_ERROR)
                    return

                if path == "/api/pointcloud":
                    if server_ref._get_pointcloud is None:
                        self._send_json({"ok": False, "error": "Point cloud unavailable"}, HTTPStatus.SERVICE_UNAVAILABLE)
                        return
                    try:
                        max_pts = int(qs.get("max_points", ["20000"])[0])
                        max_pts = max(500, min(60000, max_pts))
                    except ValueError:
                        max_pts = 20000
                    try:
                        self._send_json(server_ref._get_pointcloud(max_pts))
                    except Exception as exc:
                        self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.INTERNAL_SERVER_ERROR)
                    return

                if path.startswith("/api/camera/") and path.endswith(".jpg"):
                    cam_name = path[len("/api/camera/") : -len(".jpg")]
                    try:
                        quality = int(qs.get("q", [str(server_ref.stream_quality)])[0])
                    except ValueError:
                        quality = server_ref.stream_quality
                    jpg, _ = server_ref.get_camera_jpeg(cam_name, last_seq=-1, quality=quality, timeout=1.5)
                    if jpg is None:
                        self._send_json({"ok": False, "error": f"No frame available for '{cam_name}'"}, HTTPStatus.NOT_FOUND)
                        return
                    self._send_bytes(jpg, "image/jpeg")
                    return

                if path.startswith("/stream/"):
                    cam_name = path[len("/stream/") :]
                    self._stream_mjpeg(cam_name, qs)
                    return

                self._send_json({"ok": False, "error": "Not found"}, HTTPStatus.NOT_FOUND)

            def _stream_mjpeg(self, cam_name: str, qs: dict[str, list[str]]) -> None:
                try:
                    fps = max(1, min(30, int(qs.get("fps", [str(server_ref.stream_fps)])[0])))
                except ValueError:
                    fps = server_ref.stream_fps
                try:
                    quality = max(15, min(95, int(qs.get("q", [str(server_ref.stream_quality)])[0])))
                except ValueError:
                    quality = server_ref.stream_quality

                boundary = b"lunaboticsframe"
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={boundary.decode()}")
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                self.send_header("Pragma", "no-cache")
                self.send_header("Connection", "close")
                self.end_headers()

                with server_ref._cam_lock:
                    server_ref._cam_active_viewers[cam_name] = server_ref._cam_active_viewers.get(cam_name, 0) + 1

                period = 1.0 / float(fps)
                last_seq = -1
                try:
                    while server_ref._alive:
                        t0 = time.monotonic()
                        jpg, seq = server_ref.get_camera_jpeg(
                            cam_name,
                            last_seq=last_seq,
                            quality=quality,
                            timeout=1.0,
                        )
                        if jpg is not None:
                            last_seq = seq
                            part = (
                                b"--" + boundary + b"\r\n"
                                b"Content-Type: image/jpeg\r\n"
                                b"Content-Length: " + str(len(jpg)).encode("ascii") + b"\r\n\r\n"
                                + jpg + b"\r\n"
                            )
                            self.wfile.write(part)
                            self.wfile.flush()
                        elapsed = time.monotonic() - t0
                        if elapsed < period:
                            time.sleep(period - elapsed)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    with server_ref._cam_lock:
                        cur = server_ref._cam_active_viewers.get(cam_name, 1) - 1
                        server_ref._cam_active_viewers[cam_name] = max(0, cur)

            def do_POST(self) -> None:
                parsed = urlparse(self.path)
                path = parsed.path
                body = self._read_json_body()
                if body is None:
                    self._send_json({"ok": False, "detail": "Invalid JSON body"}, HTTPStatus.BAD_REQUEST)
                    return

                if path == "/api/goal":
                    if "x" not in body or "y" not in body:
                        self._send_json({"ok": False, "detail": "Missing required fields 'x' and 'y'"}, HTTPStatus.BAD_REQUEST)
                        return
                    try:
                        gx = float(body["x"])
                        gy = float(body["y"])
                        frame = str(body.get("frame", "world")).lower().strip()
                        if frame not in ("world", "apriltag"):
                            raise ValueError("frame must be 'world' or 'apriltag'")
                        tag_id = int(body["tag_id"]) if body.get("tag_id") is not None else None
                        yaw_rad: Optional[float] = None
                        if body.get("yaw_rad") is not None:
                            yaw_rad = float(body["yaw_rad"])
                        elif body.get("yaw_deg") is not None and str(body["yaw_deg"]).strip() != "":
                            yaw_rad = math.radians(float(body["yaw_deg"]))
                    except (TypeError, ValueError) as exc:
                        self._send_json({"ok": False, "detail": f"Invalid goal parameter: {exc}"}, HTTPStatus.BAD_REQUEST)
                        return

                    if server_ref._on_set_goal is not None:
                        server_ref._on_set_goal(gx, gy, frame, tag_id, yaw_rad)
                    self._send_json({
                        "ok": True,
                        "detail": f"Goal set ({gx:.2f}, {gy:.2f}) in '{frame}' frame",
                    })
                    return

                if path == "/api/cancel":
                    if server_ref._on_cancel_goal is not None:
                        server_ref._on_cancel_goal()
                    self._send_json({"ok": True, "detail": "Goal cancelled & stop commanded"})
                    return

                if path == "/api/localize":
                    reset = bool(body.get("reset", False))
                    if server_ref._on_localize is not None:
                        server_ref._on_localize(reset)
                    self._send_json({"ok": True, "detail": f"AprilTag localization started (reset={reset})"})
                    return

                if path == "/api/enabled":
                    enabled = bool(body.get("enabled", True))
                    if server_ref._on_set_enabled is not None:
                        server_ref._on_set_enabled(enabled)
                    self._send_json({"ok": True, "detail": f"Autonomy enabled={enabled}"})
                    return

                self._send_json({"ok": False, "detail": "Not found"}, HTTPStatus.NOT_FOUND)

        try:
            self._httpd = _ThreadedHTTPServer((self.host, self.port), _Handler)
            self._bound_port = int(self._httpd.server_address[1])
            self._alive = True
            self._thread = threading.Thread(
                target=self._httpd.serve_forever,
                kwargs={"poll_interval": 0.25},
                name="driver-ui-http",
                daemon=True,
            )
            self._thread.start()
            print(f"[DriverUI] Web dashboard listening on http://{self.host}:{self._bound_port}")
            return True
        except Exception as exc:
            print(f"[DriverUI] Failed to start on {self.host}:{self.port}: {exc}")
            self._alive = False
            return False

    def stop(self) -> None:
        self._alive = False
        with self._cam_lock:
            self._cam_cond.notify_all()
            usb_list = list(self._usb_cams.values())
            self._usb_cams.clear()
        for usb in usb_list:
            try:
                usb.stop()
            except Exception:
                pass
        if self._httpd is not None:
            try:
                self._httpd.shutdown()
                self._httpd.server_close()
            except Exception:
                pass
            self._httpd = None
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None


# ---------------------------------------------------------------------------
# Compact Snapshot Serializers (called on-demand from AutonomyNode)
# ---------------------------------------------------------------------------

def serialize_costmap_snapshot(
    costmap: Any,
    robot_pos: np.ndarray,
    robot_heading: float,
    goal_world_xy: Optional[tuple[float, float]] = None,
    plan_result: Any = None,
    tag_board_T: Optional[np.ndarray] = None,
    tag_locked: bool = False,
    pad_m: float = 2.0,
) -> dict[str, Any]:
    """
    Serialize the AlexBlox 2.5D costmap cropped around observed cells + robot/goal
    into compact base64 uint8 layers for fast on-demand pulls over Wi-Fi.

    Occupancy encoding (uint8):
      0 = UNKNOWN, 1 = FREE, 2 = OCCUPIED, 3 = CRATER
    """
    occ = costmap.occupancy
    craters = costmap.crater_mask
    cost = costmap.cost
    sdf = costmap.sdf
    cfg = costmap.cfg
    res = float(cfg.map_resolution_m)
    rows, cols = occ.shape

    observed = occ != -1
    r_bot, c_bot = costmap.world_to_cell(float(robot_pos[0]), float(robot_pos[1]))
    pad_cells = max(4, int(round(pad_m / res)))

    if np.any(observed):
        obs_r, obs_c = np.nonzero(observed)
        r0 = max(0, min(int(obs_r.min()), r_bot) - pad_cells)
        r1 = min(rows, max(int(obs_r.max()), r_bot) + pad_cells + 1)
        c0 = max(0, min(int(obs_c.min()), c_bot) - pad_cells)
        c1 = min(cols, max(int(obs_c.max()), c_bot) + pad_cells + 1)
    else:
        half = max(20, int(round(4.0 / res)))
        r0 = max(0, r_bot - half)
        r1 = min(rows, r_bot + half + 1)
        c0 = max(0, c_bot - half)
        c1 = min(cols, c_bot + half + 1)

    if goal_world_xy is not None:
        rg, cg = costmap.world_to_cell(float(goal_world_xy[0]), float(goal_world_xy[1]))
        r0 = max(0, min(r0, rg - pad_cells))
        r1 = min(rows, max(r1, rg + pad_cells + 1))
        c0 = max(0, min(c0, cg - pad_cells))
        c1 = min(cols, max(c1, cg + pad_cells + 1))

    occ_crop = occ[r0:r1, c0:c1]
    crater_crop = craters[r0:r1, c0:c1]
    cost_crop = cost[r0:r1, c0:c1]
    sdf_crop = sdf[r0:r1, c0:c1]

    occ_u8 = np.zeros(occ_crop.shape, dtype=np.uint8)
    occ_u8[occ_crop == 0] = 1
    occ_u8[occ_crop == 1] = 2
    occ_u8[crater_crop] = 3

    cost_u8 = np.clip(np.round(cost_crop * 255.0), 0, 255).astype(np.uint8)
    sdf_max = max(float(cfg.sdf_truncation_m), 1e-6)
    sdf_u8 = np.clip(np.round((sdf_crop / sdf_max) * 255.0), 0, 255).astype(np.uint8)

    path_xy: list[list[float]] = []
    if plan_result is not None and getattr(plan_result, "success", False):
        wps = getattr(plan_result, "waypoints", None)
        if wps is not None and len(wps) > 0:
            path_xy = [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in wps]

    tag_board: Optional[dict[str, float]] = None
    if tag_board_T is not None:
        tag_board = {
            "x": round(float(tag_board_T[0, 3]), 4),
            "y": round(float(tag_board_T[1, 3]), 4),
            "z": round(float(tag_board_T[2, 3]), 4),
            "yaw_rad": round(float(math.atan2(tag_board_T[1, 0], tag_board_T[0, 0])), 4),
        }

    return {
        "ts_ms": int(time.time() * 1000),
        "rows": int(occ_u8.shape[0]),
        "cols": int(occ_u8.shape[1]),
        "resolution_m": res,
        "origin_x_m": round(float(cfg.map_origin_x_m) + c0 * res, 4),
        "origin_y_m": round(float(cfg.map_origin_y_m) + r0 * res, 4),
        "sdf_truncation_m": sdf_max,
        "robot_radius_m": float(cfg.robot_footprint_radius_m),
        "robot": {
            "x": round(float(robot_pos[0]), 4),
            "y": round(float(robot_pos[1]), 4),
            "z": round(float(robot_pos[2]), 4),
            "yaw_rad": round(float(robot_heading), 4),
        },
        "goal_world_xy": (
            [round(float(goal_world_xy[0]), 4), round(float(goal_world_xy[1]), 4)]
            if goal_world_xy is not None
            else None
        ),
        "path_world_xy": path_xy,
        "tag_locked": bool(tag_locked),
        "tag_board": tag_board,
        "stats": {
            "free_cells": int(np.count_nonzero(occ == 0)),
            "occupied_cells": int(np.count_nonzero(occ == 1)),
            "crater_cells": int(np.count_nonzero(craters)),
        },
        "occ_u8_b64": base64.b64encode(occ_u8.tobytes()).decode("ascii"),
        "cost_u8_b64": base64.b64encode(cost_u8.tobytes()).decode("ascii"),
        "sdf_u8_b64": base64.b64encode(sdf_u8.tobytes()).decode("ascii"),
    }


def serialize_pointcloud_snapshot(
    points: np.ndarray,
    colors: Optional[np.ndarray],
    robot_pos: np.ndarray,
    robot_heading: float,
    goal_world_xy: Optional[tuple[float, float]] = None,
    tag_board_T: Optional[np.ndarray] = None,
    max_points: int = 20000,
) -> dict[str, Any]:
    """
    Serialize the latest denoised 3D point cloud into a bandwidth-compact payload:
      - XYZ quantized to int16 millimetres (covers +/- 32.7 m at 1 mm precision)
      - RGB quantized to uint8 (3 bytes per point)
    """
    total_points = int(len(points)) if points is not None else 0
    if total_points == 0:
        xyz_b64 = ""
        rgb_b64 = ""
        sent_count = 0
    else:
        if total_points > max_points:
            stride = max(1, total_points // max_points)
            pts = points[::stride][:max_points]
            cols = colors[::stride][:max_points] if (colors is not None and len(colors) == total_points) else None
        else:
            pts = points
            cols = colors if (colors is not None and len(colors) == total_points) else None

        sent_count = int(len(pts))
        xyz_mm = np.clip(np.round(pts * 1000.0), -32767, 32767).astype("<i2")
        if cols is not None:
            rgb_u8 = np.clip(np.round(cols * 255.0), 0, 255).astype(np.uint8)
        else:
            rgb_u8 = np.full((sent_count, 3), 200, dtype=np.uint8)

        xyz_b64 = base64.b64encode(xyz_mm.tobytes()).decode("ascii")
        rgb_b64 = base64.b64encode(rgb_u8.tobytes()).decode("ascii")

    tag_board: Optional[dict[str, float]] = None
    if tag_board_T is not None:
        tag_board = {
            "x": round(float(tag_board_T[0, 3]), 4),
            "y": round(float(tag_board_T[1, 3]), 4),
            "z": round(float(tag_board_T[2, 3]), 4),
            "yaw_rad": round(float(math.atan2(tag_board_T[1, 0], tag_board_T[0, 0])), 4),
        }

    return {
        "ts_ms": int(time.time() * 1000),
        "total_points": total_points,
        "count": sent_count,
        "scale_m": 0.001,
        "robot": {
            "x": round(float(robot_pos[0]), 4),
            "y": round(float(robot_pos[1]), 4),
            "z": round(float(robot_pos[2]), 4),
            "yaw_rad": round(float(robot_heading), 4),
        },
        "goal_world_xy": (
            [round(float(goal_world_xy[0]), 4), round(float(goal_world_xy[1]), 4)]
            if goal_world_xy is not None
            else None
        ),
        "tag_board": tag_board,
        "xyz_i16_mm_b64": xyz_b64,
        "rgb_u8_b64": rgb_b64,
    }
