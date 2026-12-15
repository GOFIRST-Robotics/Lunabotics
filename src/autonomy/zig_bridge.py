"""
zig_bridge.py — Single-client Unix Domain Socket (NDJSON) bridge between Python
autonomy and either the Zig (MFR) runtime or a CLI client.

Runs in a dedicated daemon thread with its own asyncio event loop so IPC I/O
never blocks the ZED perception loop, path planner, or RViz renderer.

Wire protocol: Newline-delimited UTF-8 JSON (NDJSON) over an AF_UNIX stream socket.
Each message is a single compact JSON object terminated by `\n`.

Only ONE client may be connected at a time (either the Zig runtime or a CLI tool).
If a second client connects while one is active, it receives a busy `ack` error
and is closed immediately.

================================================================================
Incoming JSON Requests (Client -> Python)
================================================================================
  1. Navigate to a goal:
     {"type": "set_goal", "frame": "apriltag"|"world", "x": 6.5, "y": 1.0,
      "tag_id": 0, "yaw": 0.0}
     (frame defaults to "apriltag"; tag_id and yaw are optional / nullable)

  2. Trigger spin-in-place AprilTag localization:
     {"type": "localize", "reset": false}

  3. Cancel active goal and command zero velocity:
     {"type": "cancel_goal"}

  4. Software enable / pause gate:
     {"type": "set_enabled", "enabled": true}

  5. Heartbeat / latency check:
     {"type": "ping", "ts_ms": 1733684000000}

================================================================================
Outgoing JSON Messages (Python -> Client)
================================================================================

  1. `drive_cmd` — streamed at `zig_publish_hz` (default 25 Hz) and immediately
     on supervisor state transitions:
     {
       "type": "drive_cmd",            // str: always "drive_cmd"
       "seq": 142,                     // int: monotonic sequence counter (>= 1)
       "ts_ms": 1733684000120,         // int: server Unix epoch time in ms
       "state": "TRACKING",            // str: IDLE | SEARCHING_FOR_TAG | PLANNING |
                                       //      PIVOTING | TRACKING | ALIGNING_YAW |
                                       //      HOLD_REPLAN | RECOVERING_BACKUP |
                                       //      RECOVERING_RESCAN | TRACKING_LOST |
                                       //      GOAL_REACHED | STALLED | BLOCKED
       "reason": "Tracking trajectory",// str: human-readable status detail
       "enabled": true,                // bool: software autonomy enable gate
       "drive_active": true,           // bool: true only when robot should move
       "target_heading_rad": 0.4215,   // float: desired heading in world frame (rad)
       "heading_error_rad": 0.0812,    // float: wrapped heading error (rad)
       "linear_vel_mps": 0.65,         // float: commanded forward speed (m/s)
       "angular_vel_radps": 0.24,      // float: commanded yaw rate (rad/s)
       "left_vel_mps": 0.59,           // float: skid-steer left wheel target (m/s)
       "right_vel_mps": 0.71,          // float: skid-steer right wheel target (m/s)
       "dist_to_goal_m": 2.34,         // float: Euclidean distance to goal (m)
       "tag_locked": true,             // bool: AprilTag board anchor is locked
       "detected_tags": [0, 1],        // list[int]: tag IDs seen in latest tick
       "recovery_count": 0,            // int: consecutive stall/blocked retries
       "robot_x_tag": 1.85,            // float | null: robot X in tag frame (m)
       "robot_y_tag": -0.12,           // float | null: robot Y in tag frame (m)
       "robot_yaw_tag": 0.34           // float | null: robot yaw in tag frame (rad)
     }

  2. `ack` — immediate reply to requests (`set_goal`, `localize`, `cancel_goal`,
     `set_enabled`), parse/unknown errors, or single-client busy rejection:
     {
       "type": "ack",                  // str: always "ack"
       "cmd": "set_goal",              // str: set_goal | localize | cancel_goal |
                                       //      set_enabled | connect | parse | unknown
       "ok": true,                     // bool: true if accepted, false on error/busy
       "detail": "Goal accepted ...",  // str: human-readable explanation
       "ts_ms": 1733684000125          // int: server Unix epoch time in ms
     }

  3. `pong` — immediate reply to `ping`:
     {
       "type": "pong",                 // str: always "pong"
       "ts_ms": 1733684000000,         // int | null: echoed client ts_ms
       "server_ts_ms": 1733684000004   // int: server Unix epoch time in ms
     }
"""

from __future__ import annotations

import asyncio
import json
import os
import threading
import time
from pathlib import Path
from typing import Any, Callable, Optional


SetGoalHandler = Callable[[float, float, str, Optional[int], Optional[float]], None]
CancelHandler = Callable[[], None]
LocalizeHandler = Callable[[bool], None]
EnableHandler = Callable[[bool], None]

DEFAULT_SOCKET_PATH = "/tmp/lunabotics_autonomy.sock"


def _now_ms() -> int:
    return int(time.time() * 1000)


class ZigBridge:
    """
    Thread-safe single-client Unix domain socket (NDJSON) bridge between Python
    autonomy and the Zig MFR runtime (or a CLI client).
    """

    def __init__(
        self,
        socket_path: str = DEFAULT_SOCKET_PATH,
        publish_hz: float = 25.0,
        on_set_goal: Optional[SetGoalHandler] = None,
        on_cancel_goal: Optional[CancelHandler] = None,
        on_localize: Optional[LocalizeHandler] = None,
        on_set_enabled: Optional[EnableHandler] = None,
    ) -> None:
        self.socket_path = str(socket_path)
        self.publish_period_s = 1.0 / max(float(publish_hz), 1.0)

        self._on_set_goal = on_set_goal
        self._on_cancel_goal = on_cancel_goal
        self._on_localize = on_localize
        self._on_set_enabled = on_set_enabled

        self._lock = threading.Lock()
        self._latest_json: Optional[str] = None
        self._seq: int = 0
        self._last_publish_ts: float = 0.0
        self._connected: bool = False

        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._stop_evt: Optional[asyncio.Event] = None
        self._client: Optional[asyncio.StreamWriter] = None
        self._ready_evt = threading.Event()
        self._alive = False
        self._thread: Optional[threading.Thread] = None

    @property
    def is_running(self) -> bool:
        return self._alive

    @property
    def is_connected(self) -> bool:
        """True while the single allowed client (Zig or CLI) is connected."""
        with self._lock:
            return self._connected

    def start(self) -> bool:
        """Start the Unix socket bridge in a background daemon thread."""
        if self._alive:
            return True

        self._ready_evt.clear()
        self._thread = threading.Thread(target=self._run_thread, name="zig-bridge", daemon=True)
        self._thread.start()
        self._ready_evt.wait(timeout=3.0)
        return self._alive

    def stop(self) -> None:
        """Gracefully shut down the bridge, close any active client, and remove the socket."""
        if not self._alive:
            return
        self._alive = False
        if self._loop is not None and self._stop_evt is not None:
            try:
                self._loop.call_soon_threadsafe(self._stop_evt.set)
            except Exception:
                pass
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def publish_drive_cmd(self, payload: dict[str, Any], force: bool = False) -> None:
        """
        Rate-limited send of a `drive_cmd` dict to the connected client.
        Non-blocking and safe to call from the main autonomy loop.
        """
        if not self._alive:
            return

        now = time.perf_counter()
        if (not force) and ((now - self._last_publish_ts) < self.publish_period_s):
            return
        self._last_publish_ts = now

        with self._lock:
            self._seq += 1
            msg = dict(payload)
            msg["type"] = "drive_cmd"
            msg["seq"] = self._seq
            msg["ts_ms"] = _now_ms()
            encoded = json.dumps(msg, separators=(",", ":"))
            self._latest_json = encoded
            connected = self._connected

        if connected and self._loop is not None:
            try:
                self._loop.call_soon_threadsafe(self._schedule_send, encoded)
            except Exception:
                pass

    # ------------------------------------------------------------------ #
    #  Asyncio Unix Socket Server Loop                                   #
    # ------------------------------------------------------------------ #

    def _run_thread(self) -> None:
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        self._loop = loop
        try:
            loop.run_until_complete(self._serve_forever())
        except Exception as exc:
            print(f"[ZigBridge] Server exited with error: {exc}")
        finally:
            self._alive = False
            self._ready_evt.set()
            try:
                loop.close()
            except Exception:
                pass

    async def _serve_forever(self) -> None:
        self._stop_evt = asyncio.Event()

        sock_path = Path(self.socket_path)
        sock_path.parent.mkdir(parents=True, exist_ok=True)
        if sock_path.exists() or sock_path.is_symlink():
            try:
                sock_path.unlink()
            except OSError as exc:
                print(f"[ZigBridge] Warning: could not remove stale socket '{self.socket_path}': {exc}")

        server = await asyncio.start_unix_server(self._handle_client, path=self.socket_path)
        try:
            os.chmod(self.socket_path, 0o666)
        except OSError:
            pass

        self._alive = True
        self._ready_evt.set()
        print(f"[ZigBridge] Listening on unix://{self.socket_path} (single-client mode)")

        try:
            async with server:
                await self._stop_evt.wait()
        finally:
            if self._client is not None:
                try:
                    self._client.close()
                    await self._client.wait_closed()
                except Exception:
                    pass
                self._client = None
            with self._lock:
                self._connected = False
            try:
                if sock_path.exists():
                    sock_path.unlink()
            except OSError:
                pass

    async def _handle_client(
        self,
        reader: asyncio.StreamReader,
        writer: asyncio.StreamWriter,
    ) -> None:
        # Enforce strict single-client exclusivity (either CLI or Zig client)
        if self._client is not None:
            print("[ZigBridge] Rejected extra client: bridge already has an active client")
            try:
                await self._send_ack(
                    writer,
                    "connect",
                    False,
                    "Bridge busy: only 1 client is allowed at a time",
                )
            except Exception:
                pass
            try:
                writer.close()
                await writer.wait_closed()
            except Exception:
                pass
            return

        self._client = writer
        with self._lock:
            self._connected = True
            latest = self._latest_json

        print("[ZigBridge] Client connected")

        try:
            # Send latest state immediately upon connect
            if latest is not None:
                await self._send_line(writer, latest)

            while True:
                raw_bytes = await reader.readline()
                if not raw_bytes:
                    break
                line = raw_bytes.decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                await self._dispatch_message(writer, line)
        except Exception:
            pass
        finally:
            if self._client is writer:
                self._client = None
                with self._lock:
                    self._connected = False
            try:
                writer.close()
                await writer.wait_closed()
            except Exception:
                pass
            print("[ZigBridge] Client disconnected")

    async def _dispatch_message(self, writer: asyncio.StreamWriter, raw: str) -> None:
        try:
            data = json.loads(raw)
        except json.JSONDecodeError as exc:
            await self._send_ack(writer, "parse", False, f"Invalid JSON: {exc}")
            return

        if not isinstance(data, dict):
            await self._send_ack(writer, "parse", False, "Expected JSON object")
            return

        msg_type = str(data.get("type", "")).lower().strip()

        if msg_type == "ping":
            await self._send_json(writer, {
                "type": "pong",
                "ts_ms": data.get("ts_ms"),
                "server_ts_ms": _now_ms(),
            })
            return

        if msg_type == "set_goal":
            if "x" not in data or "y" not in data:
                await self._send_ack(writer, "set_goal", False, "Missing required fields 'x' and 'y'")
                return
            try:
                gx = float(data["x"])
                gy = float(data["y"])
                frame = str(data.get("frame", "apriltag")).lower().strip()
                tag_id = int(data["tag_id"]) if data.get("tag_id") is not None else None
                yaw = float(data["yaw"]) if data.get("yaw") is not None else None
            except (TypeError, ValueError) as exc:
                await self._send_ack(writer, "set_goal", False, f"Bad goal parameter: {exc}")
                return

            if self._on_set_goal is not None:
                self._on_set_goal(gx, gy, frame, tag_id, yaw)
            await self._send_ack(
                writer,
                "set_goal",
                True,
                f"Goal accepted ({gx:.2f}, {gy:.2f}) in '{frame}' frame",
            )
            return

        if msg_type == "localize":
            reset = bool(data.get("reset", False))
            if self._on_localize is not None:
                self._on_localize(reset)
            await self._send_ack(writer, "localize", True, "Spin-in-place AprilTag localization started")
            return

        if msg_type == "cancel_goal":
            if self._on_cancel_goal is not None:
                self._on_cancel_goal()
            await self._send_ack(writer, "cancel_goal", True, "Goal cancelled")
            return

        if msg_type == "set_enabled":
            enabled = bool(data.get("enabled", True))
            if self._on_set_enabled is not None:
                self._on_set_enabled(enabled)
            await self._send_ack(writer, "set_enabled", True, f"Autonomy enabled={enabled}")
            return

        await self._send_ack(writer, msg_type or "unknown", False, f"Unknown command type '{msg_type}'")

    @staticmethod
    async def _send_line(writer: asyncio.StreamWriter, encoded: str) -> None:
        writer.write((encoded + "\n").encode("utf-8"))
        await writer.drain()

    @classmethod
    async def _send_json(cls, writer: asyncio.StreamWriter, obj: dict[str, Any]) -> None:
        await cls._send_line(writer, json.dumps(obj, separators=(",", ":")))

    @classmethod
    async def _send_ack(cls, writer: asyncio.StreamWriter, cmd: str, ok: bool, detail: str) -> None:
        await cls._send_json(writer, {
            "type": "ack",
            "cmd": cmd,
            "ok": ok,
            "detail": detail,
            "ts_ms": _now_ms(),
        })

    def _schedule_send(self, encoded: str) -> None:
        if self._loop is None or self._client is None:
            return
        self._loop.create_task(self._send_coro(encoded))

    async def _send_coro(self, encoded: str) -> None:
        client = self._client
        if client is None:
            return
        try:
            client.write((encoded + "\n").encode("utf-8"))
            await client.drain()
        except Exception:
            if self._client is client:
                self._client = None
                with self._lock:
                    self._connected = False
            try:
                client.close()
            except Exception:
                pass
