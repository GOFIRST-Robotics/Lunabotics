"""
ws_bridge.py — Asynchronous Python JSON WebSocket server for Zig (MFR) integration.

Runs in a dedicated daemon thread with its own asyncio event loop so network I/O
never blocks the ZED perception loop, path planner, or RViz renderer.

Supported incoming JSON requests (Zig -> Python):
  - {"type": "set_goal", "frame": "apriltag"|"world", "x": float, "y": float,
     "tag_id": int|null, "yaw": float|null}
  - {"type": "localize", "reset": bool}
  - {"type": "cancel_goal"}
  - {"type": "set_enabled", "enabled": bool}
  - {"type": "ping", "ts_ms": int}

Outgoing JSON messages (Python -> Zig):
  - Immediate {"type": "ack", ...} replies to requests
  - 25 Hz {"type": "drive_cmd", ...} flat JSON packets containing drive heading,
    velocities, supervisor state, and AprilTag lock telemetry
"""

from __future__ import annotations

import asyncio
import json
import threading
import time
from typing import Any, Callable, Optional

try:
    import websockets
    _HAS_WEBSOCKETS = True
except ImportError:
    websockets = None  # type: ignore[assignment]
    _HAS_WEBSOCKETS = False


SetGoalHandler = Callable[[float, float, str, Optional[int], Optional[float]], None]
CancelHandler = Callable[[], None]
LocalizeHandler = Callable[[bool], None]
EnableHandler = Callable[[bool], None]


def _now_ms() -> int:
    return int(time.time() * 1000)


class AutonomyWebSocketServer:
    """
    Thread-safe JSON WebSocket server bridging Python autonomy to Zig MFR clients.
    """

    def __init__(
        self,
        host: str = "0.0.0.0",
        port: int = 8766,
        publish_hz: float = 25.0,
        on_set_goal: Optional[SetGoalHandler] = None,
        on_cancel_goal: Optional[CancelHandler] = None,
        on_localize: Optional[LocalizeHandler] = None,
        on_set_enabled: Optional[EnableHandler] = None,
    ) -> None:
        self.host = host
        self.port = int(port)
        self.publish_period_s = 1.0 / max(float(publish_hz), 1.0)

        self._on_set_goal = on_set_goal
        self._on_cancel_goal = on_cancel_goal
        self._on_localize = on_localize
        self._on_set_enabled = on_set_enabled

        self._lock = threading.Lock()
        self._latest_json: Optional[str] = None
        self._seq: int = 0
        self._last_publish_ts: float = 0.0
        self._client_count: int = 0
        self._bound_port: int = self.port

        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._stop_evt: Optional[asyncio.Event] = None
        self._clients: set[Any] = set()
        self._ready_evt = threading.Event()
        self._alive = False
        self._thread: Optional[threading.Thread] = None

    @property
    def is_running(self) -> bool:
        return self._alive

    @property
    def client_count(self) -> int:
        with self._lock:
            return self._client_count

    @property
    def bound_port(self) -> int:
        return self._bound_port

    def start(self) -> bool:
        """Start the WebSocket server in a background daemon thread."""
        if not _HAS_WEBSOCKETS:
            print("[WS] 'websockets' package not installed; WebSocket server disabled.")
            return False
        if self._alive:
            return True

        self._ready_evt.clear()
        self._thread = threading.Thread(target=self._run_thread, name="autonomy-ws", daemon=True)
        self._thread.start()
        self._ready_evt.wait(timeout=3.0)
        return self._alive

    def stop(self) -> None:
        """Gracefully shut down the WebSocket server and close all clients."""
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
        Rate-limited broadcast of a `drive_cmd` dict to all connected Zig clients.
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
            has_clients = self._client_count > 0

        if has_clients and self._loop is not None:
            try:
                self._loop.call_soon_threadsafe(self._schedule_broadcast, encoded)
            except Exception:
                pass

    # ------------------------------------------------------------------ #
    #  Asyncio Server Loop                                               #
    # ------------------------------------------------------------------ #

    def _run_thread(self) -> None:
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        self._loop = loop
        try:
            loop.run_until_complete(self._serve_forever())
        except Exception as exc:
            print(f"[WS] Server exited with error: {exc}")
        finally:
            self._alive = False
            self._ready_evt.set()
            try:
                loop.close()
            except Exception:
                pass

    async def _serve_forever(self) -> None:
        assert websockets is not None
        self._stop_evt = asyncio.Event()

        async with websockets.serve(self._handle_client, self.host, self.port) as server:
            # Resolve actual bound port (supports port=0 ephemeral test binding)
            if server.sockets:
                self._bound_port = int(server.sockets[0].getsockname()[1])
            self._alive = True
            self._ready_evt.set()
            print(f"[WS] Autonomy WebSocket server listening on ws://{self.host}:{self._bound_port}")
            await self._stop_evt.wait()

    async def _handle_client(self, ws: Any) -> None:
        self._clients.add(ws)
        with self._lock:
            self._client_count = len(self._clients)
            latest = self._latest_json

        remote = getattr(ws, "remote_address", "client")
        print(f"[WS] Client connected: {remote} (total={self._client_count})")

        try:
            # Send latest state immediately upon connect
            if latest is not None:
                await ws.send(latest)

            async for raw in ws:
                if not isinstance(raw, str):
                    await self._send_ack(ws, "unknown", False, "Binary frames not supported; send UTF-8 JSON")
                    continue
                await self._dispatch_message(ws, raw)
        except Exception:
            pass
        finally:
            self._clients.discard(ws)
            with self._lock:
                self._client_count = len(self._clients)
            print(f"[WS] Client disconnected: {remote} (total={self._client_count})")

    async def _dispatch_message(self, ws: Any, raw: str) -> None:
        try:
            data = json.loads(raw)
        except json.JSONDecodeError as exc:
            await self._send_ack(ws, "parse", False, f"Invalid JSON: {exc}")
            return

        if not isinstance(data, dict):
            await self._send_ack(ws, "parse", False, "Expected JSON object")
            return

        msg_type = str(data.get("type", "")).lower().strip()

        if msg_type == "ping":
            await ws.send(json.dumps({
                "type": "pong",
                "ts_ms": data.get("ts_ms"),
                "server_ts_ms": _now_ms(),
            }))
            return

        if msg_type == "set_goal":
            if "x" not in data or "y" not in data:
                await self._send_ack(ws, "set_goal", False, "Missing required fields 'x' and 'y'")
                return
            try:
                gx = float(data["x"])
                gy = float(data["y"])
                frame = str(data.get("frame", "apriltag")).lower().strip()
                tag_id = int(data["tag_id"]) if data.get("tag_id") is not None else None
                yaw = float(data["yaw"]) if data.get("yaw") is not None else None
            except (TypeError, ValueError) as exc:
                await self._send_ack(ws, "set_goal", False, f"Bad goal parameter: {exc}")
                return

            if self._on_set_goal is not None:
                self._on_set_goal(gx, gy, frame, tag_id, yaw)
            await self._send_ack(
                ws,
                "set_goal",
                True,
                f"Goal accepted ({gx:.2f}, {gy:.2f}) in '{frame}' frame",
            )
            return

        if msg_type == "localize":
            reset = bool(data.get("reset", False))
            if self._on_localize is not None:
                self._on_localize(reset)
            await self._send_ack(ws, "localize", True, "Spin-in-place AprilTag localization started")
            return

        if msg_type == "cancel_goal":
            if self._on_cancel_goal is not None:
                self._on_cancel_goal()
            await self._send_ack(ws, "cancel_goal", True, "Goal cancelled")
            return

        if msg_type == "set_enabled":
            enabled = bool(data.get("enabled", True))
            if self._on_set_enabled is not None:
                self._on_set_enabled(enabled)
            await self._send_ack(ws, "set_enabled", True, f"Autonomy enabled={enabled}")
            return

        await self._send_ack(ws, msg_type or "unknown", False, f"Unknown command type '{msg_type}'")

    @staticmethod
    async def _send_ack(ws: Any, cmd: str, ok: bool, detail: str) -> None:
        await ws.send(json.dumps({
            "type": "ack",
            "cmd": cmd,
            "ok": ok,
            "detail": detail,
            "ts_ms": _now_ms(),
        }))

    def _schedule_broadcast(self, encoded: str) -> None:
        if self._loop is None or not self._clients:
            return
        self._loop.create_task(self._broadcast_coro(encoded))

    async def _broadcast_coro(self, encoded: str) -> None:
        if not self._clients:
            return
        dead: list[Any] = []
        for client in list(self._clients):
            try:
                await client.send(encoded)
            except Exception:
                dead.append(client)
        for d in dead:
            self._clients.discard(d)
        if dead:
            with self._lock:
                self._client_count = len(self._clients)
