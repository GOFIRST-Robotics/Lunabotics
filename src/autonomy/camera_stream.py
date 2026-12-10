"""
camera_stream.py — GPU-accelerated AV1 / H.264 Foxglove video streaming server
for USB webcams (`/dev/video*`) and live in-process ZED left-camera feeds.

Publishes standard `foxglove.CompressedVideo` channels over a Foxglove WebSocket
server (default `ws://0.0.0.0:8767`, separate from Zig's `:8765`) so any laptop
on the same network can view all robot cameras natively in Foxglove Studio.

Encoder auto-selection (probed at startup):
  - AV1 preferred:
      1. `ffmpeg` NVIDIA NVENC (`av1_nvenc` — RTX 40/50 & supported Jetson builds)
      2. `gst-launch-1.0` Jetson V4L2 NVENC (`nvv4l2av1enc` -> `nvv4l2h264enc`)
      3. `ffmpeg` NVIDIA NVENC H.264 fallback (`h264_nvenc` — RTX 20/30/40/50)
      4. CPU `libx264` ultrafast zerolatency fallback
  - Uses IVF container framing (`-f ivf`) for AV1 so every yielded chunk is an
    exact AV1 temporal unit (zero partial-frame glitches in WebCodecs).

Standalone usage:
    uv run python src/autonomy/camera_stream.py --usb-cams /dev/video0 /dev/video2 --codec av1 --bitrate 450
"""

from __future__ import annotations

import argparse
import re
import shutil
import struct
import subprocess
import threading
import time
from dataclasses import dataclass
from typing import BinaryIO, Iterator, Optional

import numpy as np

try:
    import foxglove
    from foxglove.channels import CompressedVideoChannel
    from foxglove.schemas import CompressedVideo, Timestamp
    _HAS_FOXGLOVE = True
except ImportError:
    foxglove = None  # type: ignore[assignment]
    CompressedVideoChannel = None  # type: ignore[assignment]
    CompressedVideo = None  # type: ignore[assignment]
    Timestamp = None  # type: ignore[assignment]
    _HAS_FOXGLOVE = False


@dataclass(frozen=True)
class EncoderSpec:
    """Resolved video encoder backend and Foxglove CompressedVideo format."""
    backend: str        # "ffmpeg" | "gst"
    encoder: str        # "av1_nvenc" | "h264_nvenc" | "nvv4l2h264enc" | "libx264" | ...
    foxglove_format: str  # "av1" | "h264"
    framing: str        # "ivf" | "annexb"


def _read_exact(stream: BinaryIO, n: int) -> Optional[bytes]:
    """Read exactly `n` bytes from a binary pipe, returning None on EOF."""
    buf = bytearray()
    while len(buf) < n:
        chunk = stream.read(n - len(buf))
        if not chunk:
            return None
        buf.extend(chunk)
    return bytes(buf)


def iter_ivf_frames(stream: BinaryIO) -> Iterator[bytes]:
    """
    Demux an IVF stream (e.g. `ffmpeg -f ivf pipe:1`) into exact AV1 temporal-unit
    frame payloads. IVF header = 32 bytes (`DKIF...`), each frame = 12-byte `<IQ`
    (size_u32, pts_u64) followed by `size_u32` payload bytes.
    """
    header = _read_exact(stream, 32)
    if header is None or header[:4] != b"DKIF":
        return
    while True:
        fhdr = _read_exact(stream, 12)
        if fhdr is None:
            return
        frame_size, _pts = struct.unpack("<IQ", fhdr)
        if frame_size == 0:
            continue
        payload = _read_exact(stream, frame_size)
        if payload is None:
            return
        yield payload


def iter_annexb_access_units(stream: BinaryIO, chunk_size: int = 16384) -> Iterator[bytes]:
    """
    Split an H.264 Annex-B byte stream into complete Access Units (grouping
    parameter sets SPS/PPS/SEI with their following coded slice / IDR NAL unit).
    Caches the latest SPS (type 7) and PPS (type 8) and ensures every IDR
    keyframe (type 5) carries them so late-joining Foxglove WebCodecs clients
    can always initialize the decoder immediately.
    """
    start_re = re.compile(rb"\x00\x00\x00\x01|\x00\x00\x01")
    buf = bytearray()
    au = bytearray()
    au_has_vcl = False
    au_has_idr = False
    au_has_sps = False
    au_has_pps = False
    last_sps: Optional[bytes] = None
    last_pps: Optional[bytes] = None

    def _nal_info(nal: bytes) -> tuple[int, bool]:
        """Return (nal_unit_type, is_first_slice_of_frame).
        In H.264 slice headers, `first_mb_in_slice` is the first Exp-Golomb
        field; value 0 encodes as a leading `1` bit (`byte & 0x80 != 0`).
        Subsequent slices of a multi-slice frame have `first_mb_in_slice > 0`
        and must stay in the same Access Unit.
        """
        offset = 4 if nal.startswith(b"\x00\x00\x00\x01") else 3
        if len(nal) <= offset:
            return 0, False
        ntype = nal[offset] & 0x1F
        is_first_slice = (
            ntype in (1, 2, 3, 4, 5)
            and len(nal) > offset + 1
            and ((nal[offset + 1] & 0x80) != 0)
        )
        return ntype, is_first_slice

    def _finalize_au() -> bytes:
        prefix = bytearray()
        if au_has_idr:
            if not au_has_sps and last_sps is not None:
                prefix.extend(last_sps)
            if not au_has_pps and last_pps is not None:
                prefix.extend(last_pps)
        if prefix:
            prefix.extend(au)
            return bytes(prefix)
        return bytes(au)

    def _feed_nal(nal: bytes) -> Optional[bytes]:
        nonlocal au_has_vcl, au_has_idr, au_has_sps, au_has_pps, last_sps, last_pps
        ntype, is_first_slice = _nal_info(nal)
        is_vcl = ntype in (1, 2, 3, 4, 5)
        is_boundary = (ntype in (6, 7, 8, 9)) or is_first_slice
        emitted = None
        if au_has_vcl and is_boundary:
            emitted = _finalize_au()
            au.clear()
            au_has_vcl = False
            au_has_idr = False
            au_has_sps = False
            au_has_pps = False
        if ntype == 7:
            last_sps = nal
            au_has_sps = True
        elif ntype == 8:
            last_pps = nal
            au_has_pps = True
        elif ntype == 5:
            au_has_idr = True
        au.extend(nal)
        if is_vcl:
            au_has_vcl = True
        return emitted

    while True:
        chunk = stream.read(chunk_size)
        if not chunk:
            if buf:
                m = start_re.search(buf)
                if m is not None:
                    emitted = _feed_nal(bytes(buf[m.start():]))
                    if emitted is not None:
                        yield emitted
            if au and au_has_vcl:
                yield _finalize_au()
            return
        buf.extend(chunk)

        matches = [m.start() for m in start_re.finditer(buf)]
        if len(matches) < 2:
            continue

        for i in range(len(matches) - 1):
            emitted = _feed_nal(bytes(buf[matches[i]:matches[i + 1]]))
            if emitted is not None:
                yield emitted

        del buf[:matches[-1]]


def _probe_ffmpeg_encoder(encoder: str) -> bool:
    """Run a fast 1-frame 64x64 probe to verify actual GPU/encoder availability."""
    if shutil.which("ffmpeg") is None:
        return False
    cmd = [
        "ffmpeg", "-hide_banner", "-loglevel", "error",
        "-f", "lavfi", "-i", "color=c=black:s=128x128:d=0.04",
        "-frames:v", "1",
        "-c:v", encoder,
        "-f", "null", "-",
    ]
    try:
        res = subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=4.0)
        return res.returncode == 0
    except Exception:
        return False


def _probe_gst_element(element: str) -> bool:
    if shutil.which("gst-launch-1.0") is None or shutil.which("gst-inspect-1.0") is None:
        return False
    try:
        res = subprocess.run(
            ["gst-inspect-1.0", element],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=2.0,
        )
        return res.returncode == 0
    except Exception:
        return False


def select_encoder(preferred_codec: str = "av1") -> EncoderSpec:
    """
    Auto-detect the best available GPU encoder on this host (Desktop RTX or Jetson Orin),
    falling back gracefully to H.264 NVENC and CPU libx264.
    """
    pref = preferred_codec.lower().strip()
    candidates: list[EncoderSpec] = []

    if pref == "av1":
        candidates.extend([
            EncoderSpec("ffmpeg", "av1_nvenc", "av1", "ivf"),
            EncoderSpec("ffmpeg", "h264_nvenc", "h264", "annexb"),
            EncoderSpec("gst", "nvv4l2h264enc", "h264", "annexb"),
            EncoderSpec("ffmpeg", "libx264", "h264", "annexb"),
        ])
    else:
        candidates.extend([
            EncoderSpec("ffmpeg", "h264_nvenc", "h264", "annexb"),
            EncoderSpec("gst", "nvv4l2h264enc", "h264", "annexb"),
            EncoderSpec("ffmpeg", "libx264", "h264", "annexb"),
        ])

    for spec in candidates:
        if spec.backend == "ffmpeg" and _probe_ffmpeg_encoder(spec.encoder):
            return spec
        if spec.backend == "gst" and _probe_gst_element(spec.encoder):
            return spec

    return EncoderSpec("ffmpeg", "libx264", "h264", "annexb")


def build_ffmpeg_encode_args(
    spec: EncoderSpec,
    out_width: int,
    out_height: int,
    fps: int,
    bitrate_kbps: int,
) -> list[str]:
    """Build low-latency output encoding arguments for ffmpeg."""
    gop = max(int(fps), 10)
    bitrate = f"{max(int(bitrate_kbps), 100)}k"
    bufsize = f"{max(int(bitrate_kbps) * 2, 200)}k"

    args = [
        "-vf", f"scale={out_width}:{out_height},format=nv12" if "nvenc" in spec.encoder else f"scale={out_width}:{out_height},format=yuv420p",
        "-r", str(fps),
        "-c:v", spec.encoder,
        "-b:v", bitrate,
        "-maxrate", bitrate,
        "-bufsize", bufsize,
        "-g", str(gop),
        "-bf", "0",
    ]
    if spec.encoder == "av1_nvenc":
        args.extend(["-preset", "p1", "-tune", "ull", "-rc", "cbr", "-bsf:v", "dump_extra=freq=keyframe", "-f", "ivf"])
    elif spec.encoder == "h264_nvenc":
        args.extend([
            "-profile:v", "main",
            "-preset", "p1",
            "-tune", "ull",
            "-zerolatency", "1",
            "-rc", "cbr",
            "-forced-idr", "1",
            "-aud", "1",
            "-bsf:v", "dump_extra=freq=keyframe",
            "-f", "h264",
        ])
    elif spec.encoder == "libsvtav1":
        args.extend(["-preset", "10", "-f", "ivf"])
    else:  # libx264
        args.extend([
            "-profile:v", "baseline",
            "-preset", "ultrafast",
            "-tune", "zerolatency",
            "-x264-params", "repeat-headers=1:annexb=1:slices=1:aud=1",
            "-f", "h264",
        ])

    args.extend(["-flush_packets", "1", "pipe:1"])
    return args


def _make_foxglove_timestamp():
    ns = time.time_ns()
    return Timestamp(sec=ns // 1_000_000_000, nsec=ns % 1_000_000_000)


class _UsbCameraWorker:
    """Captures a `/dev/videoN` webcam directly through a GPU encoder subprocess."""

    def __init__(
        self,
        device_path: str,
        name: str,
        spec: EncoderSpec,
        width: int,
        height: int,
        fps: int,
        bitrate_kbps: int,
        on_frame,
    ) -> None:
        self.device_path = device_path
        self.name = name
        self.spec = spec
        self.width = width
        self.height = height
        self.fps = fps
        self.bitrate_kbps = bitrate_kbps
        self._on_frame = on_frame

        self._alive = True
        self._proc: Optional[subprocess.Popen] = None
        self._thread = threading.Thread(target=self._run, name=f"cam-{name}", daemon=True)
        self._thread.start()

    def _build_cmd(self) -> list[str]:
        if self.spec.backend == "gst":
            bitrate_bps = max(int(self.bitrate_kbps), 100) * 1000
            return [
                "gst-launch-1.0", "-q",
                "v4l2src", f"device={self.device_path}",
                "!", "videoconvert", "!", "videoscale",
                "!", f"video/x-raw,width={self.width},height={self.height},framerate={self.fps}/1",
                "!", "nvvidconv", "!", "video/x-raw(memory:NVMM),format=NV12",
                "!", "nvv4l2h264enc", f"bitrate={bitrate_bps}", f"idrinterval={self.fps}",
                "insert-sps-pps=true", "control-rate=1", "preset-level=1",
                "!", "video/x-h264,stream-format=byte-stream",
                "!", "fdsink", "fd=1",
            ]
        return [
            "ffmpeg", "-hide_banner", "-loglevel", "error",
            "-f", "v4l2",
            "-framerate", str(self.fps),
            "-video_size", f"{self.width}x{self.height}",
            "-i", self.device_path,
            *build_ffmpeg_encode_args(self.spec, self.width, self.height, self.fps, self.bitrate_kbps),
        ]

    def _run(self) -> None:
        cmd = self._build_cmd()
        try:
            self._proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                bufsize=0,
            )
            assert self._proc.stdout is not None
            frame_iter = (
                iter_ivf_frames(self._proc.stdout)
                if self.spec.framing == "ivf"
                else iter_annexb_access_units(self._proc.stdout)
            )
            for payload in frame_iter:
                if not self._alive:
                    break
                self._on_frame(self.name, payload, self.spec.foxglove_format)
        except Exception as exc:
            print(f"[VideoStream] USB camera '{self.name}' ({self.device_path}) stopped: {exc}")
        finally:
            self.stop()

    def stop(self) -> None:
        self._alive = False
        if self._proc is not None:
            try:
                self._proc.terminate()
                self._proc.wait(timeout=1.5)
            except Exception:
                try:
                    self._proc.kill()
                except Exception:
                    pass
            self._proc = None


class _RawFrameWorker:
    """
    Non-blocking GPU encoder for in-process NumPy BGRA/RGB frames (e.g. ZED left cameras).
    Uses a 1-slot drop-oldest mailbox so `push_frame()` never blocks SLAM or planning.
    """

    def __init__(
        self,
        name: str,
        spec: EncoderSpec,
        out_width: int,
        out_height: int,
        fps: int,
        bitrate_kbps: int,
        on_frame,
    ) -> None:
        self.name = name
        # Raw pipe feeds always use ffmpeg (falls back to h264_nvenc/libx264 if gst was picked)
        self.spec = spec if spec.backend == "ffmpeg" else EncoderSpec("ffmpeg", "libx264", "h264", "annexb")
        self.out_width = out_width
        self.out_height = out_height
        self.fps = max(1, int(fps))
        self.bitrate_kbps = bitrate_kbps
        self._on_frame = on_frame

        self._lock = threading.Lock()
        self._evt = threading.Event()
        self._latest_frame: Optional[np.ndarray] = None
        self._min_period_s = 1.0 / float(self.fps)
        self._last_push_ts = 0.0

        self._alive = True
        self._proc: Optional[subprocess.Popen] = None
        self._reader_thread: Optional[threading.Thread] = None
        self._writer_thread = threading.Thread(target=self._writer_loop, name=f"enc-{name}", daemon=True)
        self._writer_thread.start()

    def push(self, frame: np.ndarray) -> None:
        """Non-blocking drop-oldest handoff of a (H, W, 3|4) uint8 image."""
        if not self._alive or frame is None or frame.size == 0:
            return
        now = time.perf_counter()
        if (now - self._last_push_ts) < self._min_period_s:
            return
        self._last_push_ts = now
        with self._lock:
            self._latest_frame = np.ascontiguousarray(frame, dtype=np.uint8)
        self._evt.set()

    def _start_encoder(self, in_h: int, in_w: int, channels: int) -> bool:
        pix_fmt = "bgra" if channels == 4 else "rgb24"
        cmd = [
            "ffmpeg", "-hide_banner", "-loglevel", "error",
            "-f", "rawvideo",
            "-pix_fmt", pix_fmt,
            "-s", f"{in_w}x{in_h}",
            "-r", str(self.fps),
            "-i", "pipe:0",
            *build_ffmpeg_encode_args(self.spec, self.out_width, self.out_height, self.fps, self.bitrate_kbps),
        ]
        try:
            self._proc = subprocess.Popen(
                cmd,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                bufsize=0,
            )
            self._reader_thread = threading.Thread(target=self._reader_loop, name=f"read-{self.name}", daemon=True)
            self._reader_thread.start()
            return True
        except Exception as exc:
            print(f"[VideoStream] Failed to start encoder for '{self.name}': {exc}")
            return False

    def _writer_loop(self) -> None:
        in_shape: Optional[tuple[int, int, int]] = None
        while self._alive:
            if not self._evt.wait(timeout=0.25):
                continue
            self._evt.clear()
            with self._lock:
                frame = self._latest_frame
                self._latest_frame = None
            if frame is None:
                continue

            if frame.ndim == 2:
                frame = np.repeat(frame[:, :, None], 3, axis=2)
            h, w, c = frame.shape
            if self._proc is None or in_shape != (h, w, c):
                self._stop_proc()
                in_shape = (h, w, c)
                if not self._start_encoder(h, w, c):
                    continue

            assert self._proc is not None and self._proc.stdin is not None
            try:
                self._proc.stdin.write(frame.tobytes())
            except Exception:
                self._stop_proc()

    def _reader_loop(self) -> None:
        proc = self._proc
        if proc is None or proc.stdout is None:
            return
        frame_iter = (
            iter_ivf_frames(proc.stdout)
            if self.spec.framing == "ivf"
            else iter_annexb_access_units(proc.stdout)
        )
        for payload in frame_iter:
            if not self._alive:
                break
            self._on_frame(self.name, payload, self.spec.foxglove_format)

    def _stop_proc(self) -> None:
        if self._proc is not None:
            try:
                if self._proc.stdin:
                    self._proc.stdin.close()
            except Exception:
                pass
            try:
                self._proc.terminate()
                self._proc.wait(timeout=1.5)
            except Exception:
                try:
                    self._proc.kill()
                except Exception:
                    pass
            self._proc = None

    def stop(self) -> None:
        self._alive = False
        self._evt.set()
        self._stop_proc()


class FoxgloveVideoStreamer:
    """
    Unified GPU-accelerated AV1/H.264 Foxglove video server streaming both:
      - Direct `/dev/videoN` USB webcams (`add_usb_camera`)
      - In-process ZED left cameras (`push_frame("zed_front_left", bgra_np)`)
    """

    def __init__(
        self,
        host: str = "0.0.0.0",
        port: int = 8767,
        codec: str = "av1",
        width: int = 640,
        height: int = 360,
        fps: int = 15,
        bitrate_kbps: int = 450,
    ) -> None:
        self.host = host
        self.port = int(port)
        self.width = int(width)
        self.height = int(height)
        self.fps = int(fps)
        self.bitrate_kbps = int(bitrate_kbps)

        self.encoder_spec = select_encoder(codec)
        self._server = None
        self._channels: dict[str, object] = {}
        self._usb_workers: list[_UsbCameraWorker] = []
        self._raw_workers: dict[str, _RawFrameWorker] = {}
        self._lock = threading.Lock()
        self._running = False

    @property
    def is_running(self) -> bool:
        return self._running

    def start(self) -> bool:
        if not _HAS_FOXGLOVE:
            print("[VideoStream] 'foxglove-sdk' not installed; run `uv sync` or `pip install foxglove-sdk`.")
            return False
        if self._running:
            return True

        self._server = foxglove.start_server(host=self.host, port=self.port)
        self._running = True
        print(
            f"[VideoStream] Foxglove server listening on ws://{self.host}:{self.port} "
            f"[encoder={self.encoder_spec.encoder}, format={self.encoder_spec.foxglove_format}, "
            f"{self.width}x{self.height}@{self.fps}fps {self.bitrate_kbps}kbps]"
        )
        return True

    @staticmethod
    def _v4l2_device_name(device_path: str) -> str:
        """Read the V4L2 card name from sysfs (e.g. 'ZED 2i', 'Integrated Camera')."""
        dev_name = device_path.rstrip("/").rsplit("/", 1)[-1]
        sysfs = f"/sys/class/video4linux/{dev_name}/name"
        try:
            with open(sysfs, "r", encoding="utf-8", errors="replace") as f:
                return f.read().strip()
        except OSError:
            return ""

    def add_usb_camera(
        self,
        device_path: str,
        name: Optional[str] = None,
        skip_zed: bool = True,
    ) -> None:
        """Start streaming a `/dev/videoN` USB webcam onto `/camera/<name>`."""
        if not self._running:
            return
        if skip_zed:
            card = self._v4l2_device_name(device_path)
            if "zed" in card.lower() or "stereolabs" in card.lower():
                print(
                    f"[VideoStream] Skipping '{device_path}' ({card}) — "
                    f"reserved for ZED SDK (streamed automatically via /camera/zed_*)"
                )
                return
        cam_name = name or device_path.strip("/").replace("/", "_")
        worker = _UsbCameraWorker(
            device_path=device_path,
            name=cam_name,
            spec=self.encoder_spec,
            width=self.width,
            height=self.height,
            fps=self.fps,
            bitrate_kbps=self.bitrate_kbps,
            on_frame=self._publish_encoded_frame,
        )
        self._usb_workers.append(worker)
        print(f"[VideoStream] Added USB webcam '{device_path}' -> /camera/{cam_name}")

    def push_frame(self, name: str, frame_bgra: np.ndarray) -> None:
        """Non-blockingly push a ZED left-camera BGRA/RGB frame onto `/camera/<name>`."""
        if not self._running:
            return
        with self._lock:
            worker = self._raw_workers.get(name)
            if worker is None:
                worker = _RawFrameWorker(
                    name=name,
                    spec=self.encoder_spec,
                    out_width=self.width,
                    out_height=self.height,
                    fps=self.fps,
                    bitrate_kbps=self.bitrate_kbps,
                    on_frame=self._publish_encoded_frame,
                )
                self._raw_workers[name] = worker
                print(f"[VideoStream] Registered live feed -> /camera/{name}")
        worker.push(frame_bgra)

    def _publish_encoded_frame(self, name: str, payload: bytes, fmt: str) -> None:
        if not self._running or not _HAS_FOXGLOVE:
            return
        with self._lock:
            ch = self._channels.get(name)
            if ch is None:
                ch = CompressedVideoChannel(topic=f"/camera/{name}")
                self._channels[name] = ch
        ch.log(CompressedVideo(
            timestamp=_make_foxglove_timestamp(),
            frame_id=name,
            data=payload,
            format=fmt,
        ))

    def stop(self) -> None:
        self._running = False
        for w in self._usb_workers:
            w.stop()
        self._usb_workers.clear()
        with self._lock:
            for w in self._raw_workers.values():
                w.stop()
            self._raw_workers.clear()
            self._channels.clear()
        if self._server is not None:
            try:
                self._server.stop()
            except Exception:
                pass
            self._server = None


def main() -> None:
    parser = argparse.ArgumentParser(description="Standalone GPU-Accelerated AV1/H.264 Foxglove USB Camera Streamer")
    parser.add_argument("--usb-cams", nargs="+", required=True, help="V4L2 devices, e.g. /dev/video0 /dev/video2")
    parser.add_argument("--host",     type=str, default="0.0.0.0", help="Foxglove WebSocket bind host")
    parser.add_argument("--port",     type=int, default=8767,      help="Foxglove WebSocket bind port")
    parser.add_argument("--codec",    type=str, choices=("av1", "h264"), default="h264", help="Preferred GPU codec (h264 recommended for Foxglove WebCodecs)")
    parser.add_argument("--width",    type=int, default=640,       help="Output stream width")
    parser.add_argument("--height",   type=int, default=360,       help="Output stream height")
    parser.add_argument("--fps",      type=int, default=15,        help="Output stream FPS")
    parser.add_argument("--bitrate",  type=int, default=450,       help="Target bitrate per camera in kbps")
    args = parser.parse_args()

    streamer = FoxgloveVideoStreamer(
        host=args.host,
        port=args.port,
        codec=args.codec,
        width=args.width,
        height=args.height,
        fps=args.fps,
        bitrate_kbps=args.bitrate,
    )
    if not streamer.start():
        return
    for dev in args.usb_cams:
        streamer.add_usb_camera(dev)

    print("Streaming USB cameras to Foxglove. Press Ctrl-C to stop.")
    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\nStopping camera streamer.")
    finally:
        streamer.stop()


if __name__ == "__main__":
    main()
