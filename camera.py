"""Camera capture, evidence logging and a non-blocking vision worker.

Frame sources: Pi Camera 3 (picamera2) on the vehicle, and OpenCV sources
(GStreamer pipeline, video file, webcam) or an image folder for simulation and
desk work. Every source returns ``CapturedFrame`` and the detector does not
know where a frame came from.
"""
from __future__ import annotations

import ipaddress
import json
import queue
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable


# Picamera2/libcamera pixel-format names describe the packed 24-bit word, not
# the left-to-right channel order of the NumPy array.  RGB888 therefore arrives
# as B, G, R and can be passed directly to OpenCV.
PICAMERA2_PIXEL_FORMAT = "RGB888"


def udp_h264_pipeline(host: str, port: int, bitrate_kbps: int, fps: int) -> str:
    """Return a validated, low-latency RTP/H.264 GStreamer sender pipeline."""
    try:
        address = ipaddress.ip_address(host)
    except ValueError as exc:
        raise ValueError(f"Geçersiz QGC video IP adresi: {host!r}") from exc
    if address.version != 4:
        raise ValueError("QGC UDP video yayını için IPv4 adresi gerekli")
    if not 1 <= int(port) <= 65535:
        raise ValueError("UDP video portu 1..65535 arasında olmalı")
    if not 100 <= int(bitrate_kbps) <= 20000:
        raise ValueError("Video bitrate 100..20000 kbit/s arasında olmalı")
    if not 1 <= int(fps) <= 60:
        raise ValueError("Video FPS 1..60 arasında olmalı")
    return (
        "appsrc is-live=true do-timestamp=true format=time ! "
        "queue leaky=downstream max-size-buffers=2 ! "
        "videoconvert ! video/x-raw,format=I420 ! "
        f"x264enc tune=zerolatency speed-preset=ultrafast bitrate={int(bitrate_kbps)} "
        f"key-int-max={int(fps)} bframes=0 byte-stream=true ! "
        "h264parse config-interval=-1 ! "
        "rtph264pay config-interval=1 pt=96 ! "
        f"udpsink host={address} port={int(port)} sync=false async=false"
    )


@dataclass(frozen=True)
class CapturedFrame:
    seq: int
    capture_time_s: float
    image: object
    sensor_timestamp_used: bool


class EvidenceLogger:
    def __init__(self, directory: str | Path):
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.root = Path(directory) / stamp
        self.root.mkdir(parents=True, exist_ok=True)
        self._file = (self.root / "events.jsonl").open("a", encoding="utf-8")
        self._lock = threading.Lock()

    def event(self, kind: str, **data) -> None:
        row = {"wall_time": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
               "monotonic_s": time.monotonic(), "event": kind, **data}
        with self._lock:
            self._file.write(json.dumps(row, ensure_ascii=False, allow_nan=False,
                                        default=str) + "\n")
            self._file.flush()

    def save_image(self, name: str, image, quality: int = 85,
                   input_is_rgb: bool = False) -> Path | None:
        try:
            import cv2
        except ImportError:
            return None
        path = self.root / f"{name}.jpg"
        if input_is_rgb:
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        cv2.imwrite(str(path), image, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
        return path

    def close(self) -> None:
        with self._lock:
            if not self._file.closed:
                self._file.close()


class PiCameraSource:
    def __init__(self, width: int, height: int, fps: int, latency_s: float):
        self.width, self.height, self.fps, self.latency_s = width, height, fps, latency_s
        self.seq = 0
        self._offset = None

    def open(self) -> None:
        try:
            from picamera2 import Picamera2
        except ImportError as exc:
            raise RuntimeError("picamera2 is required on Raspberry Pi") from exc
        self.cam = Picamera2()
        self.cam.configure(self.cam.create_video_configuration(
            main={"size": (self.width, self.height), "format": PICAMERA2_PIXEL_FORMAT},
            controls={"FrameRate": float(self.fps)}))
        self.cam.start()
        time.sleep(0.5)

    def capture(self) -> CapturedFrame:
        request = self.cam.capture_request()
        try:
            image = request.make_array("main")
            metadata = request.get_metadata()
        finally:
            request.release()
        now = time.monotonic()
        sensor_ns = metadata.get("SensorTimestamp")
        if sensor_ns is None:
            capture_time, used = now, False
        else:
            sensor_s = sensor_ns * 1e-9
            if self._offset is None:
                self._offset = now - sensor_s
            capture_time, used = sensor_s + self._offset, True
        self.seq += 1
        return CapturedFrame(self.seq, capture_time, image, used)

    def close(self) -> None:
        if hasattr(self, "cam"):
            self.cam.stop()


class OpenCvSource:
    """GStreamer pipeline, video file or webcam through cv2.VideoCapture.

    Frames come as B, G, R. If the source size differs from width x height the
    frame is resized, so HFOV/VFOV must be the source camera's.
    """

    def __init__(self, kind: str, uri: str, width: int, height: int, fps: int):
        self.kind, self.uri = kind, uri
        self.width, self.height, self.fps = int(width), int(height), int(fps)
        self.seq = 0
        self.source_size: tuple[int, int] | None = None
        self._cap = None
        self._cv2 = None
        self._next_s = 0.0

    def open(self) -> None:
        try:
            import cv2
        except ImportError as exc:
            raise RuntimeError("opencv-python is required for this camera source") from exc
        self._cv2 = cv2
        if self.kind == "gstreamer":
            self._cap = cv2.VideoCapture(self.uri, cv2.CAP_GSTREAMER)
        elif self.kind == "webcam":
            self._cap = cv2.VideoCapture(int(self.uri or 0))
        else:
            self._cap = cv2.VideoCapture(self.uri)
        if not self._cap.isOpened():
            raise RuntimeError(f"Görüntü kaynağı açılamadı ({self.kind}): {self.uri!r}")

    def capture(self) -> CapturedFrame | None:
        if self.kind == "video":
            # Play a file at the configured rate, not as fast as it decodes.
            now = time.monotonic()
            if now < self._next_s:
                time.sleep(self._next_s - now)
            self._next_s = max(now, self._next_s) + 1.0 / self.fps
        ok, image = self._cap.read()
        if not ok or image is None:
            if self.kind == "video":
                return None
            raise RuntimeError(f"Kaynaktan kare okunamadı ({self.kind})")
        now = time.monotonic()
        self.source_size = (image.shape[1], image.shape[0])
        if self.source_size != (self.width, self.height):
            image = self._cv2.resize(image, (self.width, self.height),
                                     interpolation=self._cv2.INTER_AREA)
        self.seq += 1
        return CapturedFrame(self.seq, now, image, False)

    def close(self) -> None:
        if self._cap is not None:
            self._cap.release()


class ImageFolderSource:
    """Images of a folder, in name order, at the configured rate."""

    EXTENSIONS = {".jpg", ".jpeg", ".png", ".bmp"}

    def __init__(self, folder: str, width: int, height: int, fps: int):
        self.folder = Path(folder)
        self.width, self.height, self.fps = int(width), int(height), int(fps)
        self.seq = 0
        self.source_size: tuple[int, int] | None = None
        self._files: list[Path] = []
        self._cv2 = None
        self._next_s = 0.0

    def open(self) -> None:
        try:
            import cv2
        except ImportError as exc:
            raise RuntimeError("opencv-python is required for this camera source") from exc
        self._cv2 = cv2
        if not self.folder.is_dir():
            raise RuntimeError(f"Fotoğraf klasörü bulunamadı: {self.folder}")
        self._files = sorted(p for p in self.folder.iterdir()
                             if p.suffix.lower() in self.EXTENSIONS)
        if not self._files:
            raise RuntimeError(f"Klasörde fotoğraf yok: {self.folder}")

    def capture(self) -> CapturedFrame | None:
        if self.seq >= len(self._files):
            return None
        now = time.monotonic()
        if now < self._next_s:
            time.sleep(self._next_s - now)
        self._next_s = max(now, self._next_s) + 1.0 / self.fps
        path = self._files[self.seq]
        image = self._cv2.imread(str(path))
        if image is None:
            raise RuntimeError(f"Fotoğraf okunamadı: {path}")
        self.source_size = (image.shape[1], image.shape[0])
        if self.source_size != (self.width, self.height):
            image = self._cv2.resize(image, (self.width, self.height),
                                     interpolation=self._cv2.INTER_AREA)
        self.seq += 1
        return CapturedFrame(self.seq, time.monotonic(), image, False)

    def close(self) -> None:
        pass


def open_camera_source(kind: str, uri: str, width: int, height: int, fps: int,
                       latency_s: float, gstreamer_default: str = ""):
    """Build the frame source named in config.CAMERA_SOURCE."""
    if kind == "picamera":
        return PiCameraSource(width, height, fps, latency_s)
    if kind == "gstreamer":
        return OpenCvSource(kind, uri or gstreamer_default, width, height, fps)
    if kind in ("video", "webcam"):
        if kind == "video" and not uri:
            raise ValueError("CAMERA_SOURCE='video' için CAMERA_URI video dosyası olmalı")
        return OpenCvSource(kind, uri, width, height, fps)
    if kind == "images":
        if not uri:
            raise ValueError("CAMERA_SOURCE='images' için CAMERA_URI klasör olmalı")
        return ImageFolderSource(uri, width, height, fps)
    raise ValueError(f"Bilinmeyen görüntü kaynağı: {kind!r} "
                     "(picamera, gstreamer, video, images, webcam)")


class UdpVideoStreamer(threading.Thread):
    """Send only the newest frame so video can never block vision capture.

    ``overlay(image, detections)`` draws the detections on the frame. It runs in
    this thread and only for frames that are actually sent, so drawing never
    slows down detection.
    """

    def __init__(self, host: str, port: int, width: int, height: int, fps: int,
                 bitrate_kbps: int, input_is_rgb: bool = False,
                 overlay: Callable[[object, dict], object] | None = None):
        super().__init__(name="udp-video-streamer", daemon=True)
        self.host, self.port = host, int(port)
        self.width, self.height, self.fps = int(width), int(height), int(fps)
        self.bitrate_kbps = int(bitrate_kbps)
        self.input_is_rgb = input_is_rgb
        self.pipeline = udp_h264_pipeline(host, port, bitrate_kbps, fps)
        self.error: Exception | None = None
        self.frames_sent = 0
        self.frames_dropped = 0
        self.ready = threading.Event()
        self._stop_event = threading.Event()
        self._frames: queue.Queue = queue.Queue(maxsize=1)
        self._next_submit_s = 0.0
        self.overlay = overlay
        self.overlay_errors = 0

    @property
    def endpoint(self) -> str:
        return f"{self.host}:{self.port}"

    def submit(self, image, detections: dict | None = None) -> None:
        if self._stop_event.is_set() or self.error is not None:
            return
        now = time.monotonic()
        if now < self._next_submit_s:
            return
        self._next_submit_s = now + 1.0 / self.fps
        item = (image, detections)
        try:
            self._frames.put_nowait(item)
        except queue.Full:
            try:
                self._frames.get_nowait()
                self.frames_dropped += 1
            except queue.Empty:
                pass
            try:
                self._frames.put_nowait(item)
            except queue.Full:
                self.frames_dropped += 1

    def wait_ready(self, timeout_s: float = 3.0) -> bool:
        return self.ready.wait(timeout_s) and self.error is None

    def run(self) -> None:
        writer = None
        try:
            import cv2
            import numpy as np
            writer = cv2.VideoWriter(
                self.pipeline, cv2.CAP_GSTREAMER, 0, float(self.fps),
                (self.width, self.height), True)
            if not writer.isOpened():
                raise RuntimeError(
                    "GStreamer UDP/H.264 VideoWriter açılamadı; "
                    "OpenCV GStreamer ve x264 eklentilerini kontrol et")
            self.ready.set()
            while not self._stop_event.is_set():
                try:
                    image, detections = self._frames.get(timeout=0.2)
                except queue.Empty:
                    continue
                if self.overlay is not None:
                    try:
                        image = self.overlay(image.copy(), detections or {})
                    except Exception:
                        # A drawing problem must not stop the video: send it unmarked.
                        self.overlay_errors += 1
                if image.shape[1] != self.width or image.shape[0] != self.height:
                    image = cv2.resize(image, (self.width, self.height),
                                       interpolation=cv2.INTER_LINEAR)
                if self.input_is_rgb:
                    image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
                image = np.ascontiguousarray(image, dtype=np.uint8)
                writer.write(image)
                self.frames_sent += 1
        except Exception as exc:
            self.error = exc
        finally:
            self.ready.set()
            if writer is not None:
                writer.release()

    def stop(self) -> None:
        self._stop_event.set()
        if self.is_alive():
            self.join(timeout=3)


class VisionWorker(threading.Thread):
    def __init__(self, source, detector, expected_px_provider: Callable,
                 callback: Callable[[CapturedFrame, dict], None],
                 frame_callback: Callable[[object], None] | None = None,
                 stream_callback: Callable[[object, dict | None], None] | None = None):
        super().__init__(name="vision-worker", daemon=True)
        self.source = source
        self.detector = detector
        self.expected_px_provider = expected_px_provider
        self.callback = callback
        self.frame_callback = frame_callback      # raw frame, before detection
        self.stream_callback = stream_callback    # frame + its detections (video stream)
        self.enabled = False
        self.error: Exception | None = None
        self.frames = 0
        self.finished = False      # video file / image folder reached its end
        self._stop_event = threading.Event()

    def run(self) -> None:
        try:
            self.source.open()
            while not self._stop_event.is_set():
                frame = self.source.capture()
                if frame is None:
                    self.finished = True
                    break
                self.frames += 1
                if self.frame_callback is not None:
                    self.frame_callback(frame.image)
                detections = None
                if self.enabled:
                    detections = self.detector.detect(frame.image, self.expected_px_provider())
                    self.callback(frame, detections)
                if self.stream_callback is not None:
                    self.stream_callback(frame.image, detections)
        except Exception as exc:
            self.error = exc
        finally:
            try:
                self.source.close()
            except Exception:
                pass

    def stop(self) -> None:
        self._stop_event.set()
        if self.is_alive():
            self.join(timeout=3)
