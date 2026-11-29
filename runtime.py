"""Rotary-wing vision runtime: camera -> detector -> geolocation -> target locks.

Vision part of the TEST V2 FlightRuntime, standalone. It reads telemetry from
MAVLink (or from any object with ``telemetry()`` and ``statustext()``), never
commands the vehicle, and gives the same outputs as the fixed-wing code:

* per-frame detections (pixel centre, side, corners, confidence, shape)
* ground position of each detection (local N/E from the reference point)
* frozen target locks (position, covariance, sample count, spread)
* events.jsonl evidence log and marked evidence images
* STATUSTEXT lock message and optional QGC video stream

Use from Python::

    system = VisionSystem("outputs", vehicle=vehicle)
    system.start()
    ...
    system.locks()      # {"blue": {...}, "red": {...}} once locked
    system.stop()
"""
from __future__ import annotations

import json
import math
import socket
import threading
import time
from pathlib import Path
from typing import Callable

import config
from camera import (EvidenceLogger, UdpVideoStreamer, VisionWorker,
                    open_camera_source)
from detector import PolygonTargetDetector, ShapeGate, draw_detections
from geolocation import (CameraModel, Observation, TargetTracker, TelemetryBuffer,
                         TelemetrySample, geolocate_frame)
from geometry import GeoPoint, geo_to_local, local_to_geo


def _finite_or_none(value: float) -> float | None:
    return value if math.isfinite(value) else None


class VisionSystem:
    def __init__(self, output_dir: str | Path, vehicle=None, *,
                 ref: GeoPoint | None = None,
                 source=None,
                 use_size_gate: bool = True,
                 video_host: str | None = None, video_port: int = 5600,
                 video_fps: int = 15, video_bitrate_kbps: int = 1000,
                 result_udp: tuple[str, int] | None = None,
                 on_detection: Callable[[dict], None] | None = None,
                 on_lock: Callable[[dict], None] | None = None):
        """
        vehicle      : Px4Vehicle (connected) or an object with telemetry() and
                       statustext(). None -> pixel detections only, no ground
                       position and no locks.
        ref          : reference point of the local N/E frame. None -> the
                       vehicle's home position at start().
        source       : frame source; None -> built from config.CAMERA_SOURCE.
        use_size_gate: False -> no expected-size check (desk test, target
                       close to the camera); only the DET_MIN_PX floor applies.
        result_udp   : (host, port) to send each detection/lock as a JSON line.
        on_detection : called with a dict for every accepted detection.
        on_lock      : called with a dict when a target is locked.
        """
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.vehicle = vehicle
        self.ref = ref
        self.use_size_gate = use_size_gate
        self.on_detection = on_detection
        self.on_lock = on_lock
        self.logger = EvidenceLogger(self.output_dir / "logs")
        self.telemetry_buffer = TelemetryBuffer(maxlen=1200)
        dist = config.CAM_DIST_COEFFS or (0.0, 0.0, 0.0, 0.0, 0.0)
        extrinsics = config.CAM_EXTRINSICS_RPY_DEG or (0.0, 0.0, config.CAM_YAW_OFFSET_DEG)
        self.camera_model = CameraModel(config.FRAME_W, config.FRAME_H,
                                        config.HFOV_DEG, config.VFOV_DEG,
                                        tuple(dist), tuple(extrinsics), config.CAM_MIRRORED)
        self.detector = PolygonTargetDetector(
            ShapeGate(angle_tol_deg=config.SHAPE_ANGLE_TOL_DEG,
                      side_ratio_max=config.SHAPE_SIDE_RATIO_MAX,
                      circle_fill_win=dict(config.SHAPE_CIRCLE_FILL_WIN),
                      solidity_min=config.SHAPE_SOLIDITY_MIN,
                      triangle_fill_min=config.SHAPE_TRIANGLE_FILL_MIN),
            min_px=config.DET_MIN_PX, min_confidence=config.DET_MIN_CONF,
            min_saturation=config.DET_MIN_SATURATION,
            size_gate=tuple(config.DET_SIZE_GATE), input_is_rgb=config.CAMERA_INPUT_RGB,
            target_shapes=dict(config.TARGET_SHAPES))
        if config.COLOR_PROFILES:
            self.detector.COLOR_PROFILES = config.COLOR_PROFILES
        self.colors = tuple(config.TARGET_SHAPES)
        self.tracker = TargetTracker(config.GEO_MIN_SAMPLES, config.GEO_MAX_SPREAD_M,
                                     config.GEO_CLUSTER_RADIUS_M, config.GEO_DOMINANCE)
        self._tracker_lock = threading.Lock()
        self._buffer_lock = threading.Lock()
        self._last_buffer_time = 0.0
        self._last_evidence = {c: 0.0 for c in self.colors}
        self._latest: dict[str, list[dict]] = {c: [] for c in self.colors}
        self._latest_lock = threading.Lock()
        self._locks: dict[str, dict] = {}
        self._size_warned = False
        self._stop = threading.Event()
        self._sampler: threading.Thread | None = None
        self._udp = None
        self._udp_target = result_udp
        if result_udp is not None:
            self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.video_streamer = None if video_host is None else UdpVideoStreamer(
            video_host, video_port, config.FRAME_W, config.FRAME_H, video_fps,
            video_bitrate_kbps, input_is_rgb=config.CAMERA_INPUT_RGB,
            overlay=self.draw_overlay)
        self.source = source or open_camera_source(
            config.CAMERA_SOURCE, config.CAMERA_URI, config.FRAME_W, config.FRAME_H,
            config.CAMERA_FPS, config.CAM_LATENCY_S, config.GSTREAMER_INPUT_PIPELINE)
        self.vision = VisionWorker(
            self.source, self.detector, self._expected_pixels, self._on_detections,
            stream_callback=None if self.video_streamer is None else self.video_streamer.submit)

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------
    def start(self, enabled: bool = True, first_frame_timeout_s: float = 5.0) -> None:
        if self.vehicle is not None and self.ref is None:
            self.ref = self.vehicle.home_position()
        self.logger.event("VISION_START", source=config.CAMERA_SOURCE,
                          telemetry=self.vehicle is not None,
                          ref=None if self.ref is None else {"lat": self.ref.lat, "lon": self.ref.lon},
                          frame=[config.FRAME_W, config.FRAME_H],
                          fov_deg=[config.HFOV_DEG, config.VFOV_DEG],
                          target_shapes=dict(config.TARGET_SHAPES),
                          target_size_m=dict(config.TARGET_SIZE_M),
                          size_gate=self.use_size_gate)
        if self.video_streamer is not None:
            self.video_streamer.start()
            if self.video_streamer.wait_ready(3.0):
                self.logger.event("VIDEO_STREAM_READY", endpoint=self.video_streamer.endpoint,
                                  fps=self.video_streamer.fps,
                                  bitrate_kbps=self.video_streamer.bitrate_kbps)
            else:
                # Video to QGC is not needed for detection: go on without it.
                self.logger.event("VIDEO_STREAM_FAILED", error=str(self.video_streamer.error))
                print(f"UYARI: QGC video yayını başlatılamadı: {self.video_streamer.error}", flush=True)
                # The stopped streamer ignores frames, so the callback chain stays.
                self.video_streamer.stop()
                self.video_streamer = None
        if self.vehicle is not None:
            self._sampler = threading.Thread(target=self._sample_loop, name="telemetry-sampler",
                                             daemon=True)
            self._sampler.start()
        self.vision.enabled = enabled
        self.vision.start()
        deadline = time.monotonic() + first_frame_timeout_s
        while (self.vision.frames == 0 and self.vision.error is None
               and not self.vision.finished and time.monotonic() < deadline):
            time.sleep(0.05)
        if self.vision.error:
            self.stop()
            raise RuntimeError(f"Kamera başlatılamadı: {self.vision.error}")
        if self.vision.frames == 0 and not self.vision.finished:
            self.stop()
            raise RuntimeError("Kameradan kare gelmedi")

    def enable(self) -> None:
        """Start detecting (frames keep flowing either way)."""
        self.vision.enabled = True
        self.logger.event("VISION_ENABLED")

    def disable(self) -> None:
        self.vision.enabled = False
        self.logger.event("VISION_DISABLED")

    def locks(self) -> dict[str, dict]:
        """Frozen targets so far, keyed by colour."""
        with self._tracker_lock:
            return {c: dict(v) for c, v in self._locks.items()}

    def all_locked(self) -> bool:
        with self._tracker_lock:
            return all(c in self._locks for c in self.colors)

    def latest_detections(self) -> dict[str, list[dict]]:
        """Accepted detections of the last processed frame."""
        with self._latest_lock:
            return {c: list(v) for c, v in self._latest.items()}

    def draw_overlay(self, image, detections: dict | None):
        """Mark detections and the lock state on a frame (QGC video / evidence)."""
        try:
            import cv2
        except ImportError:
            return image
        locks = self.locks()
        names = {"blue": "MAVI ALTIGEN", "red": "KIRMIZI UCGEN"}
        lines = ["TESPIT " + ("ACIK" if self.vision.enabled else "KAPALI")]
        for color in self.colors:
            lines.append(f"{names.get(color, color.upper())}: "
                         + ("KILIT" if color in locks else "-"))
        y = 6
        for text in lines:
            (w, h), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
            cv2.rectangle(image, (4, y), (12 + w, y + h + base + 6), (0, 0, 0), -1)
            cv2.putText(image, text, (8, y + h + 3), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (255, 255, 255), 1, cv2.LINE_AA)
            y += h + base + 10
        # Detections last, so a target near the corner is drawn over the status text.
        if detections:
            image = draw_detections(image, detections, config.CAMERA_INPUT_RGB)
        return image

    @property
    def running(self) -> bool:
        return self.vision.is_alive()

    @property
    def error(self) -> Exception | None:
        return self.vision.error

    @property
    def finished(self) -> bool:
        return self.vision.finished

    def status_line(self) -> str:
        locked = ",".join(sorted(self.locks())) or "-"
        return f"kamera={self.vision.frames} {self.detector.stats_summary()} kilit={locked}"

    def stop(self) -> None:
        self.vision.enabled = False
        self._stop.set()
        if self.vision.is_alive():
            self.vision.stop()
        if self._sampler is not None and self._sampler.is_alive():
            self._sampler.join(timeout=2)
        if self.video_streamer is not None:
            self.video_streamer.stop()
        self.logger.event("VISION_STOP", frames=self.vision.frames,
                          detector=self.detector.stats_summary(), locks=self.locks())
        self._write_locks_file()
        self.logger.close()
        if self._udp is not None:
            self._udp.close()
            self._udp = None

    # ------------------------------------------------------------------
    # Internals
    # ------------------------------------------------------------------
    def _expected_pixels(self) -> dict[str, float] | None:
        if not self.use_size_gate:
            return None
        agl = None
        if self.vehicle is not None:
            agl = self.vehicle.telemetry().agl_m
        agl = max(3.0, agl or config.VISION_NOMINAL_AGL_M)
        return {color: self.camera_model.expected_px(size, agl)
                for color, size in config.TARGET_SIZE_M.items()}

    def _sample_loop(self) -> None:
        period = 1.0 / max(1.0, float(config.TELEMETRY_SAMPLE_HZ))
        while not self._stop.is_set():
            try:
                self._sample_from_vehicle()
            except Exception as exc:
                self.logger.event("TELEMETRY_SAMPLE_ERROR", error=str(exc))
            self._stop.wait(period)

    def _sample_from_vehicle(self) -> TelemetrySample | None:
        if self.vehicle is None or self.ref is None:
            return None
        t = self.vehicle.telemetry()
        if not t.lat or not t.lon:
            return None
        local = geo_to_local(self.ref, GeoPoint(t.lat, t.lon))
        stamp = time.monotonic()
        with self._buffer_lock:
            if stamp <= self._last_buffer_time:
                stamp = self._last_buffer_time + 1e-6
            self._last_buffer_time = stamp
            sample = TelemetrySample(
                stamp, local.n, local.e, -t.agl_m, t.vn_mps, t.ve_mps, t.vd_mps,
                t.roll_rad, t.pitch_rad, t.yaw_rad, t.agl_m, t.agl_source,
                t.agl_uncertainty_m, t.telemetry_fresh(max_age_s=config.TELEMETRY_MAX_AGE_S))
            self.telemetry_buffer.add(sample)
        return sample

    def _emit(self, row: dict) -> None:
        if self._udp is not None and self._udp_target is not None:
            try:
                self._udp.sendto((json.dumps(row, ensure_ascii=False) + "\n").encode(),
                                 self._udp_target)
            except OSError:
                pass

    def _callback(self, fn, row: dict) -> None:
        # A failing user callback must not stop the vision thread.
        if fn is None:
            return
        try:
            fn(dict(row))
        except Exception as exc:
            self.logger.event("CALLBACK_ERROR", error=repr(exc))

    def _write_locks_file(self) -> None:
        path = self.logger.root / "locks.json"
        try:
            path.write_text(json.dumps(self.locks(), ensure_ascii=False, indent=2,
                                       allow_nan=False), encoding="utf-8")
        except (OSError, ValueError):
            pass

    def _lock_dict(self, frozen) -> dict:
        geo = local_to_geo(self.ref, frozen.point)
        return {"color": frozen.color, "shape": config.TARGET_SHAPES.get(frozen.color, ""),
                "lat": geo.lat, "lon": geo.lon,
                "n_m": frozen.point.n, "e_m": frozen.point.e,
                "covariance_m2": [list(row) for row in frozen.covariance_m2],
                "samples": frozen.sample_count, "spread_m": frozen.spread_m,
                "dominance": _finite_or_none(frozen.dominance),
                "time_start_s": frozen.time_start_s, "time_end_s": frozen.time_end_s}

    def _on_detections(self, frame, detections) -> None:
        source_size = getattr(self.source, "source_size", None)
        if (not self._size_warned and source_size is not None
                and tuple(source_size) != (config.FRAME_W, config.FRAME_H)):
            self._size_warned = True
            self.logger.event("FRAME_RESIZED", source=list(source_size),
                              to=[config.FRAME_W, config.FRAME_H])
            print(f"UYARI: kaynak {source_size[0]}x{source_size[1]} kare veriyor, "
                  f"{config.FRAME_W}x{config.FRAME_H} boyutuna ölçekleniyor. "
                  "HFOV/VFOV kaynak kameranınki olmalı.", flush=True)
        if self.vehicle is not None:
            self._sample_from_vehicle()
        latency = 0.0 if frame.sensor_timestamp_used else config.CAM_LATENCY_S
        latest: dict[str, list[dict]] = {c: [] for c in self.colors}
        for color in self.colors:
            items = detections.get(color) or []
            for det in items:
                latest[color].append({"color": color, "shape": det.shape,
                                      "px": [det.cx, det.cy], "side_px": det.side_px,
                                      "confidence": det.confidence,
                                      "corners": None if det.corners is None
                                      else [[float(x), float(y)] for x, y in det.corners]})
            if not items:
                continue
            det = items[0]
            row = {"type": "detection", "frame": frame.seq, "t_s": frame.capture_time_s,
                   **latest[color][0]}
            located = None
            if self.vehicle is not None and self.ref is not None:
                located = geolocate_frame(
                    frame.capture_time_s, det.cx, det.cy, self.telemetry_buffer,
                    self.camera_model, latency, config.GEO_MAX_ROLL_DEG,
                    config.GEO_MAX_PITCH_DEG, config.GEO_MIN_AGL_M)
            estimate = None
            telem = None
            if located is not None:
                point, telem = located
                geo = local_to_geo(self.ref, point)
                row.update({"n_m": point.n, "e_m": point.e, "lat": geo.lat, "lon": geo.lon,
                            "agl_m": telem.agl_m})
                confidence = max(0.01, min(1.0, det.confidence / 100.0))
                new_lock = None
                with self._tracker_lock:
                    added = self.tracker.add(color, Observation(point, confidence,
                                                                frame.capture_time_s))
                    estimate = self.tracker.estimate(color)
                    if added and self.tracker.lockable(color) and color not in self.tracker.frozen:
                        try:
                            frozen = self.tracker.freeze(color)
                        except ValueError as exc:
                            self.logger.event("LOCK_REJECTED", color=color, reason=str(exc))
                        else:
                            new_lock = self._lock_dict(frozen)
                            self._locks[color] = new_lock
                if new_lock is not None:
                    self.logger.event("TARGET_LOCK", **new_lock)
                    if config.SEND_STATUSTEXT and self.vehicle is not None:
                        try:
                            self.vehicle.statustext(
                                f"V2 {color.upper()} LOCK n={new_lock['samples']} "
                                f"spread={new_lock['spread_m']:.1f}m")
                        except Exception as exc:
                            self.logger.event("STATUSTEXT_ERROR", error=str(exc))
                    self._write_locks_file()
                    self._emit({"type": "lock", **new_lock})
                    self._callback(self.on_lock, new_lock)
            self.logger.event("DETECTION", color=color, shape=det.shape,
                              confidence=det.confidence, px=[det.cx, det.cy],
                              side_px=det.side_px,
                              located=located is not None,
                              estimate=None if estimate is None else {
                                  "samples": estimate.sample_count,
                                  "spread_m": estimate.spread_m,
                                  "n": estimate.point.n, "e": estimate.point.e},
                              telemetry_time_s=None if telem is None else telem.t_s,
                              agl_m=None if telem is None else telem.agl_m)
            self._emit(row)
            self._callback(self.on_detection, row)
            now = time.monotonic()
            if now - self._last_evidence[color] >= config.DETECTION_EVIDENCE_PERIOD_S:
                self._last_evidence[color] = now
                image = draw_detections(frame.image.copy(), detections, config.CAMERA_INPUT_RGB)
                self.logger.save_image(f"{frame.seq:07d}_{color}", image,
                                       config.JPEG_QUALITY, config.CAMERA_INPUT_RGB)
        with self._latest_lock:
            self._latest = latest
