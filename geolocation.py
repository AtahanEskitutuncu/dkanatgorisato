"""Timestamp-aligned camera geolocation with covariance-based target locks."""
from __future__ import annotations

import math
import statistics
import threading
from collections import deque
from dataclasses import dataclass

from geometry import Point


@dataclass(frozen=True)
class TelemetrySample:
    t_s: float
    n_m: float
    e_m: float
    d_m: float
    vn_mps: float
    ve_mps: float
    vd_mps: float
    roll_rad: float
    pitch_rad: float
    yaw_rad: float
    agl_m: float
    agl_source: str
    agl_uncertainty_m: float
    agl_healthy: bool = True


class TelemetryBuffer:
    def __init__(self, maxlen: int = 1000):
        self._samples: deque[TelemetrySample] = deque(maxlen=maxlen)
        self._lock = threading.Lock()

    def add(self, sample: TelemetrySample) -> None:
        with self._lock:
            if self._samples and sample.t_s <= self._samples[-1].t_s:
                raise ValueError("Telemetry timestamps must strictly increase.")
            self._samples.append(sample)

    def interpolate(self, t_s: float, max_gap_s: float = 0.20) -> TelemetrySample | None:
        with self._lock:
            samples = list(self._samples)
        if len(samples) < 2 or t_s < samples[0].t_s or t_s > samples[-1].t_s:
            return None
        for a, b in zip(samples, samples[1:]):
            if a.t_s <= t_s <= b.t_s:
                if b.t_s - a.t_s > max_gap_s:
                    return None
                q = (t_s - a.t_s) / (b.t_s - a.t_s)
                def lerp(x: float, y: float) -> float: return x + q * (y - x)
                def angle(x: float, y: float) -> float:
                    return x + q * ((y - x + math.pi) % (2 * math.pi) - math.pi)
                return TelemetrySample(t_s, *[lerp(getattr(a, k), getattr(b, k)) for k in
                    ("n_m", "e_m", "d_m", "vn_mps", "ve_mps", "vd_mps")],
                    angle(a.roll_rad, b.roll_rad), angle(a.pitch_rad, b.pitch_rad),
                    angle(a.yaw_rad, b.yaw_rad), lerp(a.agl_m, b.agl_m),
                    a.agl_source if a.agl_source == b.agl_source else "transition",
                    max(a.agl_uncertainty_m, b.agl_uncertainty_m),
                    a.agl_healthy and b.agl_healthy)
        return None


@dataclass(frozen=True)
class CameraModel:
    width_px: int
    height_px: int
    hfov_deg: float
    vfov_deg: float
    dist_coeffs: tuple[float, float, float, float, float] = (0, 0, 0, 0, 0)
    body_rpy_deg: tuple[float, float, float] = (0, 0, 0)
    mirrored: bool = False

    @property
    def fx(self) -> float:
        return (self.width_px / 2) / math.tan(math.radians(self.hfov_deg) / 2)

    @property
    def fy(self) -> float:
        return (self.height_px / 2) / math.tan(math.radians(self.vfov_deg) / 2)

    def ground_footprint(self, agl_m: float) -> tuple[float, float]:
        return (2 * agl_m * math.tan(math.radians(self.hfov_deg) / 2),
                2 * agl_m * math.tan(math.radians(self.vfov_deg) / 2))

    def expected_px(self, target_size_m: float, agl_m: float) -> float:
        return target_size_m * self.fx / agl_m if agl_m > 0 else 0

    def _undistort_normalized(self, px: float, py: float) -> tuple[float, float]:
        x = ((self.width_px - 1 - px) if self.mirrored else px) - self.width_px / 2
        y = py - self.height_px / 2
        xd, yd = x / self.fx, y / self.fy
        k1, k2, p1, p2, k3 = self.dist_coeffs
        xu, yu = xd, yd
        for _ in range(5):
            r2 = xu * xu + yu * yu
            radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 ** 3
            tx = 2 * p1 * xu * yu + p2 * (r2 + 2 * xu * xu)
            ty = p1 * (r2 + 2 * yu * yu) + 2 * p2 * xu * yu
            if abs(radial) < 1e-9: break
            xu, yu = (xd - tx) / radial, (yd - ty) / radial
        return xu, yu

    def project_to_ground(self, px: float, py: float, telem: TelemetrySample,
                          max_tilt_deg: float = 50.0) -> Point | None:
        if not telem.agl_healthy or telem.agl_m <= 0:
            return None
        x_right, y_down = self._undistort_normalized(px, py)
        # Nadir pinhole ray: body forward, right, down.
        ray = [-(y_down), x_right, 1.0]
        mount = tuple(math.radians(x) for x in self.body_rpy_deg)
        ray = _rotate_rpy(ray, *mount)
        ray = _rotate_rpy(ray, telem.roll_rad, telem.pitch_rad, telem.yaw_rad)
        down = ray[2]
        if down <= math.cos(math.radians(max_tilt_deg)):
            return None
        scale = telem.agl_m / down
        return Point(telem.e_m + ray[1] * scale, telem.n_m + ray[0] * scale)


def _rotate_rpy(v: list[float], roll: float, pitch: float, yaw: float) -> list[float]:
    # Body FRD -> local NED, ZYX intrinsic rotation.
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    x, y, z = v
    return [(cp * cy) * x + (sr * sp * cy - cr * sy) * y + (cr * sp * cy + sr * sy) * z,
            (cp * sy) * x + (sr * sp * sy + cr * cy) * y + (cr * sp * sy - sr * cy) * z,
            -sp * x + sr * cp * y + cr * cp * z]


@dataclass(frozen=True)
class Observation:
    point: Point
    confidence: float
    t_s: float


@dataclass(frozen=True)
class FrozenTarget:
    color: str
    point: Point
    covariance_m2: tuple[tuple[float, float], tuple[float, float]]
    sample_count: int
    spread_m: float
    dominance: float
    time_start_s: float
    time_end_s: float


class TargetTracker:
    def __init__(self, min_samples: int = 15, max_spread_m: float = 6.0,
                 cluster_radius_m: float = 8.0, dominance: float = 1.8):
        self.min_samples, self.max_spread_m = min_samples, max_spread_m
        self.cluster_radius_m, self.required_dominance = cluster_radius_m, dominance
        self.samples: dict[str, list[Observation]] = {"blue": [], "red": []}
        self.frozen: dict[str, FrozenTarget] = {}

    def add(self, color: str, obs: Observation) -> bool:
        if color in self.frozen: return False
        self.samples[color].append(obs); return True

    def _clusters(self, color: str) -> list[list[Observation]]:
        clusters: list[list[Observation]] = []
        for obs in sorted(self.samples[color], key=lambda x: -x.confidence):
            for c in clusters:
                center = Point(statistics.fmean(x.point.e for x in c), statistics.fmean(x.point.n for x in c))
                if math.hypot(obs.point.e - center.e, obs.point.n - center.n) <= self.cluster_radius_m:
                    c.append(obs); break
            else: clusters.append([obs])
        return sorted(clusters, key=lambda c: sum(x.confidence for x in c), reverse=True)

    def estimate(self, color: str) -> FrozenTarget | None:
        if color in self.frozen: return self.frozen[color]
        clusters = self._clusters(color)
        if not clusters: return None
        c = clusters[0]; ws = sum(max(x.confidence, 1e-6) for x in c)
        e = sum(x.point.e * x.confidence for x in c) / ws
        n = sum(x.point.n * x.confidence for x in c) / ws
        de, dn = [x.point.e - e for x in c], [x.point.n - n for x in c]
        denom = max(len(c) - 1, 1)
        vee = sum(x*x for x in de) / denom; vnn = sum(x*x for x in dn) / denom
        ven = sum(x*y for x, y in zip(de, dn)) / denom
        distances = sorted(math.hypot(x, y) for x, y in zip(de, dn))
        spread = distances[len(distances)//2]
        second = sum(x.confidence for x in clusters[1]) if len(clusters) > 1 else 0
        dom = (sum(x.confidence for x in c) / second) if second else math.inf
        return FrozenTarget(color, Point(e, n), ((vnn, ven), (ven, vee)), len(c), spread,
                            dom, min(x.t_s for x in c), max(x.t_s for x in c))

    def lockable(self, color: str) -> bool:
        e = self.estimate(color)
        return bool(e and e.sample_count >= self.min_samples and
                    e.spread_m <= self.max_spread_m and e.dominance >= self.required_dominance)

    def freeze(self, color: str) -> FrozenTarget:
        if not self.lockable(color): raise ValueError(f"{color} target is not lockable")
        estimate = self.estimate(color); assert estimate is not None
        other = self.estimate("red" if color == "blue" else "blue")
        if other and math.hypot(estimate.point.e - other.point.e, estimate.point.n - other.point.n) < 2:
            raise ValueError("Red/blue clusters are spatially mixed.")
        self.frozen[color] = estimate; return estimate


def geolocate_frame(frame_capture_s: float, px: float, py: float,
                    telemetry: TelemetryBuffer, camera: CameraModel,
                    measured_camera_latency_s: float,
                    max_roll_deg: float = 22, max_pitch_deg: float = 18,
                    min_agl_m: float = 12) -> tuple[Point, TelemetrySample] | None:
    t = frame_capture_s - measured_camera_latency_s
    telem = telemetry.interpolate(t)
    if telem is None or abs(math.degrees(telem.roll_rad)) > max_roll_deg or \
            abs(math.degrees(telem.pitch_rad)) > max_pitch_deg or telem.agl_m < min_agl_m:
        return None
    p = camera.project_to_ground(px, py, telem)
    return None if p is None else (p, telem)

