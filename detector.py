"""Rotary-wing target detector: blue regular hexagon, red equilateral triangle.

    blue -> regular hexagon, 2 m side
    red  -> equilateral triangle, 1 m side   (orange is accepted as red)

Colour and shape are coupled: the blue mask is searched only for a hexagon and
the red mask only for a triangle. There are no decoy shapes on the field, so
the shape checks exist to reject noise blobs and broken masks.

Shape checks (all rotation invariant):
  1. polygon approximation (approxPolyDP) must give exactly 6 / 3 vertices
  2. interior angles ~120 / ~60 deg and similar side lengths
  3. ratios: area / min-enclosing-circle area, area / min-enclosing-triangle
     area (triangle only), solidity

Pixel size limits follow the telemetry altitude: the minimum side length and
the area pre-filter are derived from the expected side length, never below a
fixed floor.

Dependency rule kept from TEST V2: plan, tests and simulation do not require
OpenCV or NumPy. OpenCV is imported only inside ``classify_contour``/``detect``.
"""
from __future__ import annotations

import math
import threading
from dataclasses import dataclass
from typing import Sequence


@dataclass(frozen=True)
class Detection:
    color: str
    cx: float
    cy: float
    confidence: float
    side_px: float
    bbox: tuple[int, int, int, int] = (0, 0, 0, 0)
    corners: object | None = None
    estimated_size_m: float | None = None
    shape: str = ""


@dataclass(frozen=True)
class ShapeSpec:
    name: str
    vertices: int
    interior_deg: float
    # area / area of the minimum enclosing circle for the ideal shape
    circle_fill: float
    # polygon area per unit side length squared
    area_per_side2: float

    def side_from_area(self, area: float) -> float:
        return math.sqrt(max(area, 0.0) / self.area_per_side2)

    def area_from_side(self, side: float) -> float:
        return self.area_per_side2 * side * side


HEXAGON = ShapeSpec("hexagon", 6, 120.0, 3 * math.sqrt(3) / (2 * math.pi),
                    3 * math.sqrt(3) / 2)
TRIANGLE = ShapeSpec("triangle", 3, 60.0, 3 * math.sqrt(3) / (4 * math.pi),
                     math.sqrt(3) / 4)
SHAPES = {"hexagon": HEXAGON, "triangle": TRIANGLE}
TARGET_SHAPES = {"blue": "hexagon", "red": "triangle"}


def _angles(points: Sequence[tuple[float, float]]) -> list[float] | None:
    out: list[float] = []
    for i, p in enumerate(points):
        prev, nxt = points[i - 1], points[(i + 1) % len(points)]
        a = (prev[0] - p[0], prev[1] - p[1])
        b = (nxt[0] - p[0], nxt[1] - p[1])
        la, lb = math.hypot(*a), math.hypot(*b)
        if min(la, lb) < 1e-6:
            return None
        cosv = max(-1.0, min(1.0, (a[0] * b[0] + a[1] * b[1]) / (la * lb)))
        out.append(math.degrees(math.acos(cosv)))
    return out


def _sides(points: Sequence[tuple[float, float]]) -> list[float]:
    n = len(points)
    return [math.hypot(points[(i + 1) % n][0] - points[i][0],
                       points[(i + 1) % n][1] - points[i][1]) for i in range(n)]


class ShapeGate:
    """Polygon validation for the one shape expected in a colour mask.

    angle_tol_deg     : max |interior angle - ideal| per vertex
    side_ratio_max    : max(side) / min(side)
    circle_fill_win   : allowed window of area / min-enclosing-circle area per
                        shape (ideal: hexagon 0.827, triangle 0.413, circle 1.0).
                        The hexagon window's lower end also covers a tilted
                        camera: the apparent shape is compressed by cos(tilt).
    solidity_min      : contour area / convex hull area
    triangle_fill_min : area / min-enclosing-triangle area (triangle only).
                        Corner rounding from colour bleed barely moves it,
                        a round blob sits near 0.60, and camera tilt does not
                        change it (a compressed triangle is still a triangle).
    """

    APPROX_EPSILONS = (0.015, 0.02, 0.03, 0.04, 0.05, 0.06, 0.08)
    DEFAULT_CIRCLE_FILL_WIN = {"hexagon": (0.65, 0.93), "triangle": (0.30, 0.76)}

    def __init__(self, angle_tol_deg: float = 25.0, side_ratio_max: float = 1.6,
                 circle_fill_win: dict[str, Sequence[float]] | None = None,
                 solidity_min: float = 0.85, triangle_fill_min: float = 0.75):
        self.angle_tol_deg = angle_tol_deg
        self.side_ratio_max = side_ratio_max
        self.circle_fill_win = {k: tuple(v) for k, v in self.DEFAULT_CIRCLE_FILL_WIN.items()}
        self.circle_fill_win.update({k: tuple(v) for k, v in (circle_fill_win or {}).items()})
        self.solidity_min = solidity_min
        self.triangle_fill_min = triangle_fill_min

    # ---- pure-python part (unit-testable without OpenCV) -----------------
    def accept(self, points: Sequence[tuple[float, float]], shape: str,
               circle_fill: float | None = None, solidity: float = 1.0) -> bool:
        spec = SHAPES[shape]
        if len(points) != spec.vertices or solidity < self.solidity_min:
            return False
        angles = _angles(points)
        if angles is None or any(abs(a - spec.interior_deg) > self.angle_tol_deg for a in angles):
            return False
        sides = _sides(points)
        if min(sides) < 1e-6 or max(sides) / min(sides) > self.side_ratio_max:
            return False
        if circle_fill is not None:
            lo, hi = self.circle_fill_win[shape]
            if not lo <= circle_fill <= hi:
                return False
        return True

    def _f_sol(self, solidity: float) -> float:
        return max(0.0, min(1.0, (solidity - self.solidity_min) /
                                 max(1e-6, 1.0 - self.solidity_min)))

    def _f_fill(self, shape: str, circle_fill: float, tri_fill: float | None) -> float:
        if shape == "triangle" and tri_fill is not None:
            return max(0.0, min(1.0, (tri_fill - self.triangle_fill_min) /
                                    max(1e-6, 1.0 - self.triangle_fill_min)))
        lo, hi = self.circle_fill_win[shape]
        ideal = SHAPES[shape].circle_fill
        half = (ideal - lo) if circle_fill < ideal else (hi - ideal)
        return max(0.0, 1.0 - abs(circle_fill - ideal) / max(1e-6, half))

    def score(self, points: Sequence[tuple[float, float]], shape: str,
              circle_fill: float, solidity: float, tri_fill: float | None = None) -> float:
        spec = SHAPES[shape]
        angles = _angles(points) or [0.0]
        sides = _sides(points)
        angle_dev = max(abs(spec.interior_deg - a) for a in angles)
        side_ratio = max(sides) / max(min(sides), 1e-6)
        f_angle = max(0.0, 1.0 - angle_dev / self.angle_tol_deg)
        f_side = max(0.0, 1.0 - (side_ratio - 1.0) / max(1e-6, self.side_ratio_max - 1.0))
        f_fill = self._f_fill(shape, circle_fill, tri_fill)
        return 100.0 * (0.30 * f_angle + 0.25 * f_side + 0.30 * f_fill +
                        0.15 * self._f_sol(solidity))

    # ---- OpenCV part -----------------------------------------------------
    def classify_contour(self, contour, shape: str, cv2, np) -> tuple[str, dict | None]:
        """Return ("ok", info) or (reject_reason, None)."""
        spec = SHAPES[shape]
        area = cv2.contourArea(contour)
        if area <= 0:
            return "shape", None
        hull = cv2.convexHull(contour)
        hull_area = cv2.contourArea(hull)
        solidity = area / hull_area if hull_area > 0 else 0.0
        if solidity < self.solidity_min:
            return "solidity", None
        (_, _), radius = cv2.minEnclosingCircle(contour)
        if radius < 2:
            return "shape", None
        circle_fill = area / (math.pi * radius * radius)
        lo, hi = self.circle_fill_win[shape]
        if not lo <= circle_fill <= hi:
            return "circle_fill", None
        tri_fill = None
        if shape == "triangle":
            tri_area, tri = cv2.minEnclosingTriangle(hull)
            tri_fill = area / tri_area if tri is not None and tri_area > 0 else 0.0
            if tri_fill < self.triangle_fill_min:
                return "triangle_fill", None
        perimeter = cv2.arcLength(hull, True)
        for eps in self.APPROX_EPSILONS:
            approx = cv2.approxPolyDP(hull, eps * perimeter, True)
            if len(approx) != spec.vertices:
                continue
            points_np = approx.reshape(-1, 2).astype(np.float32)
            points = [tuple(map(float, p)) for p in points_np]
            if self.accept(points, shape, circle_fill, solidity):
                return "ok", {"points": points_np,
                              "side_px": spec.side_from_area(area),
                              "confidence": self.score(points, shape, circle_fill,
                                                       solidity, tri_fill),
                              "area": area}
        return "vertices", None


class PolygonTargetDetector:
    COLOR_PROFILES = {
        "red": {
            # Orange is intentionally accepted as red for this mission.
            "low": [([0, 70, 40], [30, 255, 255]), ([155, 65, 40], [180, 255, 255])],
            "normal": [([0, 100, 60], [28, 255, 255]), ([160, 95, 60], [180, 255, 255])],
            "high": [([0, 120, 80], [30, 255, 255]), ([162, 115, 80], [180, 255, 255])],
        },
        "blue": {
            "low": [([95, 60, 40], [135, 255, 255])],
            "normal": [([95, 80, 60], [130, 255, 255])],
            "high": [([100, 100, 80], [130, 255, 255])],
        },
    }

    def __init__(self, shape_gate: ShapeGate | None = None, min_px: int = 16,
                 min_confidence: float = 45.0, min_saturation: int = 90,
                 size_gate: tuple[float, float] = (0.45, 2.00),
                 input_is_rgb: bool = True,
                 target_shapes: dict[str, str] | None = None):
        self.shape_gate = shape_gate or ShapeGate()
        # Absolute floor on the SIDE length in pixels. Below ~16 px a blurred
        # triangle cannot be told from a round blob.
        self.min_px = min_px
        self.min_confidence = min_confidence
        self.min_saturation = min_saturation
        self.size_gate = size_gate
        self.input_is_rgb = input_is_rgb
        self.target_shapes = dict(target_shapes or TARGET_SHAPES)
        self._brightness = 128.0
        self._lock = threading.Lock()
        self.stats = {"frames": 0, "shape_rejected": 0, "size_rejected": 0,
                      "saturation_rejected": 0, "confidence_rejected": 0,
                      "accepted": {c: 0 for c in self.target_shapes}}

    @staticmethod
    def _mask(hsv, ranges, cv2, np):
        mask = cv2.inRange(hsv, np.array(ranges[0][0], np.uint8),
                           np.array(ranges[0][1], np.uint8))
        for lo, hi in ranges[1:]:
            mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        return mask

    def _count(self, key: str) -> None:
        with self._lock:
            self.stats[key] += 1

    def min_side_px(self, expected: float | None) -> float:
        """Minimum accepted side length: tied to the expected size, with a floor."""
        if expected:
            return max(float(self.min_px), self.size_gate[0] * expected)
        return float(self.min_px)

    def detect(self, frame, expected_px: dict[str, float] | None = None) -> dict[str, list[Detection]]:
        try:
            import cv2
            import numpy as np
        except ImportError as exc:
            raise RuntimeError("opencv-python and numpy are required for camera detection") from exc
        blurred = cv2.GaussianBlur(frame, (3, 3), 0)
        code = cv2.COLOR_RGB2HSV if self.input_is_rgb else cv2.COLOR_BGR2HSV
        hsv = cv2.cvtColor(blurred, code)
        mean_v = float(np.mean(hsv[:, :, 2]))
        self._brightness = 0.8 * self._brightness + 0.2 * mean_v
        key = "low" if self._brightness < 100 else "high" if self._brightness > 180 else "normal"
        kernel = np.ones((3, 3), np.uint8)
        masks = {c: self._mask(hsv, self.COLOR_PROFILES[c][key], cv2, np)
                 for c in self.target_shapes}
        for mask in masks.values():
            cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, dst=mask, iterations=1)
            cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, dst=mask, iterations=1)

        output: dict[str, list[Detection]] = {c: [] for c in self.target_shapes}
        frame_area = float(frame.shape[0] * frame.shape[1])
        for color, shape in self.target_shapes.items():
            spec = SHAPES[shape]
            expected = (expected_px or {}).get(color)
            min_side = self.min_side_px(expected)
            # Pre-filter: area of the target shape at the minimum side length,
            # with a margin for a compressed (tilted) view.
            min_area = 0.80 * spec.area_from_side(min_side)
            contours, _ = cv2.findContours(masks[color], cv2.RETR_EXTERNAL,
                                           cv2.CHAIN_APPROX_SIMPLE)
            for contour in contours:
                area = cv2.contourArea(contour)
                if area < min_area or area > frame_area * 0.60:
                    continue
                verdict, info = self.shape_gate.classify_contour(contour, shape, cv2, np)
                if verdict != "ok":
                    self._count("shape_rejected")
                    continue
                assert info is not None
                side = float(info["side_px"])
                if side < min_side:
                    self._count("size_rejected")
                    continue
                estimated_size = None
                if expected:
                    if side > self.size_gate[1] * expected:
                        self._count("size_rejected")
                        continue
                    estimated_size = side / expected
                fill = np.zeros(masks[color].shape, np.uint8)
                cv2.drawContours(fill, [contour], -1, 255, -1)
                if cv2.mean(hsv[:, :, 1], mask=fill)[0] < self.min_saturation:
                    self._count("saturation_rejected")
                    continue
                confidence = float(info["confidence"])
                if confidence < self.min_confidence:
                    self._count("confidence_rejected")
                    continue
                x, y, w, h = cv2.boundingRect(contour)
                moments = cv2.moments(contour)
                cx = moments["m10"] / moments["m00"] if moments["m00"] else x + w / 2
                cy = moments["m01"] / moments["m00"] if moments["m00"] else y + h / 2
                output[color].append(Detection(color, cx, cy, confidence, side,
                                               (x, y, w, h), info["points"],
                                               estimated_size, shape))
            output[color].sort(key=lambda d: d.confidence, reverse=True)
            if output[color]:
                with self._lock:
                    self.stats["accepted"][color] += 1
        with self._lock:
            self.stats["frames"] += 1
        return output

    def stats_summary(self) -> str:
        with self._lock:
            s = {**self.stats, "accepted": dict(self.stats["accepted"])}
        return (f"frames={s['frames']} accepted(B/R)={s['accepted'].get('blue', 0)}/"
                f"{s['accepted'].get('red', 0)} shape={s['shape_rejected']} "
                f"size={s['size_rejected']} sat={s['saturation_rejected']} "
                f"conf={s['confidence_rejected']}")


def draw_detections(frame, detections: dict[str, list[Detection]], input_is_rgb: bool = True):
    """Mark the best detection of each colour: outline, centre cross and label.

    The outline is yellow so it stands out on both the blue and the red target;
    the label is white on black.
    """
    try:
        import cv2
        import numpy as np
    except ImportError:
        return frame
    yellow = (255, 255, 0) if input_is_rgb else (0, 255, 255)
    names = {"hexagon": "MAVI ALTIGEN", "triangle": "KIRMIZI UCGEN"}
    for color, items in detections.items():
        for det in items[:1]:
            if det.corners is not None:
                cv2.polylines(frame, [det.corners.astype(np.int32)], True, yellow, 2, cv2.LINE_AA)
            cx, cy = int(round(det.cx)), int(round(det.cy))
            cv2.drawMarker(frame, (cx, cy), yellow, cv2.MARKER_CROSS, 12, 2)
            label = f"{names.get(det.shape, (det.shape or color).upper())} {det.confidence:.0f}%"
            (w, h), base = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
            x, y, _, _ = det.bbox
            top = y - h - base - 8
            if top < 0:                       # no room above: put it below the shape
                top = y + det.bbox[3] + 4
            x = max(0, min(x, frame.shape[1] - w - 8))
            cv2.rectangle(frame, (x, top), (x + w + 8, top + h + base + 6), (0, 0, 0), -1)
            cv2.putText(frame, label, (x + 4, top + h + 3), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (255, 255, 255), 1, cv2.LINE_AA)
    return frame
