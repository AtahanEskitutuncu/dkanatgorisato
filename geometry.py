"""Local N/E geometry used by the vision modules (subset of TEST V2 geometry.py)."""
from __future__ import annotations

import math
from dataclasses import dataclass

EARTH_RADIUS_M = 6378137.0


class GeometryError(ValueError):
    pass


@dataclass(frozen=True)
class GeoPoint:
    lat: float
    lon: float


@dataclass(frozen=True)
class Point:
    e: float
    n: float

    def __add__(self, other: "Point") -> "Point":
        return Point(self.e + other.e, self.n + other.n)

    def __sub__(self, other: "Point") -> "Point":
        return Point(self.e - other.e, self.n - other.n)

    def scale(self, k: float) -> "Point":
        return Point(self.e * k, self.n * k)


def distance(a: Point, b: Point) -> float:
    return math.hypot(a.e - b.e, a.n - b.n)


def geo_to_local(ref: GeoPoint, p: GeoPoint) -> Point:
    if not (-90 <= p.lat <= 90 and -180 <= p.lon <= 180):
        raise GeometryError(f"Invalid coordinate: {p}")
    lat0 = math.radians((ref.lat + p.lat) / 2.0)
    return Point(math.radians(p.lon - ref.lon) * EARTH_RADIUS_M * math.cos(lat0),
                 math.radians(p.lat - ref.lat) * EARTH_RADIUS_M)


def local_to_geo(ref: GeoPoint, p: Point) -> GeoPoint:
    lat = ref.lat + math.degrees(p.n / EARTH_RADIUS_M)
    lon = ref.lon + math.degrees(p.e / (EARTH_RADIUS_M * math.cos(math.radians((ref.lat + lat) / 2))))
    return GeoPoint(lat, lon)
