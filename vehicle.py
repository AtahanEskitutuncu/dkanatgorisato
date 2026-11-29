"""PX4 MAVLink telemetry for the vision system (read-only subset of TEST V2 vehicle.py).

The vision system only reads position, altitude and attitude, and sends
STATUSTEXT messages. It never commands the vehicle. pymavlink is imported
lazily. A background receiver owns MAVLink reads.
"""
from __future__ import annotations

import math
import queue
import threading
import time
from dataclasses import dataclass, replace

from geometry import GeoPoint


@dataclass
class Telemetry:
    t_s: float = 0.0
    lat: float = 0.0
    lon: float = 0.0
    alt_amsl_m: float = 0.0
    agl_m: float = 0.0
    vn_mps: float = 0.0
    ve_mps: float = 0.0
    vd_mps: float = 0.0
    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    yaw_rad: float = 0.0
    groundspeed_mps: float = 0.0
    fix_type: int = 0
    satellites: int = 0
    eph_m: float = 99.0
    armed: bool = False
    mode: str = "UNKNOWN"
    last_heartbeat_s: float = 0.0
    last_position_s: float = 0.0
    last_attitude_s: float = 0.0
    agl_source: str = "home_relative"
    agl_uncertainty_m: float = 1.0

    @property
    def gps_ok(self) -> bool:
        return self.fix_type >= 3 and self.satellites >= 8 and self.lat != 0.0

    def link_healthy(self, now_s: float | None = None, max_age_s: float = 3.0) -> bool:
        return (now_s or time.monotonic()) - self.last_heartbeat_s <= max_age_s

    def telemetry_fresh(self, now_s: float | None = None, max_age_s: float = 0.25) -> bool:
        now = now_s or time.monotonic()
        return now - min(self.last_position_s, self.last_attitude_s) <= max_age_s


class Px4Vehicle:
    def __init__(self, connection: str, baud: int = 921600, source_system: int = 246,
                 heartbeat_timeout_s: float = 30.0):
        self.connection = connection
        self.baud = baud
        self.source_system = source_system
        self.heartbeat_timeout_s = heartbeat_timeout_s
        self.master = None
        self.mavutil = None
        self._telemetry = Telemetry()
        self._lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._stop = threading.Event()
        self._rx_thread: threading.Thread | None = None
        self._home_messages: queue.Queue = queue.Queue()

    def connect(self) -> None:
        try:
            from pymavlink import mavutil
        except ImportError as exc:
            raise RuntimeError("pymavlink gerekli: pip install pymavlink") from exc
        self.mavutil = mavutil
        kwargs = {"source_system": self.source_system, "autoreconnect": True}
        if not self.connection.startswith(("udp", "tcp")):
            kwargs["baud"] = self.baud
        self.master = mavutil.mavlink_connection(self.connection, **kwargs)
        heartbeat = self.master.wait_heartbeat(timeout=self.heartbeat_timeout_s)
        if heartbeat is None:
            raise TimeoutError(
                f"Heartbeat alınamadı ({self.connection}). Bağlantı adresini/baud ayarını kontrol et."
            )
        self._rx_thread = threading.Thread(target=self._receiver, name="mavlink-rx", daemon=True)
        self._rx_thread.start()
        self.request_streams()

    def close(self) -> None:
        self._stop.set()
        if self._rx_thread:
            self._rx_thread.join(timeout=2)
        if self.master:
            try:
                self.master.close()
            except Exception:
                pass

    def _receiver(self) -> None:
        assert self.master is not None and self.mavutil is not None
        m = self.mavutil.mavlink
        while not self._stop.is_set():
            try:
                msg = self.master.recv_match(blocking=True, timeout=0.5)
            except Exception:
                time.sleep(0.1)
                continue
            if msg is None:
                continue
            kind = msg.get_type()
            if kind == "BAD_DATA":
                continue
            now = time.monotonic()
            if kind == "GLOBAL_POSITION_INT":
                with self._lock:
                    self._telemetry.lat = msg.lat / 1e7
                    self._telemetry.lon = msg.lon / 1e7
                    self._telemetry.alt_amsl_m = msg.alt / 1000.0
                    self._telemetry.agl_m = max(0.0, msg.relative_alt / 1000.0)
                    self._telemetry.vn_mps = msg.vx / 100.0
                    self._telemetry.ve_mps = msg.vy / 100.0
                    self._telemetry.vd_mps = msg.vz / 100.0
                    self._telemetry.groundspeed_mps = math.hypot(msg.vx, msg.vy) / 100.0
                    self._telemetry.t_s = now
                    self._telemetry.last_position_s = now
            elif kind == "ATTITUDE":
                with self._lock:
                    self._telemetry.roll_rad = float(msg.roll)
                    self._telemetry.pitch_rad = float(msg.pitch)
                    self._telemetry.yaw_rad = float(msg.yaw)
                    self._telemetry.t_s = now
                    self._telemetry.last_attitude_s = now
            elif kind == "GPS_RAW_INT":
                with self._lock:
                    self._telemetry.fix_type = int(msg.fix_type)
                    self._telemetry.satellites = int(msg.satellites_visible)
                    if int(msg.eph) != 65535:
                        self._telemetry.eph_m = float(msg.eph) / 100.0
            elif kind == "HEARTBEAT":
                if msg.get_srcSystem() == self.master.target_system:
                    mode = self.mavutil.mode_string_v10(msg).upper().replace("_", ".")
                    with self._lock:
                        self._telemetry.mode = mode
                        self._telemetry.armed = bool(msg.base_mode & m.MAV_MODE_FLAG_SAFETY_ARMED)
                        self._telemetry.last_heartbeat_s = now
            elif kind == "HOME_POSITION":
                self._home_messages.put(msg)

    def telemetry(self) -> Telemetry:
        with self._lock:
            return replace(self._telemetry)

    @staticmethod
    def _drain(q: queue.Queue) -> None:
        while True:
            try:
                q.get_nowait()
            except queue.Empty:
                return

    def _command_long(self, command: int, params=()) -> None:
        assert self.master is not None
        p = list(params) + [0.0] * (7 - len(params))
        with self._send_lock:
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component, command, 0,
                *[float(x) for x in p[:7]])

    def request_streams(self) -> None:
        assert self.mavutil is not None
        m = self.mavutil.mavlink
        streams = ((m.MAVLINK_MSG_ID_ATTITUDE, 50),
                   (m.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 30),
                   (m.MAVLINK_MSG_ID_GPS_RAW_INT, 5))
        for message_id, hz in streams:
            self._command_long(m.MAV_CMD_SET_MESSAGE_INTERVAL,
                               (message_id, int(1_000_000 / hz)))
            time.sleep(0.02)

    def wait_gps(self, min_sats: int = 8, max_eph_m: float = 3.0,
                 timeout_s: float = 180.0) -> Telemetry:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            t = self.telemetry()
            if t.fix_type >= 3 and t.satellites >= min_sats and t.eph_m <= max_eph_m and t.lat:
                return t
            print(f"GPS bekleniyor: fix={t.fix_type} sats={t.satellites} eph={t.eph_m:.1f}m",
                  end="\r", flush=True)
            time.sleep(1)
        raise TimeoutError("Geçerli GPS/home konumu alınamadı")

    def home_position(self, timeout_s: float = 5.0) -> GeoPoint:
        assert self.master is not None and self.mavutil is not None
        self._drain(self._home_messages)
        self._command_long(self.mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, (242,))
        try:
            msg = self._home_messages.get(timeout=timeout_s)
            if msg.latitude and msg.longitude:
                return GeoPoint(msg.latitude / 1e7, msg.longitude / 1e7)
        except queue.Empty:
            pass
        current = self.wait_gps(timeout_s=max(10.0, timeout_s))
        return GeoPoint(current.lat, current.lon)

    def statustext(self, text: str, severity: int = 6) -> None:
        if self.master is not None:
            payload = str(text).encode("ascii", "replace")[:50]
            with self._send_lock:
                self.master.mav.statustext_send(int(severity), payload)
        print(f"[YKI] {text}", flush=True)
