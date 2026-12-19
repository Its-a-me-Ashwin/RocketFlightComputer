"""
Rocket telemetry ground station. USB receives LoRa telemetry. Bluetooth LE
connects directly to the FC's HM-10 for commands and settings (FFE0/FFE1).
Python 3.11+; install with: python -m pip install PySide6 pyserial bleak
"""

import asyncio
import secrets
import sys
import os
import csv
import json
import math
import queue
import struct
import threading
import time
import urllib.request
from datetime import datetime, timezone
from pathlib import Path

try:
    from bleak import BleakClient, BleakScanner
except ImportError:
    BleakClient = BleakScanner = None  # LoRa HUD also works without BLE installed

import serial
import serial.tools.list_ports
from PySide6.QtWidgets import (
    QApplication,
    QMainWindow,
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QGridLayout,
    QLabel,
    QComboBox,
    QLineEdit,
    QPushButton,
    QMessageBox,
    QFrame,
    QGroupBox,
    QScrollArea,
)
from PySide6.QtCore import QTimer, Qt, QRectF, QPointF
from PySide6.QtGui import QFont, QPainter, QPen, QBrush, QColor, QPixmap, QPolygonF

# ---------- CONFIG ----------
DEFAULT_BAUD = 57600
DEBUG_PRINT = True

# Packet format: extended with attitude (roll/pitch/yaw centidegrees)
PACKET_FMT = "<2sIihiiBhhhB"
PACKET_SIZE = struct.calcsize(PACKET_FMT)  # the bridge emits fixed 28-byte records
BLE_SERVICE = "0000ffe0-0000-1000-8000-00805f9b34fb"
BLE_UART = "0000ffe1-0000-1000-8000-00805f9b34fb"
STATE_NAMES = [
    "READY", "CALIBRATING", "INIT", "ARMED", "BOOST", "COAST", "APOGEE",
    "DEPLOY_DROGUE", "DROGUE_DESCENT", "DEPLOY_MAIN", "MAIN_DESCENT", "FINISHED"
]

# FC flight-config keys (must match CFG_KEYS in RocketComputer.ino)
# (key, type, label) — type: u32 = integer, f32 = decimal, bool = 0/1
SETTINGS_KEYS = [
    ("launch_alt_gain_m", "f32", "Launch alt gain (m)"),
    ("launch_anet_thresh", "f32", "Launch accel thresh (m/s²)"),
    ("launch_confirm_ms", "u32", "Launch confirm (ms)"),
    ("min_time_after_arm_ms", "u32", "Min time after arm (ms)"),
    ("armed_idle_timeout_ms", "u32", "Armed idle timeout (ms)"),
    ("apogee_min_ms", "u32", "Apogee min (ms)"),
    ("apogee_confirm_ms", "u32", "Apogee confirm (ms)"),
    ("apogee_vneg_thresh", "f32", "Apogee vneg thresh (m/s)"),
    ("drogue_min_ms", "u32", "Drogue min (ms)"),
    ("drogue_max_ms", "u32", "Drogue max (ms)"),
    ("main_deploy_alt_m", "f32", "Main deploy alt (m)"),
    ("main_min_ms", "u32", "Main min (ms)"),
    ("main_max_ms", "u32", "Main max (ms)"),
    ("airstart_enabled", "bool", "Airstart enabled"),
    ("airstart_ms_after_launch", "u32", "Airstart delay (ms)"),
    ("ground_baro_stable_ms", "u32", "Ground baro stable (ms)"),
    ("ground_baro_thresh_pa", "f32", "Ground baro thresh (Pa)"),
    ("ground_alt_near_m", "f32", "Ground alt near (m)"),
    ("ground_alt_hold_ms", "u32", "Ground alt hold (ms)"),
    ("pyro_pulse_ms", "u32", "Pyro pulse (ms)"),
    ("drogue_overspeed_mps", "f32", "Drogue overspeed (m/s)"),
]

# CSV logging
DATA_DIR = Path("data")
CSV_HEADER = ["timestamp_utc", "time_ms", "alt_m", "vel_m_s", "lat", "lon", "state", "state_name", "roll_deg", "pitch_deg", "yaw_deg"]


class AttitudeWidget(QWidget):
    """Simple attitude indicator: horizon line (roll) + pitch offset. Roll/pitch in degrees."""
    def __init__(self, size=140, parent=None):
        super().__init__(parent)
        self.setFixedSize(size, size)
        self.roll = 0.0   # degrees
        self.pitch = 0.0  # degrees
        self.size = size

    def set_attitude(self, roll: float, pitch: float):
        self.roll = roll if roll is not None else 0.0
        self.pitch = pitch if pitch is not None else 0.0
        self.update()

    def paintEvent(self, event):
        super().paintEvent(event)
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        cx, cy = self.size / 2, self.size / 2
        r = (self.size / 2) - 10
        roll_rad = math.radians(-self.roll)
        pitch_scale = 2.5  # pixels per degree
        dy = self.pitch * pitch_scale  # nose up = horizon moves down
        dx = r * math.cos(roll_rad)
        dy_h = r * math.sin(roll_rad)
        x1, y1 = cx - dx, cy - dy_h + dy
        x2, y2 = cx + dx, cy + dy_h + dy
        p.setPen(QPen(QColor(70, 70, 70), 2))
        p.setBrush(QBrush(QColor(240, 240, 245)))
        p.drawEllipse(5, 5, self.size - 10, self.size - 10)
        p.setPen(QPen(QColor(0, 0, 0), 3))
        p.drawLine(int(x1), int(y1), int(x2), int(y2))
        p.setPen(QPen(QColor(220, 20, 20), 2))
        p.setBrush(QBrush(QColor(220, 20, 20)))
        nose_y = cy - int(r * 0.65) - int(dy)
        p.drawEllipse(int(cx - 5), int(nose_y - 5), 10, 10)
        p.setPen(QPen(QColor(50, 50, 50), 2))
        p.setBrush(QBrush(Qt.BrushStyle.NoBrush))
        p.drawEllipse(5, 5, self.size - 10, self.size - 10)


# ---------------- Live plots ----------------
class LivePlotWidget(QWidget):
    """Rolling time-series: altitude (blue, left axis) and velocity (red, right axis)."""

    def __init__(self, window_s=120.0, max_points=7200, parent=None):
        super().__init__(parent)
        self.setMinimumHeight(230)
        self._window_s = window_s
        self._samples = []       # (t_s, alt_m|None, vel_m/s|None)
        self._max_points = max_points

    def add_sample(self, t_s, alt, vel):
        self._samples.append((t_s, alt, vel))
        # trim: by count and by age (keep a bit beyond the display window)
        if len(self._samples) > self._max_points:
            self._samples = self._samples[-self._max_points // 2:]
        cutoff = t_s - self._window_s * 3
        while len(self._samples) > 2 and self._samples[0][0] < cutoff:
            self._samples.pop(0)
        self.update()

    def clear(self):
        self._samples = []
        self.update()

    def paintEvent(self, event):
        super().paintEvent(event)
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), QColor(255, 255, 255))
        if len(self._samples) < 2:
            p.setPen(QColor(130, 130, 130))
            p.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, "Waiting for telemetry…")
            return
        w, h = self.width(), self.height()
        ml, mr, mt, mb = 46, 46, 26, 24
        cw, ch = w - ml - mr, h - mt - mb
        t_end = self._samples[-1][0]
        t0 = t_end - self._window_s
        win = [s for s in self._samples if s[0] >= t0]
        if len(win) < 2:
            win = self._samples[-2:]
        t0, t_end = win[0][0], win[-1][0]
        span = max(1e-6, t_end - t0)
        alts = [s[1] for s in win if s[1] is not None]
        vels = [s[2] for s in win if s[2] is not None]
        if not alts:
            p.setPen(QColor(130, 130, 130))
            p.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, "Waiting for telemetry…")
            return
        a_lo, a_hi = min(alts), max(alts)
        if a_hi - a_lo < 1.0:
            a_hi = a_lo + 1.0
        if vels:
            v_lo, v_hi = min(vels), max(vels)
            if v_hi - v_lo < 1.0:
                v_hi = v_lo + 1.0
        else:
            v_lo, v_hi = 0.0, 1.0

        def xa(t):
            return ml + (t - t0) / span * cw

        def ya(a):
            return mt + ch - (a - a_lo) / (a_hi - a_lo) * ch

        def yv(v):
            return mt + ch - (v - v_lo) / (v_hi - v_lo) * ch

        # grid + axis labels
        p.setFont(QFont("Segoe UI", 8))
        p.setPen(QColor(228, 228, 228))
        for i in range(5):
            y = mt + ch * i / 4
            p.drawLine(int(ml), int(y), int(w - mr), int(y))
        p.setPen(QColor(100, 100, 100))
        for i in range(5):
            y = mt + ch * i / 4
            av = a_hi - (a_hi - a_lo) * i / 4
            p.drawText(2, int(y) + 3, f"{av:.0f} m")
            vv = v_hi - (v_hi - v_lo) * i / 4
            p.drawText(int(w - mr + 4), int(y) + 3, f"{vv:.0f}")
        for i in range(6):
            tv = t0 + span * i / 5
            p.setPen(QColor(228, 228, 228))
            p.drawLine(int(xa(tv)), int(mt), int(xa(tv)), int(mt + ch))
            p.setPen(QColor(100, 100, 100))
            p.drawText(int(xa(tv)) - 12, h - 8, f"{tv:.0f}s")
        # series
        alt_pts = []
        vel_pts = []
        for (t, a, v) in win:
            if a is not None:
                alt_pts.append(QPointF(xa(t), ya(a)))
            if v is not None:
                vel_pts.append(QPointF(xa(t), yv(v)))
        if len(alt_pts) >= 2:
            p.setPen(QPen(QColor(0, 102, 204), 2))
            p.drawPolyline(QPolygonF(alt_pts))
        if len(vel_pts) >= 2:
            p.setPen(QPen(QColor(204, 51, 0), 2))
            p.drawPolyline(QPolygonF(vel_pts))
        # legend
        p.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
        p.setPen(QColor(0, 102, 204))
        p.drawText(int(ml) + 8, int(mt) + 14, "ALTITUDE (m)")
        p.setPen(QColor(204, 51, 0))
        p.drawText(int(ml) + 110, int(mt) + 14, "VELOCITY (m/s, right axis)")


# ---------------- Map (OpenStreetMap tiles, RAM cache, background fetch) ----------------
TILE_SIZE = 256
MAP_ZOOM = 16
MAP_GRID = 3           # 3x3 tiles at z16 ≈ ±0.7–1 km square
OSM_USER_AGENT = "RocketGroundStation/1.0 (amateur rocketry ground station, personal use)"


def lonlat_to_global_px(lat, lon, zoom):
    """Slippy-map projection: lat/lon -> global pixel coords at zoom."""
    n = 2.0 ** zoom * TILE_SIZE
    x = (lon + 180.0) / 360.0 * n
    lat_rad = math.radians(lat)
    y = (1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n
    return x, y


def fetch_pc_location(timeout=6.0):
    """Best-effort geo-IP lookup of the ground station's rough location. None on failure."""
    for url in ("https://ipapi.co/json/", "http://ip-api.com/json/"):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": OSM_USER_AGENT})
            with urllib.request.urlopen(req, timeout=timeout) as r:
                d = json.loads(r.read().decode("utf-8", "replace"))
            lat = d.get("lat", d.get("latitude"))
            lon = d.get("lon", d.get("longitude"))
            if lat is not None and lon is not None:
                return float(lat), float(lon)
        except Exception:
            continue
    return None


class TileFetcher:
    """Downloads OSM tiles on a worker thread into a RAM cache; GUI drains results."""

    def __init__(self):
        self._lock = threading.Lock()
        self._cache = {}               # (z, x, y) -> png bytes
        self._pending = set()
        self._queue = queue.Queue()
        self._results = queue.Queue()  # GUI drains: (z, x, y, png bytes)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

    def request(self, z, x, y):
        key = (z, x, y)
        with self._lock:
            if key in self._cache or key in self._pending:
                return
            self._pending.add(key)
        self._queue.put(key)

    def drain(self):
        out = []
        while True:
            try:
                out.append(self._results.get_nowait())
            except queue.Empty:
                break
        return out

    def stop(self):
        self._stop.set()

    def _worker(self):
        while not self._stop.is_set():
            try:
                z, x, y = self._queue.get(timeout=0.2)
            except queue.Empty:
                continue
            data = None
            try:
                url = f"https://tile.openstreetmap.org/{z}/{x}/{y}.png"
                req = urllib.request.Request(url, headers={"User-Agent": OSM_USER_AGENT})
                with urllib.request.urlopen(req, timeout=10) as r:
                    data = r.read()
            except Exception:
                pass
            with self._lock:
                self._pending.discard((z, x, y))
                if data:
                    self._cache[(z, x, y)] = data
            if data:
                self._results.put((z, x, y, data))


class MapWidget(QWidget):
    """Live map around the launch pad: cached OSM tiles + rocket track + position."""

    def __init__(self, fetcher: TileFetcher, parent=None):
        super().__init__(parent)
        self.setMinimumHeight(320)
        self._fetcher = fetcher
        self._pixmaps = {}     # (z, x, y) -> QPixmap
        self._origin = None    # (tile_x, tile_y) of grid NW corner
        self._zoom = MAP_ZOOM
        self._center = None
        self._track = []       # (lat, lon), capped
        self._status = "Waiting for location (PC geo-IP or first GPS fix)…"

    def set_center(self, lat, lon):
        gx, gy = lonlat_to_global_px(lat, lon, self._zoom)
        cx, cy = int(gx // TILE_SIZE), int(gy // TILE_SIZE)
        self._origin = (cx - MAP_GRID // 2, cy - MAP_GRID // 2)
        self._center = (lat, lon)
        self._status = "Loading map tiles…"
        ox, oy = self._origin
        for dy in range(MAP_GRID):
            for dx in range(MAP_GRID):
                self._fetcher.request(self._zoom, ox + dx, oy + dy)
        self.update()

    def add_position(self, lat, lon):
        self._track.append((lat, lon))
        if len(self._track) > 3000:
            self._track = self._track[-1500:]
        self.update()

    def last_position(self):
        return self._track[-1] if self._track else None

    def clear_track(self):
        self._track = []
        self.update()

    def ingest_tiles(self, tiles):
        changed = False
        for (z, x, y, data) in tiles:
            pm = QPixmap()
            if pm.loadFromData(data):
                self._pixmaps[(z, x, y)] = pm
                changed = True
        if changed:
            self._status = ""
            self.update()

    def has_tiles(self):
        return any(k[0] == self._zoom for k in self._pixmaps)

    def _geo_to_screen(self, lat, lon, scale, ox, oy):
        gx, gy = lonlat_to_global_px(lat, lon, self._zoom)
        sx = ox + (gx - self._origin[0] * TILE_SIZE) * scale
        sy = oy + (gy - self._origin[1] * TILE_SIZE) * scale
        return sx, sy

    def paintEvent(self, event):
        super().paintEvent(event)
        p = QPainter(self)
        p.fillRect(self.rect(), QColor(233, 236, 233))
        if self._origin is None:
            p.setPen(QColor(110, 110, 110))
            p.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, self._status)
            return
        grid_px = MAP_GRID * TILE_SIZE
        scale = min(self.width(), self.height()) / grid_px
        ox = (self.width() - grid_px * scale) / 2
        oy = (self.height() - grid_px * scale) / 2
        tx0, ty0 = self._origin
        for dy in range(MAP_GRID):
            for dx in range(MAP_GRID):
                key = (self._zoom, tx0 + dx, ty0 + dy)
                pm = self._pixmaps.get(key)
                rect = QRectF(ox + dx * TILE_SIZE * scale, oy + dy * TILE_SIZE * scale,
                              TILE_SIZE * scale, TILE_SIZE * scale)
                if pm is not None:
                    p.drawPixmap(rect, pm, QRectF(0, 0, TILE_SIZE, TILE_SIZE))
                else:
                    p.fillRect(rect, QColor(222, 226, 222))
        if not self.has_tiles():
            p.setPen(QColor(110, 110, 110))
            p.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter,
                       self._status or "Map unavailable (offline?) — tiles failed to load")
        if len(self._track) >= 2:
            p.setPen(QPen(QColor(255, 210, 0), 2))
            pts = [QPointF(*self._geo_to_screen(la, lo, scale, ox, oy)) for (la, lo) in self._track]
            p.drawPolyline(QPolygonF(pts))
        if self._track:
            sx, sy = self._geo_to_screen(*self._track[-1], scale, ox, oy)
            p.setPen(QPen(QColor(200, 30, 30), 2))
            p.setBrush(QBrush(QColor(220, 40, 40)))
            p.drawEllipse(QPointF(sx, sy), 5, 5)
        # OSM attribution (required by the tile license)
        p.setPen(QColor(90, 90, 90))
        p.setFont(QFont("Segoe UI", 8))
        p.drawText(6, self.height() - 6, "© OpenStreetMap contributors")


def get_serial_ports():
    """Return list of (device_name, description) for COM/serial ports. OS-aware."""
    ports = list(serial.tools.list_ports.comports())
    result = []
    for p in ports:
        device = p.device
        desc = p.description or ""
        result.append((device, f"{device} — {desc}"))
    return sorted(result, key=lambda x: x[0])


class BluetoothControl:
    """HM-10 UART client. All GATT operations and notifications share one loop."""

    def __init__(self):
        self.loop = asyncio.new_event_loop()
        self.thread = threading.Thread(target=self.loop.run_forever, daemon=True)
        self.thread.start()
        self.client = None
        self.characteristic = None
        self.connected = False
        self.fc_state = None
        self.pending_tag = None
        self.lines = None
        self.buffer = bytearray()

    def submit(self, coroutine):
        return asyncio.run_coroutine_threadsafe(coroutine, self.loop)

    async def scan(self):
        if BleakScanner is None:
            raise RuntimeError("Install Bluetooth support with: python -m pip install bleak")
        return sorted(await BleakScanner.discover(timeout=5.0),
                      key=lambda dev: (dev.name or "", dev.address))

    def _lost(self, client):
        if client is not self.client:
            return
        self.client = None
        self.connected = False
        self.fc_state = None
        self.buffer.clear()
        if self.lines is not None:
            self.lines.put_nowait(None)

    def _set_state(self, line):
        if line.startswith("STATE "):
            value = line[6:]
            if value.isdecimal() and int(value) < len(STATE_NAMES):
                self.fc_state = int(value)
                return True
        return False

    def _notify(self, client, data):
        if client is not self.client:
            return
        self.buffer.extend(data)
        while b"\n" in self.buffer:
            raw, _, rest = self.buffer.partition(b"\n")
            self.buffer = bytearray(rest)
            line = raw.rstrip(b"\r").decode("ascii", errors="replace")
            if self._set_state(line):
                continue
            tag, _, payload = line.partition(" ")
            if self.lines is not None and tag == self.pending_tag:
                # Apply state in wire order, even if an unsolicited transition
                # arrives in the same notification as this STATUS reply.
                self._set_state(payload)
                self.lines.put_nowait(payload)
        if len(self.buffer) > 2048:
            self.buffer.clear()

    async def open(self, device):
        client = BleakClient(device, disconnected_callback=self._lost, timeout=12)
        self.client = client
        self.buffer.clear()
        try:
            await client.connect()
            service = client.services.get_service(BLE_SERVICE)
            char = service.get_characteristic(BLE_UART) if service else None
            if char is None or "notify" not in char.properties or not (
                    {"write", "write-without-response"} & set(char.properties)):
                raise RuntimeError("Selected device has no writable, notifying HM-10 UART (FFE0/FFE1)")
            self.characteristic = char
            await client.start_notify(char, lambda _, data: self._notify(client, data))
            await self.request("STATUS")  # round trip through the module UART to this firmware
            if self.client is not client or not client.is_connected:
                raise ConnectionError("Bluetooth disconnected during handshake")
            self.connected = True
        except BaseException:
            await self.disconnect()
            raise

    async def disconnect(self):
        client = self.client
        if client is not None:
            try:
                if client.is_connected:
                    await client.disconnect()
            finally:
                self._lost(client)

    async def request(self, command):
        client = self.client
        if client is None or not client.is_connected:
            raise ConnectionError("Bluetooth disconnected")
        if self.lines is not None:
            raise RuntimeError("Another Bluetooth command is pending")
        tag = "@" + secrets.token_hex(4)
        self.pending_tag = tag
        self.lines = asyncio.Queue()
        config = {}
        # Cancel a partial UART line left by a dropped link. The FC echoes the
        # tag, so a delayed ACK from another request cannot confirm this one.
        wire = ("\x18" + tag + " " + command + "\n").encode("ascii")
        expected = "ACK " + (" ".join(command.split()[:2]) if command.startswith("SET ") else command)
        try:
            async with asyncio.timeout(6):
                with_response = "write" in self.characteristic.properties
                for offset in range(0, len(wire), 20):
                    if offset and not with_response:
                        await asyncio.sleep(0.025)  # let the 9600-baud UART drain a chunk
                    await client.write_gatt_char(self.characteristic, wire[offset:offset + 20],
                                                 response=with_response)
                while True:
                    line = await self.lines.get()
                    if line is None:
                        raise ConnectionError("Bluetooth disconnected before FC reply")
                    if line.startswith("NACK "):
                        raise ValueError(line)
                    if (command == "STATUS" and line.startswith("STATE ") and
                            line[6:].isdecimal() and int(line[6:]) < len(STATE_NAMES)):
                        return self.fc_state
                    if command == "CFG?":
                        if line == "CFG END":
                            if set(config) != {key for key, _, _ in SETTINGS_KEYS}:
                                raise ValueError("Incomplete FC settings; read again")
                            return config
                        parts = line.split(" ", 2)
                        if len(parts) == 3 and parts[0] == "CFG":
                            config[parts[1]] = parts[2]
                    elif line == expected or (command == "PING" and line == "PONG"):
                        return line
        except TimeoutError as error:
            raise TimeoutError(f"No FC reply to {command.split()[0]}; outcome unconfirmed") from error
        finally:
            self.pending_tag = None
            self.lines = None

    async def flight_command(self, command):
        try:
            reply = await self.request(command)
        except (ValueError, TimeoutError) as error:
            # Refresh pad state after a rejection or lost ACK. Never resend ARM.
            if self.client is not None:
                try:
                    await self.request("STATUS")
                except Exception:
                    pass
            raise error
        try:
            await self.request("STATUS")
        except Exception:
            self.fc_state = None
            return reply + " (FC acknowledged; read settings to refresh state)"
        return reply

    async def read_settings(self):
        await self.request("STATUS")
        return await self.request("CFG?")

    async def apply(self, changes):
        for key, value in changes:
            try:
                await self.request(f"SET {key} {value}")
            except Exception as error:
                raise RuntimeError(f"Stopped at {key}: {error}. Read back settings before saving.") from error
        return await self.request("CFG?")

    def close(self):
        async def shutdown():
            tasks = asyncio.all_tasks() - {asyncio.current_task()}
            for task in tasks:
                task.cancel()
            if tasks:
                await asyncio.gather(*tasks, return_exceptions=True)
            await self.disconnect()

        try:
            self.submit(shutdown()).result(timeout=4)
        except Exception:
            pass
        self.loop.call_soon_threadsafe(self.loop.stop)
        self.thread.join(timeout=1)
        if not self.thread.is_alive():
            self.loop.close()


class TelemetryPanel(QFrame):
    """LoRa telemetry HUD with an independent Bluetooth control connection."""

    def __init__(self, title: str, baud_default: int = DEFAULT_BAUD, parent=None):
        super().__init__(parent)
        self.title = title
        self.setFrameStyle(QFrame.Shape.StyledPanel | QFrame.Shadow.Raised)
        self.setLineWidth(1)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(12, 12, 12, 12)

        self.time_ms = None
        self.alt = None
        self.vel = None
        self.lat = None
        self.lon = None
        self.state = None
        self.roll = None
        self.pitch = None
        self.yaw = None
        self.log_file = None  # when set, writer thread writes each packet to this file and flushes
        self.last_raw_hex = ""
        self.last_error_msg = ""
        self.last_packet_time = None
        self.connection_lost = False
        self.connection_timeout_sec = 3.0
        self._status_text = "Disconnected"  # set by reader thread; displayed in main thread

        self.ser = None
        self._stop = threading.Event()
        self._thread = None
        self._telemetry_closed = queue.SimpleQueue()

        self.ble = BluetoothControl()
        self._ble_future = None
        self._ble_action = ""
        self._ble_was_connected = False
        self._ble_message = "Bluetooth disconnected"
        self._cfg_values = {}
        self._cfg_fields = {}

        # Async port refresh / connect (comports() and port open can block on Windows)
        self._ports_lock = threading.Lock()
        self._ports_pending = None
        self._ports_refreshing = False
        self._conn_lock = threading.Lock()
        self._conn_result = None   # serial.Serial or Exception
        self._connecting = False
        self._conn_desc = ""
        self._want_disconnect = False

        # COM port on its own line
        port_row = QHBoxLayout()
        port_row.addWidget(QLabel("LoRa bridge USB port"))
        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(280)
        self.port_combo.setEditable(False)
        port_row.addWidget(self.port_combo)
        port_row.addStretch()
        layout.addLayout(port_row)

        # Baud rate on its own line
        baud_row = QHBoxLayout()
        baud_row.addWidget(QLabel("Baud:"))
        self.baud_edit = QLineEdit()
        self.baud_edit.setMaximumWidth(100)
        self.baud_edit.setText(str(baud_default))
        baud_row.addWidget(self.baud_edit)
        baud_row.addStretch()
        layout.addLayout(baud_row)

        # Status and buttons
        btn_row = QHBoxLayout()
        self.status_label = QLabel("Disconnected")
        self.status_label.setStyleSheet("color: #666;")
        btn_row.addWidget(self.status_label)
        btn_row.addStretch()
        self.connect_btn = QPushButton("Connect")
        self.connect_btn.clicked.connect(self.connect)
        btn_row.addWidget(self.connect_btn)
        self.disconnect_btn = QPushButton("Disconnect")
        self.disconnect_btn.clicked.connect(self.disconnect)
        self.disconnect_btn.setEnabled(False)
        btn_row.addWidget(self.disconnect_btn)
        layout.addLayout(btn_row)

        ble_row = QHBoxLayout()
        ble_row.addWidget(QLabel("Bluetooth control"))
        self.ble_combo = QComboBox()
        self.ble_combo.setMinimumWidth(220)
        ble_row.addWidget(self.ble_combo)
        self.scan_btn = QPushButton("Scan BLE")
        self.scan_btn.clicked.connect(lambda: self._ble_job("Scan", self.ble.scan()))
        ble_row.addWidget(self.scan_btn)
        self.ble_connect_btn = QPushButton("Connect BLE")
        self.ble_connect_btn.clicked.connect(self._connect_ble)
        ble_row.addWidget(self.ble_connect_btn)
        self.ble_disconnect_btn = QPushButton("Disconnect BLE")
        self.ble_disconnect_btn.clicked.connect(lambda: self._ble_job("Disconnect", self.ble.disconnect()))
        ble_row.addWidget(self.ble_disconnect_btn)
        layout.addLayout(ble_row)
        self.ble_status = QLabel("Bluetooth disconnected")
        self.ble_status.setWordWrap(True)
        layout.addWidget(self.ble_status)
        btn_row = QHBoxLayout()
        self.start_btn = QPushButton("START")
        self.start_btn.clicked.connect(lambda: self._ble_job("START", self.ble.flight_command("START")))
        self.start_btn.setEnabled(False)
        self.start_btn.setToolTip("Send START: begin 5 s sensor calibration (READY only)")
        btn_row.addWidget(self.start_btn)
        self.rearm_btn = QPushButton("ARM")
        self.rearm_btn.clicked.connect(lambda: self._ble_job("ARM", self.ble.flight_command("ARM")))
        self.rearm_btn.setEnabled(False)
        self.rearm_btn.setToolTip("Send ARM: INIT → ARMED (explicit command only, no auto-arm). Also re-arms after 5 min idle timeout returns FC to INIT")
        btn_row.addWidget(self.rearm_btn)
        self.disarm_btn = QPushButton("DISARM")
        self.disarm_btn.clicked.connect(lambda: self._ble_job("DISARM", self.ble.flight_command("DISARM")))
        self.disarm_btn.setEnabled(False)
        self.disarm_btn.setToolTip("Send DISARM: ARMED → INIT (safe disarm on pad)")
        btn_row.addWidget(self.disarm_btn)
        self.reset_btn = QPushButton("RESET")
        self.reset_btn.clicked.connect(lambda: self._ble_job("RESET", self.ble.flight_command("RESET")))
        self.reset_btn.setEnabled(False)
        self.reset_btn.setToolTip("Send RESET: INIT → READY (re-enable settings editing and recalibration; INIT only)")
        btn_row.addWidget(self.reset_btn)
        layout.addLayout(btn_row)

        # State (big)
        state_label = QLabel("STATE")
        state_label.setFont(QFont("Segoe UI", 12))
        layout.addWidget(state_label)
        self.state_value = QLabel("--")
        self.state_value.setFont(QFont("Segoe UI", 36, QFont.Weight.Bold))
        self.state_value.setStyleSheet("color: #0066cc;")
        layout.addWidget(self.state_value)

        # Metrics grid
        grid = QGridLayout()
        big_font = QFont("Segoe UI", 24, QFont.Weight.Bold)
        label_font = QFont("Segoe UI", 11)
        self.alt_value = QLabel("-- m")
        self.alt_value.setFont(big_font)
        self.vel_value = QLabel("-- m/s")
        self.vel_value.setFont(big_font)
        self.lat_value = QLabel("--")
        self.lat_value.setFont(big_font)
        self.lon_value = QLabel("--")
        self.lon_value.setFont(big_font)
        grid.addWidget(QLabel("ALTITUDE"), 0, 0)
        grid.addWidget(self.alt_value, 1, 0)
        grid.addWidget(QLabel("VELOCITY"), 0, 1)
        grid.addWidget(self.vel_value, 1, 1)
        grid.addWidget(QLabel("LATITUDE"), 2, 0)
        grid.addWidget(self.lat_value, 3, 0)
        grid.addWidget(QLabel("LONGITUDE"), 2, 1)
        grid.addWidget(self.lon_value, 3, 1)
        for i in range(4):
            grid.setRowStretch(i, 0)
        layout.addLayout(grid)

        # Attitude (roll/pitch/yaw + indicator)
        att_row = QHBoxLayout()
        att_row.addWidget(QLabel("ATTITUDE"))
        self.roll_value = QLabel("--°")
        self.pitch_value = QLabel("--°")
        self.yaw_value = QLabel("--°")
        att_row.addWidget(QLabel("R:"))
        att_row.addWidget(self.roll_value)
        att_row.addWidget(QLabel("P:"))
        att_row.addWidget(self.pitch_value)
        att_row.addWidget(QLabel("Y:"))
        att_row.addWidget(self.yaw_value)
        att_row.addStretch()
        self.attitude_widget = AttitudeWidget(120)
        att_row.addWidget(self.attitude_widget)
        layout.addLayout(att_row)

        # Debug row
        debug_layout = QGridLayout()
        debug_layout.addWidget(QLabel("Last packet (hex):"), 0, 0)
        self.last_hex_label = QLabel("")
        self.last_hex_label.setFont(QFont("Consolas", 9))
        self.last_hex_label.setWordWrap(True)
        debug_layout.addWidget(self.last_hex_label, 0, 1)
        debug_layout.addWidget(QLabel("Error:"), 1, 0)
        self.last_err_label = QLabel("")
        self.last_err_label.setStyleSheet("color: #a00;")
        self.last_err_label.setWordWrap(True)
        debug_layout.addWidget(self.last_err_label, 1, 1)
        debug_layout.addWidget(QLabel("Since last packet:"), 2, 0)
        self.watchdog_label = QLabel("--")
        self.watchdog_label.setFont(QFont("Segoe UI", 10, QFont.Weight.Bold))
        debug_layout.addWidget(self.watchdog_label, 2, 1)
        layout.addLayout(debug_layout)

        # ---- FC settings over Bluetooth ----
        self.settings_box = QGroupBox("FC settings over Bluetooth (editable in READY)")
        settings_layout = QVBoxLayout()
        cfg_btns = QHBoxLayout()
        self.cfg_read_btn = QPushButton("Read from FC")
        self.cfg_read_btn.clicked.connect(self.read_settings)
        cfg_btns.addWidget(self.cfg_read_btn)
        self.cfg_apply_btn = QPushButton("Apply changes")
        self.cfg_apply_btn.clicked.connect(self.apply_settings)
        cfg_btns.addWidget(self.cfg_apply_btn)
        self.cfg_save_btn = QPushButton("Save to flash")
        self.cfg_save_btn.clicked.connect(self.save_settings)
        cfg_btns.addWidget(self.cfg_save_btn)
        cfg_btns.addStretch()
        settings_layout.addLayout(cfg_btns)
        cfg_grid = QGridLayout()
        half = (len(SETTINGS_KEYS) + 1) // 2
        for i, (key, _typ, label) in enumerate(SETTINGS_KEYS):
            col = 0 if i < half else 2
            row = i if i < half else i - half
            cfg_grid.addWidget(QLabel(label), row, col)
            edit = QLineEdit()
            edit.setMaximumWidth(90)
            self._cfg_fields[key] = edit
            cfg_grid.addWidget(edit, row, col + 1)
        settings_layout.addLayout(cfg_grid)
        self.settings_box.setLayout(settings_layout)
        self.settings_box.setEnabled(False)
        layout.addWidget(self.settings_box)

        self._refresh_ports()

    def _refresh_ports(self):
        """Async: list_ports.comports() can block for seconds on Windows — never on the GUI thread."""
        if self._ports_refreshing:
            return
        self._ports_refreshing = True

        def worker():
            try:
                ports = get_serial_ports()
            except Exception:
                ports = []
            with self._ports_lock:
                self._ports_pending = ports

        threading.Thread(target=worker, daemon=True).start()

    def _apply_pending_ports(self):
        with self._ports_lock:
            ports = self._ports_pending
            self._ports_pending = None
        if ports is None:
            return
        self._ports_refreshing = False
        current = self.port_combo.currentText()
        self.port_combo.clear()
        disp_list = [disp for _, disp in ports]
        self.port_combo.addItems(disp_list)
        if disp_list and not current:
            self.port_combo.setCurrentIndex(0)
        elif current in disp_list:
            self.port_combo.setCurrentText(current)

    def _set_error(self, msg: str):
        self.last_error_msg = msg
        self._status_text = f"Error: {msg[:60]}..."

    def connect(self):
        disp = self.port_combo.currentText().strip()
        device = disp.split(" — ")[0].strip() if " — " in disp else disp
        if not device:
            QMessageBox.critical(self, "No port", "Select a COM/serial port.")
            return
        try:
            baud = int(self.baud_edit.text().strip())
        except ValueError:
            QMessageBox.critical(self, "Invalid baud", "Baud must be an integer.")
            return
        if self._connecting or (self.ser is not None and self.ser.is_open):
            return
        self._connecting = True
        self._want_disconnect = False
        self._conn_desc = f"{device} @ {baud}"
        self._status_text = f"Connecting {self._conn_desc}..."

        def worker():
            try:
                ser = serial.Serial(device, baudrate=baud, timeout=0.1)
                res = ser
            except Exception as e:
                res = e
            with self._conn_lock:
                self._conn_result = res

        threading.Thread(target=worker, daemon=True).start()

    def _apply_pending_connection(self):
        """Finish an async connect() on the GUI thread when the port open returns."""
        with self._conn_lock:
            res = self._conn_result
            self._conn_result = None
        if res is None:
            return
        self._connecting = False
        if self._want_disconnect:
            self._want_disconnect = False
            if not isinstance(res, Exception):
                try:
                    res.close()
                except Exception:
                    pass
            return
        if isinstance(res, Exception):
            QMessageBox.critical(self, "Connection error", f"Could not open {self._conn_desc}:\n{res}")
            self._status_text = "Disconnected"
            return
        self.ser = res
        self._status_text = f"Connected {self._conn_desc} — waiting for telemetry"
        self.connect_btn.setEnabled(False)
        self.disconnect_btn.setEnabled(True)
        self._stop = threading.Event()
        self.last_packet_time = None
        self.connection_lost = False
        self._thread = threading.Thread(target=self._reader_loop, args=(res, self._stop), daemon=True)
        self._thread.start()

    def disconnect(self):
        if self._connecting:
            self._want_disconnect = True
            return
        self._stop.set()
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self._status_text = "Disconnected"
        self.connect_btn.setEnabled(True)
        self.disconnect_btn.setEnabled(False)
        self.last_packet_time = None
        self.connection_lost = True

    def _reader_loop(self, port, stop):
        buf = bytearray()
        try:
            while not stop.is_set():
                chunk = port.read(port.in_waiting or 1)
                if stop.is_set() or self.ser is not port:
                    return
                buf.extend(chunk)
                while len(buf) >= 2:
                    start = buf.find(b"RC")
                    if start < 0:
                        buf[:] = b"R" if buf.endswith(b"R") else b""
                        break
                    del buf[:start]
                    if len(buf) < PACKET_SIZE:
                        break
                    packet = bytes(buf[:PACKET_SIZE])
                    check = 0
                    for byte in packet:
                        check ^= byte
                    if check:
                        del buf[:1]
                        self._set_error("Telemetry checksum mismatch")
                        continue
                    del buf[:PACKET_SIZE]
                    self.last_raw_hex = packet.hex(" ")
                    (_, time_ms, alt_cm, vel_cmps, lat_1e7, lon_1e7, state,
                     roll_centi, pitch_centi, yaw_centi, _) = struct.unpack(PACKET_FMT, packet)
                    self.connection_lost = False
                    self.last_error_msg = ""
                    self._status_text = "Receiving OK"
                    self.alt = alt_cm / 100.0
                    self.vel = vel_cmps / 100.0
                    self.lat = lat_1e7 / 1e7 if lat_1e7 != -2147483648 else None
                    self.lon = lon_1e7 / 1e7 if lon_1e7 != -2147483648 else None
                    self.state = state
                    if (roll_centi, pitch_centi, yaw_centi) != (-32768,) * 3:
                        self.roll = roll_centi / 100.0
                        self.pitch = pitch_centi / 100.0
                        self.yaw = yaw_centi / 100.0
                    else:
                        self.roll = self.pitch = self.yaw = None
                    if self.log_file is not None:
                        try:
                            ts_utc = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"
                            state_name = STATE_NAMES[state] if 0 <= state < len(STATE_NAMES) else ""
                            row = [
                                ts_utc, time_ms,
                                self.alt if self.alt is not None else "",
                                self.vel if self.vel is not None else "",
                                self.lat if self.lat is not None else "",
                                self.lon if self.lon is not None else "",
                                state, state_name,
                                self.roll if self.roll is not None else "",
                                self.pitch if self.pitch is not None else "",
                                self.yaw if self.yaw is not None else "",
                            ]
                            w = csv.writer(self.log_file, lineterminator="\n")
                            w.writerow(row)
                            self.log_file.flush()
                        except Exception:
                            pass
                    # Publish freshness only after the entire sample is available.
                    self.time_ms = time_ms
                    self.last_packet_time = time.time()
        except Exception as error:
            if not stop.is_set():
                self._telemetry_closed.put((port, str(error)))

    def _ble_job(self, label, coroutine):
        if self._ble_future is not None:
            coroutine.close()
            return
        self._ble_action = label
        self._ble_message = f"{label}…"
        self._ble_future = self.ble.submit(coroutine)

    def _connect_ble(self):
        device = self.ble_combo.currentData()
        if device is not None:
            self._ble_job("Connect", self.ble.open(device))

    def read_settings(self):
        self._ble_job("Read settings", self.ble.read_settings())

    def apply_settings(self):
        changes = []
        try:
            for key, typ, _ in SETTINGS_KEYS:
                val = self._cfg_fields[key].text().strip()
                if val == self._cfg_values.get(key):
                    continue
                if typ == "bool":
                    if val.lower() not in ("0", "1", "true", "false", "on", "off"):
                        raise ValueError(key)
                    val = "1" if val.lower() in ("1", "true", "on") else "0"
                elif typ == "u32":
                    if not val.isascii() or not val.isdecimal() or int(val) > 0xffffffff:
                        raise ValueError(key)
                elif not math.isfinite(float(val)):
                    raise ValueError(key)
                if not val.isascii() or len(val) > 40:
                    raise ValueError(key)
                changes.append((key, val))
        except ValueError:
            QMessageBox.critical(self, "Invalid setting", f"Check the value for {key}.")
            return
        if changes:
            self._ble_job("Apply settings", self.ble.apply(changes))
        else:
            self._ble_message = "No changes to apply"

    def save_settings(self):
        self._ble_job("Save settings", self.ble.request("SAVECFG"))

    def _update_ble(self):
        connected = self.ble.connected
        if self._ble_was_connected and not connected:
            self._cfg_values.clear()
            for edit in self._cfg_fields.values():
                edit.clear()
            self._ble_message = "Bluetooth disconnected"
        self._ble_was_connected = connected
        future = self._ble_future
        if future is not None and future.done():
            self._ble_future = None
            action = self._ble_action
            try:
                result = future.result()
                if action == "Scan":
                    self.ble_combo.clear()
                    for dev in result:
                        self.ble_combo.addItem(f"{dev.name or 'Unnamed'} ({dev.address})", dev)
                    self._ble_message = f"Found {len(result)} BLE devices"
                elif action == "Connect":
                    self._ble_message = "FC answered over Bluetooth"
                    if self.ble.fc_state == 0:
                        self.read_settings()
                elif action in ("Read settings", "Apply settings") and connected:
                    self._cfg_values = result
                    for key, value in result.items():
                        self._cfg_fields[key].setText(value)
                    self._ble_message = f"{action} confirmed ({len(result)} settings)"
                elif action == "Disconnect":
                    self._ble_message = "Bluetooth disconnected"
                else:
                    self._ble_message = str(result)
            except Exception as error:
                self._ble_message = f"{action} failed: {error}"
                if action in ("Apply settings", "Read settings"):
                    self._cfg_values.clear()
        idle = self._ble_future is None
        state = self.ble.fc_state
        state_name = STATE_NAMES[state] if connected and state is not None else ""
        self.ble_status.setText(f"BLE · {state_name} · {self._ble_message}" if state_name else self._ble_message)
        self.scan_btn.setEnabled(idle and not connected)
        self.ble_combo.setEnabled(idle and not connected)
        self.ble_connect_btn.setEnabled(idle and not connected and self.ble_combo.count() > 0)
        self.ble_disconnect_btn.setEnabled(idle and connected)
        self.start_btn.setEnabled(idle and connected and state == 0)
        self.rearm_btn.setEnabled(idle and connected and state == 2)
        self.reset_btn.setEnabled(idle and connected and state == 2)
        # Allow a pad DISARM attempt even if the latest state notification was lost.
        self.disarm_btn.setEnabled(idle and connected)
        self.settings_box.setEnabled(idle and connected)
        editable = state == 0 and bool(self._cfg_values)
        for edit in self._cfg_fields.values():
            edit.setReadOnly(not editable)
        self.cfg_apply_btn.setEnabled(editable)
        self.cfg_save_btn.setEnabled(editable and all(
            self._cfg_fields[key].text().strip() == val for key, val in self._cfg_values.items()))

    def update_ui(self):
        self._apply_pending_ports()
        self._apply_pending_connection()
        self._update_ble()
        while not self._telemetry_closed.empty():
            port, error = self._telemetry_closed.get_nowait()
            if self.ser is port:
                self.disconnect()
                self._set_error(f"LoRa USB: {error}")
        self.status_label.setText(self._status_text)
        self.status_label.setStyleSheet("color: #a00;" if "Error" in self._status_text else "color: #444;")
        self.alt_value.setText(self._fmt_num(self.alt, "m"))
        self.vel_value.setText(self._fmt_num(self.vel, "m/s"))
        self.lat_value.setText(self._fmt_float(self.lat))
        self.lon_value.setText(self._fmt_float(self.lon))
        if self.state is not None and 0 <= self.state < len(STATE_NAMES):
            self.state_value.setText(STATE_NAMES[self.state])
        else:
            self.state_value.setText("--")
        if self.roll is not None:
            self.roll_value.setText(f"{self.roll:.1f}°")
            self.pitch_value.setText(f"{self.pitch:.1f}°")
            self.yaw_value.setText(f"{self.yaw:.1f}°")
            self.attitude_widget.set_attitude(self.roll, self.pitch)
        else:
            self.roll_value.setText("--°")
            self.pitch_value.setText("--°")
            self.yaw_value.setText("--°")
            self.attitude_widget.set_attitude(None, None)
        self.last_hex_label.setText(self.last_raw_hex)
        self.last_err_label.setText(self.last_error_msg)

        if self.ser is not None and self.ser.is_open and self.last_packet_time is not None:
            elapsed = time.time() - self.last_packet_time
            if elapsed > self.connection_timeout_sec:
                if not self.connection_lost:
                    self.connection_lost = True
                self.watchdog_label.setText(f"{int(elapsed // 60):02d}:{int(elapsed % 60):02d} (LOST!)")
                self.watchdog_label.setStyleSheet("color: #f00; font-weight: bold;")
            else:
                if self.connection_lost:
                    self.connection_lost = False
                self.watchdog_label.setText(f"{elapsed:.2f} s")
                self.watchdog_label.setStyleSheet("color: #0a0; font-weight: bold;")
        else:
            self.watchdog_label.setText("--")
            self.watchdog_label.setStyleSheet("color: #666;")

    @staticmethod
    def _fmt_num(v, suffix=""):
        if v is None:
            return f"-- {suffix}".strip()
        return f"{v:.2f} {suffix}".strip()

    @staticmethod
    def _fmt_float(v):
        if v is None:
            return "--"
        return f"{v:.6f}"

    def set_log_file(self, f):
        self.log_file = f

    def stop_logging(self):
        if self.log_file is not None:
            try:
                self.log_file.close()
            except Exception:
                pass
            self.log_file = None


def cleanup_empty_data_dirs():
    """Remove empty directories under data/ so they don't accumulate."""
    if not DATA_DIR.exists():
        return
    for p in list(DATA_DIR.iterdir()):
        if p.is_dir() and not any(p.iterdir()):
            try:
                p.rmdir()
            except Exception:
                pass


class GroundStationWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Telemetry HUD — FC")
        self.setMinimumSize(1200, 720)
        self.resize(1500, 860)

        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QVBoxLayout(central)
        main_layout.setContentsMargins(12, 12, 12, 12)

        cleanup_empty_data_dirs()

        top_bar = QHBoxLayout()
        refresh_btn = QPushButton("Refresh COM ports")
        refresh_btn.clicked.connect(self._refresh_ports)
        top_bar.addWidget(refresh_btn)
        self._log_btn = QPushButton("Start logging")
        self._log_btn.clicked.connect(self._toggle_logging)
        self._logging_active = False
        top_bar.addWidget(self._log_btn)
        top_bar.addStretch()
        main_layout.addLayout(top_bar)

        content = QHBoxLayout()
        self.panel = TelemetryPanel("FC (LoRa → Serial)", DEFAULT_BAUD)
        panel_scroll = QScrollArea()
        panel_scroll.setWidgetResizable(True)
        panel_scroll.setWidget(self.panel)
        content.addWidget(panel_scroll, 1)

        right_col = QVBoxLayout()
        right_col.addWidget(QLabel("ALTITUDE / VELOCITY — LIVE"))
        self.plot = LivePlotWidget(window_s=120.0)
        right_col.addWidget(self.plot)
        map_row = QHBoxLayout()
        map_row.addWidget(QLabel("MAP — LIVE (±~1 km)"))
        map_row.addStretch()
        self._center_btn = QPushButton("Center on rocket")
        self._center_btn.clicked.connect(self._center_on_rocket)
        map_row.addWidget(self._center_btn)
        right_col.addLayout(map_row)
        self.fetcher = TileFetcher()
        self.map = MapWidget(self.fetcher)
        right_col.addWidget(self.map, 1)
        content.addLayout(right_col, 1)
        main_layout.addLayout(content)

        # Map centering state: geo-IP result (or first GPS fix) claims the center once
        self._geo_queue = queue.Queue()
        self._map_centered = False
        self._last_sample_t = None
        threading.Thread(target=self._locate_pc, daemon=True).start()

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._schedule_ui_update)
        self._timer.start(100)

    def _locate_pc(self):
        """Background: find rough PC location at startup so the map is ready before GPS lock."""
        loc = fetch_pc_location()
        if loc is not None:
            self._geo_queue.put(loc)

    def _center_on_rocket(self):
        pos = self.map.last_position()
        if pos is not None:
            self.map.set_center(*pos)
            self._map_centered = True

    def _refresh_ports(self):
        self.panel._refresh_ports()

    def _toggle_logging(self):
        if self._logging_active:
            self.panel.stop_logging()
            self._logging_active = False
            self._log_btn.setText("Start logging")
            return
        DATA_DIR.mkdir(parents=True, exist_ok=True)
        start_utc = datetime.now(timezone.utc).strftime("%Y%m%d-%H%M%S")
        d = DATA_DIR / start_utc
        d.mkdir(parents=True, exist_ok=True)
        f = None
        try:
            f = open(d / "data.csv", "w", newline="")
            csv.writer(f, lineterminator="\n").writerow(CSV_HEADER)
            f.flush()
            self.panel.set_log_file(f)
            self._logging_active = True
            self._log_btn.setText("Stop logging")
        except Exception as e:
            QMessageBox.critical(self, "Logging Error", f"Could not start logging: {e}")
            if f and not f.closed:
                try:
                    f.close()
                except Exception:
                    pass

    def _schedule_ui_update(self):
        self.panel.update_ui()
        # Feed plot + map with fresh telemetry samples
        if self.panel.time_ms is not None and self.panel.time_ms != self._last_sample_t:
            self._last_sample_t = self.panel.time_ms
            self.plot.add_sample(self.panel.time_ms / 1000.0, self.panel.alt, self.panel.vel)
            if self.panel.lat is not None and self.panel.lon is not None:
                if not self._map_centered:
                    self._map_centered = True
                    self.map.set_center(self.panel.lat, self.panel.lon)
                self.map.add_position(self.panel.lat, self.panel.lon)
        # Drain background results (map tiles, PC location) — never blocks the GUI
        self.map.ingest_tiles(self.fetcher.drain())
        try:
            loc = self._geo_queue.get_nowait()
        except queue.Empty:
            loc = None
        if loc is not None and not self._map_centered:
            self._map_centered = True
            self.map.set_center(*loc)

    def disconnect_all(self):
        if self._logging_active:
            self.panel.stop_logging()
            self._logging_active = False
            self._log_btn.setText("Start logging")
        self.panel.disconnect()
        self.panel.ble.close()

    def closeEvent(self, event):
        self.fetcher.stop()
        self.disconnect_all()
        event.accept()


def main():
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    window = GroundStationWindow()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()