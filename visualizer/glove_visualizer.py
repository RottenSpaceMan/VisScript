"""
VisScript — Glove Diagnostics & Visualizer
Desktop companion for the BNO055 + MPU6050 glove → robotic arm system.

Connects via WiFi TCP — the visualizer runs a TCP server that the
glove Pico connects to (standing in for the arm). Optionally forwards
data to the real arm (proxy / passthrough mode).

Firmware sends JSON lines over TCP:
  {"j4":-3.2,"j5":12.5,"x":28.1,"y":-1.3,"z":4.2,"f0":10,"f1":25,"f2":30,"f3":45,"f4":15,"s1":40}

  j4 = hand pitch (palmarflexion/dorsiflexion, degrees)
  j5 = hand roll  (pronation/supination, degrees)
  x,y,z = position from quaternion FK (BNO055 + flex sensor, cm)
  f0 = thumb flex sensor (0-100%)
  f1-f4 = finger flex sensors (0-100%)
  s1 = thumb adduction/abduction (0-100%)

  Special messages:
  {"reset": true}  — glove requests trail/calibration reset

Setup:
  1. Create a WiFi hotspot on your PC (note the IP, usually 192.168.137.1)
  2. Update glove firmware sim_main.py with the hotspot SSID/password/IP
  3. Run this script, click "Start Server"
  4. Power on the glove Pico — it will connect automatically

Proxy mode:
  Enter the real arm's IP:port to forward all data through to the arm
  while also visualising it locally.
"""

import sys
import json
import time
import csv
import math
import socket
import random
import threading
from datetime import datetime
from collections import deque

import numpy as np
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QSplitter, QPushButton, QLabel, QTextEdit, QGroupBox,
    QFormLayout, QProgressBar, QLineEdit, QSpinBox, QTabWidget,
    QAbstractSpinBox,
)
from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QThread
from PyQt5.QtGui import QColor, QPalette, QFont
import pyqtgraph as pg
import pyqtgraph.opengl as gl


# ================================================================
# TCP server — listens for the glove Pico's connection
# ================================================================
class TcpServerThread(QThread):
    data_received = pyqtSignal(dict)
    status_changed = pyqtSignal(str)
    raw_line_received = pyqtSignal(str)
    error_occurred = pyqtSignal(str)
    client_connected = pyqtSignal(str)
    client_disconnected = pyqtSignal()
    reset_received = pyqtSignal()
    mode_changed = pyqtSignal(str)       # "hand" or "gripper"
    haptic_received = pyqtSignal(dict)   # {"p0":..., "p1":..., ...}

    def __init__(self):
        super().__init__()
        self.running = False
        self.server_sock = None
        self.client_sock = None
        self.forward_sock = None
        self.forward_addr = None  # (ip, port) or None
        self._fwd_lock = threading.Lock()

    def start_server(self, host, port):
        try:
            self.server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            if sys.platform == "win32":
                self.server_sock.setsockopt(
                    socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            else:
                self.server_sock.setsockopt(
                    socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.server_sock.settimeout(1.0)
            self.server_sock.bind((host, port))
            self.server_sock.listen(1)
            self.running = True
            self.status_changed.emit(f"Listening on {host}:{port}")
            self.start()
            return True
        except OSError as e:
            self.error_occurred.emit(f"Bind failed: {e}")
            return False

    def set_forward(self, ip, port):
        """Enable proxy mode — forward all received data to the real arm."""
        self.forward_addr = (ip, port) if ip else None

    def stop_server(self):
        self.running = False
        if self.client_sock:
            try:
                self.client_sock.close()
            except OSError:
                pass
            self.client_sock = None
        with self._fwd_lock:
            if self.forward_sock:
                try:
                    self.forward_sock.close()
                except OSError:
                    pass
                self.forward_sock = None
        if self.server_sock:
            try:
                self.server_sock.close()
            except OSError:
                pass
            self.server_sock = None
        self.wait(3000)
        self.status_changed.emit("Server stopped")

    def run(self):
        while self.running:
            self.status_changed.emit("Waiting for glove Pico...")
            client = self._accept_client()
            if client is None:
                continue

            self.client_sock = client
            addr = client.getpeername()
            self.client_connected.emit(f"{addr[0]}:{addr[1]}")
            self.status_changed.emit(f"Glove connected: {addr[0]}:{addr[1]}")

            if self.forward_addr:
                self._connect_forward()
                if self.forward_sock:
                    self._start_haptic_listener()

            self._read_loop(client)

            client.close()
            self.client_sock = None
            self.client_disconnected.emit()
            with self._fwd_lock:
                if self.forward_sock:
                    try:
                        self.forward_sock.close()
                    except OSError:
                        pass
                    self.forward_sock = None

            if self.running:
                self.status_changed.emit("Glove disconnected. Waiting for reconnect...")

    def _accept_client(self):
        while self.running:
            try:
                client, _addr = self.server_sock.accept()
                client.settimeout(1.0)
                return client
            except socket.timeout:
                continue
            except OSError:
                break
        return None

    def _connect_forward(self):
        ip, port = self.forward_addr
        try:
            self.forward_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.forward_sock.settimeout(5.0)
            self.forward_sock.connect((ip, port))
            self.status_changed.emit(
                f"Glove connected + forwarding to {ip}:{port}"
            )
        except OSError as e:
            self.error_occurred.emit(f"Forward connect failed: {e}")
            self.forward_sock = None

    def _read_loop(self, client):
        buf = b""
        while self.running:
            try:
                chunk = client.recv(4096)
                if not chunk:
                    break
                buf += chunk

                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    text = line.decode("utf-8", errors="replace").strip()
                    if not text:
                        continue
                    self.raw_line_received.emit(text)
                    parsed = self._parse(text)
                    if parsed:
                        self.data_received.emit(parsed)

            except socket.timeout:
                continue
            except OSError as e:
                if self.running:
                    self.error_occurred.emit(f"Read error: {e}")
                break

    def send_data(self, data):
        """Send a JSON line to the arm over the forward socket."""
        with self._fwd_lock:
            if not self.forward_sock:
                return
            try:
                line = json.dumps(data, separators=(",", ":")) + "\n"
                self.forward_sock.sendall(line.encode("utf-8"))
            except OSError as e:
                self.error_occurred.emit(f"Forward send: {e}")
                try:
                    self.forward_sock.close()
                except OSError:
                    pass
                self.forward_sock = None

    def _start_haptic_listener(self):
        """Start a background thread to read haptic data from the arm."""
        def _listen():
            buf = b""
            sock = self.forward_sock
            if not sock:
                return
            while self.running and sock:
                try:
                    chunk = sock.recv(1024)
                    if not chunk:
                        break
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        text = line.decode("utf-8", errors="replace").strip()
                        if not text or not text.startswith("{"):
                            continue
                        try:
                            d = json.loads(text)
                            if any(k in d for k in ("p0", "p1", "p2", "p3", "p4")):
                                self.haptic_received.emit(d)
                        except (json.JSONDecodeError, ValueError):
                            pass
                except socket.timeout:
                    continue
                except OSError:
                    break

        t = threading.Thread(target=_listen, daemon=True)
        t.start()

    def _parse(self, text):
        if text.startswith("{"):
            try:
                d = json.loads(text)
                # Handle reset signal from glove firmware
                if d.get("reset"):
                    self.reset_received.emit()
                    return None
                # Handle mode switch from glove firmware
                if "mode" in d:
                    mode = d["mode"]
                    if mode in ("hand", "gripper"):
                        self.mode_changed.emit(mode)
                    return None
                if any(k in d for k in ("j4", "j5", "x", "y", "z", "f1", "s1", "g0")):
                    return d
            except (json.JSONDecodeError, ValueError):
                pass
        return None


# ================================================================
# Demo data generator (synthetic glove data for testing without hw)
# ================================================================
class DemoDataGenerator(QThread):
    data_received = pyqtSignal(dict)
    mode_changed = pyqtSignal(str)       # emitted on hand↔gripper switch
    haptic_received = pyqtSignal(dict)   # simulated haptic feedback

    def __init__(self):
        super().__init__()
        self.running = False
        self.t = 0.0
        self._demo_mode = "hand"

    def start_demo(self):
        self.running = True
        self.t = 0.0
        self._demo_mode = "hand"
        self.start()

    def stop_demo(self):
        self.running = False
        self.wait(2000)

    def run(self):
        dt = 0.1  # 10 Hz like the real firmware
        mode_period = 15.0  # switch mode every 15 seconds
        last_mode_switch = 0.0

        while self.running:
            self.t += dt

            # Mode switching every N seconds
            if self.t - last_mode_switch >= mode_period:
                last_mode_switch = self.t
                new_mode = "gripper" if self._demo_mode == "hand" else "hand"
                self._demo_mode = new_mode
                self.mode_changed.emit(new_mode)

            # j4 = pitch (palmarflexion/dorsiflexion)
            pitch = 25 * math.sin(2 * math.pi * 0.10 * self.t + 0.5)
            # j5 = roll (pronation/supination)
            roll  = 40 * math.sin(2 * math.pi * 0.15 * self.t)

            x = 30 + 5 * math.sin(2 * math.pi * 0.12 * self.t) + random.gauss(0, 0.3)
            y = 5 * math.sin(2 * math.pi * 0.08 * self.t + 0.7) + random.gauss(0, 0.3)
            z = 5 * math.sin(2 * math.pi * 0.18 * self.t + 1.3) + random.gauss(0, 0.3)

            data = {
                "j4": pitch,
                "j5": roll,
                "x": x,
                "y": y,
                "z": z,
            }

            if self._demo_mode == "gripper":
                # Gripper: only index finger controls gripper open/close
                g0 = 50 + 45 * math.sin(2 * math.pi * 0.2 * self.t)
                data["g0"] = max(0, min(100, g0))
            else:
                # Hand: all finger flex + thumb adduction
                f0 = 50 + 40 * math.sin(2 * math.pi * 0.12 * self.t + 0.3)
                f1 = 50 + 45 * math.sin(2 * math.pi * 0.2 * self.t)
                f2 = 50 + 40 * math.sin(2 * math.pi * 0.15 * self.t + 0.8)
                f3 = 50 + 35 * math.sin(2 * math.pi * 0.25 * self.t + 1.5)
                f4 = 50 + 30 * math.sin(2 * math.pi * 0.18 * self.t + 2.0)
                s1 = 50 + 35 * math.sin(2 * math.pi * 0.10 * self.t + 0.7)
                data.update({
                    "f0": max(0, min(100, f0)),
                    "f1": max(0, min(100, f1)),
                    "f2": max(0, min(100, f2)),
                    "f3": max(0, min(100, f3)),
                    "f4": max(0, min(100, f4)),
                    "s1": max(0, min(100, s1)),
                })

            self.data_received.emit(data)

            # Simulate haptic feedback (pressure sensors)
            if random.random() < 0.3:  # ~3 Hz haptic updates
                self.haptic_received.emit({
                    "p0": random.randint(0, 60),
                    "p1": random.randint(0, 80),
                    "p2": random.randint(0, 70),
                    "p3": random.randint(0, 50),
                    "p4": random.randint(0, 40),
                })

            time.sleep(dt)


# ================================================================
# 3D OpenGL visualisation — position cube + orientation + trail
# ================================================================
class Cube3DView(gl.GLViewWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(400, 320)
        self.setCameraPosition(distance=80, elevation=30, azimuth=45)
        self.setBackgroundColor(248, 249, 252)

        self.trail_data = deque(maxlen=1200)
        self.max_range = 80
        self.current_pos = np.array([0.0, 0.0, 0.0])

        self._setup_scene()

    @staticmethod
    def _rotation_matrix(roll_deg, pitch_deg, yaw_deg):
        roll_r = math.radians(roll_deg)
        pitch_r = math.radians(pitch_deg)
        yaw_r = math.radians(yaw_deg)

        cy, sy = math.cos(yaw_r), math.sin(yaw_r)
        cp, sp = math.cos(pitch_r), math.sin(pitch_r)
        cr, sr = math.cos(roll_r), math.sin(roll_r)
        return np.array([
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ], dtype="float32")

    @staticmethod
    def _cuboid_mesh(size_x, size_y, size_z):
        hx, hy, hz = size_x / 2.0, size_y / 2.0, size_z / 2.0
        v = np.array([
            [-hx, -hy, -hz], [hx, -hy, -hz], [hx, hy, -hz], [-hx, hy, -hz],
            [-hx, -hy, hz], [hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz],
        ], dtype="float32")
        f = np.array([
            [0, 1, 2], [0, 2, 3],
            [4, 5, 6], [4, 6, 7],
            [0, 1, 5], [0, 5, 4],
            [2, 3, 7], [2, 7, 6],
            [0, 3, 7], [0, 7, 4],
            [1, 2, 6], [1, 6, 5],
        ], dtype="int32")
        c = np.array([
            [0.72, 0.78, 0.92, 0.85], [0.72, 0.78, 0.92, 0.85],
            [0.66, 0.73, 0.90, 0.85], [0.66, 0.73, 0.90, 0.85],
            [0.62, 0.69, 0.86, 0.85], [0.62, 0.69, 0.86, 0.85],
            [0.77, 0.82, 0.94, 0.85], [0.77, 0.82, 0.94, 0.85],
            [0.58, 0.66, 0.84, 0.85], [0.58, 0.66, 0.84, 0.85],
            [0.78, 0.84, 0.95, 0.85], [0.78, 0.84, 0.95, 0.85],
        ], dtype="float32")
        return v, f, c

    @staticmethod
    def _finger_polyline(base, flex_pct, lengths, base_yaw_deg=0.0):
        # Flex 0..100 maps to a realistic curl range.
        bend = np.radians(max(0.0, min(100.0, flex_pct)) * 0.8)
        phases = (0.45, 0.35, 0.20)

        points = [np.array(base, dtype="float32")]
        theta = 0.0
        yaw = np.radians(base_yaw_deg)
        for seg_len, phase in zip(lengths, phases):
            theta += bend * phase
            dir_local = np.array([
                np.sin(yaw) * np.cos(theta),
                np.cos(yaw) * np.cos(theta),
                -np.sin(theta),
            ], dtype="float32")
            points.append(points[-1] + dir_local * seg_len)
        return np.array(points, dtype="float32")

    def _setup_scene(self):
        grid = gl.GLGridItem()
        grid.setSize(80, 80)
        grid.setSpacing(5, 5)
        grid.setColor((0, 0, 0, 30))
        self.addItem(grid)

        for pts, c in [
            ([[0, 0, 0], [20, 0, 0]], (1, 0.2, 0.2, 0.9)),
            ([[0, 0, 0], [0, 20, 0]], (0.2, 1, 0.2, 0.9)),
            ([[0, 0, 0], [0, 0, 20]], (0.3, 0.3, 1, 0.9)),
        ]:
            self.addItem(gl.GLLinePlotItem(
                pos=np.array(pts, dtype="float32"), color=c, width=2.5
            ))

        self.addItem(gl.GLScatterPlotItem(
            pos=np.array([[21, 0, 0], [0, 21, 0], [0, 0, 21]], dtype="float32"),
            size=5,
            color=np.array([[1, 0.2, 0.2, 0.9], [0.2, 1, 0.2, 0.9], [0.3, 0.3, 1, 0.9]]),
            pxMode=True,
        ))

        self.addItem(gl.GLScatterPlotItem(
            pos=np.array([[0, 0, 0]], dtype="float32"),
            size=7, color=(1, 1, 0.3, 0.5), pxMode=True,
        ))

        verts, faces, colors = self._cuboid_mesh(5.4, 2.2, 0.9)
        self.wrist_block = gl.GLMeshItem(
            vertexes=verts, faces=faces, faceColors=colors,
            smooth=False, drawEdges=True, edgeColor=(1, 1, 1, 0.5),
        )
        self.addItem(self.wrist_block)

        self.palm_line = gl.GLLinePlotItem(color=(0.22, 0.42, 0.86, 0.95), width=5)
        self.addItem(self.palm_line)

        self.finger_lines = {
            "thumb": gl.GLLinePlotItem(color=(0.95, 0.52, 0.38, 0.95), width=4),
            "index": gl.GLLinePlotItem(color=(0.96, 0.64, 0.32, 0.95), width=4),
            "middle": gl.GLLinePlotItem(color=(0.35, 0.78, 0.36, 0.95), width=4),
            "ring": gl.GLLinePlotItem(color=(0.48, 0.36, 0.92, 0.95), width=4),
            "pinky": gl.GLLinePlotItem(color=(0.92, 0.30, 0.62, 0.95), width=4),
        }
        for line in self.finger_lines.values():
            self.addItem(line)

        self.pos_dot = gl.GLScatterPlotItem(
            pos=np.array([[0, 0, 0]], dtype="float32"),
            size=10, color=(1, 0.3, 0.3, 0.95), pxMode=True,
        )
        self.addItem(self.pos_dot)

        self.trail_line = gl.GLLinePlotItem(
            color=(0.0, 0.45, 0.8, 0.8), width=1.5, antialias=True,
        )
        self.addItem(self.trail_line)

        self.orient_x = gl.GLLinePlotItem(color=(1, 0.2, 0.2, 0.7), width=2)
        self.orient_y = gl.GLLinePlotItem(color=(0.2, 1, 0.2, 0.7), width=2)
        self.orient_z = gl.GLLinePlotItem(color=(0.3, 0.3, 1, 0.7), width=2)
        self.addItem(self.orient_x)
        self.addItem(self.orient_y)
        self.addItem(self.orient_z)

    def update_position(
        self, x, y, z,
        roll_deg=0, pitch_deg=0, yaw_deg=0,
        f0=0, f1=0, f2=0, f3=0, f4=0,
        s1=0, g0=0, gripper_mode=False,
    ):
        self.current_pos = np.array([x, y, z])

        tr = pg.Transform3D()
        tr.translate(x, y, z)
        tr.rotate(yaw_deg, 0, 0, 1)
        tr.rotate(pitch_deg, 0, 1, 0)
        tr.rotate(roll_deg, 1, 0, 0)
        self.wrist_block.setTransform(tr)

        axis_len = 3.0
        R = self._rotation_matrix(roll_deg, pitch_deg, yaw_deg)
        origin = np.array([x, y, z], dtype="float32")

        # Hand local pose at neutral: flat, horizontal, and face-down.
        palm_local = np.array([
            [-2.2, -0.2, 0.0],
            [2.2, -0.2, 0.0],
            [2.2, 1.2, 0.0],
            [-2.2, 1.2, 0.0],
            [-2.2, -0.2, 0.0],
        ], dtype="float32")

        if gripper_mode:
            # Gripper: two jaws that open/close based on g0
            # g0: 0% = open, 100% = closed
            jaw_gap = 2.0 * (1.0 - max(0, min(100, g0)) / 100.0)  # 0..2
            jaw_left = self._finger_polyline(
                (-1.0, 1.0, jaw_gap / 2), 0, (2.5, 0, 0), base_yaw_deg=0.0)
            jaw_right = self._finger_polyline(
                (1.0, 1.0, -jaw_gap / 2), 0, (2.5, 0, 0), base_yaw_deg=0.0)
            jaw_left_w = jaw_left @ R.T + origin
            jaw_right_w = jaw_right @ R.T + origin
            self.finger_lines["index"].setData(pos=jaw_left_w)
            self.finger_lines["ring"].setData(pos=jaw_right_w)
            # Hide unused finger lines
            empty = np.array([[0, 0, 0]], dtype="float32")
            for name in ("thumb", "middle", "pinky"):
                self.finger_lines[name].setData(pos=empty)
        else:
            # Thumb adduction: s1 0% = abducted (spread out, -60°),
            #                  s1 100% = adducted (tucked in, -20°)
            thumb_yaw = -60.0 + (max(0, min(100, s1)) / 100.0) * 40.0

            finger_defs = {
                "thumb": ((-2.4, 0.2, 0.0), f0, (1.3, 1.0, 0.8), thumb_yaw),
                "index": ((-1.5, 1.1, 0.0), f1, (1.7, 1.2, 0.9), 0.0),
                "middle": ((-0.5, 1.2, 0.0), f2, (1.9, 1.3, 1.0), 0.0),
                "ring": ((0.6, 1.1, 0.0), f3, (1.75, 1.2, 0.9), 0.0),
                "pinky": ((1.6, 1.0, 0.0), f4, (1.45, 1.0, 0.75), 0.0),
            }

            for name, (base, flex, lengths, yaw_offset) in finger_defs.items():
                pts_local = self._finger_polyline(base, flex, lengths, base_yaw_deg=yaw_offset)
                pts_world = pts_local @ R.T + origin
                self.finger_lines[name].setData(pos=pts_world)

        palm_world = palm_local @ R.T + origin
        self.palm_line.setData(pos=palm_world)

        for line, col in [(self.orient_x, 0), (self.orient_y, 1), (self.orient_z, 2)]:
            tip = origin + R[:, col] * axis_len
            line.setData(pos=np.array([origin, tip], dtype="float32"))

        self.pos_dot.setData(pos=np.array([[x, y, z]], dtype="float32"))

        self.trail_data.append([x, y, z])
        if len(self.trail_data) >= 2:
            self.trail_line.setData(pos=np.array(self.trail_data, dtype="float32"))

        self._auto_scale()

    def _auto_scale(self):
        if not self.trail_data:
            return
        dist = float(np.linalg.norm(self.current_pos))
        trail_arr = np.array(self.trail_data)
        max_coord = float(max(np.max(np.abs(trail_arr)), dist, 10))
        target = max_coord * 3.5 + 10

        if target > self.max_range:
            self.max_range = target
        elif target < self.max_range * 0.6:
            self.max_range *= 0.98
        self.setCameraPosition(distance=self.max_range)

    def clear_trail(self):
        self.trail_data.clear()
        self.trail_line.setData(pos=np.array([[0, 0, 0]], dtype="float32"))
        for line in (self.orient_x, self.orient_y, self.orient_z):
            line.setData(pos=np.array([[0, 0, 0]], dtype="float32"))
        self.max_range = 80
        self.setCameraPosition(distance=80)


# ================================================================
# 2D flat-plane projections (XY, XZ, YZ)
# ================================================================
class FlatPlanesView(QWidget):
    """Three 2D scatter/trail plots showing position projected onto XY, XZ, YZ planes."""

    def __init__(self):
        super().__init__()
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(2)

        # Toolbar
        toolbar = QHBoxLayout()
        toolbar.setContentsMargins(4, 2, 4, 2)
        self.btn_autoscale = QPushButton("Auto Scale")
        self.btn_autoscale.setCheckable(True)
        self.btn_autoscale.setChecked(True)
        self.btn_autoscale.setFixedWidth(100)
        self.btn_autoscale.toggled.connect(self._toggle_autoscale)
        toolbar.addWidget(self.btn_autoscale)
        toolbar.addStretch()
        root.addLayout(toolbar)

        # Plots row
        plots_layout = QHBoxLayout()
        plots_layout.setContentsMargins(0, 0, 0, 0)
        plots_layout.setSpacing(4)

        self.auto_scale = True
        self.max_pts = 1200
        self.buffers = {p: {a: deque(maxlen=self.max_pts) for a in ("h", "v")}
                        for p in ("xy", "xz", "yz")}
        self.plots = {}

        plane_defs = [
            ("xy", "Top  (X-Y)",   "X", "Y"),
            ("xz", "Front (X-Z)",  "X", "Z"),
            ("yz", "Side  (Y-Z)",  "Y", "Z"),
        ]

        for key, title, h_label, v_label in plane_defs:
            pw = pg.PlotWidget(title=title)
            pw.setBackground((250, 251, 255))
            pw.showGrid(x=True, y=True, alpha=0.25)
            pw.setLabel("bottom", h_label)
            pw.setLabel("left", v_label)
            pw.setAspectLocked(True)

            # Trail line
            trail = pw.plot(pen=pg.mkPen("#00D9FF", width=1.3), name="Trail")

            # Current position dot
            dot = pw.plot(pen=None, symbol="o", symbolSize=8,
                          symbolBrush="#FF4444", name="Pos")

            self.plots[key] = {"widget": pw, "trail": trail, "dot": dot}
            plots_layout.addWidget(pw)

        root.addLayout(plots_layout, stretch=1)

    def _toggle_autoscale(self, checked):
        self.auto_scale = checked
        self.btn_autoscale.setText("Auto Scale" if checked else "Free Zoom")
        if not checked:
            for key in self.plots:
                self.plots[key]["widget"].enableAutoRange(enable=False)

    def update_position(self, x, y, z):
        mapping = {"xy": (x, y), "xz": (x, z), "yz": (y, z)}
        for key, (h, v) in mapping.items():
            buf = self.buffers[key]
            buf["h"].append(h)
            buf["v"].append(v)
            hlist = list(buf["h"])
            vlist = list(buf["v"])
            self.plots[key]["trail"].setData(hlist, vlist)
            self.plots[key]["dot"].setData([h], [v])

        if self.auto_scale:
            self._apply_uniform_scale()

    def _apply_uniform_scale(self):
        # Collect all coordinate values per axis
        all_x = list(self.buffers["xy"]["h"]) + list(self.buffers["xz"]["h"])
        all_y = list(self.buffers["xy"]["v"]) + list(self.buffers["yz"]["h"])
        all_z = list(self.buffers["xz"]["v"]) + list(self.buffers["yz"]["v"])

        if not all_x:
            return

        # Global min/max per axis
        ranges = {}
        for name, vals in [('x', all_x), ('y', all_y), ('z', all_z)]:
            if vals:
                ranges[name] = (min(vals), max(vals))
            else:
                ranges[name] = (0, 0)

        # Largest span across all axes → uniform zoom
        spans = [ranges[a][1] - ranges[a][0] for a in ranges]
        max_span = max(max(spans), 0.02)
        padding = max_span * 0.15
        half = max_span / 2 + padding

        # Center each axis, apply same half-range
        axis_ranges = {}
        for a in ranges:
            center = (ranges[a][0] + ranges[a][1]) / 2
            axis_ranges[a] = (center - half, center + half)

        plane_axes = {"xy": ('x', 'y'), "xz": ('x', 'z'), "yz": ('y', 'z')}
        for key, (h_axis, v_axis) in plane_axes.items():
            pw = self.plots[key]["widget"]
            pw.setXRange(*axis_ranges[h_axis], padding=0)
            pw.setYRange(*axis_ranges[v_axis], padding=0)

    def clear_trail(self):
        for key in self.buffers:
            self.buffers[key]["h"].clear()
            self.buffers[key]["v"].clear()
            self.plots[key]["trail"].setData([], [])
            self.plots[key]["dot"].setData([], [])


# ================================================================
# Real-time 2D plots
# ================================================================
class DataPlots(QWidget):
    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(2)
        pg.setConfigOptions(antialias=False)

        self.max_pts = 600
        axis_colors = {"x": "#FF4444", "y": "#44FF44", "z": "#4488FF"}
        angle_colors = {"pitch": "#44DDFF", "roll": "#FF6644"}

        self.plots = {}
        self.buffers = {}

        pw = pg.PlotWidget(title="Position")
        pw.setMaximumHeight(110)
        pw.setBackground((250, 251, 255))
        pw.showGrid(x=True, y=True, alpha=0.2)
        pw.addLegend(offset=(60, 5))
        curves = {}
        for axis, color in axis_colors.items():
            curves[axis] = pw.plot(pen=pg.mkPen(color, width=1.2), name=axis.upper())
        self.plots["pos"] = {"widget": pw, "curves": curves}
        self.buffers["pos"] = {a: deque(maxlen=self.max_pts) for a in "xyz"}
        layout.addWidget(pw)

        pw2 = pg.PlotWidget(title="Orientation (\u00b0)")
        pw2.setMaximumHeight(110)
        pw2.setBackground((250, 251, 255))
        pw2.showGrid(x=True, y=True, alpha=0.2)
        pw2.addLegend(offset=(60, 5))
        curves2 = {}
        for name, color in angle_colors.items():
            curves2[name] = pw2.plot(pen=pg.mkPen(color, width=1.2), name=name.capitalize())
        self.plots["angles"] = {"widget": pw2, "curves": curves2}
        self.buffers["angles"] = {a: deque(maxlen=self.max_pts) for a in angle_colors}
        layout.addWidget(pw2)

        pw3 = pg.PlotWidget(title="Finger Flex / Gripper (0-100%)")
        pw3.setMaximumHeight(110)
        pw3.setBackground((250, 251, 255))
        pw3.showGrid(x=True, y=True, alpha=0.2)
        pw3.addLegend(offset=(60, 5))
        pw3.setYRange(0, 105)
        finger_colors = {
            "f0": "#FF5555", "f1": "#FF8844", "f2": "#44FF88",
            "f3": "#8844FF", "f4": "#FF44AA", "s1": "#44BBDD",
            "g0": "#FFCC00",
        }
        curves3 = {}
        for name, color in finger_colors.items():
            style = pg.mkPen(color, width=1.4,
                             style=Qt.DashLine if name == "g0" else Qt.SolidLine)
            label = name.upper() if name != "g0" else "GRIP"
            curves3[name] = pw3.plot(pen=style, name=label)
        self.plots["fingers"] = {"widget": pw3, "curves": curves3}
        self.buffers["fingers"] = {f: deque(maxlen=self.max_pts) for f in finger_colors}
        layout.addWidget(pw3)

    def push_pos(self, x, y, z):
        buf = self.buffers["pos"]
        buf["x"].append(x)
        buf["y"].append(y)
        buf["z"].append(z)
        self._refresh_pos()

    def batch_push_pos(self, xs, ys, zs):
        buf = self.buffers["pos"]
        buf["x"].extend(xs)
        buf["y"].extend(ys)
        buf["z"].extend(zs)
        self._refresh_pos()

    def _refresh_pos(self):
        buf = self.buffers["pos"]
        curves = self.plots["pos"]["curves"]
        for axis in "xyz":
            curves[axis].setData(list(buf[axis]))

    def push_angles(self, pitch, roll):
        buf = self.buffers["angles"]
        buf["pitch"].append(pitch)
        buf["roll"].append(roll)
        self._refresh_angles()

    def batch_push_angles(self, pitches, rolls):
        buf = self.buffers["angles"]
        buf["pitch"].extend(pitches)
        buf["roll"].extend(rolls)
        self._refresh_angles()

    def _refresh_angles(self):
        buf = self.buffers["angles"]
        curves = self.plots["angles"]["curves"]
        for name in buf:
            curves[name].setData(list(buf[name]))

    def push_fingers(self, f0, f1, f2, f3, f4, s1=0, g0=0):
        buf = self.buffers["fingers"]
        for name, val in [("f0", f0), ("f1", f1), ("f2", f2), ("f3", f3),
                          ("f4", f4), ("s1", s1), ("g0", g0)]:
            buf[name].append(val)
        self._refresh_fingers()

    def batch_push_fingers(self, f0s, f1s, f2s, f3s, f4s, s1s, g0s):
        buf = self.buffers["fingers"]
        buf["f0"].extend(f0s)
        buf["f1"].extend(f1s)
        buf["f2"].extend(f2s)
        buf["f3"].extend(f3s)
        buf["f4"].extend(f4s)
        buf["s1"].extend(s1s)
        buf["g0"].extend(g0s)
        self._refresh_fingers()

    def _refresh_fingers(self):
        buf = self.buffers["fingers"]
        curves = self.plots["fingers"]["curves"]
        for name in buf:
            curves[name].setData(list(buf[name]))

    def clear_all(self):
        for name in self.buffers:
            for key in self.buffers[name]:
                self.buffers[name][key].clear()


# ================================================================
# Finger flex bar display
# ================================================================
class FingerBars(QWidget):
    HAND_NAMES = ["Thumb (f0)", "Index (f1)", "Middle (f2)", "Ring (f3)", "Pinky (f4)", "Thm Add (s1)"]
    HAND_COLORS = ["#FF5555", "#FF8844", "#44FF88", "#8844FF", "#FF44AA", "#44BBDD"]
    GRIP_NAME = "Gripper (g0)"
    GRIP_COLOR = "#FFCC00"

    def __init__(self):
        super().__init__()
        self._layout = QVBoxLayout(self)
        self._layout.setContentsMargins(4, 2, 4, 2)
        self._layout.setSpacing(2)

        self._gripper_mode = False

        # Hand-mode bars (f0-f4, s1)
        self.hand_bars = []
        self.hand_labels = []
        self.hand_rows = []
        for name, color in zip(self.HAND_NAMES, self.HAND_COLORS):
            row, bar, lbl_val = self._make_bar_row(name, color)
            self._layout.addLayout(row)
            self.hand_bars.append(bar)
            self.hand_labels.append(lbl_val)
            self.hand_rows.append(row)

        # Gripper-mode bar (g0)
        row_g, bar_g, lbl_g = self._make_bar_row(self.GRIP_NAME, self.GRIP_COLOR)
        self._layout.addLayout(row_g)
        self.gripper_bar = bar_g
        self.gripper_label = lbl_g
        self.gripper_row = row_g
        self._set_row_visible(row_g, False)

    def _make_bar_row(self, name, color):
        row = QHBoxLayout()
        lbl_name = QLabel(name)
        lbl_name.setFixedWidth(85)
        lbl_name.setFont(QFont("Consolas", 9))
        bar = QProgressBar()
        bar.setRange(0, 100)
        bar.setValue(0)
        bar.setTextVisible(True)
        bar.setFormat("%v%")
        bar.setStyleSheet(f"""
            QProgressBar {{
                background-color: #1a1a2e; border: 1px solid #2a3f6f;
                border-radius: 3px; height: 16px; text-align: center;
                color: #ddd; font-size: 10px;
            }}
            QProgressBar::chunk {{
                background-color: {color}; border-radius: 2px;
            }}
        """)
        lbl_val = QLabel("0%")
        lbl_val.setFixedWidth(40)
        lbl_val.setFont(QFont("Consolas", 9))
        lbl_val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        row.addWidget(lbl_name)
        row.addWidget(bar, stretch=1)
        row.addWidget(lbl_val)
        return row, bar, lbl_val

    @staticmethod
    def _set_row_visible(row, visible):
        for i in range(row.count()):
            w = row.itemAt(i).widget()
            if w:
                w.setVisible(visible)

    def set_mode(self, gripper_mode):
        if gripper_mode == self._gripper_mode:
            return
        self._gripper_mode = gripper_mode
        for row in self.hand_rows:
            self._set_row_visible(row, not gripper_mode)
        self._set_row_visible(self.gripper_row, gripper_mode)

    def set_values(self, f0, f1, f2, f3, f4, s1=0, g0=0):
        if self._gripper_mode:
            iv = max(0, min(100, int(g0)))
            self.gripper_bar.setValue(iv)
            self.gripper_label.setText(f"{iv}%")
        else:
            vals = [f0, f1, f2, f3, f4, s1]
            for i, v in enumerate(vals):
                iv = max(0, min(100, int(v)))
                self.hand_bars[i].setValue(iv)
                self.hand_labels[i].setText(f"{iv}%")


# ================================================================
# Haptic feedback bars (FSR pressure from arm)
# ================================================================
class HapticBars(QWidget):
    NAMES = ["p0 (Thm)", "p1 (Idx)", "p2 (Mid)", "p3 (Rng)", "p4 (Pnk)"]
    COLORS = ["#FF6666", "#FFAA55", "#55DDAA", "#AA66FF", "#FF66BB"]

    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        layout.setContentsMargins(4, 2, 4, 2)
        layout.setSpacing(2)

        self.bars = []
        self.labels = []
        for name, color in zip(self.NAMES, self.COLORS):
            row = QHBoxLayout()
            lbl_name = QLabel(name)
            lbl_name.setFixedWidth(72)
            lbl_name.setFont(QFont("Consolas", 8))
            bar = QProgressBar()
            bar.setRange(0, 100)
            bar.setValue(0)
            bar.setTextVisible(True)
            bar.setFormat("%v%")
            bar.setStyleSheet(f"""
                QProgressBar {{
                    background-color: #1a1a2e; border: 1px solid #2a3f6f;
                    border-radius: 3px; height: 14px; text-align: center;
                    color: #ddd; font-size: 9px;
                }}
                QProgressBar::chunk {{
                    background-color: {color}; border-radius: 2px;
                }}
            """)
            lbl_val = QLabel("0%")
            lbl_val.setFixedWidth(36)
            lbl_val.setFont(QFont("Consolas", 8))
            lbl_val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            row.addWidget(lbl_name)
            row.addWidget(bar, stretch=1)
            row.addWidget(lbl_val)
            layout.addLayout(row)
            self.bars.append(bar)
            self.labels.append(lbl_val)

    def set_values(self, p0=0, p1=0, p2=0, p3=0, p4=0):
        vals = [p0, p1, p2, p3, p4]
        for i, v in enumerate(vals):
            iv = max(0, min(100, int(v)))
            self.bars[i].setValue(iv)
            self.labels[i].setText(f"{iv}%")


# ================================================================
# Status / telemetry panel
# ================================================================
class StatusPanel(QWidget):
    def __init__(self):
        super().__init__()
        layout = QFormLayout(self)
        layout.setContentsMargins(8, 4, 8, 4)
        layout.setSpacing(3)
        self.setFont(QFont("Consolas", 10))

        self.labels = {}
        for key, label in [
            ("mode", "End-Effector"),
            ("pos", "Position"),
            ("pitch", "Pitch (j4)"),
            ("roll", "Roll (j5)"),
            ("dist", "Dist from Origin"),
            ("rate", "Sample Rate"),
            ("samples", "Total Samples"),
            ("client", "Glove Client"),
            ("forward", "Arm Forward"),
            ("arm_json", "Arm JSON Preview"),
        ]:
            lbl = QLabel("\u2014")
            lbl.setTextInteractionFlags(Qt.TextSelectableByMouse)
            lbl.setWordWrap(True)
            self.labels[key] = lbl
            layout.addRow(f"{label}:", lbl)

    def set(self, key, text, color=None):
        lbl = self.labels.get(key)
        if lbl:
            lbl.setText(str(text))
            if color:
                lbl.setStyleSheet(f"color: {color};")
            else:
                lbl.setStyleSheet("")


# ================================================================
# Main application window
# ================================================================
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("VisScript \u2014 Glove Diagnostics")
        self.setMinimumSize(1350, 880)

        self.tcp_server = TcpServerThread()
        self.demo_gen = DemoDataGenerator()
        self.log_active = False
        self.log_file = None
        self.log_writer = None
        self.sample_count = 0
        self.rate_counter = 0
        self.demo_mode = False
        self.freeze = False
        self.current_mode = "hand"  # "hand" or "gripper"
        self._pending_samples = []
        self._raw_line_buf = []
        self._pending_haptic = None  # latest haptic data dict

        self._apply_style()
        self._build_ui()
        self._connect_signals()

        self.rate_timer = QTimer()
        self.rate_timer.timeout.connect(self._tick_rate)
        self.rate_timer.start(1000)

        self._gui_timer = QTimer()
        self._gui_timer.timeout.connect(self._flush_gui)
        self._gui_timer.start(33)  # ~30 fps

        # Set initial mode display
        self.status.set("mode", "\u270b Hand", "#2ecc71")

    def _apply_style(self):
        self.setStyleSheet("""
            QMainWindow, QWidget { background-color: #f4f6fb; color: #1f2937; }
            QPushButton {
                background-color: #ffffff; border: 1px solid #c9d4e5;
                padding: 5px 12px; border-radius: 4px; color: #1f2937;
            }
            QPushButton:hover { background-color: #eef3fb; }
            QPushButton:checked { background-color: #dbe8ff; border-color: #97b7f3; }
            QPushButton:disabled { background-color: #f1f4f8; color: #8a97ab; }
            QComboBox {
                background-color: #ffffff; border: 1px solid #c9d4e5;
                padding: 4px 8px; border-radius: 4px; color: #1f2937;
            }
            QComboBox QAbstractItemView { background-color: #ffffff; color: #1f2937; }
            QGroupBox {
                border: 1px solid #d5deeb; border-radius: 6px;
                margin-top: 8px; padding-top: 14px; color: #50627d;
                font-weight: bold;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px; }
            QTextEdit {
                background-color: #ffffff; color: #1c7a48;
                font-family: Consolas, 'Courier New', monospace; font-size: 11px;
                border: 1px solid #d5deeb; border-radius: 4px;
            }
            QLabel { font-size: 11px; }
            QLineEdit {
                background-color: #ffffff; border: 1px solid #c9d4e5;
                padding: 4px 8px; border-radius: 4px; color: #1f2937;
            }
            QSpinBox {
                background-color: #ffffff; border: 1px solid #c9d4e5;
                padding: 4px 6px; border-radius: 4px; color: #1f2937;
            }
        """)

    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(6, 6, 6, 6)
        root.setSpacing(4)

        # -- TCP server bar --
        conn = QGroupBox("TCP Server (Glove connects here)")
        cl = QHBoxLayout(conn)
        cl.setSpacing(6)

        cl.addWidget(QLabel("Listen:"))
        self.edit_host = QLineEdit("0.0.0.0")
        self.edit_host.setFixedWidth(110)
        self.edit_host.setToolTip("Bind address. 0.0.0.0 = all interfaces")
        cl.addWidget(self.edit_host)
        cl.addWidget(QLabel(":"))
        self.spin_port = QSpinBox()
        self.spin_port.setRange(1024, 65535)
        self.spin_port.setValue(12345)
        self.spin_port.setButtonSymbols(QAbstractSpinBox.NoButtons)
        self.spin_port.setFixedWidth(70)
        cl.addWidget(self.spin_port)

        self.btn_server = QPushButton("Start Server")
        self.btn_server.setCheckable(True)
        cl.addWidget(self.btn_server)

        cl.addWidget(QLabel("  \u2502  "))

        cl.addWidget(QLabel("Forward to arm:"))
        self.edit_fwd_ip = QLineEdit("")
        self.edit_fwd_ip.setPlaceholderText("e.g. 192.168.4.1")
        self.edit_fwd_ip.setFixedWidth(120)
        self.edit_fwd_ip.setToolTip("Leave empty to disable forwarding (stand-in mode)")
        cl.addWidget(self.edit_fwd_ip)
        cl.addWidget(QLabel(":"))
        self.spin_fwd_port = QSpinBox()
        self.spin_fwd_port.setRange(1, 65535)
        self.spin_fwd_port.setValue(12345)
        self.spin_fwd_port.setButtonSymbols(QAbstractSpinBox.NoButtons)
        self.spin_fwd_port.setFixedWidth(70)
        cl.addWidget(self.spin_fwd_port)

        cl.addWidget(QLabel("  \u2502  "))

        self.btn_demo = QPushButton("Demo Mode")
        self.btn_demo.setCheckable(True)
        self.btn_log = QPushButton("Start Log")
        self.btn_log.setCheckable(True)
        self.btn_reset = QPushButton("Reset Trail")
        self.btn_freeze = QPushButton("Freeze")
        self.btn_freeze.setCheckable(True)
        for w in [self.btn_demo, self.btn_log, self.btn_reset, self.btn_freeze]:
            cl.addWidget(w)

        cl.addStretch()
        self.lbl_status = QLabel("Server stopped")
        self.lbl_status.setStyleSheet("color: #e74c3c; font-weight: bold;")
        cl.addWidget(self.lbl_status)
        root.addWidget(conn)

        # -- main content --
        hsplit = QSplitter(Qt.Horizontal)

        left = QWidget()
        ll = QVBoxLayout(left)
        ll.setContentsMargins(0, 0, 0, 0)
        ll.setSpacing(4)

        self.view_tabs = QTabWidget()
        self.view_tabs.setStyleSheet("""
            QTabWidget::pane { border: 1px solid #d5deeb; }
            QTabBar::tab {
                background: #edf2fb; color: #2b3a51; padding: 5px 14px;
                border: 1px solid #d5deeb; border-bottom: none; border-radius: 4px 4px 0 0;
            }
            QTabBar::tab:selected { background: #ffffff; color: #1f2937; }
            QTabBar::tab:hover { background: #e4ecfa; }
        """)
        self.cube_view = Cube3DView()
        self.flat_view = FlatPlanesView()
        self.view_tabs.addTab(self.cube_view, "3D View")
        self.view_tabs.addTab(self.flat_view, "2D Planes")
        ll.addWidget(self.view_tabs, stretch=3)

        self.plots = DataPlots()
        ll.addWidget(self.plots, stretch=2)
        hsplit.addWidget(left)

        right = QWidget()
        rl = QVBoxLayout(right)
        rl.setContentsMargins(0, 0, 0, 0)
        rl.setSpacing(4)

        tbox = QGroupBox("Live Telemetry")
        tl = QVBoxLayout(tbox)
        self.status = StatusPanel()
        tl.addWidget(self.status)
        rl.addWidget(tbox)

        fbox = QGroupBox("Finger Flex / Gripper")
        fl = QVBoxLayout(fbox)
        self.finger_bars = FingerBars()
        fl.addWidget(self.finger_bars)
        rl.addWidget(fbox)

        hbox = QGroupBox("Haptic Feedback (Arm FSR)")
        hl = QVBoxLayout(hbox)
        self.haptic_bars = HapticBars()
        hl.addWidget(self.haptic_bars)
        rl.addWidget(hbox)

        sbox = QGroupBox("Data Monitor")
        sl = QVBoxLayout(sbox)
        self.raw_log = QTextEdit()
        self.raw_log.setReadOnly(True)
        sl.addWidget(self.raw_log)
        rl.addWidget(sbox, stretch=1)

        right.setFixedWidth(390)
        hsplit.addWidget(right)
        root.addWidget(hsplit, stretch=1)

    def _connect_signals(self):
        self.btn_server.toggled.connect(self._toggle_server)
        self.btn_demo.toggled.connect(self._toggle_demo)
        self.btn_log.toggled.connect(self._toggle_log)
        self.btn_reset.clicked.connect(self._reset)
        self.btn_freeze.toggled.connect(self._toggle_freeze)

        self.tcp_server.data_received.connect(self._on_data)
        self.tcp_server.raw_line_received.connect(self._on_raw_line)
        self.tcp_server.status_changed.connect(self._on_conn_status)
        self.tcp_server.error_occurred.connect(self._on_error)
        self.tcp_server.client_connected.connect(self._on_client_connected)
        self.tcp_server.client_disconnected.connect(self._on_client_disconnected)
        self.tcp_server.reset_received.connect(self._on_remote_reset)
        self.tcp_server.mode_changed.connect(self._on_mode_changed)
        self.tcp_server.haptic_received.connect(self._on_haptic)

        self.demo_gen.data_received.connect(self._on_data)
        self.demo_gen.mode_changed.connect(self._on_mode_changed)
        self.demo_gen.haptic_received.connect(self._on_haptic)

    # ---- toolbar actions ----

    def _toggle_server(self, checked):
        if checked:
            host = self.edit_host.text().strip() or "0.0.0.0"
            port = self.spin_port.value()

            fwd_ip = self.edit_fwd_ip.text().strip()
            fwd_port = self.spin_fwd_port.value()
            self.tcp_server.set_forward(fwd_ip, fwd_port)

            self.sample_count = 0
            if self.tcp_server.start_server(host, port):
                self.btn_server.setText("Stop Server")
                self.btn_demo.setEnabled(False)
                self.edit_host.setEnabled(False)
                self.spin_port.setEnabled(False)
                self.edit_fwd_ip.setEnabled(False)
                self.spin_fwd_port.setEnabled(False)

                if fwd_ip:
                    self.status.set("forward",
                        f"\u2192 {fwd_ip}:{fwd_port} (proxy)", "#f39c12")
                else:
                    self.status.set("forward",
                        "Disabled (stand-in mode)", "#888")
            else:
                self.btn_server.setChecked(False)
        else:
            self.tcp_server.stop_server()
            self.btn_server.setText("Start Server")
            self.btn_demo.setEnabled(True)
            self.edit_host.setEnabled(True)
            self.spin_port.setEnabled(True)
            self.edit_fwd_ip.setEnabled(True)
            self.spin_fwd_port.setEnabled(True)
            self.status.set("client", "\u2014")
            self.status.set("forward", "\u2014")

    def _toggle_demo(self, checked):
        if checked:
            self.sample_count = 0
            self.demo_mode = True
            self.demo_gen.start_demo()
            self.btn_demo.setText("Stop Demo")
            self.btn_server.setEnabled(False)
            self._on_conn_status("Demo Mode Active")
        else:
            self.demo_gen.stop_demo()
            self.demo_mode = False
            self.btn_demo.setText("Demo Mode")
            self.btn_server.setEnabled(True)
            self._on_conn_status("Server stopped")

    def _toggle_log(self, checked):
        if checked:
            ts = datetime.now().strftime("%Y%m%d_%H%M%S")
            fname = f"glove_log_{ts}.csv"
            try:
                self.log_file = open(fname, "w", newline="")
                self.log_writer = csv.writer(self.log_file)
                self.log_writer.writerow([
                    "timestamp", "sample", "mode",
                    "j4_pitch", "j5_roll",
                    "x", "y", "z",
                    "f0", "f1", "f2", "f3", "f4", "s1", "g0",
                ])
                self.log_active = True
                self.btn_log.setText(f"Logging: {fname}")
            except OSError as e:
                self.btn_log.setChecked(False)
                self._on_error(f"Log file: {e}")
        else:
            self.log_active = False
            if self.log_file:
                self.log_file.close()
                self.log_file = None
            self.btn_log.setText("Start Log")

    def _reset(self):
        self.cube_view.clear_trail()
        self.flat_view.clear_trail()
        self.plots.clear_all()
        self.sample_count = 0

    def _on_remote_reset(self):
        """Handle reset signal sent by glove firmware."""
        self._reset()
        self._on_raw_line("[RESET] Glove requested reset — trails cleared")

    def _toggle_freeze(self, checked):
        self.freeze = checked
        self.btn_freeze.setText("Frozen" if checked else "Freeze")

    # ---- data handling ----

    def _on_data(self, data):
        if self.freeze:
            return

        self.sample_count += 1
        self.rate_counter += 1
        self._pending_samples.append(data)

        # CSV logging (lightweight I/O, no GUI)
        if self.log_active and self.log_writer:
            x = data.get("x", 0.0)
            y = data.get("y", 0.0)
            z = -data.get("z", 0.0)
            self.log_writer.writerow([
                datetime.now().isoformat(), self.sample_count,
                self.current_mode,
                data.get("j4", ""), data.get("j5", ""),
                x, y, z,
                data.get("f0", 0), data.get("f1", 0),
                data.get("f2", 0), data.get("f3", 0), data.get("f4", 0),
                data.get("s1", 0), data.get("g0", 0),
            ])

        # Forward raw values to arm (no x inversion for hardware)
        fwd = {
            "j4": round(data.get("j4", 0.0), 1),
            "j5": round(data.get("j5", 0.0), 1),
            "x": round(data.get("x", 0.0), 2),
            "y": round(data.get("y", 0.0), 2),
            "z": round(data.get("z", 0.0), 2),
        }
        if self.current_mode == "gripper":
            fwd["g0"] = round(data.get("g0", 0), 1)
        else:
            fwd.update({
                "f0": round(data.get("f0", 0), 1),
                "f1": round(data.get("f1", 0), 1),
                "f2": round(data.get("f2", 0), 1),
                "f3": round(data.get("f3", 0), 1),
                "f4": round(data.get("f4", 0), 1),
                "s1": round(data.get("s1", 0), 1),
            })
        self.tcp_server.send_data(fwd)

    def _flush_gui(self):
        """Called at ~30 fps to batch-update all GUI widgets."""
        # ---- flush raw lines ----
        if self._raw_line_buf:
            self.raw_log.append("\n".join(self._raw_line_buf))
            self._raw_line_buf.clear()
            doc = self.raw_log.document()
            if doc.blockCount() > 600:
                cursor = self.raw_log.textCursor()
                cursor.movePosition(cursor.Start)
                cursor.movePosition(cursor.Down, cursor.KeepAnchor, 100)
                cursor.removeSelectedText()
                cursor.deleteChar()

        # ---- flush CSV to disk ----
        if self.log_active and self.log_file:
            self.log_file.flush()

        # ---- process pending data samples ----
        samples = self._pending_samples
        if not samples:
            return
        self._pending_samples = []

        # Batch-extract data for time-series plots
        pitches, rolls = [], []
        xs, ys, zs = [], [], []
        f0s, f1s, f2s, f3s, f4s, s1s, g0s = [], [], [], [], [], [], []
        for d in samples:
            pitches.append(d.get("j4", 0.0))
            rolls.append(d.get("j5", 0.0))
            xs.append(d.get("x", 0.0))
            ys.append(d.get("y", 0.0))
            zs.append(-d.get("z", 0.0))
            f0s.append(d.get("f0", 0))
            f1s.append(d.get("f1", 0))
            f2s.append(d.get("f2", 0))
            f3s.append(d.get("f3", 0))
            f4s.append(d.get("f4", 0))
            s1s.append(d.get("s1", 0))
            g0s.append(d.get("g0", 0))

        # One setData call per curve
        self.plots.batch_push_pos(xs, ys, zs)
        self.plots.batch_push_angles(pitches, rolls)
        self.plots.batch_push_fingers(f0s, f1s, f2s, f3s, f4s, s1s, g0s)

        # Latest sample for spatial views and status
        data = samples[-1]
        pitch, roll = pitches[-1], rolls[-1]
        x, y, z = xs[-1], ys[-1], zs[-1]
        f0, f1, f2, f3, f4 = f0s[-1], f1s[-1], f2s[-1], f3s[-1], f4s[-1]
        s1 = s1s[-1]
        g0 = g0s[-1]
        is_gripper = (self.current_mode == "gripper")

        self.cube_view.update_position(
            x, y, z,
            roll_deg=roll, pitch_deg=pitch, yaw_deg=0,
            f0=f0, f1=f1, f2=f2, f3=f3, f4=f4,
            s1=s1, g0=g0, gripper_mode=is_gripper,
        )
        self.flat_view.update_position(x, y, z)
        self.finger_bars.set_values(f0, f1, f2, f3, f4, s1, g0)

        # Haptic bars (if we have pending haptic data)
        if self._pending_haptic:
            h = self._pending_haptic
            self.haptic_bars.set_values(
                h.get("p0", 0), h.get("p1", 0), h.get("p2", 0),
                h.get("p3", 0), h.get("p4", 0),
            )
            self._pending_haptic = None

        self.status.set("pos", f"x={x:.2f}  y={y:.2f}  z={z:.2f}")
        self.status.set("pitch", f"{data.get('j4', 0):.1f}\u00b0")
        self.status.set("roll",  f"{data.get('j5', 0):.1f}\u00b0")

        dist = math.sqrt(x**2 + y**2 + z**2)
        self.status.set("dist", f"{dist:.4f}")
        self.status.set("samples", str(self.sample_count))

        arm_preview = json.dumps(data, separators=(",", ":"))
        if len(arm_preview) > 80:
            arm_preview = arm_preview[:77] + "..."
        self.status.set("arm_json", arm_preview)

    def _on_raw_line(self, text):
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        self._raw_line_buf.append(f"[{ts}] {text}")

    def _on_conn_status(self, msg):
        self.lbl_status.setText(msg)
        if "connected" in msg.lower() or "demo" in msg.lower():
            self.lbl_status.setStyleSheet("color: #2ecc71; font-weight: bold;")
        elif "waiting" in msg.lower() or "listening" in msg.lower():
            self.lbl_status.setStyleSheet("color: #f39c12; font-weight: bold;")
        else:
            self.lbl_status.setStyleSheet("color: #e74c3c; font-weight: bold;")

    def _on_error(self, msg):
        self.lbl_status.setText(f"Error: {msg}")
        self.lbl_status.setStyleSheet("color: #e74c3c; font-weight: bold;")

    def _on_client_connected(self, addr):
        self.status.set("client", f"\u2713 {addr}", "#2ecc71")

    def _on_client_disconnected(self):
        self.status.set("client", "Disconnected", "#e74c3c")

    def _on_mode_changed(self, mode):
        """Handle hand/gripper mode switch from glove or demo."""
        self.current_mode = mode
        is_gripper = (mode == "gripper")
        self.finger_bars.set_mode(is_gripper)
        if is_gripper:
            self.status.set("mode", "\U0001f91e Gripper", "#f39c12")
        else:
            self.status.set("mode", "\u270b Hand", "#2ecc71")
        self._on_raw_line(f"[MODE] Switched to {mode.upper()} mode")
        # Forward mode switch to arm
        self.tcp_server.send_data({"mode": mode})

    def _on_haptic(self, data):
        """Store latest haptic data for GUI update on next flush."""
        self._pending_haptic = data

    def _tick_rate(self):
        self.status.set("rate", f"{self.rate_counter} Hz")
        self.rate_counter = 0

    def closeEvent(self, event):
        if self.demo_mode:
            self.demo_gen.stop_demo()
        self.tcp_server.stop_server()
        if self.log_file:
            self.log_file.close()
        event.accept()


# ================================================================
# Entry point
# ================================================================
if __name__ == "__main__":
    app = QApplication(sys.argv)
    app.setStyle("Fusion")

    pal = QPalette()
    pal.setColor(QPalette.Window, QColor(244, 246, 251))
    pal.setColor(QPalette.WindowText, QColor(31, 41, 55))
    pal.setColor(QPalette.Base, QColor(255, 255, 255))
    pal.setColor(QPalette.Text, QColor(31, 41, 55))
    pal.setColor(QPalette.Button, QColor(255, 255, 255))
    pal.setColor(QPalette.ButtonText, QColor(31, 41, 55))
    pal.setColor(QPalette.Highlight, QColor(96, 140, 227))
    app.setPalette(pal)

    win = MainWindow()
    win.show()
    sys.exit(app.exec_())
