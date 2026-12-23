#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
火箭/卫星遥测上位机
------------------------------------------------

1. Byte 3:
   - 0x01 -> 火箭
   - 0x02 -> 卫星/载荷

2. Byte 34: 开伞状态
   - 0x01 -> 未激活
   - 0x02 -> 激活

3. Byte 35: 弹出状态
   - 0x01 -> 未弹出
   - 0x02 -> 弹出

4. 姿态与GPS迹线显示：
   - 火箭区和卫星区各自显示一组图
   - 每个区域左侧为姿态窗口，右侧为本目标 GPS XYZ 迹线

5. 数据包回溯与保存：
   - 自动保存所有接收帧（CSV + 原始BIN + HEX日志）
   - 火箭/卫星分区历史回溯表
   - 双击历史帧可回看并重新显示姿态与字段
   - 可单独导出火箭区或卫星区历史 CSV

说明：新版协议文档中仍残留少量旧表述，本程序统一按新版字段总表执行：
Byte34=开伞状态，Byte35=弹出状态。
"""
import csv
import math
import os
import struct
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np
import serial
import serial.tools.list_ports
from PyQt5 import QtCore, QtGui, QtWidgets

import matplotlib
matplotlib.use("Qt5Agg")
matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
matplotlib.rcParams["axes.unicode_minus"] = False

from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
from mpl_toolkits.mplot3d.art3d import Line3DCollection


FRAME_LEN = 38
SOF = b"\x55\xAA"
VERSION_EXPECTED = 0x01
LENGTH_EXPECTED = 0x1F

SOURCE_ROCKET = 0x01
SOURCE_SATELLITE = 0x02

MAX_HISTORY_PER_SOURCE = 1000
MAX_GPS_TRACE_POINTS = 800
EARTH_RADIUS_M = 6378137.0


def crc16_ccitt_false(data: bytes) -> int:
    """CRC16/CCITT-FALSE, poly=0x1021, init=0xFFFF"""
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc & 0xFFFF


def format_utc_ms(utc_ms: int) -> str:
    h = utc_ms // 3_600_000
    rem = utc_ms % 3_600_000
    m = rem // 60_000
    rem %= 60_000
    s = rem // 1000
    ms = rem % 1000
    return f"{h:02d}:{m:02d}:{s:02d}.{ms:03d} (UTC当日毫秒={utc_ms})"


def parachute_state_text(v: int) -> str:
    if v == 0x01:
        return "未激活 (0x01)"
    if v == 0x02:
        return "激活 (0x02)"
    return f"未知 (0x{v:02X})"


def popup_state_text(v: int) -> str:
    if v == 0x01:
        return "未弹出 (0x01)"
    if v == 0x02:
        return "弹出 (0x02)"
    return f"未知 (0x{v:02X})"


def source_text(v: int) -> str:
    if v == SOURCE_ROCKET:
        return "火箭 (0x01)"
    if v == SOURCE_SATELLITE:
        return "卫星/载荷 (0x02)"
    return f"未知来源 (0x{v:02X})"


def safe_float_text(v: float, digits: int = 2) -> str:
    return f"{v:.{digits}f}"


def gps_to_local_xyz(lon: float, lat: float, alt_m: float, ref_lon: float, ref_lat: float, ref_alt_m: float):
    """
    将 GPS 经纬度/海拔换算为本地近似 XYZ 坐标。

    X: 东向位移，单位 m
    Y: 北向位移，单位 m
    Z: 相对起点高度，单位 m

    这里使用短距离场景常用的等矩形近似，适合火箭地面站实时显示轨迹；
    第一帧作为每个目标自己的原点。
    """
    ref_lat_rad = math.radians(ref_lat)
    x = math.radians(lon - ref_lon) * EARTH_RADIUS_M * math.cos(ref_lat_rad)
    y = math.radians(lat - ref_lat) * EARTH_RADIUS_M
    z = alt_m - ref_alt_m
    return x, y, z


def euler_to_rotation_matrix(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """按 Z(偏航) * Y(俯仰) * X(横滚) 顺序生成旋转矩阵"""
    roll = math.radians(roll_deg)
    pitch = math.radians(pitch_deg)
    yaw = math.radians(yaw_deg)

    cx, sx = math.cos(roll), math.sin(roll)
    cy, sy = math.cos(pitch), math.sin(pitch)
    cz, sz = math.cos(yaw), math.sin(yaw)

    rx = np.array([
        [1, 0, 0],
        [0, cx, -sx],
        [0, sx, cx],
    ])
    ry = np.array([
        [cy, 0, sy],
        [0, 1, 0],
        [-sy, 0, cy],
    ])
    rz = np.array([
        [cz, -sz, 0],
        [sz, cz, 0],
        [0, 0, 1],
    ])
    return rz @ ry @ rx


@dataclass
class TelemetryFrame:
    raw: bytes
    source: int
    ver: int
    length: int
    seq: int
    utc_ms: int
    lon: float
    lat: float
    gps_alt_m: float
    roll_deg: float
    pitch_deg: float
    yaw_deg: float
    baro_alt_m: float
    heading_deg: float
    parachute_state: int
    popup_state: int
    crc_recv: int
    crc_calc: int
    recv_timestamp: float = field(default_factory=time.time)

    @property
    def source_name(self) -> str:
        return source_text(self.source)

    @property
    def parachute_label(self) -> str:
        return "开伞状态"

    @property
    def parachute_text(self) -> str:
        return parachute_state_text(self.parachute_state)

    @property
    def popup_label(self) -> str:
        return "弹出状态"

    @property
    def popup_text(self) -> str:
        return popup_state_text(self.popup_state)

    @property
    def raw_hex(self) -> str:
        return " ".join(f"{b:02X}" for b in self.raw)

    @property
    def recv_time_text(self) -> str:
        return datetime.fromtimestamp(self.recv_timestamp).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]

    def to_csv_row(self) -> List[str]:
        return [
            self.recv_time_text,
            self.source_name,
            f"0x{self.source:02X}",
            str(self.seq),
            f"0x{self.ver:02X}",
            str(self.length),
            str(self.utc_ms),
            f"{self.lon:.7f}",
            f"{self.lat:.7f}",
            f"{self.gps_alt_m:.3f}",
            f"{self.roll_deg:.2f}",
            f"{self.pitch_deg:.2f}",
            f"{self.yaw_deg:.2f}",
            f"{self.baro_alt_m:.3f}",
            f"{self.heading_deg:.2f}",
            self.parachute_text,
            self.popup_text,
            f"0x{self.crc_recv:04X}",
            f"0x{self.crc_calc:04X}",
            self.raw_hex,
        ]


class FrameParser:
    def __init__(self):
        self.buffer = bytearray()
        self.total_frames = 0
        self.crc_errors = 0
        self.sync_losses = 0

    def feed(self, data: bytes) -> List[TelemetryFrame]:
        self.buffer.extend(data)
        out: List[TelemetryFrame] = []

        while True:
            if len(self.buffer) < FRAME_LEN:
                break

            sof_index = self.buffer.find(SOF)
            if sof_index < 0:
                if len(self.buffer) > 1:
                    del self.buffer[:-1]
                self.sync_losses += 1
                break

            if sof_index > 0:
                del self.buffer[:sof_index]
                self.sync_losses += 1
                if len(self.buffer) < FRAME_LEN:
                    break

            frame = bytes(self.buffer[:FRAME_LEN])

            if frame[0:2] != SOF:
                del self.buffer[0]
                self.sync_losses += 1
                continue

            crc_recv = struct.unpack_from("<H", frame, 36)[0]
            crc_calc = crc16_ccitt_false(frame[2:36])

            if crc_recv != crc_calc:
                del self.buffer[0]
                self.crc_errors += 1
                continue

            parsed = self.parse_frame(frame, crc_recv, crc_calc)
            out.append(parsed)
            self.total_frames += 1
            del self.buffer[:FRAME_LEN]

        return out

    @staticmethod
    def parse_frame(frame: bytes, crc_recv: int, crc_calc: int) -> TelemetryFrame:
        ver = frame[2]
        source = frame[3]
        length = frame[4]
        seq = frame[5]

        utc_ms = struct.unpack_from("<I", frame, 6)[0]
        lon_e7 = struct.unpack_from("<i", frame, 10)[0]
        lat_e7 = struct.unpack_from("<i", frame, 14)[0]
        gps_alt_mm = struct.unpack_from("<i", frame, 18)[0]
        roll_cdeg = struct.unpack_from("<h", frame, 22)[0]
        pitch_cdeg = struct.unpack_from("<h", frame, 24)[0]
        yaw_cdeg = struct.unpack_from("<h", frame, 26)[0]
        baro_alt_mm = struct.unpack_from("<i", frame, 28)[0]
        head_cdeg = struct.unpack_from("<H", frame, 32)[0]
        parachute_state = frame[34]
        popup_state = frame[35]

        return TelemetryFrame(
            raw=frame,
            source=source,
            ver=ver,
            length=length,
            seq=seq,
            utc_ms=utc_ms,
            lon=lon_e7 / 1e7,
            lat=lat_e7 / 1e7,
            gps_alt_m=gps_alt_mm / 1000.0,
            roll_deg=roll_cdeg / 100.0,
            pitch_deg=pitch_cdeg / 100.0,
            yaw_deg=yaw_cdeg / 100.0,
            baro_alt_m=baro_alt_mm / 1000.0,
            heading_deg=head_cdeg / 100.0,
            parachute_state=parachute_state,
            popup_state=popup_state,
            crc_recv=crc_recv,
            crc_calc=crc_calc,
            recv_timestamp=time.time(),
        )


class SerialWorker(QtCore.QThread):
    frame_received = QtCore.pyqtSignal(object)
    status_message = QtCore.pyqtSignal(str)
    port_opened = QtCore.pyqtSignal(str)
    port_closed = QtCore.pyqtSignal(str)

    def __init__(self, port: str, baudrate: int):
        super().__init__()
        self.port = port
        self.baudrate = baudrate
        self._running = True
        self._serial = None
        self.parser = FrameParser()
        self.last_status_emit = 0.0

    def run(self):
        try:
            self._serial = serial.Serial(self.port, self.baudrate, timeout=0.05)
            self.port_opened.emit(f"串口已打开: {self.port} @ {self.baudrate}")
        except Exception as e:
            self.status_message.emit(f"打开串口失败: {e}")
            return

        while self._running:
            try:
                waiting = self._serial.in_waiting if self._serial else 0
                data = self._serial.read(waiting or 1)
                if data:
                    frames = self.parser.feed(data)
                    for f in frames:
                        self.frame_received.emit(f)

                now = time.time()
                if now - self.last_status_emit > 1.0:
                    self.last_status_emit = now
                    self.status_message.emit(
                        f"接收帧数: {self.parser.total_frames} | CRC错误: {self.parser.crc_errors} | 同步修正: {self.parser.sync_losses}"
                    )
            except Exception as e:
                self.status_message.emit(f"串口接收异常: {e}")
                break

        try:
            if self._serial and self._serial.is_open:
                self._serial.close()
        except Exception:
            pass
        self.port_closed.emit("串口已关闭")

    def stop(self):
        self._running = False


class SaveManager:
    CSV_HEADER = [
        "recv_time",
        "source_name",
        "source_hex",
        "seq",
        "ver",
        "length",
        "utc_ms",
        "lon_deg",
        "lat_deg",
        "gps_alt_m",
        "roll_deg",
        "pitch_deg",
        "yaw_deg",
        "baro_alt_m",
        "heading_deg",
        "parachute_state",
        "popup_state",
        "crc_recv",
        "crc_calc",
        "raw_hex",
    ]

    def __init__(self):
        base_dir = Path.cwd() / "telemetry_logs"
        base_dir.mkdir(parents=True, exist_ok=True)
        session_name = datetime.now().strftime("session_%Y%m%d_%H%M%S")
        self.session_dir = base_dir / session_name
        self.session_dir.mkdir(parents=True, exist_ok=True)

        self.all_csv_path = self.session_dir / "all_packets.csv"
        self.rocket_csv_path = self.session_dir / "rocket_packets.csv"
        self.satellite_csv_path = self.session_dir / "satellite_packets.csv"
        self.hex_log_path = self.session_dir / "all_raw_frames_hex.txt"
        self.bin_log_path = self.session_dir / "all_raw_frames.bin"

        self._all_csv_file = open(self.all_csv_path, "w", newline="", encoding="utf-8-sig")
        self._rocket_csv_file = open(self.rocket_csv_path, "w", newline="", encoding="utf-8-sig")
        self._sat_csv_file = open(self.satellite_csv_path, "w", newline="", encoding="utf-8-sig")
        self._hex_file = open(self.hex_log_path, "a", encoding="utf-8")
        self._bin_file = open(self.bin_log_path, "ab")

        self._all_writer = csv.writer(self._all_csv_file)
        self._rocket_writer = csv.writer(self._rocket_csv_file)
        self._sat_writer = csv.writer(self._sat_csv_file)

        self._all_writer.writerow(self.CSV_HEADER)
        self._rocket_writer.writerow(self.CSV_HEADER)
        self._sat_writer.writerow(self.CSV_HEADER)
        self.flush()

    def save_frame(self, frame: TelemetryFrame):
        row = frame.to_csv_row()
        self._all_writer.writerow(row)

        if frame.source == SOURCE_ROCKET:
            self._rocket_writer.writerow(row)
        elif frame.source == SOURCE_SATELLITE:
            self._sat_writer.writerow(row)

        self._hex_file.write(
            f"[{frame.recv_time_text}] SRC={frame.source_name} SEQ={frame.seq} HEX={frame.raw_hex}\n"
        )
        self._bin_file.write(frame.raw)
        self.flush()

    def flush(self):
        self._all_csv_file.flush()
        self._rocket_csv_file.flush()
        self._sat_csv_file.flush()
        self._hex_file.flush()
        self._bin_file.flush()

    def close(self):
        for fp in [
            self._all_csv_file,
            self._rocket_csv_file,
            self._sat_csv_file,
            self._hex_file,
            self._bin_file,
        ]:
            try:
                fp.flush()
                fp.close()
            except Exception:
                pass


class AttitudeCanvas(FigureCanvas):
    def __init__(self, title: str, model_type: str = "cube", parent=None):
        self.figure = Figure(figsize=(4.2, 3.3), dpi=100)
        super().__init__(self.figure)
        self.setParent(parent)

        self.ax = self.figure.add_subplot(111, projection="3d")
        self.model_type = model_type
        self.title = title

        self.ax.set_title(title, fontsize=11, pad=10)
        self.ax.set_xlabel("X")
        self.ax.set_ylabel("Y")
        self.ax.set_zlabel("Z")
        self.ax.set_xlim(-1.8, 1.8)
        self.ax.set_ylim(-1.8, 1.8)
        self.ax.set_zlim(-1.8, 1.8)
        self.ax.set_box_aspect((1, 1, 1))
        self.ax.view_init(elev=22, azim=45)
        self.ax.grid(True, linestyle="--", alpha=0.35)

        self.base_segments = self._build_segments(model_type)
        self.collection = Line3DCollection(self.base_segments, linewidths=2.0)
        self.ax.add_collection3d(self.collection)

        axis_segments = [
            np.array([[0, 0, 0], [1.4, 0, 0]]),
            np.array([[0, 0, 0], [0, 1.4, 0]]),
            np.array([[0, 0, 0], [0, 0, 1.4]]),
        ]
        self.axis_collection = Line3DCollection(axis_segments, linewidths=1.2, linestyles="--")
        self.ax.add_collection3d(self.axis_collection)

        self.text_handle = self.ax.text2D(0.02, 0.02, "", transform=self.ax.transAxes, fontsize=10)
        self.update_attitude(0.0, 0.0, 0.0)

    def _build_segments(self, model_type: str) -> List[np.ndarray]:
        if model_type == "cube":
            return self._build_cube_segments()
        return self._build_rocket_segments()

    @staticmethod
    def _build_cube_segments() -> List[np.ndarray]:
        v = np.array([
            [-1, -1, -1],
            [ 1, -1, -1],
            [ 1,  1, -1],
            [-1,  1, -1],
            [-1, -1,  1],
            [ 1, -1,  1],
            [ 1,  1,  1],
            [-1,  1,  1],
        ], dtype=float)
        edges = [
            (0, 1), (1, 2), (2, 3), (3, 0),
            (4, 5), (5, 6), (6, 7), (7, 4),
            (0, 4), (1, 5), (2, 6), (3, 7),
        ]
        return [np.array([v[a], v[b]]) for a, b in edges]

    @staticmethod
    def _build_rocket_segments() -> List[np.ndarray]:
        segs = []

        nose = np.array([0.0, 0.0, 1.55])
        body_top = 0.95
        body_bottom = -0.95
        tail = np.array([0.0, 0.0, -1.25])
        radius = 0.35
        fin_radius = 0.55
        fin_z = -1.05

        upper_ring = []
        lower_ring = []
        for i in range(8):
            ang = 2 * math.pi * i / 8
            upper_ring.append(np.array([radius * math.cos(ang), radius * math.sin(ang), body_top]))
            lower_ring.append(np.array([radius * math.cos(ang), radius * math.sin(ang), body_bottom]))

        for i in range(8):
            j = (i + 1) % 8
            segs.append(np.array([upper_ring[i], upper_ring[j]]))
            segs.append(np.array([lower_ring[i], lower_ring[j]]))
            segs.append(np.array([upper_ring[i], lower_ring[i]]))
            segs.append(np.array([upper_ring[i], nose]))

        fin_dirs = [
            np.array([ fin_radius, 0.0, fin_z]),
            np.array([-fin_radius, 0.0, fin_z]),
            np.array([0.0,  fin_radius, fin_z]),
            np.array([0.0, -fin_radius, fin_z]),
        ]
        fin_roots = [
            np.array([ radius, 0.0, body_bottom]),
            np.array([-radius, 0.0, body_bottom]),
            np.array([0.0,  radius, body_bottom]),
            np.array([0.0, -radius, body_bottom]),
        ]
        for root, tip in zip(fin_roots, fin_dirs):
            segs.append(np.array([root, tip]))
            segs.append(np.array([tip, tail]))

        for p in lower_ring[::2]:
            segs.append(np.array([p, tail]))

        return segs

    def update_attitude(self, roll: float, pitch: float, yaw: float):
        r = euler_to_rotation_matrix(roll, pitch, yaw)
        rotated_segments = []
        for seg in self.base_segments:
            rotated = (r @ seg.T).T
            rotated_segments.append(rotated)

        self.collection.set_segments(rotated_segments)
        self.text_handle.set_text(f"Roll={roll:.2f}°\nPitch={pitch:.2f}°\nYaw={yaw:.2f}°")
        self.draw_idle()


class GPSTraceCanvas(FigureCanvas):
    def __init__(self, title: str, parent=None):
        self.figure = Figure(figsize=(4.4, 3.3), dpi=100)
        super().__init__(self.figure)
        self.setParent(parent)

        self.title = title
        self.ref_lon: Optional[float] = None
        self.ref_lat: Optional[float] = None
        self.ref_alt_m: Optional[float] = None
        self.sample_index = 0
        self.ns: List[int] = []
        self.xs: List[float] = []
        self.ys: List[float] = []
        self.zs: List[float] = []

        grid = self.figure.add_gridspec(2, 1, height_ratios=[2.2, 1.2], hspace=0.35)
        self.ax_3d = self.figure.add_subplot(grid[0], projection="3d")
        self.ax_ts = self.figure.add_subplot(grid[1])

        self.figure.suptitle(title, fontsize=10)
        self.ax_3d.set_xlabel("X 东向/m")
        self.ax_3d.set_ylabel("Y 北向/m")
        self.ax_3d.set_zlabel("Z 高度/m")
        self.ax_3d.view_init(elev=24, azim=45)
        self.ax_3d.grid(True, linestyle="--", alpha=0.35)

        (self.line_3d,) = self.ax_3d.plot([], [], [], marker="o", markersize=2, linewidth=1.6, label="XYZ空间迹线")
        (self.current_3d,) = self.ax_3d.plot([], [], [], marker="o", markersize=6, linestyle="", label="最新点")
        self.info_text = self.ax_3d.text2D(0.02, 0.02, "等待GPS数据", transform=self.ax_3d.transAxes, fontsize=9)

        (self.line_x,) = self.ax_ts.plot([], [], label="X 东向/m")
        (self.line_y,) = self.ax_ts.plot([], [], label="Y 北向/m")
        (self.line_z,) = self.ax_ts.plot([], [], label="Z 高度/m")
        self.ax_ts.set_xlabel("样本序号")
        self.ax_ts.set_ylabel("位移/m")
        self.ax_ts.grid(True, linestyle="--", alpha=0.35)
        self.ax_ts.legend(loc="upper right", fontsize=8)

        self._redraw()

    @staticmethod
    def _axis_limits(values: List[float], min_pad: float = 1.0):
        if not values:
            return -1.0, 1.0
        mn = min(values)
        mx = max(values)
        if abs(mx - mn) < 1e-6:
            return mn - min_pad, mx + min_pad
        pad = max((mx - mn) * 0.12, min_pad)
        return mn - pad, mx + pad

    def _equal_xyz_limits(self, min_radius: float = 1.0, pad_ratio: float = 0.15):
        """
        3D GPS迹线专用：三轴等比例自动缩放。
        这样 X/Y/Z 的空间比例不会被压扁或拉长，轨迹形状更接近真实位移。
        """
        if not self.xs:
            return (-1.0, 1.0), (-1.0, 1.0), (-1.0, 1.0)

        x_min, x_max = min(self.xs), max(self.xs)
        y_min, y_max = min(self.ys), max(self.ys)
        z_min, z_max = min(self.zs), max(self.zs)

        x_mid = (x_min + x_max) / 2.0
        y_mid = (y_min + y_max) / 2.0
        z_mid = (z_min + z_max) / 2.0

        max_range = max(x_max - x_min, y_max - y_min, z_max - z_min)
        radius = max(max_range * (0.5 + pad_ratio), min_radius)

        return (x_mid - radius, x_mid + radius), (y_mid - radius, y_mid + radius), (z_mid - radius, z_mid + radius)

    def reset_trace(self):
        self.ref_lon = None
        self.ref_lat = None
        self.ref_alt_m = None
        self.sample_index = 0
        self.ns.clear()
        self.xs.clear()
        self.ys.clear()
        self.zs.clear()
        self._redraw()

    def update_trace(self, frame: TelemetryFrame):
        if self.ref_lon is None:
            self.ref_lon = frame.lon
            self.ref_lat = frame.lat
            self.ref_alt_m = frame.gps_alt_m

        x, y, z = gps_to_local_xyz(
            frame.lon,
            frame.lat,
            frame.gps_alt_m,
            self.ref_lon,
            self.ref_lat,
            self.ref_alt_m,
        )

        self.sample_index += 1
        self.ns.append(self.sample_index)
        self.xs.append(x)
        self.ys.append(y)
        self.zs.append(z)

        if len(self.xs) > MAX_GPS_TRACE_POINTS:
            self.ns.pop(0)
            self.xs.pop(0)
            self.ys.pop(0)
            self.zs.pop(0)

        self._redraw(frame=frame)

    def _redraw(self, frame: Optional[TelemetryFrame] = None):
        self.line_3d.set_data(self.xs, self.ys)
        self.line_3d.set_3d_properties(self.zs)

        if self.xs:
            self.current_3d.set_data([self.xs[-1]], [self.ys[-1]])
            self.current_3d.set_3d_properties([self.zs[-1]])
        else:
            self.current_3d.set_data([], [])
            self.current_3d.set_3d_properties([])

        # 3D空间迹线使用等比例自动缩放：三轴轴距一致，轨迹不会因为单轴缩放而失真。
        x_lim, y_lim, z_lim = self._equal_xyz_limits()
        self.ax_3d.set_xlim(*x_lim)
        self.ax_3d.set_ylim(*y_lim)
        self.ax_3d.set_zlim(*z_lim)
        self.ax_3d.set_box_aspect((1, 1, 1))

        self.line_x.set_data(self.ns, self.xs)
        self.line_y.set_data(self.ns, self.ys)
        self.line_z.set_data(self.ns, self.zs)

        if self.ns:
            self.ax_ts.set_xlim(min(self.ns), max(self.ns) if min(self.ns) != max(self.ns) else min(self.ns) + 1)
            xyz_all = self.xs + self.ys + self.zs
            self.ax_ts.set_ylim(*self._axis_limits(xyz_all))
        else:
            self.ax_ts.set_xlim(0, 1)
            self.ax_ts.set_ylim(-1, 1)

        if frame and self.xs:
            self.info_text.set_text(
                f"起点: Lon={self.ref_lon:.7f}, Lat={self.ref_lat:.7f}, Alt={self.ref_alt_m:.2f}m\n"
                f"当前: X={self.xs[-1]:.2f}m, Y={self.ys[-1]:.2f}m, Z={self.zs[-1]:.2f}m\n"
                f"GPS: Lon={frame.lon:.7f}, Lat={frame.lat:.7f}, Alt={frame.gps_alt_m:.2f}m"
            )
        else:
            self.info_text.set_text("等待GPS数据\n第一帧会作为本目标XYZ原点")

        self.draw_idle()


class DataField(QtWidgets.QFrame):
    def __init__(self, name: str, value: str = "--", parent=None):
        super().__init__(parent)
        self.setFrameShape(QtWidgets.QFrame.StyledPanel)
        self.setStyleSheet("""
            QFrame {
                border: 1px solid #D9D9D9;
                border-radius: 8px;
                background: #FAFAFA;
            }
            QLabel[nameLabel="true"] {
                color: #666666;
                font-size: 12px;
            }
            QLabel[valueLabel="true"] {
                color: #111111;
                font-size: 13px;
                font-weight: 600;
            }
        """)
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setSpacing(4)

        self.name_label = QtWidgets.QLabel(name)
        self.name_label.setProperty("nameLabel", True)
        self.value_label = QtWidgets.QLabel(value)
        self.value_label.setProperty("valueLabel", True)
        self.value_label.setWordWrap(True)

        layout.addWidget(self.name_label)
        layout.addWidget(self.value_label)

    def set_value(self, text: str):
        self.value_label.setText(text)


class TelemetryPanel(QtWidgets.QGroupBox):
    def __init__(self, title: str, source_id: int, attitude_title: str, model_type: str, parent=None):
        super().__init__(title, parent)
        self.source_id = source_id
        self.title_base = title
        self.last_frame: Optional[TelemetryFrame] = None

        self.setStyleSheet("""
            QGroupBox {
                font-size: 16px;
                font-weight: 700;
                border: 2px solid #CFCFCF;
                border-radius: 10px;
                margin-top: 12px;
                background: white;
            }
            QGroupBox::title {
                left: 12px;
                padding: 0 6px 0 6px;
            }
        """)

        root = QtWidgets.QVBoxLayout(self)
        root.setSpacing(10)
        root.setContentsMargins(12, 16, 12, 12)

        # 上半部分：左边显示姿态，右边显示本区域自己的 GPS XYZ 迹线
        self.top_splitter = QtWidgets.QSplitter(QtCore.Qt.Horizontal)

        self.attitude_canvas = AttitudeCanvas(attitude_title, model_type)
        self.gps_trace_canvas = GPSTraceCanvas(f"{title} GPS XYZ迹线")

        self.top_splitter.addWidget(self.attitude_canvas)
        self.top_splitter.addWidget(self.gps_trace_canvas)
        self.top_splitter.setSizes([420, 420])
        root.addWidget(self.top_splitter, 1)

        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(10)

        self.fields: Dict[str, DataField] = {}
        field_names = [
            ("source", "来源"),
            ("recv_time", "接收时间"),
            ("seq", "帧序号"),
            ("ver", "协议版本"),
            ("length", "载荷长度"),
            ("utc", "UTC时间"),
            ("lon", "经度"),
            ("lat", "纬度"),
            ("gps_alt", "GPS海拔"),
            ("roll", "横滚角 Roll"),
            ("pitch", "俯仰角 Pitch"),
            ("yaw", "偏航角 Yaw"),
            ("baro_alt", "气压海拔"),
            ("heading", "航向角"),
            ("parachute", "开伞状态"),
            ("popup", "弹出状态"),
            ("crc", "CRC16"),
            ("raw_hex", "原始帧"),
        ]

        for idx, (key, label) in enumerate(field_names):
            card = DataField(label)
            self.fields[key] = card
            row = idx // 3
            col = idx % 3
            grid.addWidget(card, row, col)

        root.addLayout(grid)

    def update_frame(self, frame: TelemetryFrame):
        self.last_frame = frame

        self.setTitle(f"{self.title_base}  |  最近显示帧序号: {frame.seq}")
        self.fields["source"].set_value(frame.source_name)
        self.fields["recv_time"].set_value(frame.recv_time_text)
        self.fields["seq"].set_value(str(frame.seq))
        self.fields["ver"].set_value(f"0x{frame.ver:02X}")
        len_text = f"{frame.length} (0x{frame.length:02X})"
        if frame.length != LENGTH_EXPECTED:
            len_text += "  [与原协议不同]"
        self.fields["length"].set_value(len_text)
        self.fields["utc"].set_value(format_utc_ms(frame.utc_ms))
        self.fields["lon"].set_value(f"{frame.lon:.7f} °")
        self.fields["lat"].set_value(f"{frame.lat:.7f} °")
        self.fields["gps_alt"].set_value(f"{frame.gps_alt_m:.3f} m")
        self.fields["roll"].set_value(f"{frame.roll_deg:.2f} °")
        self.fields["pitch"].set_value(f"{frame.pitch_deg:.2f} °")
        self.fields["yaw"].set_value(f"{frame.yaw_deg:.2f} °")
        self.fields["baro_alt"].set_value(f"{frame.baro_alt_m:.3f} m")
        self.fields["heading"].set_value(f"{frame.heading_deg:.2f} °")
        self.fields["parachute"].name_label.setText(frame.parachute_label)
        self.fields["parachute"].set_value(frame.parachute_text)
        self.fields["popup"].name_label.setText(frame.popup_label)
        self.fields["popup"].set_value(frame.popup_text)
        self.fields["crc"].set_value(f"接收=0x{frame.crc_recv:04X} / 计算=0x{frame.crc_calc:04X}")
        self.fields["raw_hex"].set_value(frame.raw_hex)

        self.attitude_canvas.update_attitude(frame.roll_deg, frame.pitch_deg, frame.yaw_deg)


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("火箭 / 卫星遥测上位机")
        self.resize(1680, 1040)
        self.worker: Optional[SerialWorker] = None
        self.save_manager = SaveManager()
        self.history_frames: Dict[int, List[TelemetryFrame]] = {
            SOURCE_ROCKET: [],
            SOURCE_SATELLITE: [],
        }

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(10)

        ctrl_box = QtWidgets.QGroupBox("串口控制")
        ctrl_layout = QtWidgets.QGridLayout(ctrl_box)

        self.port_combo = QtWidgets.QComboBox()
        self.baud_combo = QtWidgets.QComboBox()
        self.baud_combo.addItems(["9600", "57600", "115200", "230400", "460800", "921600"])
        self.baud_combo.setCurrentText("115200")

        self.refresh_btn = QtWidgets.QPushButton("刷新串口")
        self.open_btn = QtWidgets.QPushButton("打开串口")
        self.close_btn = QtWidgets.QPushButton("关闭串口")
        self.close_btn.setEnabled(False)
        self.open_save_dir_btn = QtWidgets.QPushButton("打开保存目录")
        self.rocket_trace_clear_btn = QtWidgets.QPushButton("清空火箭迹线")
        self.sat_trace_clear_btn = QtWidgets.QPushButton("清空卫星迹线")
        self.all_trace_clear_btn = QtWidgets.QPushButton("清空全部迹线")

        self.port_status = QtWidgets.QLabel("未连接")
        self.port_status.setMinimumWidth(220)
        self.save_dir_label = QtWidgets.QLabel(str(self.save_manager.session_dir))
        self.save_dir_label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)

        ctrl_layout.addWidget(QtWidgets.QLabel("串口:"), 0, 0)
        ctrl_layout.addWidget(self.port_combo, 0, 1)
        ctrl_layout.addWidget(QtWidgets.QLabel("波特率:"), 0, 2)
        ctrl_layout.addWidget(self.baud_combo, 0, 3)
        ctrl_layout.addWidget(self.refresh_btn, 0, 4)
        ctrl_layout.addWidget(self.open_btn, 0, 5)
        ctrl_layout.addWidget(self.close_btn, 0, 6)
        ctrl_layout.addWidget(QtWidgets.QLabel("状态:"), 0, 7)
        ctrl_layout.addWidget(self.port_status, 0, 8)

        ctrl_layout.addWidget(QtWidgets.QLabel("保存目录:"), 1, 0)
        ctrl_layout.addWidget(self.save_dir_label, 1, 1, 1, 7)
        ctrl_layout.addWidget(self.open_save_dir_btn, 1, 8)

        ctrl_layout.addWidget(QtWidgets.QLabel("GPS迹线:"), 2, 0)
        ctrl_layout.addWidget(self.rocket_trace_clear_btn, 2, 1)
        ctrl_layout.addWidget(self.sat_trace_clear_btn, 2, 2)
        ctrl_layout.addWidget(self.all_trace_clear_btn, 2, 3)
        trace_tip = QtWidgets.QLabel("每个目标第一帧GPS作为自己的XYZ原点：X=东向，Y=北向，Z=相对GPS海拔；3D迹线会按三轴等比例自动缩放。")
        trace_tip.setWordWrap(True)
        ctrl_layout.addWidget(trace_tip, 2, 4, 1, 5)

        root.addWidget(ctrl_box)

        splitter_main = QtWidgets.QSplitter(QtCore.Qt.Vertical)

        splitter_top = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        self.rocket_panel = TelemetryPanel("火箭区", SOURCE_ROCKET, "火箭姿态", "rocket")
        self.satellite_panel = TelemetryPanel("卫星区", SOURCE_SATELLITE, "立方体卫星姿态", "cube")
        splitter_top.addWidget(self.rocket_panel)
        splitter_top.addWidget(self.satellite_panel)
        splitter_top.setSizes([840, 840])
        splitter_main.addWidget(splitter_top)

        bottom_tabs = QtWidgets.QTabWidget()
        bottom_tabs.addTab(self._build_history_tab(), "数据包回溯")
        bottom_tabs.addTab(self._build_log_tab(), "运行日志")
        splitter_main.addWidget(bottom_tabs)
        splitter_main.setSizes([700, 300])

        root.addWidget(splitter_main, 1)

        self.refresh_btn.clicked.connect(self.refresh_ports)
        self.open_btn.clicked.connect(self.open_port)
        self.close_btn.clicked.connect(self.close_port)
        self.open_save_dir_btn.clicked.connect(self.open_save_dir)
        self.rocket_trace_clear_btn.clicked.connect(self.clear_rocket_gps_trace)
        self.sat_trace_clear_btn.clicked.connect(self.clear_satellite_gps_trace)
        self.all_trace_clear_btn.clicked.connect(self.clear_all_gps_traces)

        self.refresh_ports()
        self.append_log("程序已启动，等待选择串口。")
        self.append_log(f"数据自动保存目录: {self.save_manager.session_dir}")

    def _build_log_tab(self) -> QtWidgets.QWidget:
        widget = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(widget)
        self.log_edit = QtWidgets.QPlainTextEdit()
        self.log_edit.setReadOnly(True)
        layout.addWidget(self.log_edit)
        return widget

    def _build_history_tab(self) -> QtWidgets.QWidget:
        widget = QtWidgets.QWidget()
        layout = QtWidgets.QHBoxLayout(widget)

        rocket_box = QtWidgets.QGroupBox("火箭历史帧")
        rocket_layout = QtWidgets.QVBoxLayout(rocket_box)
        rocket_btn_layout = QtWidgets.QHBoxLayout()
        self.rocket_show_selected_btn = QtWidgets.QPushButton("显示选中帧")
        self.rocket_show_latest_btn = QtWidgets.QPushButton("显示最新帧")
        self.rocket_export_btn = QtWidgets.QPushButton("导出火箭历史CSV")
        rocket_btn_layout.addWidget(self.rocket_show_selected_btn)
        rocket_btn_layout.addWidget(self.rocket_show_latest_btn)
        rocket_btn_layout.addWidget(self.rocket_export_btn)
        rocket_layout.addLayout(rocket_btn_layout)
        self.rocket_history_table = self._create_history_table()
        rocket_layout.addWidget(self.rocket_history_table)

        sat_box = QtWidgets.QGroupBox("卫星历史帧")
        sat_layout = QtWidgets.QVBoxLayout(sat_box)
        sat_btn_layout = QtWidgets.QHBoxLayout()
        self.sat_show_selected_btn = QtWidgets.QPushButton("显示选中帧")
        self.sat_show_latest_btn = QtWidgets.QPushButton("显示最新帧")
        self.sat_export_btn = QtWidgets.QPushButton("导出卫星历史CSV")
        sat_btn_layout.addWidget(self.sat_show_selected_btn)
        sat_btn_layout.addWidget(self.sat_show_latest_btn)
        sat_btn_layout.addWidget(self.sat_export_btn)
        sat_layout.addLayout(sat_btn_layout)
        self.satellite_history_table = self._create_history_table()
        sat_layout.addWidget(self.satellite_history_table)

        layout.addWidget(rocket_box, 1)
        layout.addWidget(sat_box, 1)

        self.rocket_history_table.itemDoubleClicked.connect(lambda _: self.show_selected_history_frame(SOURCE_ROCKET))
        self.satellite_history_table.itemDoubleClicked.connect(lambda _: self.show_selected_history_frame(SOURCE_SATELLITE))
        self.rocket_show_selected_btn.clicked.connect(lambda: self.show_selected_history_frame(SOURCE_ROCKET))
        self.sat_show_selected_btn.clicked.connect(lambda: self.show_selected_history_frame(SOURCE_SATELLITE))
        self.rocket_show_latest_btn.clicked.connect(lambda: self.show_latest_history_frame(SOURCE_ROCKET))
        self.sat_show_latest_btn.clicked.connect(lambda: self.show_latest_history_frame(SOURCE_SATELLITE))
        self.rocket_export_btn.clicked.connect(lambda: self.export_history_csv(SOURCE_ROCKET))
        self.sat_export_btn.clicked.connect(lambda: self.export_history_csv(SOURCE_SATELLITE))

        return widget

    def _create_history_table(self) -> QtWidgets.QTableWidget:
        table = QtWidgets.QTableWidget(0, 9)
        table.setHorizontalHeaderLabels([
            "接收时间", "SEQ", "UTC", "Roll", "Pitch", "Yaw", "开伞", "弹出", "CRC"
        ])
        table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        table.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection)
        table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        table.setAlternatingRowColors(True)
        table.verticalHeader().setVisible(False)
        header = table.horizontalHeader()
        header.setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeToContents)
        for i in range(1, 9):
            header.setSectionResizeMode(i, QtWidgets.QHeaderView.Stretch)
        return table

    def clear_rocket_gps_trace(self):
        self.rocket_panel.gps_trace_canvas.reset_trace()
        self.append_log("已清空火箭GPS XYZ迹线。")

    def clear_satellite_gps_trace(self):
        self.satellite_panel.gps_trace_canvas.reset_trace()
        self.append_log("已清空卫星GPS XYZ迹线。")

    def clear_all_gps_traces(self):
        self.rocket_panel.gps_trace_canvas.reset_trace()
        self.satellite_panel.gps_trace_canvas.reset_trace()
        self.append_log("已清空全部GPS XYZ迹线。")

    def append_log(self, text: str):
        ts = time.strftime("%H:%M:%S")
        self.log_edit.appendPlainText(f"[{ts}] {text}")

    def open_save_dir(self):
        QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(str(self.save_manager.session_dir)))

    def refresh_ports(self):
        self.port_combo.clear()
        ports = list(serial.tools.list_ports.comports())
        for p in ports:
            label = f"{p.device} - {p.description}"
            self.port_combo.addItem(label, p.device)

        if not ports:
            self.port_combo.addItem("未发现串口", "")
        self.append_log("串口列表已刷新。")

    def open_port(self):
        if self.worker is not None:
            self.append_log("串口已在运行中。")
            return

        port = self.port_combo.currentData()
        if not port:
            QtWidgets.QMessageBox.warning(self, "提示", "请先选择有效串口。")
            return

        baud = int(self.baud_combo.currentText())
        self.worker = SerialWorker(port, baud)
        self.worker.frame_received.connect(self.on_frame_received)
        self.worker.status_message.connect(self.on_status_message)
        self.worker.port_opened.connect(self.on_port_opened)
        self.worker.port_closed.connect(self.on_port_closed)
        self.worker.finished.connect(self.on_worker_finished)
        self.worker.start()

        self.open_btn.setEnabled(False)
        self.close_btn.setEnabled(True)

    def close_port(self):
        if self.worker is not None:
            self.worker.stop()
            self.worker.wait(1200)
        self.open_btn.setEnabled(True)
        self.close_btn.setEnabled(False)

    def on_port_opened(self, text: str):
        self.port_status.setText(text)
        self.append_log(text)

    def on_port_closed(self, text: str):
        self.port_status.setText(text)
        self.append_log(text)

    def on_worker_finished(self):
        self.worker = None
        self.open_btn.setEnabled(True)
        self.close_btn.setEnabled(False)

    def on_status_message(self, text: str):
        self.port_status.setText(text)

    def add_frame_to_history(self, frame: TelemetryFrame):
        if frame.source not in self.history_frames:
            return

        frame_list = self.history_frames[frame.source]
        frame_list.insert(0, frame)

        table = self.rocket_history_table if frame.source == SOURCE_ROCKET else self.satellite_history_table
        table.insertRow(0)
        items = [
            frame.recv_time_text,
            str(frame.seq),
            format_utc_ms(frame.utc_ms).split(" ")[0],
            safe_float_text(frame.roll_deg, 2),
            safe_float_text(frame.pitch_deg, 2),
            safe_float_text(frame.yaw_deg, 2),
            frame.parachute_text,
            frame.popup_text,
            f"0x{frame.crc_recv:04X}",
        ]
        for col, text in enumerate(items):
            table.setItem(0, col, QtWidgets.QTableWidgetItem(text))

        if len(frame_list) > MAX_HISTORY_PER_SOURCE:
            frame_list.pop()
            table.removeRow(table.rowCount() - 1)

    def get_selected_history_row(self, source_id: int) -> int:
        table = self.rocket_history_table if source_id == SOURCE_ROCKET else self.satellite_history_table
        indexes = table.selectionModel().selectedRows()
        if not indexes:
            return -1
        return indexes[0].row()

    def show_selected_history_frame(self, source_id: int):
        row = self.get_selected_history_row(source_id)
        if row < 0:
            QtWidgets.QMessageBox.information(self, "提示", "请先在历史表中选中一帧。")
            return
        self.show_history_frame_by_row(source_id, row)

    def show_latest_history_frame(self, source_id: int):
        if not self.history_frames[source_id]:
            QtWidgets.QMessageBox.information(self, "提示", "当前还没有历史帧。")
            return
        self.show_history_frame_by_row(source_id, 0)
        table = self.rocket_history_table if source_id == SOURCE_ROCKET else self.satellite_history_table
        table.selectRow(0)

    def show_history_frame_by_row(self, source_id: int, row: int):
        frames = self.history_frames[source_id]
        if row < 0 or row >= len(frames):
            return
        frame = frames[row]
        panel = self.rocket_panel if source_id == SOURCE_ROCKET else self.satellite_panel
        panel.update_frame(frame)
        zone = "火箭" if source_id == SOURCE_ROCKET else "卫星"
        self.append_log(f"已回溯显示{zone}历史帧: SEQ={frame.seq}, 接收时间={frame.recv_time_text}")

    def export_history_csv(self, source_id: int):
        frames = self.history_frames[source_id]
        if not frames:
            QtWidgets.QMessageBox.information(self, "提示", "当前没有可导出的历史数据。")
            return

        default_name = "rocket_history_export.csv" if source_id == SOURCE_ROCKET else "satellite_history_export.csv"
        file_path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self,
            "导出历史CSV",
            str(self.save_manager.session_dir / default_name),
            "CSV Files (*.csv)"
        )
        if not file_path:
            return

        try:
            with open(file_path, "w", newline="", encoding="utf-8-sig") as f:
                writer = csv.writer(f)
                writer.writerow(SaveManager.CSV_HEADER)
                for frame in reversed(frames):
                    writer.writerow(frame.to_csv_row())
            self.append_log(f"历史数据已导出: {file_path}")
        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "导出失败", f"导出CSV失败: {e}")

    def on_frame_received(self, frame: TelemetryFrame):
        if frame.ver != VERSION_EXPECTED:
            self.append_log(f"警告: 收到协议版本 0x{frame.ver:02X}，原协议为 0x{VERSION_EXPECTED:02X}")
        if frame.length != LENGTH_EXPECTED:
            self.append_log(f"警告: 收到长度 {frame.length}，原协议为 {LENGTH_EXPECTED}")
        if frame.parachute_state not in (0x01, 0x02):
            self.append_log(f"警告: Byte34 开伞状态取值异常: 0x{frame.parachute_state:02X}")
        if frame.popup_state not in (0x01, 0x02):
            self.append_log(f"警告: Byte35 弹出状态取值异常: 0x{frame.popup_state:02X}")

        try:
            self.save_manager.save_frame(frame)
        except Exception as e:
            self.append_log(f"警告: 自动保存失败: {e}")

        self.add_frame_to_history(frame)

        if frame.source == SOURCE_ROCKET:
            self.rocket_panel.gps_trace_canvas.update_trace(frame)
            self.rocket_panel.update_frame(frame)
            self.append_log(
                f"火箭帧: SEQ={frame.seq}, GPS_XYZ迹线已更新, Roll={frame.roll_deg:.2f}, Pitch={frame.pitch_deg:.2f}, Yaw={frame.yaw_deg:.2f}, "
                f"{frame.parachute_label}={frame.parachute_text}, {frame.popup_label}={frame.popup_text}"
            )
        elif frame.source == SOURCE_SATELLITE:
            self.satellite_panel.gps_trace_canvas.update_trace(frame)
            self.satellite_panel.update_frame(frame)
            self.append_log(
                f"卫星帧: SEQ={frame.seq}, GPS_XYZ迹线已更新, Roll={frame.roll_deg:.2f}, Pitch={frame.pitch_deg:.2f}, Yaw={frame.yaw_deg:.2f}, "
                f"{frame.parachute_label}={frame.parachute_text}, {frame.popup_label}={frame.popup_text}"
            )
        else:
            self.append_log(f"收到未知来源帧: Byte3=0x{frame.source:02X}")


    def closeEvent(self, event: QtGui.QCloseEvent):
        try:
            if self.worker is not None:
                self.worker.stop()
                self.worker.wait(1500)
        except Exception:
            pass
        try:
            self.save_manager.close()
        except Exception:
            pass
        super().closeEvent(event)



def main():
    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    win = MainWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
