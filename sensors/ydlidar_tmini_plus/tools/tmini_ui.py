#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-mini Plus LiDAR console: a PyQt6 window for tmini.py, laid out like cmp10a_imu_hardware's cmp10a_ui.py.

    python3 tmini_ui.py                                  # English (default)
    python3 tmini_ui.py --lang zh --port /dev/ttyUSB0       # 繁體中文, connect at start
    python3 tmini_ui.py --config my_robot/lidar_back.yaml --flipped     # its own settings file; upside down

The LiDAR's info and health, the live scan (top view, in the angles the ROS driver publishes or the
LiDAR's own), its statistics, the scan frequency (read, set), restart, and two calibrations: which
way the LiDAR faces on the robot (its rpy in the URDF; --flipped or the box: mounted upside down), and
the angles that parts of the robot block (ignore_array). The frequency and ignore_array go into a
settings file (--config, or Choose; config/tmini_plus.yaml by default), which a driver reads when it
starts.

The port is opened exclusively: while a driver that locks it has it, this can't open it.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
import traceback
from typing import Callable, Dict, List, Optional, Tuple

try:
    from PyQt6.QtCore import QPointF, QRectF, Qt, QThread, QTimer, pyqtSignal
    from PyQt6.QtGui import QBrush, QColor, QFont, QPainter, QPalette, QPen
    from PyQt6.QtWidgets import (
        QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QFormLayout, QGridLayout,
        QGroupBox, QHBoxLayout, QLabel, QLineEdit, QMainWindow, QMessageBox, QPushButton, QSpinBox,
        QSplitter, QTabWidget, QTextEdit, QVBoxLayout, QWidget,
    )
except ImportError as exc:  # pragma: no cover
    raise SystemExit(
        "PyQt6 not installed. Run `pip install PyQt6` or `sudo apt install python3-pyqt6`.\n"
        "On Ubuntu you may also need: sudo apt install libxcb-cursor0") from exc

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tmini import (  # noqa: E402
    CONFIG, FLAG_GLASS, FLAG_SUN, FREQ_MAX, FREQ_MIN, HEALTH, RANGE_MAX, Tmini, Turn,
    blocked_ranges, circular_mean, find_ports, ignore_string, mount_rpy, port_name,
    nearest, parse_ignore, raw_angle, read_config, ros_angle, turn_check, write_config,
)

MONO = QFont("monospace")
EN, ZH = 0, 1
LANG = EN
FLIPPED = False             # --flipped: the box's start
CONFIG_FILE = CONFIG        # --config: the settings file at the start

STRINGS: Dict[str, tuple] = {
    "app_title": ("T-mini Plus LiDAR Console", "T-mini Plus LiDAR 控制台"),
    "port": ("Port", "序列埠"),
    "refresh": ("Refresh", "重新整理"),
    "connect": ("Connect", "連線"),
    "disconnect": ("Disconnect", "斷線"),
    "lang_btn": ("中文", "English"),
    "not_connected": ("not connected", "未連線"),
    "connected": ("{port} · {name}", "{port} · {name}"),
    "unnamed": ("no udev name", "沒有 udev 名稱"),
    # left
    "grp_dev": ("Device", "裝置"),
    "d_model": ("Model", "型號"), "d_fw": ("Firmware", "韌體"), "d_hw": ("Hardware", "硬體版本"),
    "d_sn": ("Serial", "序號"), "d_health": ("Health", "狀態"),
    "health_fmt": ("{s} (error 0x{e:04X})", "{s}（錯誤碼 0x{e:04X}）"),
    "grp_live": ("Live", "即時資料"),
    "l_scan": ("Scanning", "掃描"),
    "l_rate": ("Scan rate", "掃描頻率"),
    "l_points": ("Points a turn", "每圈點數"),
    "l_near": ("Nearest echo", "最近的回波"),
    "l_flags": ("Flagged points (last turn)", "被標記的點（最近一圈）"),
    "l_link": ("Link", "傳輸"),
    "yes": ("yes", "是"), "no": ("no", "否"),
    "rate_fmt": ("{host:.2f} Hz measured · {rep:.1f} Hz reported", "實測 {host:.2f} Hz · LiDAR 回報 {rep:.1f} Hz"),
    "points_fmt": ("{n} · {v} with an echo", "{n} 點 · {v} 點有回波"),
    "near_fmt": ("{d:.3f} m at {a:+.1f}° (ROS) / {r:.1f}° (LiDAR)", "{d:.3f} m，ROS {a:+.1f}° / LiDAR {r:.1f}°"),
    "flags_fmt": ("glass {g} · sunlight {s}", "玻璃 {g} · 陽光 {s}"),
    "link_fmt": ("{kb:.1f} kB/s · {e} bad checksums in {p} packets", "{kb:.1f} kB/s · {p} 個封包中 {e} 個校驗錯誤"),
    "start": ("Start scan", "開始掃描"),
    "stop": ("Stop scan", "停止掃描"),
    "no_data": ("no data", "無資料"),
    # tabs
    "tab_scan": ("Scan", "掃描圖"),
    "tab_settings": ("Settings", "設定"),
    "tab_cal": ("Calibration", "校正"),
    # scan view
    "v_range": ("range ", "範圍 "),
    "v_frame": ("Up on screen", "畫面朝上"),
    "v_ros": ("ROS x (0°, as published)", "ROS 的 x（0°，發布的角度）"),
    "v_raw": ("the LiDAR's 0° mark", "LiDAR 本身的 0°"),
    "v_pause": ("Pause", "暫停"),
    "v_blocked": ("Show ignore_array", "顯示 ignore_array"),
    "v_save": ("Save turns…", "存下掃描…"),
    "v_hover": ("{a:+.1f}° (ROS) / {r:.1f}° (LiDAR) · {d:.3f} m · intensity {q}",
                "ROS {a:+.1f}° / LiDAR {r:.1f}° · {d:.3f} m · 強度 {q}"),
    "v_cursor": ("cursor {a:+.1f}° (ROS) · {d:.2f} m", "游標 ROS {a:+.1f}° · {d:.2f} m"),
    "v_note": ("Counter-clockwise from x, as the driver's scan has it; the scan is drawn as seen from above "
               "the LiDAR. Hover over a point for its angle and distance.",
               "角度從 x 逆時針算，跟驅動的 scan 一樣；畫的是從 LiDAR 上方往下看。滑鼠移到點上看它的角度和距離。"),
    # settings
    "grp_freq": ("Scan frequency", "掃描頻率"),
    "f_now": ("On the LiDAR", "LiDAR 目前"),
    "f_target": ("Set to", "設成"),
    "f_read": ("Read", "讀取"),
    "f_set": ("Set on the LiDAR", "設定到 LiDAR"),
    "f_note": ("6-12 Hz. Slower gives more points a turn (4000 points/s: 10 Hz about 400, 0.9°; 6 Hz about 670, "
               "0.54°). The LiDAR keeps it after a restart, but the driver sets the settings file's "
               "value at every start: to keep it, write it to the settings file below.",
               "6–12 Hz。越慢每圈點越多（每秒 4000 點：10 Hz 約 400 點、0.9°；6 Hz 約 670 點、0.54°）。"
               "LiDAR 重新啟動後還是這個值，但驅動每次啟動都會設成設定檔的值：要留著，寫進下面的設定檔。"),
    "grp_cfg": ("Settings file (the driver's settings for this LiDAR)", "設定檔（驅動給這顆 LiDAR 的設定）"),
    "c_file": ("File", "檔案"),
    "c_choose": ("Choose…", "選擇…"),
    "c_values": ("In the file", "檔案裡"),
    "c_freq": ("Write the frequency", "寫入頻率"),
    "c_reload": ("Re-read", "重新讀取"),
    "c_note": ("A driver reads the file when it starts (from an image: once the image is built again).",
               "驅動啟動時才會讀這個檔案（在 image 裡跑的：要重建 image）。"),
    "c_missing": ("{p} not found", "找不到 {p}"),
    "grp_misc": ("LiDAR", "LiDAR"),
    "restart": ("Restart the LiDAR", "重新啟動 LiDAR"),
    "reread": ("Read info and health", "讀取資訊和狀態"),
    # calibration: direction
    "grp_dir": ("Which way it faces (its rpy in the URDF)", "朝哪個方向（URDF 裡它的 rpy）"),
    "dir_flipped": ("Mounted upside down", "倒裝"),
    "dir_hint": ("Put a narrow object (a bottle, a table leg) closer to the LiDAR than anything else, "
                 "1: straight ahead of the robot, press Front; 2: to the robot's left, press Left. Front "
                 "gives the yaw, Left checks the turning direction (+90° upright, −90° turned over). "
                 "Echoes closer than the minimum (its cable, a guard) are skipped.",
                 "放一個細的東西（瓶子、桌腳），比其他東西都靠近 LiDAR。1：放在機身正前方，按「前方」；"
                 "2：放在機身左邊，按「左邊」。前方算出 yaw，左邊檢查轉向（正放 +90°，倒放 −90°）。"
                 "比最小距離更近的回波（線、保護罩）不算。"),
    "dir_min": ("Skip echoes closer than", "忽略比這更近的"),
    "dir_front": ("Front", "前方"),
    "dir_left": ("Left", "左邊"),
    "dir_none": ("—", "—"),
    "dir_got": ("{a:+.1f}° (ROS), {d:.2f} m, {n} turns", "ROS {a:+.1f}°，{d:.2f} m，{n} 圈"),
    "dir_rpy": ("URDF: the LiDAR's rpy \"{rpy}\"", "URDF：LiDAR 的 rpy 改成 \"{rpy}\""),
    "dir_ok": ("turning direction OK: {d:+.0f}° (expected {e:+.0f}°)", "轉向正確：{d:+.0f}°（應該是 {e:+.0f}°）"),
    "dir_bad": ("turning direction WRONG: {d:+.0f}°, expected {e:+.0f}° (mirrored scan, or mounted the other way up)",
                "轉向不對：{d:+.0f}°，應該是 {e:+.0f}°（掃描被鏡像，或裝反了）"),
    # calibration: blocked
    "grp_blk": ("Blocked angles (ignore_array)", "遮住的角度（ignore_array）"),
    "blk_hint": ("With the LiDAR mounted and nothing else close, measure: angles where an echo closer "
                 "than the distance comes in most turns are the pillars. The driver drops those angles "
                 "(range 0) once they are in the config file.",
                 "LiDAR 裝好、旁邊沒有別的東西時量測：大部分圈都有比這個距離更近的回波的角度，"
                 "就是被機身擋住的地方。寫進設定檔後，驅動會把這些角度的距離設成 0。"),
    "blk_near": ("Closer than", "比這更近"),
    "blk_share": ("in at least", "至少佔"),
    "blk_margin": ("widen each side by", "每邊加寬"),
    "blk_secs": ("measure for", "量測"),
    "blk_run": ("Measure", "量測"),
    "blk_running": ("measuring, {s:.0f} s left …", "量測中，還有 {s:.0f} 秒 …"),
    "blk_result": ("ignore_array", "ignore_array"),
    "blk_write": ("Write to the config file", "寫進設定檔"),
    "blk_none": ("nothing blocked", "沒有被遮住的角度"),
    # dialogs, log
    "confirm": ("Confirm", "確認"),
    "q_write": ("Write to {p}:\n{c}\n\nA driver uses it from its next start.",
                "寫進 {p}：\n{c}\n\n驅動下次啟動時才會用到。"),
    "q_restart": ("Restart the LiDAR? It stops scanning and comes back in about 2 s.",
                  "重新啟動 LiDAR？它會停止掃描，約 2 秒後回來。"),
    "log_ready": ("ready", "就緒"),
    "log_connecting": ("connecting to {p} …", "連線到 {p} …"),
    "log_connected": ("connected: {m}, firmware {f}, serial {s}", "已連線：{m}，韌體 {f}，序號 {s}"),
    "log_error": ("error: {e}", "錯誤：{e}"),
    "log_busy": ("busy, try again in a moment", "忙碌中，稍後再試"),
    "log_port_busy": ("{p} is in use: another program holds it (a driver?): let it go first.",
                      "{p} 被佔用：別的程式鎖著它（驅動？），先讓它放開。"),
    "log_lost": ("connection lost: {e}", "連線中斷：{e}"),
    "log_freq": ("scan frequency on the LiDAR: {f:.2f} Hz", "LiDAR 的掃描頻率：{f:.2f} Hz"),
    "log_started": ("scanning (the motor takes about 2 s to reach speed)", "開始掃描（馬達約 2 秒到轉速）"),
    "log_stopped": ("scan stopped", "已停止掃描"),
    "log_restarted": ("LiDAR restarted", "LiDAR 已重新啟動"),
    "log_written": ("written: {p}", "已寫入：{p}"),
    "log_saved": ("saved {n} turns to {p}", "已存 {n} 圈到 {p}"),
    "log_blocked": ("blocked angles from {n} turns: {r}", "從 {n} 圈量到的遮住角度：{r}"),
    "log_no_turns": ("no turns: is it scanning?", "沒有資料：有在掃描嗎？"),
    "log_no_echo": ("no echo farther than {m:.2f} m in the last turns", "最近幾圈沒有比 {m:.2f} m 更遠的回波"),
    "log_bad_ignore": ("ignore_array: {e}", "ignore_array：{e}"),
    "log_unhandled": ("unexpected error: {e}", "未預期的錯誤：{e}"),
}


def tr(key: str, **fmt) -> str:
    pair = STRINGS.get(key)
    text = pair[LANG] if pair else key
    return text.format(**fmt) if fmt else text


# --------------------------------------------------------------------------
class Worker(QThread):
    """Runs a blocking LiDAR operation off the UI thread."""
    done = pyqtSignal(object)
    failed = pyqtSignal(str)

    def __init__(self, fn: Callable, *args, **kwargs):
        super().__init__()
        self._fn, self._args, self._kwargs = fn, args, kwargs

    def run(self):
        try:
            self.done.emit(self._fn(*self._args, **self._kwargs))
        except Exception as exc:
            self.failed.emit(str(exc))


# --------------------------------------------------------------------------
class ScanView(QWidget):
    """One turn from above: range rings, angle spokes in ROS degrees, points coloured by intensity,
    the nearest echo, and ignore_array's sectors."""
    hovered = pyqtSignal(str)
    zoomed = pyqtSignal(float)

    def __init__(self):
        super().__init__()
        self.turn: Optional[Turn] = None
        self.range_m = 3.0
        self.raw_up = False             # the LiDAR's own 0 deg up instead of ROS x
        self.ignore: List[Tuple[float, float]] = []
        self.show_ignore = True
        self.min_near = 0.05
        self.setMinimumSize(360, 360)
        self.setMouseTracking(True)

    # ROS angle (deg) -> screen angle (deg, counter-clockwise from 3 o'clock)
    def screen_angle(self, ros_deg: float) -> float:
        return ros_deg + (-90.0 if self.raw_up else 90.0)

    def geometry_(self):
        r = self.rect()
        cx, cy = r.center().x(), r.center().y()
        scale = (min(r.width(), r.height()) / 2 - 24) / self.range_m
        return cx, cy, scale

    def to_screen(self, ros_deg: float, d: float, cx, cy, scale) -> QPointF:
        a = math.radians(self.screen_angle(ros_deg))
        return QPointF(cx + d * scale * math.cos(a), cy - d * scale * math.sin(a))

    def set_turn(self, turn: Optional[Turn]):
        self.turn = turn
        self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        pal = self.palette()
        fg, grid = pal.color(QPalette.ColorRole.Text), pal.color(QPalette.ColorRole.Mid)
        p.fillRect(self.rect(), pal.color(QPalette.ColorRole.Base))
        cx, cy, scale = self.geometry_()
        rmax = self.range_m * scale
        # ignore_array sectors
        if self.show_ignore:
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QBrush(QColor(224, 49, 49, 60)))
            box = QRectF(cx - rmax, cy - rmax, 2 * rmax, 2 * rmax)
            for a1, a2 in self.ignore:
                p.drawPie(box, int(self.screen_angle(a1) * 16), int((a2 - a1) * 16))
            p.setBrush(Qt.BrushStyle.NoBrush)
        # rings, labelled between two spokes
        step = 0.25 if self.range_m <= 1.0 else 0.5 if self.range_m <= 3.0 else 1.0 if self.range_m <= 6.0 else 2.0
        k = 1
        while k * step <= self.range_m + 1e-9:
            rr = k * step * scale
            p.setPen(QPen(grid, 1, Qt.PenStyle.DotLine))
            p.drawEllipse(QPointF(cx, cy), rr, rr)
            p.setPen(grid)
            p.drawText(self.to_screen(-15, k * step, cx, cy, scale) + QPointF(2, -2), f"{k * step:g} m")
            k += 1
        # spokes every 30 deg: ROS angles, or the LiDAR's own (clockwise from its mark)
        for a in range(-150, 181, 30):
            end = self.to_screen(a, self.range_m, cx, cy, scale)
            p.setPen(QPen(grid, 1, Qt.PenStyle.DotLine))
            p.drawLine(QPointF(cx, cy), end)
            lab = self.to_screen(a, self.range_m + 12 / scale, cx, cy, scale)
            if self.raw_up:
                raw = int(round(raw_angle(a))) % 360
                text = {0: "x · 180°", 90: "y · 90°"}.get(a, "LiDAR 0°" if raw == 0 else f"{raw}°")
            else:
                text = {0: "x 0°", 90: "y 90°"}.get(a, f"{a}°")
            p.setPen(fg if a in (0, 90) or (self.raw_up and a == 180) else grid)
            w = p.fontMetrics().horizontalAdvance(text)
            p.drawText(QPointF(lab.x() - w / 2, lab.y() + 4), text)
        # the x axis, and (ROS view) the direction its angles increase in
        p.setPen(QPen(QColor("#1c7ed6"), 2))
        tip = self.to_screen(0, self.range_m * 0.18, cx, cy, scale)
        p.drawLine(QPointF(cx, cy), tip)
        if not self.raw_up:
            arc = QRectF(cx - 22, cy - 22, 44, 44)
            p.drawArc(arc, int(self.screen_angle(10) * 16), int(60 * 16))
            p.drawEllipse(self.to_screen(70, 22 / scale, cx, cy, scale), 2.5, 2.5)
        if self.turn is None or not len(self.turn):
            p.setPen(grid)
            p.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, tr("no_data"))
            return
        # points
        p.setPen(Qt.PenStyle.NoPen)
        for a, d, q in zip(self.turn.angles, self.turn.dists, self.turn.intens):
            if d <= 0 or d > self.range_m:
                continue
            p.setBrush(QColor.fromHsv(int(220 - 220 * min(q, 255) / 255), 200, 220))
            p.drawEllipse(self.to_screen(ros_angle(a), d, cx, cy, scale), 2.2, 2.2)
        near = nearest(self.turn, self.min_near)
        if near and near[1] <= self.range_m:
            pt = self.to_screen(ros_angle(near[0]), near[1], cx, cy, scale)
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.setPen(QPen(QColor("#f08c00"), 2))
            p.drawEllipse(pt, 7, 7)
            p.drawText(QPointF(pt.x() + 9, pt.y() - 9), f"{ros_angle(near[0]):+.1f}° {near[1]:.3f} m")

    def mouseMoveEvent(self, event):
        cx, cy, scale = self.geometry_()
        pos = event.position()
        dx, dy = pos.x() - cx, cy - pos.y()
        d = math.hypot(dx, dy) / scale
        ros = (math.degrees(math.atan2(dy, dx)) - (-90.0 if self.raw_up else 90.0) + 180.0) % 360.0 - 180.0
        text = tr("v_cursor", a=ros, d=d)
        if self.turn is not None:
            best, best_px = None, 12.0
            for a, dist, q in zip(self.turn.angles, self.turn.dists, self.turn.intens):
                if dist <= 0 or dist > self.range_m:
                    continue
                s = self.to_screen(ros_angle(a), dist, cx, cy, scale)
                px = math.hypot(s.x() - pos.x(), s.y() - pos.y())
                if px < best_px:
                    best, best_px = (a, dist, q), px
            if best:
                text = tr("v_hover", a=ros_angle(best[0]), r=best[0], d=best[1], q=best[2])
        self.hovered.emit(text)

    def wheelEvent(self, event):
        f = 0.85 if event.angleDelta().y() > 0 else 1 / 0.85
        self.zoomed.emit(max(0.2, min(RANGE_MAX, self.range_m * f)))


# --------------------------------------------------------------------------
class MainWindow(QMainWindow):

    def __init__(self):
        super().__init__()
        self.config = CONFIG_FILE
        self.resize(1320, 900)
        self.lidar = Tmini()
        self._info = None                       # (DeviceInfo, health) last read
        self._workers: list = []
        self._busy = False
        self._texts: List[tuple] = []          # (setter, key) for retranslate
        self._shown_turn: Optional[float] = None
        self._bytes = (time.monotonic(), 0)
        self._kbps = 0.0
        self._record_until = 0.0
        self._record_from = 0.0
        self._dir: Dict[str, Optional[float]] = {"front": None, "left": None}
        self._tick_count = 0

        root = QWidget()
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.addLayout(self._build_topbar())
        split = QSplitter(Qt.Orientation.Horizontal)
        split.addWidget(self._build_left())
        split.addWidget(self._build_tabs())
        split.setSizes([400, 920])
        outer.addWidget(split, 1)
        self.log_view = QTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumHeight(120)
        self.log_view.setFont(MONO)
        outer.addWidget(self.log_view)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(50)
        self.view.min_near = self.dir_min.value()
        self.retranslate()
        self.refresh_ports()
        self.load_config()
        self.log(tr("log_ready"))

    # ---------------- helpers ----------------
    def t(self, setter, key):
        self._texts.append((setter, key))
        return setter

    def button(self, key, slot, style=""):
        b = QPushButton()
        self.t(b.setText, key)
        b.clicked.connect(slot)
        if style:
            b.setStyleSheet(style)
        return b

    def group(self, key, layout_cls=QVBoxLayout):
        g = QGroupBox()
        self.t(g.setTitle, key)
        return g, layout_cls(g)

    def label(self, key):
        lbl = QLabel()
        self.t(lbl.setText, key)
        return lbl

    def hint(self, key):
        lbl = QLabel()
        lbl.setWordWrap(True)
        lbl.setStyleSheet("color:#868e96;")
        self.t(lbl.setText, key)
        return lbl

    def value(self):
        v = QLabel("—")
        v.setFont(MONO)
        v.setWordWrap(True)
        v.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        return v

    def log(self, message: str):
        self.log_view.append(f"[{time.strftime('%H:%M:%S')}] {message}")
        self.log_view.verticalScrollBar().setValue(self.log_view.verticalScrollBar().maximum())

    def run_async(self, fn, *args, on_done=None, **kwargs):
        if self._busy:
            self.log(tr("log_busy"))
            return
        self._busy = True
        worker = Worker(fn, *args, **kwargs)

        def done(result):
            self._busy = False          # free before on_done, which may start the next step
            if on_done:
                on_done(result)

        def failed(message):
            self._busy = False
            if "exclusively lock" in message:
                message = tr("log_port_busy", p=self.selected_port())
            self.log(tr("log_error", e=message))
            self.update_conn()
        worker.done.connect(done)
        worker.failed.connect(failed)
        worker.finished.connect(lambda: self._workers.remove(worker) if worker in self._workers else None)
        self._workers.append(worker)
        worker.start()

    def require(self) -> bool:
        if not self.lidar.is_open:
            self.log(tr("log_error", e=tr("not_connected")))
            return False
        return True

    def confirm(self, text: str) -> bool:
        return QMessageBox.question(self, tr("confirm"), text) == QMessageBox.StandardButton.Yes

    # ---------------- layout ----------------
    def _build_topbar(self):
        bar = QHBoxLayout()
        bar.addWidget(self.label("port"))
        self.port_box = QComboBox()
        self.port_box.setEditable(True)
        self.port_box.setMinimumWidth(320)
        bar.addWidget(self.port_box)
        bar.addWidget(self.button("refresh", self.refresh_ports))
        self.btn_connect = QPushButton()
        self.btn_connect.setMinimumWidth(110)
        self.btn_connect.clicked.connect(self.toggle_connect)
        bar.addWidget(self.btn_connect)
        bar.addStretch(1)
        self.lbl_conn = QLabel()
        self.lbl_conn.setFont(MONO)
        bar.addWidget(self.lbl_conn)
        self.btn_lang = QPushButton()
        self.btn_lang.setMinimumWidth(90)
        self.btn_lang.clicked.connect(self.toggle_language)
        bar.addWidget(self.btn_lang)
        return bar

    def _build_left(self):
        panel = QWidget()
        box = QVBoxLayout(panel)
        g, form = self.group("grp_dev", QFormLayout)
        self.dev: Dict[str, QLabel] = {}
        for key, title in (("model", "d_model"), ("fw", "d_fw"), ("hw", "d_hw"), ("sn", "d_sn"),
                           ("health", "d_health")):
            self.dev[key] = self.value()
            form.addRow(self.label(title), self.dev[key])
        box.addWidget(g)

        g, grid = self.group("grp_live", QGridLayout)
        self.live: Dict[str, QLabel] = {}
        rows = [("scan", "l_scan"), ("rate", "l_rate"), ("points", "l_points"), ("near", "l_near"),
                ("flags", "l_flags"), ("link", "l_link")]
        for i, (key, title) in enumerate(rows):
            grid.addWidget(self.label(title), 2 * i, 0)
            self.live[key] = self.value()
            grid.addWidget(self.live[key], 2 * i + 1, 0)
        row = QHBoxLayout()
        row.addWidget(self.button("start", self.start_scan, "background:#2f9e44;color:white;"))
        row.addWidget(self.button("stop", self.stop_scan))
        grid.addLayout(row, 2 * len(rows), 0)
        box.addWidget(g)
        box.addStretch(1)
        return panel

    def _build_tabs(self):
        self.tabs = QTabWidget()
        for build, key in ((self._build_scan, "tab_scan"), (self._build_settings, "tab_settings"),
                           (self._build_cal, "tab_cal")):
            i = self.tabs.addTab(build(), "")
            self.t(lambda text, i=i: self.tabs.setTabText(i, text), key)
        return self.tabs

    def _build_scan(self):
        page = QWidget()
        box = QVBoxLayout(page)
        row = QHBoxLayout()
        self.range_spin = QDoubleSpinBox()
        self.range_spin.setRange(0.2, RANGE_MAX)
        self.range_spin.setSingleStep(0.5)
        self.range_spin.setValue(3.0)
        self.range_spin.setSuffix(" m")
        self.t(self.range_spin.setPrefix, "v_range")
        self.range_spin.valueChanged.connect(self._range_changed)
        row.addWidget(self.range_spin)
        row.addWidget(self.label("v_frame"))
        self.frame_box = QComboBox()
        self.frame_box.addItems(["", ""])
        self.frame_box.currentIndexChanged.connect(self._frame_changed)
        row.addWidget(self.frame_box)
        self.chk_pause = QCheckBox()
        self.t(self.chk_pause.setText, "v_pause")
        row.addWidget(self.chk_pause)
        self.chk_ignore = QCheckBox()
        self.chk_ignore.setChecked(True)
        self.t(self.chk_ignore.setText, "v_blocked")
        self.chk_ignore.toggled.connect(self._ignore_toggled)
        row.addWidget(self.chk_ignore)
        row.addStretch(1)
        row.addWidget(self.button("v_save", self.save_turns))
        box.addLayout(row)
        self.view = ScanView()
        box.addWidget(self.view, 1)
        self.lbl_hover = QLabel(" ")
        self.lbl_hover.setFont(MONO)
        self.view.hovered.connect(self.lbl_hover.setText)
        self.view.zoomed.connect(self.range_spin.setValue)
        box.addWidget(self.lbl_hover)
        box.addWidget(self.hint("v_note"))
        return page

    def _build_settings(self):
        page = QWidget()
        box = QVBoxLayout(page)
        g, form = self.group("grp_freq", QFormLayout)
        self.lbl_freq = self.value()
        form.addRow(self.label("f_now"), self.lbl_freq)
        self.freq_spin = QDoubleSpinBox()
        self.freq_spin.setRange(FREQ_MIN, FREQ_MAX)
        self.freq_spin.setSingleStep(0.1)
        self.freq_spin.setDecimals(1)
        self.freq_spin.setValue(10.0)
        self.freq_spin.setSuffix(" Hz")
        form.addRow(self.label("f_target"), self.freq_spin)
        row = QHBoxLayout()
        row.addWidget(self.button("f_read", self.read_frequency))
        row.addWidget(self.button("f_set", self.set_frequency))
        row.addStretch(1)
        form.addRow(row)
        form.addRow(self.hint("f_note"))
        box.addWidget(g)

        g, form = self.group("grp_cfg", QFormLayout)
        self.lbl_cfg_path = self.value()
        row = QHBoxLayout()
        row.addWidget(self.lbl_cfg_path, 1)
        row.addWidget(self.button("c_choose", self.choose_config))
        form.addRow(self.label("c_file"), row)
        self.lbl_cfg_values = self.value()
        form.addRow(self.label("c_values"), self.lbl_cfg_values)
        row = QHBoxLayout()
        self.btn_cfg_freq = self.button("c_freq", self.write_frequency)
        row.addWidget(self.btn_cfg_freq)
        row.addWidget(self.button("c_reload", self.load_config))
        row.addStretch(1)
        form.addRow(row)
        form.addRow(self.hint("c_note"))
        box.addWidget(g)

        g, row = self.group("grp_misc", QHBoxLayout)
        row.addWidget(self.button("reread", self.read_info))
        row.addWidget(self.button("restart", self.restart))
        row.addStretch(1)
        box.addWidget(g)
        box.addStretch(1)
        return page

    def _build_cal(self):
        page = QWidget()
        box = QVBoxLayout(page)
        g, grid = self.group("grp_dir", QGridLayout)
        grid.addWidget(self.hint("dir_hint"), 0, 0, 1, 3)
        grid.addWidget(self.label("dir_min"), 1, 0)
        self.dir_min = QDoubleSpinBox()
        self.dir_min.setRange(0.05, 2.0)
        self.dir_min.setSingleStep(0.05)
        self.dir_min.setValue(0.10)
        self.dir_min.setSuffix(" m")
        self.dir_min.valueChanged.connect(lambda v: setattr(self.view, "min_near", v))
        grid.addWidget(self.dir_min, 1, 1)
        self.chk_flipped = QCheckBox()
        self.chk_flipped.setChecked(FLIPPED)
        self.t(self.chk_flipped.setText, "dir_flipped")
        self.chk_flipped.toggled.connect(lambda _on: self.update_direction())
        grid.addWidget(self.chk_flipped, 1, 2)
        self.lbl_dir: Dict[str, QLabel] = {}
        for r, key in ((2, "front"), (3, "left")):
            grid.addWidget(self.button(f"dir_{key}", lambda _c=False, k=key: self.record_direction(k)), r, 0)
            self.lbl_dir[key] = self.value()
            grid.addWidget(self.lbl_dir[key], r, 1, 1, 2)
        self.lbl_rpy = self.value()
        grid.addWidget(self.lbl_rpy, 4, 0, 1, 3)
        self.lbl_turn = self.value()
        grid.addWidget(self.lbl_turn, 5, 0, 1, 3)
        box.addWidget(g)

        g, grid = self.group("grp_blk", QGridLayout)
        grid.addWidget(self.hint("blk_hint"), 0, 0, 1, 4)
        self.blk_near = QDoubleSpinBox()
        self.blk_near.setRange(0.05, 2.0)
        self.blk_near.setSingleStep(0.05)
        self.blk_near.setValue(0.20)
        self.blk_near.setSuffix(" m")
        self.blk_share = QSpinBox()
        self.blk_share.setRange(10, 100)
        self.blk_share.setValue(80)
        self.blk_share.setSuffix(" %")
        self.blk_margin = QDoubleSpinBox()
        self.blk_margin.setRange(0.0, 10.0)
        self.blk_margin.setSingleStep(0.5)
        self.blk_margin.setValue(1.0)
        self.blk_margin.setSuffix(" °")
        self.blk_secs = QSpinBox()
        self.blk_secs.setRange(1, 20)       # Tmini.HISTORY keeps 30 s at 10 Hz
        self.blk_secs.setValue(5)
        self.blk_secs.setSuffix(" s")
        for col, (key, w) in enumerate((("blk_near", self.blk_near), ("blk_share", self.blk_share),
                                        ("blk_margin", self.blk_margin), ("blk_secs", self.blk_secs))):
            grid.addWidget(self.label(key), 1, col)
            grid.addWidget(w, 2, col)
        row = QHBoxLayout()
        row.addWidget(self.button("blk_run", self.measure_blocked))
        self.lbl_blk = QLabel()
        row.addWidget(self.lbl_blk, 1)
        grid.addLayout(row, 3, 0, 1, 4)
        grid.addWidget(self.label("blk_result"), 4, 0)
        self.ignore_edit = QLineEdit()
        self.ignore_edit.setFont(MONO)
        self.ignore_edit.textChanged.connect(self._ignore_edited)
        grid.addWidget(self.ignore_edit, 4, 1, 1, 3)
        self.btn_cfg_ignore = self.button("blk_write", self.write_ignore)
        grid.addWidget(self.btn_cfg_ignore, 5, 0)
        grid.addWidget(self.hint("c_note"), 5, 1, 1, 3)
        box.addWidget(g)
        box.addStretch(1)
        return page

    # ---------------- language ----------------
    def toggle_language(self):
        global LANG
        LANG = ZH if LANG == EN else EN
        self.retranslate()

    def retranslate(self):
        self.setWindowTitle(tr("app_title"))
        for setter, key in self._texts:
            setter(tr(key))
        self.btn_lang.setText(tr("lang_btn"))
        self.frame_box.setItemText(0, tr("v_ros"))
        self.frame_box.setItemText(1, tr("v_raw"))
        self.update_conn()
        self.load_config()
        self.update_direction()
        if self._info:
            self._show_info(*self._info)
        self.view.update()

    # ---------------- connection ----------------
    def refresh_ports(self):
        current = self.port_box.currentText()
        self.port_box.clear()
        for p in find_ports():
            real = os.path.realpath(p)
            self.port_box.addItem(p if real == p else f"{p}  ({os.path.basename(real)})", p)
        if current:
            i = self.port_box.findText(current)
            if i >= 0:
                self.port_box.setCurrentIndex(i)

    def selected_port(self) -> str:
        i = self.port_box.currentIndex()
        if i >= 0 and self.port_box.itemText(i) == self.port_box.currentText():
            return self.port_box.itemData(i)
        return self.port_box.currentText().split()[0] if self.port_box.currentText() else ""

    def toggle_connect(self):
        if self.lidar.is_open:
            self.run_async(self.lidar.close, on_done=lambda _r: (self.log(tr("disconnect")), self.update_conn()))
            return
        port = self.selected_port()
        if not port:
            return
        self.log(tr("log_connecting", p=port))

        def task():
            self.lidar.open(port)
            info = self.lidar.info()
            health = self.lidar.health()
            freq = self.lidar.frequency()
            self.lidar.start()
            return info, health, freq
        self.run_async(task, on_done=self._connected)

    def _connected(self, result):
        info, health, freq = result
        self._show_info(info, health)
        self._show_frequency(freq)
        self.log(tr("log_connected", m=info.model_name, f=info.firmware, s=info.serial))
        self.log(tr("log_started"))
        self.update_conn()

    def _show_info(self, info, health):
        self._info = (info, health)
        self.dev["model"].setText(f"{info.model_name} ({info.model})")
        self.dev["fw"].setText(info.firmware)
        self.dev["hw"].setText(str(info.hardware))
        self.dev["sn"].setText(info.serial)
        status, error = health
        self.dev["health"].setText(tr("health_fmt", s=HEALTH.get(status, status), e=error))
        self.dev["health"].setStyleSheet("" if status == 0 else "color:#e03131;")

    def update_conn(self):
        self.btn_connect.setText(tr("disconnect") if self.lidar.is_open else tr("connect"))
        if self.lidar.is_open:
            self.lbl_conn.setText(tr("connected", port=self.lidar.port,
                                     name=port_name(self.lidar.port) or tr("unnamed")))
        else:
            self.lbl_conn.setText(tr("not_connected"))

    # ---------------- scanning ----------------
    def start_scan(self):
        if self.require():
            self.run_async(self.lidar.start, on_done=lambda _r: self.log(tr("log_started")))

    def stop_scan(self):
        if self.require():
            self.run_async(self.lidar.stop, on_done=lambda _r: self.log(tr("log_stopped")))

    def read_info(self):
        if self.require():
            self.run_async(lambda: (self.lidar.info(), self.lidar.health()),
                           on_done=lambda r: self._show_info(*r))

    def restart(self):
        if self.require() and self.confirm(tr("q_restart")):
            def task():
                self.lidar.restart()
                return self.lidar.info(), self.lidar.health()

            def done(r):
                self._show_info(*r)
                self.log(tr("log_restarted"))
            self.run_async(task, on_done=done)

    def save_turns(self):
        turns = list(self.lidar.turns)[-20:]
        if not turns:
            self.log(tr("log_no_turns"))
            return
        path, _ = QFileDialog.getSaveFileName(self, tr("v_save"), f"tmini_{time.strftime('%Y%m%d_%H%M%S')}.json",
                                              "JSON (*.json)")
        if not path:
            return
        data = {"port": self.lidar.port, "lidar": port_name(self.lidar.port), "saved": time.time(),
                "angles": "raw: the LiDAR's own, deg; ros = 180 - raw", "turns": [
                    {"t": t.t, "freq": t.freq, "raw_deg": [round(a, 3) for a in t.angles],
                     "dist_m": t.dists, "intensity": t.intens, "flag": t.flags} for t in turns]}
        with open(path, "w", encoding="utf-8") as fh:
            json.dump(data, fh)
        self.log(tr("log_saved", n=len(turns), p=path))

    # ---------------- scan view ----------------
    def _range_changed(self, v):
        self.view.range_m = v
        self.view.update()

    def _frame_changed(self, i):
        self.view.raw_up = i == 1
        self.view.update()

    def _ignore_toggled(self, on):
        self.view.show_ignore = on
        self.view.update()

    def _ignore_edited(self, text):
        try:
            self.view.ignore = parse_ignore(text)
            self.ignore_edit.setStyleSheet("")
        except ValueError:
            self.ignore_edit.setStyleSheet("color:#e03131;")
        self.view.update()

    # ---------------- frequency and config ----------------
    def _show_frequency(self, f):
        self.lbl_freq.setText(f"{f:.2f} Hz")
        self.freq_spin.setValue(round(f, 1))
        self.log(tr("log_freq", f=f))

    def read_frequency(self):
        if self.require():
            self.run_async(self.lidar.frequency, on_done=self._show_frequency)

    def set_frequency(self):
        if self.require():
            self.run_async(self.lidar.set_frequency, self.freq_spin.value(), on_done=self._show_frequency)

    def config_file(self) -> str:
        return self.config

    def choose_config(self):
        path, _ = QFileDialog.getOpenFileName(self, tr("c_choose"), os.path.dirname(self.config),
                                              "YAML (*.yaml *.yml)")
        if path:
            self.config = path
            self.ignore_edit.clear()
            self.load_config()

    def load_config(self):
        path = self.config_file()
        ok = os.path.isfile(path)
        self.lbl_cfg_path.setText(path if ok else tr("c_missing", p=path))
        self.btn_cfg_freq.setEnabled(ok)
        self.btn_cfg_ignore.setEnabled(ok)
        if not ok:
            self.lbl_cfg_values.setText("—")
            return
        cfg = read_config(path)
        self.lbl_cfg_values.setText(f"frequency {cfg.get('frequency', '—')}\n"
                                    f"ignore_array \"{cfg.get('ignore_array', '')}\"")
        if not self.ignore_edit.text():
            self.ignore_edit.setText(cfg.get("ignore_array", ""))

    def _write(self, **values):
        path = self.config_file()
        cfg = read_config(path)
        change = "\n".join(f"{k}: {cfg.get(k, '—')} → {v}" for k, v in values.items())
        if not self.confirm(tr("q_write", p=path, c=change)):
            return
        try:
            write_config(path, frequency=values.get("frequency"), ignore=values.get("ignore_array"))
            self.log(tr("log_written", p=path) + "  " + change.replace("\n", "; "))
        except Exception as e:
            self.log(tr("log_error", e=e))
        self.load_config()

    def write_frequency(self):
        self._write(frequency=round(self.freq_spin.value(), 1))

    def write_ignore(self):
        text = self.ignore_edit.text().strip()
        try:
            parse_ignore(text)
        except ValueError as e:
            self.log(tr("log_bad_ignore", e=e))
            return
        self._write(ignore_array=text)

    # ---------------- calibration ----------------
    def record_direction(self, key):
        turns = list(self.lidar.turns)[-10:]
        if not turns or not self.lidar.scanning:
            self.log(tr("log_no_turns"))
            return
        hits = [nearest(t, self.dir_min.value()) for t in turns]
        hits = [h for h in hits if h]
        if not hits:
            self.log(tr("log_no_echo", m=self.dir_min.value()))
            return
        angle = circular_mean([ros_angle(a) for a, _ in hits])
        dist = sorted(d for _, d in hits)[len(hits) // 2]
        self._dir[key] = angle
        self.lbl_dir[key].setText(tr("dir_got", a=angle, d=dist, n=len(hits)))
        self.update_direction()

    def update_direction(self):
        flipped = self.chk_flipped.isChecked()
        front, left = self._dir["front"], self._dir["left"]
        for key in ("front", "left"):
            if self._dir[key] is None:
                self.lbl_dir[key].setText(tr("dir_none"))
        self.lbl_rpy.setText(tr("dir_rpy", rpy=mount_rpy(flipped, front))
                             if front is not None else "")
        if front is not None and left is not None:
            diff, expected, ok = turn_check(flipped, front, left)
            self.lbl_turn.setText(tr("dir_ok" if ok else "dir_bad", d=diff, e=expected))
            self.lbl_turn.setStyleSheet("color:#2f9e44;" if ok else "color:#e03131;")
        else:
            self.lbl_turn.setText("")

    def measure_blocked(self):
        if not self.require():
            return
        if not self.lidar.scanning:
            self.log(tr("log_no_turns"))
            return
        self._record_from = time.monotonic()
        self._record_until = self._record_from + self.blk_secs.value()

    def _finish_blocked(self):
        self._record_until = 0.0
        turns = [t for t in list(self.lidar.turns) if t.t >= self._record_from]
        if not turns:
            self.lbl_blk.setText("")
            self.log(tr("log_no_turns"))
            return
        ranges = blocked_ranges(turns, near=self.blk_near.value(), share=self.blk_share.value() / 100.0,
                                margin=self.blk_margin.value())
        text = ignore_string(ranges)
        self.ignore_edit.setText(text)
        self.lbl_blk.setText(text or tr("blk_none"))
        self.log(tr("log_blocked", n=len(turns), r=text or tr("blk_none")))

    # ---------------- periodic ----------------
    def _tick(self):
        lidar = self.lidar
        if lidar.reader_error:
            self.log(tr("log_lost", e=lidar.reader_error))
            lidar.close()
            self.update_conn()
        turn = lidar.turns[-1] if lidar.turns else None
        if turn is not None and turn.t != self._shown_turn and not self.chk_pause.isChecked():
            self._shown_turn = turn.t
            self.view.set_turn(turn)
        if self._record_until:
            left = self._record_until - time.monotonic()
            if left <= 0:
                self._finish_blocked()
            else:
                self.lbl_blk.setText(tr("blk_running", s=left))
        if self._tick_count % 5 == 0:
            self._update_live(turn)
        self._tick_count += 1

    def _update_live(self, turn):
        lidar = self.lidar
        now = time.monotonic()
        t0, b0 = self._bytes
        if now - t0 >= 1.0:
            self._kbps = (lidar.bytes_in - b0) / (now - t0) / 1000.0
            self._bytes = (now, lidar.bytes_in)
        if not lidar.is_open:
            for v in self.live.values():
                v.setText("—")
            return
        fresh = turn is not None and now - turn.t < 1.0
        self.live["scan"].setText(tr("yes") if lidar.scanning else tr("no"))
        self.live["rate"].setText(tr("rate_fmt", host=lidar.rate(), rep=turn.freq) if fresh else tr("no_data"))
        if fresh:
            self.live["points"].setText(tr("points_fmt", n=len(turn), v=turn.valid))
            near = nearest(turn, self.dir_min.value())
            self.live["near"].setText(tr("near_fmt", d=near[1], a=ros_angle(near[0]), r=near[0]) if near else "—")
            self.live["flags"].setText(tr("flags_fmt", g=turn.flags.count(FLAG_GLASS), s=turn.flags.count(FLAG_SUN)))
        else:
            for key in ("points", "near", "flags"):
                self.live[key].setText("—")
        self.live["link"].setText(tr("link_fmt", kb=self._kbps, e=lidar.parser.checksum_errors,
                                     p=lidar.parser.packets))

    def closeEvent(self, event):
        try:
            self.lidar.close()
        except Exception:
            pass
        event.accept()


def main():
    global LANG
    ap = argparse.ArgumentParser(description="T-mini Plus LiDAR console")
    ap.add_argument("--lang", choices=["en", "zh"], default="en", help="startup language (default: en)")
    ap.add_argument("--port", default="", help="connect to this port at start (e.g. /dev/ttyUSB0)")
    ap.add_argument("--config", default=CONFIG, help=f"the settings file to write (default {CONFIG})")
    ap.add_argument("--flipped", action="store_true", help="the LiDAR is mounted upside down")
    args, qt_args = ap.parse_known_args()
    global FLIPPED, CONFIG_FILE
    LANG = ZH if args.lang == "zh" else EN
    FLIPPED, CONFIG_FILE = args.flipped, os.path.abspath(args.config)

    app = QApplication([sys.argv[0]] + qt_args)
    window = MainWindow()

    def on_unhandled(exc_type, exc, tb):
        traceback.print_exception(exc_type, exc, tb)
        try:
            window.log(tr("log_unhandled", e=f"{exc_type.__name__}: {exc}"))
        except Exception:
            pass
    sys.excepthook = on_unhandled
    if args.port:
        window.port_box.setEditText(args.port)
        QTimer.singleShot(0, window.toggle_connect)
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
