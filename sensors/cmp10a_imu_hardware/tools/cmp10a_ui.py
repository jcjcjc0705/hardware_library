#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CMP10A IMU console: a PyQt6 window for cmp10a.py, laid out like damiao_hardware's dm_motor_ui.py.

    python3 cmp10a_ui.py            # English (default)
    python3 cmp10a_ui.py --lang zh  # 繁體中文

Live data and plots, the module's settings (read, write to RAM, save to flash), every register,
accelerometer level calibration, heading reset, a still measurement saved as JSON, and factory reset.
Writes take effect at once but are lost at power-off until "Save to flash".

The port is opened exclusively: with the ros2_control driver running, first
    ros2 control set_hardware_component_state <its component> unconfigured
and afterwards set it back to active. The live state is also written to a telemetry file
(CMP10A_TELEMETRY, default /tmp/cmp10a_ui_telemetry.json) for other programs, since nothing else
can open the port while this window has it.
"""

from __future__ import annotations

import argparse
import collections
import json
import math
import os
import sys
import tempfile
import time
import traceback
from typing import Callable, Dict, List, Optional

try:
    from PyQt6.QtCore import QPointF, Qt, QThread, QTimer, pyqtSignal
    from PyQt6.QtGui import QColor, QFont, QPainter, QPalette, QPen, QPolygonF
    from PyQt6.QtWidgets import (
        QApplication, QCheckBox, QComboBox, QFileDialog, QFormLayout, QGridLayout, QGroupBox,
        QHBoxLayout, QHeaderView, QLabel, QMainWindow, QMessageBox, QPushButton, QSpinBox,
        QSplitter, QTableWidget, QTableWidgetItem, QTabWidget, QTextEdit, QVBoxLayout, QWidget,
    )
except ImportError as exc:  # pragma: no cover
    raise SystemExit(
        "PyQt6 not installed. Run `pip install PyQt6` or `sudo apt install python3-pyqt6`.\n"
        "On Ubuntu you may also need: sudo apt install libxcb-cursor0") from exc

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cmp10a import (  # noqa: E402
    ALGORITHMS, BANDWIDTHS, BAUD_CODES, BAUDS, CAL_ACCEL, CAL_HEADING, G, OFFSETS, ORIENTS, PACKETS,
    RATES, REG, REG_AXIS6, REG_BANDWIDTH, REG_BAUD, REG_GYROCALITHR, REG_GYROCALTIME, REG_LEDOFF,
    REG_ORIENT, REG_RRATE, REG_RSW, REG_WZSTATIC, REG_WZTIME, REGISTERS, RECOMMENDED, Cmp10a,
    ImuError, find_ports, tilt_deg,
)

MONO = QFont("monospace")
TELEMETRY_PATH = os.environ.get(
    "CMP10A_TELEMETRY", os.path.join(tempfile.gettempdir(), "cmp10a_ui_telemetry.json"))
TELEMETRY_HISTORY = 100     # last 100 entries (5 Hz -> 20 s)

EN, ZH = 0, 1
LANG = EN

STRINGS: Dict[str, tuple] = {
    "app_title": ("CMP10A IMU Console", "CMP10A IMU 控制台"),
    "port": ("Port", "序列埠"),
    "baud": ("Baud", "速率"),
    "auto": ("auto", "自動"),
    "refresh": ("Refresh", "重新整理"),
    "connect": ("Connect", "連線"),
    "disconnect": ("Disconnect", "斷線"),
    "lang_btn": ("中文", "English"),
    "not_connected": ("not connected", "未連線"),
    "connected": ("{port} · {baud} baud", "{port} · {baud} baud"),
    # live
    "grp_live": ("Live", "即時資料"),
    "l_acc": ("Acceleration (m/s²)", "加速度 (m/s²)"),
    "l_gyro": ("Angular velocity (°/s)", "角速度 (°/s)"),
    "l_angle": ("Angle (°)", "角度 (°)"),
    "l_quat": ("Quaternion", "四元數"),
    "l_temp": ("Temperature (°C)", "溫度 (°C)"),
    "l_rates": ("Rates", "頻率"),
    "l_age": ("Data", "資料"),
    "age": ("{ms:.0f} ms ago · {e} bad checksums", "{ms:.0f} ms 前 · 校驗錯誤 {e}"),
    "no_data": ("no data", "無資料"),
    "grp_stats": ("Statistics", "統計"),
    "stats_window": ("last ", "最近 "),
    "s_acc": ("Acceleration mean / std", "加速度 平均 / 標準差"),
    "s_gyro": ("Angular velocity mean / std", "角速度 平均 / 標準差"),
    "s_g": ("|a|, tilt from +z", "|a|、與 +z 的夾角"),
    "still_zero": ("gyro reads exactly 0 (the module judged it still)", "陀螺儀輸出剛好 0（模組判定靜止）"),
    "moving": ("gyro live", "陀螺儀有輸出"),
    # tabs
    "tab_plots": ("Plots", "曲線"),
    "tab_settings": ("Settings", "設定"),
    "tab_regs": ("Registers", "參數表"),
    "tab_cal": ("Calibration", "校正"),
    "p_window": ("window ", "顯示 "),
    "p_pause": ("Pause", "暫停"),
    "p_detrend": ("Remove the mean (see the noise)", "去掉平均（看雜訊）"),
    "c_acc": ("Acceleration (m/s²)", "加速度 (m/s²)"),
    "c_gyro": ("Angular velocity (°/s)", "角速度 (°/s)"),
    "c_angle": ("Angle (°)", "角度 (°)"),
    # settings
    "grp_set": ("Module settings", "模組設定"),
    "f_rate": ("Output rate", "輸出頻率"),
    "f_baud": ("Baud rate", "序列埠速率"),
    "f_bw": ("Internal bandwidth", "內部頻寬"),
    "f_algo": ("Algorithm", "融合演算法"),
    "f_orient": ("Mounting", "安裝方向"),
    "f_led": ("LED off", "LED 關"),
    "f_gthr": ("Gyro still threshold (GYROCALITHR)", "陀螺儀靜止門檻（GYROCALITHR）"),
    "f_gtime": ("Gyro still time, ms (GYROCALTIME)", "陀螺儀靜止判定時間 ms（GYROCALTIME）"),
    "f_wztime": ("z rate zeroing time, ms (WZTIME, inferred)", "z 軸歸零判定時間 ms（WZTIME，推測）"),
    "f_wzstatic": ("z rate zeroing threshold (WZSTATIC, inferred)", "z 軸歸零門檻（WZSTATIC，推測）"),
    "grp_packets": ("Output packets", "輸出封包"),
    "bw_note": ("{n} packet types × {hz} Hz: {need:,} bps of {have:,}",
                "{n} 種封包 × {hz} Hz：需要 {need:,} bps，可用 {have:,}"),
    "bw_over": ("  TOO MUCH: raise the baud rate or send less", "  太多：提高速率或減少封包"),
    "read_settings": ("Read", "讀取"),
    "recommended": ("Recommended", "建議值"),
    "write": ("Write (RAM)", "寫入（RAM）"),
    "save_flash": ("Save to flash", "存入 flash"),
    "state_same": ("as read from the module", "跟模組讀到的一樣"),
    "state_edited": ("edited, not written", "改了，還沒寫入"),
    "state_unsaved": ("written to RAM, not saved: lost at power-off", "已寫入 RAM，還沒存入 flash：斷電會恢復"),
    "state_unread": ("not read yet", "還沒讀取"),
    # registers
    "read_all": ("Read all", "讀取全部"),
    "write_edited": ("Write edited", "寫入修改的"),
    "col_addr": ("Addr", "位址"), "col_name": ("Name", "名稱"), "col_rw": ("R/W", "讀寫"),
    "col_value": ("Value", "數值"), "col_meaning": ("Meaning", "意義"), "col_desc": ("Description", "說明"),
    "reg_note": ("Edit Value (decimal, or 0x.. hex) in the RW rows, then Write edited. Writes go to RAM; "
                 "Save to flash keeps them.",
                 "在 RW 的列修改數值（十進位或 0x 開頭的十六進位），再按「寫入修改的」。寫入的是 RAM，"
                 "要「存入 flash」才會保留。"),
    # calibration
    "grp_acc": ("Accelerometer level calibration", "加速度計水平校正"),
    "acc_hint": ("Put the module (or the robot) level and still. Afterwards roll and pitch read 0 and "
                 "the acceleration about (0, 0, +9.81). Needed again after switching the algorithm.",
                 "把模組（或機器人）放水平、不要動。校正後 roll、pitch 是 0，加速度約 (0, 0, +9.81)。"
                 "換演算法之後要重做。"),
    "acc_start": ("Calibrate", "開始校正"),
    "grp_heading": ("Heading reset (6-axis)", "航向歸零（六軸）"),
    "heading_hint": ("Sets the current yaw as 0. RAM only: with 6-axis the yaw starts at 0 at every "
                     "power-on anyway.",
                     "把現在的 yaw 設成 0。只在 RAM：六軸每次上電 yaw 本來就從 0 開始。"),
    "heading_start": ("Reset heading", "航向歸零"),
    "grp_still": ("Still measurement", "靜止量測"),
    "still_hint": ("Leave the module still; mean, noise and rate of every channel. Save as JSON for the "
                   "simulator's IMU model.",
                   "模組放著不動；量每個通道的平均、雜訊和頻率。可存成 JSON 給模擬的 IMU 模型用。"),
    "still_seconds": ("seconds ", "秒數 "),
    "still_start": ("Measure", "開始量測"),
    "still_save": ("Save JSON", "存成 JSON"),
    "still_running": ("measuring, {s:.0f} s left ...", "量測中，還有 {s:.0f} 秒 ..."),
    "grp_offsets": ("Offset registers", "偏移暫存器"),
    "offsets_read": ("Read", "讀取"),
    "grp_reset": ("Factory reset", "恢復原廠設定"),
    "reset_hint": ("Every register back to the factory's: 9600 baud, 10 Hz, 9-axis, no quaternion. "
                   "Write the recommended settings again afterwards.",
                   "所有暫存器回到出廠值：9600 baud、10 Hz、九軸、沒有四元數。之後要重新寫入建議值。"),
    "reset_start": ("Factory reset", "恢復原廠設定"),
    # dialogs
    "dlg_write_title": ("Write to the module", "寫入模組"),
    "dlg_write": ("Write {n} change(s) to the module's RAM?\n\n{s}\n\nThey take effect at once; "
                  "Save to flash keeps them after power-off.",
                  "把 {n} 項修改寫入模組的 RAM？\n\n{s}\n\n立刻生效；要「存入 flash」斷電後才會保留。"),
    "dlg_flash_title": ("Save to flash", "存入 flash"),
    "dlg_flash": ("Store the module's current settings in flash, so they stay after power-off?",
                  "把模組目前的設定存進 flash，斷電後也保留？"),
    "dlg_bw_title": ("Too much data", "資料量太大"),
    "dlg_bw": ("{need:,} bps of packets needs more than 80 % of {have:,} baud. Raise the baud rate or "
               "send fewer packets.", "封包需要 {need:,} bps，超過 {have:,} baud 的 80%。請提高速率或減少封包。"),
    "dlg_none_title": ("No output", "沒有輸出"),
    "dlg_none": ("Select at least one packet.", "至少選一種封包。"),
    "dlg_level_title": ("Not level or not still", "不水平或在動"),
    "dlg_level": ("Tilt {t:.1f}° and acceleration noise {s:.3f} m/s². The calibration makes the "
                  "current attitude read as level. Continue?",
                  "傾斜 {t:.1f}°，加速度雜訊 {s:.3f} m/s²。校正會把現在的姿態當成水平。繼續？"),
    "dlg_acc_save_title": ("Calibration done", "校正完成"),
    "dlg_acc_save": ("Accelerometer offsets {a} → {b}.\n\nSave to flash now? (No keeps them until "
                     "power-off.)", "加速度計偏移 {a} → {b}。\n\n現在存入 flash？（選否：斷電前有效）"),
    "dlg_reset_title": ("Factory reset", "恢復原廠設定"),
    "dlg_reset": ("Restore every register to the factory's, including 9600 baud and 10 Hz?",
                  "所有暫存器恢復出廠值，包括 9600 baud 和 10 Hz？"),
    "dlg_reset2": ("Really? Calibrations and the settings written are lost.",
                   "確定嗎？校正結果和寫入的設定都會不見。"),
    "dlg_read_first": ("Read first", "請先讀取"),
    # log
    "log_ready": ("Ready. Choose the port and Connect.", "就緒。選好序列埠後按連線。"),
    "log_connecting": ("connecting to {p} ...", "連線到 {p} ..."),
    "log_connected": ("connected: {p} at {b} baud", "已連線：{p}，{b} baud"),
    "log_lost": ("lost the port: {e}", "序列埠斷了：{e}"),
    "log_error": ("error: {e}", "錯誤：{e}"),
    "log_busy": ("busy, try again in a moment", "忙碌中，請稍後再試"),
    "log_read": ("read {n} registers", "讀了 {n} 個暫存器"),
    "log_no_change": ("nothing changed", "沒有修改"),
    "log_wrote": ("wrote {r} {n} = {v} ({m})", "寫入 {r} {n} = {v}（{m}）"),
    "log_baud": ("baud rate {b}: the port follows", "速率改成 {b}，序列埠跟著切換"),
    "log_saved": ("saved to flash", "已存入 flash"),
    "log_acc_done": ("accelerometer calibrated: offsets {a} → {b}", "加速度計校正完成：偏移 {a} → {b}"),
    "log_heading": ("heading reset", "航向已歸零"),
    "log_still": ("still measurement: {n} acceleration samples in {s:.0f} s", "靜止量測：{s:.0f} 秒 {n} 筆加速度"),
    "log_still_saved": ("saved {p}", "已存到 {p}"),
    "log_reset": ("factory reset done; now {b} baud", "已恢復原廠設定；現在 {b} baud"),
    "log_unhandled": ("unexpected error: {e}", "未預期的錯誤：{e}"),
    "log_bad_value": ("{n}: '{v}' is not a number in range", "{n}：「{v}」不是範圍內的數字"),
    "ro": ("read only", "唯讀"),
}

PACKET_ZH = {0x50: "時間", 0x51: "加速度", 0x52: "角速度", 0x53: "角度", 0x54: "磁場", 0x55: "端口狀態",
             0x56: "氣壓高度", 0x57: "GPS", 0x58: "地速", 0x59: "四元數", 0x5A: "GPS 精度"}
CHOICES_ZH = {"horizontal": "水平", "vertical": "垂直", "9-axis": "九軸", "6-axis": "六軸"}
SETTING_REGS = [REG_RSW, REG_RRATE, REG_BAUD, REG_BANDWIDTH, REG_AXIS6, REG_ORIENT, REG_LEDOFF,
                REG_GYROCALITHR, REG_GYROCALTIME, REG_WZTIME, REG_WZSTATIC]


def tr(key: str, **fmt) -> str:
    pair = STRINGS.get(key)
    text = pair[LANG] if pair else key
    return text.format(**fmt) if fmt else text


def packet_name(kind: int) -> str:
    return PACKET_ZH.get(kind, "?") if LANG == ZH else PACKETS.get(kind, "?")


def choice(text: str) -> str:
    return CHOICES_ZH.get(text, text) if LANG == ZH else text


def reg_desc(addr: int) -> str:
    r = REG[addr]
    return r.zh if LANG == ZH else r.en


def fmt3(values, digits=3) -> str:
    return "  ".join(f"{v:+.{digits}f}" for v in values)


# --------------------------------------------------------------------------
class Worker(QThread):
    """Runs a blocking IMU operation off the UI thread."""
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
class StripChart(QWidget):
    """The last N seconds of a few channels, auto-scaled."""
    COLORS = ["#e03131", "#2f9e44", "#1c7ed6", "#f08c00"]

    def __init__(self, labels: List[str], min_span: float):
        super().__init__()
        self.labels, self.min_span = labels, min_span
        self.title = ""
        self.data: list = []
        self.seconds = 10.0
        self.detrend = False
        self.setMinimumHeight(150)

    def set_data(self, data, seconds, detrend=False):
        self.data, self.seconds, self.detrend = data, seconds, detrend
        self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        pal = self.palette()
        fg, grid = pal.color(QPalette.ColorRole.Text), pal.color(QPalette.ColorRole.Mid)
        p.fillRect(self.rect(), pal.color(QPalette.ColorRole.Base))
        r = self.rect().adjusted(64, 30, -12, -20)
        p.setPen(fg)
        p.drawText(8, 16, self.title + ("  (− mean)" if self.detrend else ""))
        x = self.rect().right() - 12
        for i in reversed(range(len(self.labels))):
            w = p.fontMetrics().horizontalAdvance(self.labels[i]) + 10
            x -= w
            p.setPen(QColor(self.COLORS[i]))
            p.drawText(x, 16, self.labels[i])
        if len(self.data) < 2:
            p.setPen(grid)
            p.drawText(r, Qt.AlignmentFlag.AlignCenter, tr("no_data"))
            return
        t_end = self.data[-1][0]
        t0 = t_end - self.seconds
        data = [s for s in self.data if s[0] >= t0]
        step = max(1, len(data) // max(1, r.width()))
        data = data[::step]
        n = len(self.labels)
        if self.detrend:
            means = [sum(v[i] for _, v in data) / len(data) for i in range(n)]
            data = [(t, [v[i] - means[i] for i in range(n)]) for t, v in data]
        lo = min(min(v[:n]) for _, v in data)
        hi = max(max(v[:n]) for _, v in data)
        if hi - lo < self.min_span:
            mid = (hi + lo) / 2
            lo, hi = mid - self.min_span / 2, mid + self.min_span / 2
        pad = (hi - lo) * 0.08
        lo, hi = lo - pad, hi + pad
        for k in range(5):
            v = lo + (hi - lo) * k / 4
            y = r.bottom() - (v - lo) / (hi - lo) * r.height()
            p.setPen(QPen(grid, 1, Qt.PenStyle.DotLine))
            p.drawLine(r.left(), int(y), r.right(), int(y))
            p.setPen(fg)
            p.drawText(4, int(y) + 4, f"{v:+.3g}")
        p.setPen(QPen(grid))
        p.drawRect(r)
        p.setPen(fg)
        p.drawText(r.left(), self.rect().bottom() - 4, f"-{self.seconds:.0f} s")
        p.drawText(r.right() - 10, self.rect().bottom() - 4, "0")
        for i in range(n):
            poly = QPolygonF([QPointF(r.left() + (t - t0) / self.seconds * r.width(),
                                      r.bottom() - (v[i] - lo) / (hi - lo) * r.height())
                              for t, v in data])
            p.setPen(QPen(QColor(self.COLORS[i]), 1.3))
            p.drawPolyline(poly)


# --------------------------------------------------------------------------
class MainWindow(QMainWindow):

    def __init__(self):
        super().__init__()
        self.resize(1280, 860)
        self.imu = Cmp10a()
        self._workers: list = []
        self._busy = False
        self._texts: List[tuple] = []          # (setter, key) for retranslate
        self._settings_base: Dict[int, int] = {}
        self._regs_base: Dict[int, Optional[int]] = {}
        self._unsaved = False
        self._loading = False
        self._still: Optional[dict] = None
        self._still_end = 0.0
        self._telemetry = collections.deque(maxlen=TELEMETRY_HISTORY)
        self._tick_count = 0

        root = QWidget()
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.addLayout(self._build_topbar())
        split = QSplitter(Qt.Orientation.Horizontal)
        split.addWidget(self._build_left())
        split.addWidget(self._build_tabs())
        split.setSizes([400, 880])
        outer.addWidget(split, 1)
        self.log_view = QTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumHeight(120)
        self.log_view.setFont(MONO)
        outer.addWidget(self.log_view)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(50)
        self.retranslate()
        self.refresh_ports()
        self.log(tr("log_ready"))
        self.log(f"telemetry -> {TELEMETRY_PATH}")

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

    def hint(self, key):
        lbl = QLabel()
        lbl.setWordWrap(True)
        lbl.setStyleSheet("color:#868e96;")
        self.t(lbl.setText, key)
        return lbl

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
            self.log(tr("log_error", e=message))
        worker.done.connect(done)
        worker.failed.connect(failed)
        worker.finished.connect(lambda: self._workers.remove(worker) if worker in self._workers else None)
        self._workers.append(worker)
        worker.start()

    def require(self) -> bool:
        if not self.imu.is_open:
            self.log(tr("log_error", e=tr("not_connected")))
            return False
        return True

    # ---------------- layout ----------------
    def _build_topbar(self):
        bar = QHBoxLayout()
        lbl = QLabel()
        self.t(lbl.setText, "port")
        bar.addWidget(lbl)
        self.port_box = QComboBox()
        self.port_box.setEditable(True)
        self.port_box.setMinimumWidth(320)
        bar.addWidget(self.port_box)
        bar.addWidget(self.button("refresh", self.refresh_ports))
        lbl = QLabel()
        self.t(lbl.setText, "baud")
        bar.addWidget(lbl)
        self.baud_box = QComboBox()
        self.baud_box.addItem("", 0)
        for b in BAUDS:
            self.baud_box.addItem(str(b), b)
        bar.addWidget(self.baud_box)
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
        g, grid = self.group("grp_live", QGridLayout)
        self.live: Dict[str, QLabel] = {}
        rows = [("acc", "l_acc"), ("gyro", "l_gyro"), ("angle", "l_angle"), ("quat", "l_quat"),
                ("temp", "l_temp"), ("rates", "l_rates"), ("age", "l_age")]
        for i, (key, title) in enumerate(rows):
            t = QLabel()
            self.t(t.setText, title)
            grid.addWidget(t, 2 * i, 0)
            v = QLabel("—")
            v.setFont(MONO)
            v.setWordWrap(True)
            grid.addWidget(v, 2 * i + 1, 0)
            self.live[key] = v
        box.addWidget(g)

        g, grid = self.group("grp_stats", QGridLayout)
        self.stats_spin = QSpinBox()
        self.stats_spin.setRange(1, 30)
        self.stats_spin.setValue(5)
        self.stats_spin.setSuffix(" s")
        self.t(self.stats_spin.setPrefix, "stats_window")
        grid.addWidget(self.stats_spin, 0, 0)
        self.stat: Dict[str, QLabel] = {}
        for i, (key, title) in enumerate([("acc", "s_acc"), ("gyro", "s_gyro"), ("g", "s_g")]):
            t = QLabel()
            self.t(t.setText, title)
            grid.addWidget(t, 1 + 2 * i, 0)
            v = QLabel("—")
            v.setFont(MONO)
            v.setWordWrap(True)
            grid.addWidget(v, 2 + 2 * i, 0)
            self.stat[key] = v
        self.lbl_still = QLabel()
        self.lbl_still.setWordWrap(True)
        grid.addWidget(self.lbl_still, 8, 0)
        box.addWidget(g)
        box.addStretch(1)
        return panel

    def _build_tabs(self):
        self.tabs = QTabWidget()
        for build, key in ((self._build_plots, "tab_plots"), (self._build_settings, "tab_settings"),
                           (self._build_regs, "tab_regs"), (self._build_cal, "tab_cal")):
            i = self.tabs.addTab(build(), "")
            self.t(lambda text, i=i: self.tabs.setTabText(i, text), key)
        return self.tabs

    def _build_plots(self):
        page = QWidget()
        box = QVBoxLayout(page)
        row = QHBoxLayout()
        self.plot_spin = QSpinBox()
        self.plot_spin.setRange(2, 30)
        self.plot_spin.setValue(10)
        self.plot_spin.setSuffix(" s")
        self.t(self.plot_spin.setPrefix, "p_window")
        row.addWidget(self.plot_spin)
        self.chk_pause = QCheckBox()
        self.t(self.chk_pause.setText, "p_pause")
        row.addWidget(self.chk_pause)
        self.chk_detrend = QCheckBox()
        self.t(self.chk_detrend.setText, "p_detrend")
        row.addWidget(self.chk_detrend)
        row.addStretch(1)
        box.addLayout(row)
        self.charts = {0x51: StripChart(["x", "y", "z"], 0.2), 0x52: StripChart(["x", "y", "z"], 1.0),
                       0x53: StripChart(["roll", "pitch", "yaw"], 1.0)}
        for kind, key in ((0x51, "c_acc"), (0x52, "c_gyro"), (0x53, "c_angle")):
            chart = self.charts[kind]
            self.t(lambda text, c=chart: setattr(c, "title", text) or c.update(), key)
            box.addWidget(chart, 1)
        return page

    def _build_settings(self):
        page = QWidget()
        box = QHBoxLayout(page)
        left = QVBoxLayout()
        g, form = self.group("grp_set", QFormLayout)

        def combo(items):
            c = QComboBox()
            for value, text in items:
                c.addItem(text, value)
            c.currentIndexChanged.connect(self.settings_edited)
            return c

        def spin(maximum=65535):
            s = QSpinBox()
            s.setRange(0, maximum)
            s.valueChanged.connect(self.settings_edited)
            return s

        rates = [(k, f"{v} Hz") for k, v in sorted(RATES.items()) if not isinstance(v, str)]
        self.w_rate = combo(rates)
        self.w_baud = combo([(k, str(v)) for k, v in sorted(BAUD_CODES.items())])
        self.w_bw = combo([(k, f"{v} Hz") for k, v in sorted(BANDWIDTHS.items())])
        self.w_algo = combo([(k, v) for k, v in ALGORITHMS.items()])
        self.w_orient = combo([(k, v) for k, v in ORIENTS.items()])
        self.w_led = QCheckBox()
        self.w_led.toggled.connect(self.settings_edited)
        self.w_gthr, self.w_gtime, self.w_wztime, self.w_wzstatic = spin(), spin(), spin(), spin()
        for key, w in (("f_rate", self.w_rate), ("f_baud", self.w_baud), ("f_bw", self.w_bw),
                       ("f_algo", self.w_algo), ("f_orient", self.w_orient), ("f_led", self.w_led),
                       ("f_gthr", self.w_gthr), ("f_gtime", self.w_gtime), ("f_wztime", self.w_wztime),
                       ("f_wzstatic", self.w_wzstatic)):
            lbl = QLabel()
            self.t(lbl.setText, key)
            form.addRow(lbl, w)
        left.addWidget(g)
        row = QHBoxLayout()
        row.addWidget(self.button("read_settings", self.read_settings))
        row.addWidget(self.button("recommended", self.fill_recommended))
        row.addWidget(self.button("write", self.write_settings,
                                  "background:#1c7ed6;color:white;font-weight:bold;"))
        row.addWidget(self.button("save_flash", self.save_flash,
                                  "background:#e67700;color:white;font-weight:bold;"))
        left.addLayout(row)
        self.lbl_set_state = QLabel()
        self.lbl_set_state.setWordWrap(True)
        left.addWidget(self.lbl_set_state)
        left.addStretch(1)
        box.addLayout(left, 3)

        g, pbox = self.group("grp_packets")
        self.w_packets: Dict[int, QCheckBox] = {}
        for bit in range(11):
            c = QCheckBox()
            c.toggled.connect(self.settings_edited)
            pbox.addWidget(c)
            self.w_packets[bit] = c
        self.lbl_bw = QLabel()
        self.lbl_bw.setWordWrap(True)
        pbox.addWidget(self.lbl_bw)
        pbox.addStretch(1)
        box.addWidget(g, 2)
        return page

    def _build_regs(self):
        page = QWidget()
        box = QVBoxLayout(page)
        row = QHBoxLayout()
        row.addWidget(self.button("read_all", self.read_registers))
        row.addWidget(self.button("write_edited", self.write_registers,
                                  "background:#1c7ed6;color:white;font-weight:bold;"))
        row.addWidget(self.button("save_flash", self.save_flash,
                                  "background:#e67700;color:white;font-weight:bold;"))
        row.addStretch(1)
        box.addLayout(row)
        self.table = QTableWidget(len(REGISTERS), 6)
        self.table.setFont(MONO)
        self.table.verticalHeader().setVisible(False)
        header = self.table.horizontalHeader()
        for col in range(6):
            header.setSectionResizeMode(col, QHeaderView.ResizeMode.ResizeToContents)
        header.setStretchLastSection(True)
        for row_i, r in enumerate(REGISTERS):
            for col, text in enumerate([f"0x{r.addr:02X}", r.name, r.rw, "", "", ""]):
                item = QTableWidgetItem(text)
                if col != 3 or r.rw == "RO":
                    item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
                if r.rw == "RO":
                    item.setForeground(QColor("#868e96"))
                self.table.setItem(row_i, col, item)
        box.addWidget(self.table)
        box.addWidget(self.hint("reg_note"))
        return page

    def _build_cal(self):
        page = QWidget()
        grid = QGridLayout(page)

        g, b = self.group("grp_acc")
        b.addWidget(self.hint("acc_hint"))
        b.addWidget(self.button("acc_start", self.calibrate_accel,
                                "background:#1c7ed6;color:white;font-weight:bold;"))
        grid.addWidget(g, 0, 0)

        g, b = self.group("grp_heading")
        b.addWidget(self.hint("heading_hint"))
        b.addWidget(self.button("heading_start", self.reset_heading))
        grid.addWidget(g, 0, 1)

        g, b = self.group("grp_still")
        b.addWidget(self.hint("still_hint"))
        row = QHBoxLayout()
        self.still_spin = QSpinBox()
        self.still_spin.setRange(2, 600)
        self.still_spin.setValue(10)
        self.still_spin.setSuffix(" s")
        self.t(self.still_spin.setPrefix, "still_seconds")
        row.addWidget(self.still_spin)
        row.addWidget(self.button("still_start", self.start_still))
        self.btn_still_save = self.button("still_save", self.save_still)
        self.btn_still_save.setEnabled(False)
        row.addWidget(self.btn_still_save)
        row.addStretch(1)
        b.addLayout(row)
        self.still_view = QTextEdit()
        self.still_view.setReadOnly(True)
        self.still_view.setFont(MONO)
        b.addWidget(self.still_view)
        grid.addWidget(g, 1, 0, 1, 2)

        g, b = self.group("grp_offsets")
        self.lbl_offsets = QLabel("—")
        self.lbl_offsets.setFont(MONO)
        b.addWidget(self.lbl_offsets)
        b.addWidget(self.button("offsets_read", self.read_offsets))
        grid.addWidget(g, 2, 0)

        g, b = self.group("grp_reset")
        b.addWidget(self.hint("reset_hint"))
        b.addWidget(self.button("reset_start", self.factory_reset,
                                "background:#c92a2a;color:white;font-weight:bold;"))
        grid.addWidget(g, 2, 1)
        grid.setRowStretch(1, 1)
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
        self.baud_box.setItemText(0, tr("auto"))
        self.btn_connect.setText(tr("disconnect") if self.imu.is_open else tr("connect"))
        for bit, c in self.w_packets.items():
            c.setText(f"0x{0x50 + bit:02X} {packet_name(0x50 + bit)}")
        for w, table in ((self.w_algo, ALGORITHMS), (self.w_orient, ORIENTS)):
            for i in range(w.count()):
                w.setItemText(i, choice(table[w.itemData(i)]))
        self.table.setHorizontalHeaderLabels([tr(k) for k in ("col_addr", "col_name", "col_rw", "col_value",
                                                              "col_meaning", "col_desc")])
        for row, r in enumerate(REGISTERS):
            self.table.item(row, 5).setText(reg_desc(r.addr))
            self._show_meaning(row)
        self.table.resizeColumnsToContents()
        self.update_bandwidth()
        self.update_set_state()
        self.update_conn()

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
        if self.imu.is_open:
            self.imu.close()
            self.log(tr("disconnect"))
            self.update_conn()
            return
        port = self.selected_port()
        if not port:
            return
        self.log(tr("log_connecting", p=port))
        self.run_async(self.imu.open, port, self.baud_box.currentData() or None, on_done=self._connected)

    def _connected(self, baud):
        self.log(tr("log_connected", p=self.imu.port, b=baud))
        self.update_conn()
        QTimer.singleShot(300, self.read_everything)

    def update_conn(self):
        self.btn_connect.setText(tr("disconnect") if self.imu.is_open else tr("connect"))
        self.lbl_conn.setText(tr("connected", port=self.imu.port, baud=self.imu.baud)
                              if self.imu.is_open else tr("not_connected"))

    # ---------------- settings tab ----------------
    def read_everything(self):
        if self.require():
            self.run_async(self.imu.read, [r.addr for r in REGISTERS], on_done=self._registers_done)

    def read_settings(self):
        if self.require():
            self.run_async(self.imu.read, SETTING_REGS, on_done=self._settings_done)

    def _settings_done(self, values: Dict[int, Optional[int]], log: bool = True):
        self._settings_base = {k: v for k, v in values.items() if v is not None}
        self._unsaved = self._unsaved and bool(self._settings_base)
        self._load_settings(self._settings_base)
        if log:
            self.log(tr("log_read", n=len(self._settings_base)))

    def _load_settings(self, values: Dict[int, int]):
        self._loading = True
        try:
            for reg, w in ((REG_RRATE, self.w_rate), (REG_BAUD, self.w_baud), (REG_BANDWIDTH, self.w_bw),
                           (REG_AXIS6, self.w_algo), (REG_ORIENT, self.w_orient)):
                if reg in values:
                    i = w.findData(values[reg])
                    if i >= 0:
                        w.setCurrentIndex(i)
            if REG_LEDOFF in values:
                self.w_led.setChecked(values[REG_LEDOFF] == 1)
            for reg, w in ((REG_GYROCALITHR, self.w_gthr), (REG_GYROCALTIME, self.w_gtime),
                           (REG_WZTIME, self.w_wztime), (REG_WZSTATIC, self.w_wzstatic)):
                if reg in values:
                    w.setValue(values[reg])
            if REG_RSW in values:
                for bit, c in self.w_packets.items():
                    c.setChecked(bool(values[REG_RSW] >> bit & 1))
        finally:
            self._loading = False
        self.update_bandwidth()
        self.update_set_state()

    def settings_values(self) -> Dict[int, int]:
        return {REG_RSW: sum(1 << b for b, c in self.w_packets.items() if c.isChecked()),
                REG_RRATE: self.w_rate.currentData(), REG_BAUD: self.w_baud.currentData(),
                REG_BANDWIDTH: self.w_bw.currentData(), REG_AXIS6: self.w_algo.currentData(),
                REG_ORIENT: self.w_orient.currentData(), REG_LEDOFF: int(self.w_led.isChecked()),
                REG_GYROCALITHR: self.w_gthr.value(), REG_GYROCALTIME: self.w_gtime.value(),
                REG_WZTIME: self.w_wztime.value(), REG_WZSTATIC: self.w_wzstatic.value()}

    def settings_edited(self, *_):
        if not self._loading:
            self.update_bandwidth()
            self.update_set_state()

    def bandwidth(self):
        v = self.settings_values()
        n = bin(v[REG_RSW]).count("1")
        hz = RATES.get(v[REG_RRATE], 0)
        have = BAUD_CODES.get(v[REG_BAUD], 0)
        return n, hz, int(n * 11 * 10 * hz), have

    def update_bandwidth(self):
        n, hz, need, have = self.bandwidth()
        over = need > 0.8 * have
        self.lbl_bw.setText(tr("bw_note", n=n, hz=hz, need=need, have=have) + (tr("bw_over") if over else ""))
        self.lbl_bw.setStyleSheet("color:#c92a2a;" if over else "color:#868e96;")

    def update_set_state(self):
        if not self._settings_base:
            key, colour = "state_unread", "#868e96"
        elif any(self._settings_base.get(k) != v for k, v in self.settings_values().items()):
            key, colour = "state_edited", "#1c7ed6"
        elif self._unsaved:
            key, colour = "state_unsaved", "#e67700"
        else:
            key, colour = "state_same", "#2f9e44"
        self.lbl_set_state.setText(tr(key))
        self.lbl_set_state.setStyleSheet(f"color:{colour};font-weight:bold;")

    def fill_recommended(self):
        values = dict(self._settings_base or self.settings_values())
        values.update(RECOMMENDED)
        self._load_settings(values)

    def _describe(self, reg: int, value: int) -> str:
        r = REG[reg]
        shown = r.show(value)
        return f"{r.name} = {value}" + (f" ({choice(shown)})" if shown else "")

    def write_settings(self):
        if not self.require():
            return
        if not self._settings_base:
            self.log(tr("dlg_read_first"))
            return
        new = self.settings_values()
        if not new[REG_RSW]:
            QMessageBox.warning(self, tr("dlg_none_title"), tr("dlg_none"))
            return
        _, _, need, have = self.bandwidth()
        if need > 0.8 * have:
            QMessageBox.warning(self, tr("dlg_bw_title"), tr("dlg_bw", need=need, have=have))
            return
        changes = {k: v for k, v in new.items() if self._settings_base.get(k) != v}
        self._confirm_and_write(changes, SETTING_REGS, self._settings_done)

    def _confirm_and_write(self, changes: Dict[int, int], reread: List[int], on_done):
        if not changes:
            self.log(tr("log_no_change"))
            return
        summary = "\n".join(f"  0x{k:02X} {self._describe(k, v)}" for k, v in changes.items())
        if QMessageBox.question(self, tr("dlg_write_title"), tr("dlg_write", n=len(changes), s=summary)) \
                != QMessageBox.StandardButton.Yes:
            return

        def task():
            items = list(changes.items())
            baud = changes.get(REG_BAUD)
            faster = baud is not None and BAUD_CODES.get(baud, 0) > self.imu.baud
            if faster:      # more data needs the faster link first
                self.imu.set_baud(BAUD_CODES[baud])
            for k, v in items:
                if k != REG_BAUD:
                    self.imu.write(k, v)
            if baud is not None and not faster:
                self.imu.set_baud(BAUD_CODES[baud])
            time.sleep(0.2)
            return self.imu.read(reread)

        def done(values):
            self._unsaved = True
            for k, v in changes.items():
                got = values.get(k)
                self.log(tr("log_wrote", r=f"0x{k:02X}", n=REG[k].name, v=v,
                            m="OK" if got == v else f"read back {got}"))
            if REG_BAUD in changes:
                self.log(tr("log_baud", b=self.imu.baud))
                self.update_conn()
            on_done(values)
            self._registers_done(values, partial=True)
        self.run_async(task, on_done=done)

    def save_flash(self):
        if not self.require():
            return
        if QMessageBox.question(self, tr("dlg_flash_title"), tr("dlg_flash")) == QMessageBox.StandardButton.Yes:
            def done(_):
                self._unsaved = False
                self.update_set_state()
                self.log(tr("log_saved"))
            self.run_async(self.imu.save, on_done=done)

    # ---------------- registers tab ----------------
    def read_registers(self):
        if self.require():
            self.run_async(self.imu.read, [r.addr for r in REGISTERS], on_done=self._registers_done)

    def _registers_done(self, values: Dict[int, Optional[int]], partial: bool = False):
        for row, r in enumerate(REGISTERS):
            if r.addr not in values:
                continue
            v = values[r.addr]
            self._regs_base[r.addr] = v
            shown = "—" if v is None else str(v - 65536 if r.signed and v & 0x8000 else v)
            self.table.item(row, 3).setText(shown)
            self._show_meaning(row)
        self.table.resizeColumnsToContents()
        if not partial:
            self.log(tr("log_read", n=sum(v is not None for v in values.values())))
            self._settings_done({k: values.get(k) for k in SETTING_REGS}, log=False)
            self._show_offsets(values)

    def _show_meaning(self, row: int):
        r = REGISTERS[row]
        v = self._regs_base.get(r.addr)
        text = "" if v is None else choice(r.show(v))
        if r.addr == REG_RSW and v is not None and LANG == ZH:
            text = "、".join(packet_name(0x50 + b) for b in range(11) if v >> b & 1)
        self.table.item(row, 4).setText(text)

    def write_registers(self):
        if not self.require():
            return
        if not self._regs_base:
            self.log(tr("dlg_read_first"))
            return
        changes = {}
        for row, r in enumerate(REGISTERS):
            if r.rw == "RO":
                continue
            text = self.table.item(row, 3).text().strip()
            if not text or text == "—":
                continue
            try:
                value = int(text, 0)
            except ValueError:
                self.log(tr("log_bad_value", n=r.name, v=text))
                return
            lo, hi = (-32768, 32767) if r.signed else (0, 65535)
            if not lo <= value <= hi:
                self.log(tr("log_bad_value", n=r.name, v=text))
                return
            value &= 0xFFFF
            if self._regs_base.get(r.addr) != value:
                changes[r.addr] = value
        self._confirm_and_write(changes, [r.addr for r in REGISTERS if r.rw == "RW"],
                                lambda values: self._settings_done({k: values.get(k) for k in SETTING_REGS},
                                                                   log=False))

    # ---------------- calibration tab ----------------
    def calibrate_accel(self):
        if not self.require():
            return
        acc = self.imu.stats(0x51, 2.0)
        if acc is None:
            self.log(tr("log_error", e=tr("no_data")))
            return
        tilt, noise = tilt_deg(acc.mean), max(acc.std)
        if (tilt > 3.0 or noise > 0.05) and QMessageBox.question(
                self, tr("dlg_level_title"), tr("dlg_level", t=tilt, s=noise)) != QMessageBox.StandardButton.Yes:
            return

        def task():
            before = self.imu.read(OFFSETS[:3])
            self.imu.calibrate(CAL_ACCEL, 3.0)
            after = self.imu.read(OFFSETS[:3])
            return before, after

        def done(result):
            before, after = result
            a = [self._signed(before.get(k)) for k in OFFSETS[:3]]
            b = [self._signed(after.get(k)) for k in OFFSETS[:3]]
            self.log(tr("log_acc_done", a=a, b=b))
            self._unsaved = True
            self.update_set_state()
            self.read_offsets()
            if QMessageBox.question(self, tr("dlg_acc_save_title"), tr("dlg_acc_save", a=a, b=b)) \
                    == QMessageBox.StandardButton.Yes:
                def saved(_):
                    self._unsaved = False
                    self.update_set_state()
                    self.log(tr("log_saved"))
                QTimer.singleShot(600, lambda: self.run_async(self.imu.save, on_done=saved))
        self.run_async(task, on_done=done)

    @staticmethod
    def _signed(v):
        return None if v is None else (v - 65536 if v & 0x8000 else v)

    def reset_heading(self):
        if self.require():
            self.run_async(self.imu.calibrate, CAL_HEADING, 1.0, on_done=lambda _: self.log(tr("log_heading")))

    def read_offsets(self):
        if self.require():
            self.run_async(self.imu.read, OFFSETS, on_done=self._show_offsets)

    def _show_offsets(self, values):
        rows = []
        for label, regs in (("acc", OFFSETS[0:3]), ("gyro", OFFSETS[3:6]), ("mag", OFFSETS[6:9])):
            rows.append(f"{label:5s}" + "".join(f"{self._signed(values.get(k)) if values.get(k) is not None else '—':>8}"
                                                for k in regs))
        self.lbl_offsets.setText("        x       y       z\n" + "\n".join(rows))

    def start_still(self):
        if not self.require():
            return
        seconds = self.still_spin.value()
        self._still = {"start": time.time(), "seconds": seconds}
        self._still_end = time.time() + seconds
        self.btn_still_save.setEnabled(False)
        QTimer.singleShot(int(seconds * 1000) + 100, self._finish_still)

    def _finish_still(self):
        if not self._still:
            return
        seconds = self._still["seconds"]
        imu = self.imu
        result = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "port": imu.port, "baud": imu.baud,
                  "seconds": seconds, "settings": {REG[k].name: v for k, v in self._settings_base.items()},
                  "rates_hz": {f"0x{k:02X}": round(v, 2) for k, v in imu.rates(seconds).items()},
                  "checksum_errors": imu.checksum_errors}
        lines = [f"{seconds} s, {imu.port} @ {imu.baud}"]
        for kind, n, unit in ((0x51, 3, "m/s^2"), (0x52, 3, "deg/s"), (0x53, 3, "deg"), (0x59, 4, "")):
            s = imu.stats(kind, seconds, n)
            if s is None:
                continue
            result[PACKETS[kind]] = {"n": s.n, "unit": unit, "mean": s.mean, "std": s.std, "min": s.lo,
                                     "max": s.hi, "all_zero_fraction": s.zero}
            lines.append(f"0x{kind:02X} {packet_name(kind)}" + (f" ({unit})" if unit else "") + f" n={s.n}")
            lines.append(f"   mean {fmt3(s.mean, 4)}")
            lines.append(f"   std  {fmt3(s.std, 4)}")
            if kind == 0x52:
                lines.append(f"   all-zero {s.zero:.1%}")
        acc = imu.stats(0x51, seconds)
        if acc:
            g = math.sqrt(sum(x * x for x in acc.mean))
            result["g_norm"], result["tilt_deg"] = g, tilt_deg(acc.mean)
            lines.append(f"|a| {g:.4f} m/s^2 ({g / G:.4f} g), tilt {tilt_deg(acc.mean):.2f} deg")
        self._still = result
        self.still_view.setPlainText("\n".join(lines))
        self.btn_still_save.setEnabled(True)
        self.log(tr("log_still", n=acc.n if acc else 0, s=seconds))

    def save_still(self):
        if not self._still or "start" in self._still:
            return
        default = os.path.join(os.path.expanduser("~"), f"cmp10a_still_{time.strftime('%Y%m%d_%H%M%S')}.json")
        path, _ = QFileDialog.getSaveFileName(self, tr("still_save"), default, "JSON (*.json)")
        if path:
            with open(path, "w", encoding="utf-8") as fh:
                json.dump(self._still, fh, indent=1, ensure_ascii=False)
            self.log(tr("log_still_saved", p=path))

    def factory_reset(self):
        if not self.require():
            return
        for key in ("dlg_reset", "dlg_reset2"):
            if QMessageBox.warning(self, tr("dlg_reset_title"), tr(key),
                                   QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                                   QMessageBox.StandardButton.No) != QMessageBox.StandardButton.Yes:
                return

        def done(baud):
            self._unsaved = False
            self.log(tr("log_reset", b=baud))
            self.update_conn()
            QTimer.singleShot(300, self.read_everything)
        self.run_async(self.imu.factory_reset, on_done=done)

    # ---------------- periodic ----------------
    def _tick(self):
        imu = self.imu
        if imu.reader_error:
            self.log(tr("log_lost", e=imu.reader_error))
            imu.close()
            self.update_conn()
        latest = dict(imu.latest)
        now = time.time()

        def show(key, kind, fn):
            item = latest.get(kind)
            self.live[key].setText(fn(item[1]) if item else "—")
        show("acc", 0x51, lambda v: fmt3(v[:3]) + f"   |a| {math.sqrt(sum(x * x for x in v[:3])):.3f}")
        show("gyro", 0x52, lambda v: fmt3(v, 2))
        show("angle", 0x53, lambda v: fmt3(v, 2))
        show("quat", 0x59, lambda v: fmt3(v, 4))
        show("temp", 0x51, lambda v: f"{v[3]:.2f}")
        if self._tick_count % 10 == 0:
            rates = imu.rates() if imu.is_open else {}
            self.live["rates"].setText("\n".join(f"0x{k:02X} {packet_name(k):10s} {v:6.1f} Hz"
                                                 for k, v in sorted(rates.items())) or "—")
        newest = max((t for t, _ in latest.values()), default=None)
        self.live["age"].setText(tr("age", ms=1e3 * (now - newest), e=imu.checksum_errors)
                                 if newest and imu.is_open else tr("no_data"))

        if self._tick_count % 4 == 0:
            seconds = self.stats_spin.value()
            acc, gyro = imu.stats(0x51, seconds), imu.stats(0x52, seconds)
            self.stat["acc"].setText(f"{fmt3(acc.mean)}\n{fmt3(acc.std, 4)}" if acc else "—")
            self.stat["gyro"].setText(f"{fmt3(gyro.mean)}\n{fmt3(gyro.std, 4)}" if gyro else "—")
            if acc:
                g = math.sqrt(sum(x * x for x in acc.mean))
                self.stat["g"].setText(f"{g:.4f} m/s²   {tilt_deg(acc.mean):.2f}°")
            else:
                self.stat["g"].setText("—")
            recent = imu.stats(0x52, 0.5)
            if recent is None:
                self.lbl_still.setText("")
            elif recent.zero == 1.0:
                self.lbl_still.setText(tr("still_zero"))
                self.lbl_still.setStyleSheet("color:#e67700;")
            else:
                self.lbl_still.setText(tr("moving"))
                self.lbl_still.setStyleSheet("color:#2f9e44;")

        if self._still and "start" in self._still:
            self.still_view.setPlainText(tr("still_running", s=max(0.0, self._still_end - now)))

        if self._tick_count % 2 == 0 and self.tabs.currentIndex() == 0 and not self.chk_pause.isChecked():
            seconds = self.plot_spin.value()
            for kind, chart in self.charts.items():
                chart.set_data(imu.window(kind, seconds), seconds, self.chk_detrend.isChecked())

        if self._tick_count % 4 == 0:
            self._telemetry.append(self._sample(latest))
            self._write_telemetry()
        self._tick_count += 1

    def _sample(self, latest) -> dict:
        rec = {"t": round(time.time(), 3), "connected": self.imu.is_open, "port": self.imu.port,
               "baud": self.imu.baud, "checksum_errors": self.imu.checksum_errors,
               "unsaved": self._unsaved,
               "settings": {REG[k].name: v for k, v in self._settings_base.items()}}
        for kind in (0x51, 0x52, 0x53, 0x59):
            if kind in latest:
                t, v = latest[kind]
                rec[PACKETS[kind]] = {"age": round(time.time() - t, 3), "v": [round(x, 5) for x in v]}
        return rec

    def _write_telemetry(self):
        payload = {"now": self._telemetry[-1] if self._telemetry else {},
                   "rates_hz": {f"0x{k:02X}": round(v, 1) for k, v in self.imu.rates().items()},
                   "history": list(self._telemetry)}
        try:
            tmp = TELEMETRY_PATH + ".tmp"
            with open(tmp, "w", encoding="utf-8") as fh:
                json.dump(payload, fh, ensure_ascii=False)
            os.replace(tmp, TELEMETRY_PATH)
        except Exception:
            pass

    def closeEvent(self, event):
        try:
            self.imu.close()
        except Exception:
            pass
        event.accept()


def main():
    global LANG
    ap = argparse.ArgumentParser(description="CMP10A IMU console")
    ap.add_argument("--lang", choices=["en", "zh"], default="en", help="startup language (default: en)")
    ap.add_argument("--port", default="", help="connect to this port at start (e.g. /dev/ttyUSB0)")
    args, qt_args = ap.parse_known_args()
    LANG = ZH if args.lang == "zh" else EN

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
