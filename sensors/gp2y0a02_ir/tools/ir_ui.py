#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""GP2Y0A02YK0F IR console: a PyQt6 window for ir_source.py and ir_cal.py, laid out like ydlidar_tmini_plus's
tmini_ui.py.

    python3 ir_ui.py                                                     # English (default)
    python3 ir_ui.py --lang zh --hub --port /dev/ttyUSB0                 # 繁體中文, a sensor hub board
    python3 ir_ui.py --hub --pins 8-13 --names front,back,left,right,up,down --config my_robot/board.yaml
    python3 ir_ui.py --lang zh --port /dev/ttyACM0 --baud 115200 --unit 1023@5V    # any board printing numbers

The IR gives a voltage, so a board reads it; two kinds (ir_source.py): a sensor hub board (the Arduino Mega's
mega_hub firmware, or another board that speaks its protocol: the pins given, --pins or typed in), or any board
that prints a line of numbers for each reading (volts, millivolts, or ADC counts of a given full scale): as many
inputs as it has, up to 16.

Live: each input's voltage (the median of the last 0.2 s) and its distance by the calibration, and which one
reads the highest (block one to see which input it is on; --names labels them). Plot: the voltages over the
last 10 s. Calibration: one IR at a time, a flat board at a few distances (a row each; recording the last row
adds another), the voltage of each recorded, d = scale * V^-exponent fitted, and written into the calibration
file (--config; by default config/ir_calibration.yaml here). A node reads the file when it starts.

The port is opened exclusively: a driver that has it open (mega_hub_node.py on a sensor hub board) has to let go
of it first.
"""

from __future__ import annotations

import argparse
import math
import os
import statistics
import sys
import time
import traceback
from typing import Dict

try:
    from PyQt6.QtCore import QPointF, QRectF, Qt, QTimer
    from PyQt6.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
    from PyQt6.QtWidgets import (
        QApplication, QComboBox, QFormLayout, QGridLayout, QGroupBox, QHBoxLayout, QHeaderView, QLabel,
        QLineEdit, QMainWindow, QMessageBox, QPushButton, QSplitter, QTableWidget, QTableWidgetItem, QTabWidget,
        QTextEdit, QVBoxLayout, QWidget,
    )
except ImportError as exc:  # pragma: no cover
    raise SystemExit(
        "PyQt6 not installed. Run `pip install PyQt6` or `sudo apt install python3-pyqt6`.\n"
        "On Ubuntu you may also need: sudo apt install libxcb-cursor0") from exc

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ir_cal  # noqa: E402
import ir_source  # noqa: E402

MONO = QFont("monospace")
EN, ZH = 0, 1
LANG = EN
COLOURS = ["#1c7ed6", "#e8590c", "#f59f00", "#2f9e44", "#ae3ec9", "#495057", "#0ca678", "#d6336c",
           "#7048e8", "#74b816", "#1098ad", "#f76707", "#3b5bdb", "#c2255c", "#5c940d", "#868e96"]
PINS = list(range(6))       # --pins, or typed in: a sensor hub board's pins read
INPUTS = list(range(6))     # the inputs shown: the board's pins, or a printing board's columns (A0, A1, ...)
NAMES = []                  # --names: a label for each input, in order
CONFIG = ""                 # --config: the calibration file


def colour(i: int) -> str:
    return COLOURS[i % len(COLOURS)]


def label(i: int) -> str:
    pin = f"A{INPUTS[i]}" if i < len(INPUTS) else f"#{i + 1}"
    return f"{pin} {NAMES[i]}" if i < len(NAMES) and NAMES[i] else pin


def parse_pins(text: str):
    """'0-5', '0,2,4', 'A8-A10' -> pin numbers in that order (each once); ValueError when it isn't that."""
    pins = []
    for part in text.upper().replace("A", "").replace(" ", "").split(","):
        if part:
            a, _, b = part.partition("-")
            pins += [v for v in range(int(a), int(b or a) + 1) if v not in pins]
    if not 1 <= len(pins) <= ir_cal.MAX_INPUTS or not all(0 <= v < ir_cal.MAX_INPUTS for v in pins):
        raise ValueError(f"one to {ir_cal.MAX_INPUTS} of 0-{ir_cal.MAX_INPUTS - 1}")
    return pins
V_MAX = 3.3             # V at the right of the bars and the top of the plot
LIVE = 0.2              # s: the median the live values take
SPAN = 10.0             # s the plot shows
RECORD = 2.0            # s a calibration step records
BLOCKED = 1.0           # V: above this one counts as having something in front (about 60 cm)
BAUDS = [9600, 57600, 115200, 230400, 500000]

STRINGS: Dict[str, tuple] = {
    "app_title": ("GP2Y0A02YK0F IR Console", "GP2Y0A02YK0F 紅外線控制台"),
    "how": ("Read by", "接法"),
    "how_hub": ("a sensor hub board", "經集線板"),
    "how_no_hub": ("a sensor hub board: mega_hub's hub.py not found", "經集線板：找不到 mega_hub 的 hub.py"),
    "how_text": ("a board printing numbers", "文字（任何板子）"),
    "port": ("Port", "序列埠"), "baud": ("Baud", "鮑率"), "unit": ("Numbers in", "數字是"),
    "pins": ("Pins", "腳位"), "log_pins": ("Pins: {p}", "腳位：{p}"),
    "log_bad_pins": ("Pins {t}: {e}", "腳位 {t}：{e}"),
    "log_inputs": ("{n} inputs", "{n} 路"),
    "unit_V": ("volts", "電壓（V）"), "unit_mV": ("millivolts", "毫伏（mV）"),
    "unit_1023@5V": ("ADC 0-1023 of 5 V", "ADC 0–1023 對 5 V"), "unit_4095@3.3V": ("ADC 0-4095 of 3.3 V", "ADC 0–4095 對 3.3 V"),
    "refresh": ("Refresh", "重新整理"), "connect": ("Connect", "連線"), "disconnect": ("Disconnect", "斷線"),
    "lang_btn": ("中文", "English"),
    "not_connected": ("not connected", "未連線"),
    "conn_hub": ("{p} · {v}", "{p} · {v}"), "hub_waiting": ("waiting for the board (about 2 s)", "等板子（約 2 s）"),
    "conn_text": ("{p} · {b} baud · {n} inputs", "{p} · {b} baud · {n} 路"),
    "grp_live": ("Live (median of the last 0.2 s)", "即時（最近 0.2 s 的中位數）"),
    "h_input": ("Input", "輸入"), "h_volts": ("Voltage", "電壓"), "h_dist": ("Distance", "距離"),
    "far": ("nothing within 1.5 m", "1.5 m 內沒東西"), "near": ("under 20 cm", "20 cm 以內"),
    "l_highest": ("Highest now", "現在最高的"),
    "highest_fmt": ("{n}: {v:.2f} V", "{n}：{v:.2f} V"),
    "highest_none": ("none above {b:.1f} V: nothing within about 60 cm", "沒有超過 {b:.1f} V：約 60 cm 內沒東西"),
    "l_rate": ("Readings", "讀值"), "rate_fmt": ("{r:.1f} a second", "每秒 {r:.1f} 筆"),
    "live_note": ("Block one IR with a hand at about 20 cm: its row goes red. That shows which input it is on. "
                  "A sensor hub board reads the pins given (Pins, e.g. 0-4 or 0-6); a board printing numbers shows "
                  "as many as it prints.",
                  "在一顆前面約 20 cm 擋手，它那一列會框紅，看得出它接在哪一個輸入。集線板讀「腳位」給的腳（例如 0-4、"
                  "0-6）；會印數字的板子印幾個就顯示幾路。"),
    "tab_plot": ("Plot", "曲線"), "tab_cal": ("Calibration", "校正"),
    "plot_title": ("Voltage (V), last 10 s", "電壓（V），最近 10 s"),
    "c_sensor": ("IR", "紅外線"), "c_file": ("File", "檔案"),
    "c_now": ("In the file", "檔案裡"), "c_fit": ("Fitted", "擬合結果"),
    "cal_fmt": ("scale {a:.4f} · exponent {b:.3f}", "scale {a:.4f} · exponent {b:.3f}"),
    "fit_fmt": ("scale {a:.4f} · exponent {b:.3f} · worst {e:.1f} %", "scale {a:.4f} · exponent {b:.3f} · 最大誤差 {e:.1f} %"),
    "t_dist": ("Distance (cm)", "距離（cm）"), "t_volts": ("Voltage (V)", "電壓（V）"),
    "t_n": ("Readings", "讀值數"), "t_fitted": ("Fitted (cm)", "擬合（cm）"), "t_err": ("Error", "誤差"),
    "record": ("Record the selected row (2 s)", "記錄選取的那一列（2 s）"),
    "clear": ("Clear", "清除"), "fit": ("Fit", "擬合"), "write": ("Write to the file", "寫進檔案"),
    "cal_note": ("A flat, light board (at least 10 x 10 cm), square to the beam, at each distance from the front of "
                 "the IR; nothing else within its view. Select a row, Record, move the board, the next row, ... "
                 "Then Fit, and Write. A node reads the file when it starts. The distances can be edited; recording "
                 "the last row adds another.",
                 "在 IR 正前方放一塊平的淺色板子（至少 10 × 10 cm），垂直於光束，視野裡不要有別的東西。"
                 "選一列、按記錄，移動板子，換下一列……都量完按擬合，再寫入。node 啟動時才會讀這個檔案。距離可以改；記錄最後一列時會多一列。"),
    "confirm": ("Confirm", "確認"), "no_data": ("no data", "無資料"),
    "log_ready": ("Ready. A driver that has the port open (mega_hub_node.py on a sensor hub board) has to let go "
                  "of it first.",
                  "就緒。有驅動開著序列埠時（集線板的 mega_hub_node.py），要先讓它放開。"),
    "log_connecting": ("Connecting to {p}…", "連線到 {p}…"),
    "log_hub": ("{p}: {v}", "{p}：{v}"),
    "log_text": ("{p}: {n} numbers a line", "{p}：每行 {n} 個數字"),
    "log_disconnected": ("Disconnected", "已斷線"),
    "log_protocol": ("{p}: the board speaks protocol {v}, this tool {w}. Upload mega_hub firmware 0.3.0 to it "
                     "(mega_hub/firmware/firmware.sh build, then upload).",
                     "{p}：板子用的是協定 {v}，這個工具是協定 {w}。請燒 mega_hub 韌體 0.3.0"
                     "（mega_hub/firmware/firmware.sh build，再 upload）。"),
    "log_port_busy": ("{p} is held by another program (a driver such as mega_hub_node.py?): let it go first.",
                      "{p} 被別的程式佔用（mega_hub_node.py 之類的驅動？）：先讓它放開。"),
    "log_lost": ("Link lost: {e}", "連線中斷：{e}"),
    "log_error": ("Error: {e}", "錯誤：{e}"),
    "log_unhandled": ("Unexpected error: {e}", "未預期的錯誤：{e}"),
    "log_recording": ("{n}: recording {d:.0f} cm…", "{n}：記錄 {d:.0f} cm…"),
    "log_recorded": ("{n}: {d:.0f} cm → {v:.3f} V ({k} readings)", "{n}：{d:.0f} cm → {v:.3f} V（{k} 筆）"),
    "log_no_readings": ("No readings of this input while recording", "記錄期間這一路沒有讀值"),
    "log_fit": ("{n}: {r}", "{n}：{r}"),
    "log_written": ("{n} written to {p}", "{n} 已寫進 {p}"),
    "write_q": ("Write {n}'s scale {a:.4f} and exponent {b:.3f} into {p}?",
                "把 {n} 的 scale {a:.4f}、exponent {b:.3f} 寫進 {p}？"),
    "log_cal_error": ("Calibration: {e}", "校正：{e}"),
    "select_row": ("Select a row first", "先選一列"),
}


def tr(key: str, **fmt) -> str:
    pair = STRINGS.get(key)
    text = pair[LANG] if pair else key
    return text.format(**fmt) if fmt else text


class VoltBar(QWidget):
    """One IR's voltage as a bar, 0-V_MAX; framed red when it reads the highest, above BLOCKED."""

    def __init__(self, colour):
        super().__init__()
        self.colour, self.volts, self.hot = colour, None, False
        self.setMinimumSize(160, 22)

    def set(self, volts, hot):
        self.volts, self.hot = volts, hot
        self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        w, h = self.width(), self.height()
        p.fillRect(self.rect(), QColor("#f1f3f5"))
        if self.volts is not None:
            p.fillRect(QRectF(0, 0, w * min(max(self.volts, 0.0), V_MAX) / V_MAX, h), QColor(self.colour))
        if self.hot:
            p.setPen(QPen(QColor("#e03131"), 3))
            p.drawRect(1, 1, w - 2, h - 2)


class VoltPlot(QWidget):
    """The voltages over the last SPAN s."""

    def __init__(self):
        super().__init__()
        self.series = []        # [(t, [volts])], t: s before now (negative)
        self.setMinimumHeight(260)

    def set_series(self, series):
        self.series = series
        self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        left, right, top, bottom = 40, 10, 24, 24
        pw, ph = w - left - right, h - top - bottom
        p.fillRect(self.rect(), QColor("#ffffff"))
        for v in (0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0):
            y = top + ph * (1 - v / V_MAX)
            p.setPen(QPen(QColor("#dee2e6")))
            p.drawLine(left, int(y), w - right, int(y))
            p.setPen(QPen(QColor("#868e96")))
            p.drawText(QRectF(0, y - 8, left - 4, 16), Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter, f"{v:.1f}")
        for s in range(0, int(SPAN) + 1, 2):
            x = left + pw * (1 - s / SPAN)
            p.drawText(QRectF(x - 20, h - bottom + 4, 40, 16), Qt.AlignmentFlag.AlignCenter, f"-{s} s" if s else "0")
        p.setPen(QPen(QColor("#495057")))
        p.drawText(QRectF(left, 0, pw, top), Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter, tr("plot_title"))
        n = max((len(v) for _, v in self.series), default=0)
        x0 = left + pw - 6
        for i in reversed(range(n)):                                  # legend, right to left
            text = label(i)
            tw = p.fontMetrics().horizontalAdvance(text) + 18
            x0 -= tw
            p.fillRect(QRectF(x0, 8, 10, 10), QColor(colour(i)))
            p.drawText(QRectF(x0 + 13, 2, tw, 20), Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter, text)
        if len(self.series) < 2:
            return
        for i in range(n):
            points = [QPointF(left + pw * (1 + t / SPAN), top + ph * (1 - min(max(v[i], 0.0), V_MAX) / V_MAX))
                      for t, v in self.series if i < len(v)]
            p.setPen(QPen(QColor(colour(i)), 1.5))
            p.drawPolyline(QPolygonF(points))


class MainWindow(QMainWindow):

    def __init__(self):
        super().__init__()
        self.resize(1320, 840)
        self.hub = ir_source.hub_module()
        self.source = None              # ir_source.HubIr or TextIr while connected
        self._texts = []
        self._record = None             # (row, channel, start, end)
        self._fitted = None             # (channel, scale, exponent)
        self._announced = self._asked = False
        self.calibration = ir_cal.read_config(CONFIG)
        root = QWidget()
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.addLayout(self._build_topbar())
        outer.addWidget(self._build_body(), 1)
        self.log_view = QTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumHeight(110)
        self.log_view.setFont(MONO)
        outer.addWidget(self.log_view)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(100)
        if not self.hub:
            self.how_box.setCurrentIndex(1)
        self._how_changed()
        self.retranslate()
        self.refresh_ports()
        self.log(tr("log_ready"))

    # ---------------- helpers
    def t(self, setter, key):
        self._texts.append((setter, key))
        return setter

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

    def button(self, key, slot, style=""):
        b = QPushButton()
        self.t(b.setText, key)
        b.clicked.connect(slot)
        if style:
            b.setStyleSheet(style)
        return b

    @staticmethod
    def value():
        v = QLabel("—")
        v.setFont(MONO)
        v.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        return v

    def log(self, message: str):
        self.log_view.append(f"[{time.strftime('%H:%M:%S')}] {message}")
        self.log_view.verticalScrollBar().setValue(self.log_view.verticalScrollBar().maximum())

    def confirm(self, text: str) -> bool:
        return QMessageBox.question(self, tr("confirm"), text) == QMessageBox.StandardButton.Yes

    # ---------------- layout
    def _build_topbar(self):
        bar = QHBoxLayout()
        bar.addWidget(self.label("how"))
        self.how_box = QComboBox()
        self.how_box.addItems(["", ""])
        self.how_box.currentIndexChanged.connect(self._how_changed)
        bar.addWidget(self.how_box)
        bar.addWidget(self.label("port"))
        self.port_box = QComboBox()
        self.port_box.setEditable(True)
        self.port_box.setMinimumWidth(260)
        bar.addWidget(self.port_box)
        self.lbl_baud = self.label("baud")
        bar.addWidget(self.lbl_baud)
        self.baud_box = QComboBox()
        self.baud_box.addItems([str(b) for b in BAUDS])
        self.baud_box.setCurrentText("115200")
        bar.addWidget(self.baud_box)
        self.lbl_unit = self.label("unit")
        bar.addWidget(self.lbl_unit)
        self.unit_box = QComboBox()
        self.unit_box.addItems([""] * len(ir_source.UNITS))
        bar.addWidget(self.unit_box)
        self.lbl_pins = self.label("pins")
        bar.addWidget(self.lbl_pins)
        self.pins_edit = QLineEdit(", ".join(str(v) for v in PINS))
        self.pins_edit.setMaximumWidth(120)
        self.pins_edit.editingFinished.connect(self.set_pins)
        bar.addWidget(self.pins_edit)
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

    def _build_body(self):
        split = QSplitter(Qt.Orientation.Horizontal)
        left = QWidget()
        box = QVBoxLayout(left)
        g = QGroupBox()
        self.t(g.setTitle, "grp_live")
        grid = self.live_grid = QGridLayout(g)
        for j, key in ((0, "h_input"), (1, "h_volts"), (3, "h_dist")):
            grid.addWidget(self.label(key), 0, j)
        self.tags, self.bars, self.volt_text, self.dist_text = [], [], [], []
        grid.setColumnStretch(1, 1)
        box.addWidget(g)
        form = QFormLayout()
        self.highest, self.rate = self.value(), self.value()
        form.addRow(self.label("l_highest"), self.highest)
        form.addRow(self.label("l_rate"), self.rate)
        box.addLayout(form)
        box.addWidget(self.hint("live_note"))
        box.addStretch(1)
        split.addWidget(left)

        self.tabs = QTabWidget()
        self.plot = VoltPlot()
        i = self.tabs.addTab(self.plot, "")
        self.t(lambda text, i=i: self.tabs.setTabText(i, text), "tab_plot")
        i = self.tabs.addTab(self._build_cal(), "")
        self.t(lambda text, i=i: self.tabs.setTabText(i, text), "tab_cal")
        split.addWidget(self.tabs)
        split.setSizes([520, 800])
        return split

    def _build_cal(self):
        page = QWidget()
        box = QVBoxLayout(page)
        form = QFormLayout()
        self.sensor = QComboBox()
        form.addRow(self.label("c_sensor"), self.sensor)
        self.cal_file, self.cal_now, self.cal_fit = self.value(), self.value(), self.value()
        self.cal_file.setText(CONFIG)
        form.addRow(self.label("c_file"), self.cal_file)
        form.addRow(self.label("c_now"), self.cal_now)
        form.addRow(self.label("c_fit"), self.cal_fit)
        box.addLayout(form)
        self.table = QTableWidget(len(ir_cal.DISTANCES), 5)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.table.setSelectionMode(QTableWidget.SelectionMode.SingleSelection)
        self.clear_table()
        self.set_inputs(INPUTS)
        self.sensor.currentIndexChanged.connect(self._sensor_changed)
        box.addWidget(self.table, 1)
        row = QHBoxLayout()
        row.addWidget(self.button("record", self.record, "background:#2f9e44;color:white;"))
        row.addWidget(self.button("clear", self.clear_table))
        row.addWidget(self.button("fit", self.do_fit))
        row.addWidget(self.button("write", self.write))
        row.addStretch(1)
        box.addLayout(row)
        box.addWidget(self.hint("cal_note"))
        return page

    # ---------------- language
    def toggle_language(self):
        global LANG
        LANG = ZH if LANG == EN else EN
        self.retranslate()

    def retranslate(self):
        self.setWindowTitle(tr("app_title"))
        for setter, key in self._texts:
            setter(tr(key))
        self.how_box.setItemText(0, tr("how_hub") if self.hub else tr("how_no_hub"))
        self.how_box.setItemText(1, tr("how_text"))
        for i, unit in enumerate(ir_source.UNITS):
            self.unit_box.setItemText(i, tr(f"unit_{unit}"))
        self.btn_lang.setText(tr("lang_btn"))
        self.table.setHorizontalHeaderLabels([tr(k) for k in ("t_dist", "t_volts", "t_n", "t_fitted", "t_err")])
        self._show_calibration()
        self.update_conn()
        self._tick()
        self.plot.update()

    # ---------------- connection
    def via_hub(self) -> bool:
        return self.how_box.currentIndex() == 0

    def _how_changed(self, *_):
        if self.source and self.source.is_open:
            self.disconnect_()
        text = not self.via_hub()
        for w in (self.lbl_baud, self.baud_box, self.lbl_unit, self.unit_box):
            w.setVisible(text)
        for w in (self.lbl_pins, self.pins_edit):
            w.setVisible(not text)
        if not text:
            self.set_inputs(PINS)

    def refresh_ports(self):
        current = self.port_box.currentText()
        self.port_box.clear()
        for p in ir_source.serial_ports():
            real = os.path.realpath(p)
            self.port_box.addItem(p if real == p else f"{p}  ({os.path.basename(real)})", p)
        if current:
            i = self.port_box.findText(current)
            if i >= 0:
                self.port_box.setCurrentIndex(i)
            else:
                self.port_box.setEditText(current)

    def selected_port(self) -> str:
        i = self.port_box.currentIndex()
        if i >= 0 and self.port_box.itemText(i) == self.port_box.currentText():
            return self.port_box.itemData(i)
        return self.port_box.currentText().split()[0] if self.port_box.currentText() else ""

    def disconnect_(self):
        if self.source:
            self.source.close()
        self.source = None
        self.update_conn()

    def toggle_connect(self):
        if self.source and self.source.is_open:
            self.disconnect_()
            self.log(tr("log_disconnected"))
            return
        port = self.selected_port()
        if not port or (self.via_hub() and not self.hub):
            return
        self.log(tr("log_connecting", p=port))
        try:
            if self.via_hub():
                self.set_inputs(PINS)
                self.source = ir_source.HubIr(self.hub, PINS)
                self.source.open(port)
            else:
                self.source = ir_source.TextIr()
                self.source.open(port, int(self.baud_box.currentText()), ir_source.UNITS[self.unit_box.currentIndex()])
        except Exception as e:
            text = str(e)
            self.log(tr("log_port_busy", p=port) if "exclusively lock" in text or "Resource temporarily" in text
                     else tr("log_error", e=text))
            self.source = None
        self._announced = self._asked = False
        self.update_conn()

    def update_conn(self):
        src = self.source
        self.btn_connect.setText(tr("disconnect") if src and src.is_open else tr("connect"))
        if not (src and src.is_open):
            self.lbl_conn.setText(tr("not_connected"))
        elif isinstance(src, ir_source.HubIr):
            self.lbl_conn.setText(tr("conn_hub", p=src.port, v=src.version[1] if src.version else tr("hub_waiting")))
        else:
            self.lbl_conn.setText(tr("conn_text", p=src.port, b=self.baud_box.currentText(), n=src.channels or "?"))

    # ---------------- calibration
    def _show_calibration(self):
        i = self.sensor.currentIndex()
        if i < 0:
            self.cal_now.setText("—")
            return
        scales, exponents = ir_cal.as_many(self.calibration, i + 1)
        self.cal_now.setText(tr("cal_fmt", a=scales[i], b=exponents[i]))

    # ---------------- inputs
    def set_inputs(self, inputs):
        """Show these inputs (pin numbers, or a printing board's columns): a row each, and in the calibration."""
        inputs = list(inputs)
        if inputs == INPUTS and len(self.tags) == len(inputs):
            return
        INPUTS[:] = inputs
        grid = self.live_grid
        for w in self.tags + self.bars + self.volt_text + self.dist_text:
            grid.removeWidget(w)
            w.deleteLater()
        self.tags, self.bars, self.volt_text, self.dist_text = [], [], [], []
        for i in range(len(inputs)):
            tag = QLabel(label(i))
            tag.setStyleSheet(f"color:{colour(i)};font-weight:bold;")
            self.tags.append(tag)
            grid.addWidget(tag, i + 1, 0)
            self.bars.append(VoltBar(colour(i)))
            grid.addWidget(self.bars[i], i + 1, 1)
            self.volt_text.append(self.value())
            grid.addWidget(self.volt_text[i], i + 1, 2)
            self.dist_text.append(self.value())
            grid.addWidget(self.dist_text[i], i + 1, 3)
        current = self.sensor.currentIndex()
        self.sensor.blockSignals(True)
        self.sensor.clear()
        self.sensor.addItems([label(i) for i in range(len(inputs))])
        self.sensor.setCurrentIndex(min(max(current, 0), len(inputs) - 1) if inputs else -1)
        self.sensor.blockSignals(False)
        if self.sensor.currentIndex() != current:
            self.clear_table()
        self._show_calibration()

    def set_pins(self):
        text = self.pins_edit.text()
        try:
            pins = parse_pins(text)
        except ValueError as e:
            self.log(tr("log_bad_pins", t=text, e=e))
            return
        if pins == PINS:
            return
        PINS[:] = pins
        self.log(tr("log_pins", p=", ".join(f"A{v}" for v in pins)))
        if self.via_hub():
            self.set_inputs(PINS)
            if isinstance(self.source, ir_source.HubIr):
                self.source.set_pins(PINS)

    def _sensor_changed(self, *_):
        self._show_calibration()
        self.clear_table()

    def clear_table(self):
        self.table.clearContents()
        self.table.setRowCount(len(ir_cal.DISTANCES))
        for r, d in enumerate(ir_cal.DISTANCES):
            self.table.setItem(r, 0, QTableWidgetItem(f"{d * 100:.0f}"))
            for c in range(1, 5):
                item = QTableWidgetItem("")
                item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
                self.table.setItem(r, c, item)
        self._fitted = None
        if hasattr(self, "cal_fit"):
            self.cal_fit.setText("—")

    def row_distance(self, r):
        try:
            return float(self.table.item(r, 0).text()) / 100.0
        except (AttributeError, ValueError):
            return None

    def record(self):
        rows = self.table.selectionModel().selectedRows()
        if not rows:
            self.log(tr("select_row"))
            return
        r, ch = rows[0].row(), self.sensor.currentIndex()
        d = self.row_distance(r)
        if not (self.source and self.source.is_open) or d is None or ch < 0:
            return
        now = time.monotonic()
        self._record = (r, ch, now, now + RECORD)
        self.log(tr("log_recording", n=label(ch), d=d * 100))

    def _finish_record(self):
        r, ch, start, end = self._record
        self._record = None
        readings = [v[ch] for t, v in (self.source.readings(start) if self.source else []) if t <= end and ch < len(v)]
        if not readings:
            self.log(tr("log_no_readings"))
            return
        v = statistics.median(readings)
        self.table.item(r, 1).setText(f"{v:.3f}")
        self.table.item(r, 2).setText(str(len(readings)))
        self.log(tr("log_recorded", n=label(ch), d=self.row_distance(r) * 100, v=v, k=len(readings)))
        if r + 1 == self.table.rowCount():          # the last one: another row for the next distance
            self.add_row()
        self.table.selectRow(r + 1)

    def add_row(self):
        r = self.table.rowCount()
        self.table.insertRow(r)
        self.table.setItem(r, 0, QTableWidgetItem(""))
        for c in range(1, 5):
            item = QTableWidgetItem("")
            item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
            self.table.setItem(r, c, item)

    def do_fit(self):
        ch = self.sensor.currentIndex()
        points = []
        for r in range(self.table.rowCount()):
            d, text = self.row_distance(r), self.table.item(r, 1).text()
            if d and text:
                points.append((r, d, float(text)))
        try:
            a, b = ir_cal.fit([(d, v) for _, d, v in points])
        except ValueError as e:
            self.log(tr("log_cal_error", e=e))
            return
        worst = 0.0
        for r, d, v in points:
            fitted = ir_cal.distance(v, a, b)
            err = (fitted - d) / d * 100
            worst = max(worst, abs(err))
            self.table.item(r, 3).setText(f"{fitted * 100:.1f}")
            self.table.item(r, 4).setText(f"{err:+.1f} %")
        self._fitted = (ch, a, b)
        text = tr("fit_fmt", a=a, b=b, e=worst)
        self.cal_fit.setText(text)
        self.log(tr("log_fit", n=label(ch), r=text))

    def write(self):
        if not self._fitted:
            self.do_fit()
        if not self._fitted:
            return
        ch, a, b = self._fitted
        if not self.confirm(tr("write_q", n=label(ch), a=a, b=b, p=CONFIG)):
            return
        try:
            ir_cal.write_config(CONFIG, ch, a, b)
            self.calibration = ir_cal.read_config(CONFIG)
        except (OSError, ValueError) as e:
            self.log(tr("log_cal_error", e=e))
            return
        self.log(tr("log_written", n=label(ch), p=CONFIG))
        self._show_calibration()

    # ---------------- live
    def _tick(self):
        src = self.source
        if src and src.is_open and src.error:
            wrong = getattr(src, "wrong_protocol", None)
            self.log(tr("log_protocol", p=src.port, v=wrong, w=self.hub.PROTOCOL) if wrong is not None
                     else tr("log_lost", e=src.error))
            self.disconnect_()
            src = None
        if self._record and time.monotonic() >= self._record[3]:
            self._finish_record()
        if not (src and src.is_open):
            for i in range(len(self.bars)):
                self.bars[i].set(None, False)
                self.volt_text[i].setText("—")
                self.dist_text[i].setText("—")
            self.highest.setText("—")
            self.rate.setText("—")
            self.plot.set_series([])
            return
        if (isinstance(src, ir_source.HubIr) and not src.version and not self._asked and
                time.monotonic() - src.opened_at > 3.0):
            self._asked = True                  # its start-up version went missing (or it didn't restart)
            src.ask_version()
        if not self._announced:
            if isinstance(src, ir_source.HubIr) and src.version:
                self._announced = True
                self.log(tr("log_hub", p=src.port, v=src.version[1]))
            elif isinstance(src, ir_source.TextIr) and src.channels:
                self._announced = True
                self.log(tr("log_text", p=src.port, n=src.channels))
            self.update_conn()
        if isinstance(src, ir_source.TextIr) and src.channels and src.channels != len(INPUTS):
            self.set_inputs(range(src.channels))            # as many as it prints
            self.log(tr("log_inputs", n=src.channels))
            self.update_conn()
        now = time.monotonic()
        recent = [(t - now, v) for t, v in src.readings(now - SPAN)]
        live = [v for t, v in recent if t > -LIVE]
        n = max((len(v) for v in live), default=0)
        n = min(n, len(self.bars))
        if not live or not n:
            for i in range(len(self.bars)):
                self.bars[i].set(None, False)
                self.volt_text[i].setText(tr("no_data") if i == 0 else "—")
                self.dist_text[i].setText("—")
            self.highest.setText(tr("no_data"))
        else:
            volts = [statistics.median(v[i] for v in live if i < len(v)) for i in range(n)]
            top = max(range(n), key=lambda i: volts[i])
            hot = volts[top] > BLOCKED
            scales, exponents = ir_cal.as_many(self.calibration, n)
            for i in range(len(self.bars)):
                if i >= n:
                    self.bars[i].set(None, False)
                    self.volt_text[i].setText("—")
                    self.dist_text[i].setText("—")
                    continue
                self.bars[i].set(volts[i], hot and i == top)
                self.volt_text[i].setText(f"{volts[i]:.2f} V")
                d = ir_cal.distance(volts[i], scales[i], exponents[i])
                self.dist_text[i].setText(tr("far") if d > 1.5 else tr("near") if d < 0.2 else f"{d * 100:.0f} cm")
            self.highest.setText(tr("highest_fmt", n=label(top), v=volts[top]) if hot
                                 else tr("highest_none", b=BLOCKED))
        self.rate.setText(tr("rate_fmt", r=src.rate()))
        self.plot.set_series(recent[::2])

    def closeEvent(self, event):
        try:
            self.disconnect_()
        except Exception:
            pass
        event.accept()


def main():
    global LANG
    ap = argparse.ArgumentParser(description="GP2Y0A02YK0F IR console")
    ap.add_argument("--lang", choices=["en", "zh"], default="en", help="startup language (default: en)")
    ap.add_argument("--port", default="", help="connect to this port at start")
    ap.add_argument("--hub", action="store_true", help="the port is a sensor hub board's")
    ap.add_argument("--baud", type=int, default=0, help="a board printing numbers: its baud (default 115200)")
    ap.add_argument("--unit", choices=ir_source.UNITS, default="", help="a board printing numbers: what they are")
    ap.add_argument("--pins", default="0-5", help="a sensor hub board's analog pins, e.g. 0-4 or 0-6 (default 0-5)")
    ap.add_argument("--names", default="", help="a label for each input, comma-separated (e.g. where each IR is)")
    ap.add_argument("--config", default=ir_cal.CONFIG,
                    help=f"the calibration file to read and write (default {ir_cal.CONFIG})")
    args, qt_args = ap.parse_known_args()
    global CONFIG
    CONFIG = os.path.abspath(args.config)
    try:
        PINS[:] = INPUTS[:] = parse_pins(args.pins)
    except ValueError as e:
        ap.error(f"--pins {args.pins}: {e} (e.g. 0-5 or 0,2,4)")
    NAMES[:] = [n.strip() for n in args.names.split(",")] if args.names else []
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
    window.how_box.setCurrentIndex(0 if args.hub else 1 if (args.baud or args.unit or args.port) else window.how_box.currentIndex())
    if args.baud:
        window.baud_box.setCurrentText(str(args.baud))
    if args.unit:
        window.unit_box.setCurrentIndex(ir_source.UNITS.index(args.unit))
    if args.port:
        window.port_box.setEditText(args.port)
        QTimer.singleShot(0, window.toggle_connect)
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
