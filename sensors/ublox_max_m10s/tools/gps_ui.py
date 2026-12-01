#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""u-blox MAX-M10S GPS console: a PyQt6 window for ublox.py, laid out like ydlidar_tmini_plus's tmini_ui.py.

    python3 gps_ui.py                                         # English (default)
    python3 gps_ui.py --lang zh --port /dev/ttyUSB3           # 繁體中文, a GPS on its own adapter, connect at start
    python3 gps_ui.py --lang zh --hub --uarts 1,2 --port /dev/ttyUSB0     # GPS on a sensor hub board's Serial1, 2

Two ways to reach a GPS (ublox.py): direct, its UART on any 3.3 V USB serial adapter (the baud found by
listening, or given); or on a sensor hub board's UARTs (the Arduino Mega's mega_hub firmware, or another board
that speaks its protocol; the baud given, 38400 when auto), one panel for each UART given, side by side.

For each GPS: its fix (type, satellites used, position, height, accuracy, speed, UTC) from NAV-PVT, and each
satellite's signal (C/N0, dBHz) from NAV-SAT, which this window asks for once a second: green bars are the
satellites in the fix. Outdoors that shows how well an antenna sees the sky (USB 3 cables and hubs nearby can
drown the signal). Its version (MON-VER), and a hot, warm or cold start (GNSS only). Nothing is saved on the
GPS; NAV-PVT is asked for while the GPS doesn't send it by itself (from the factory it sends only NMEA).

The port is opened exclusively: a driver that has it open (mega_hub_node.py on a sensor hub board) has to let
go of it first.
"""

from __future__ import annotations

import argparse
import os
import sys
import time
import traceback
from typing import Dict

try:
    from PyQt6.QtCore import QRectF, Qt, QTimer
    from PyQt6.QtGui import QColor, QFont, QPainter, QPen
    from PyQt6.QtWidgets import (
        QApplication, QComboBox, QFormLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QMainWindow, QMessageBox,
        QPushButton, QTextEdit, QVBoxLayout, QWidget,
    )
except ImportError as exc:  # pragma: no cover
    raise SystemExit(
        "PyQt6 not installed. Run `pip install PyQt6` or `sudo apt install python3-pyqt6`.\n"
        "On Ubuntu you may also need: sudo apt install libxcb-cursor0") from exc

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ublox  # noqa: E402

MONO = QFont("monospace")
EN, ZH = 0, 1
LANG = EN
SYSTEM_LETTER = {'GPS': 'G', 'SBAS': 'S', 'Galileo': 'E', 'BeiDou': 'C', 'QZSS': 'J', 'GLONASS': 'R'}
POLL = 1.0              # s between NAV-SAT polls
CNO_MAX = 55.0          # dBHz at the top of the chart
FIELDS = ("f_fix", "f_sats", "f_pos", "f_height", "f_acc", "f_speed", "f_dop", "f_utc", "f_rate")

STRINGS: Dict[str, tuple] = {
    "app_title": ("u-blox MAX-M10S GPS Console", "u-blox MAX-M10S GPS 控制台"),
    "how": ("Connected", "接法"),
    "how_direct": ("directly (USB serial adapter)", "直接接（USB 轉序列）"),
    "how_hub": ("on a sensor hub board's UARTs", "接在集線板的 UART"),
    "how_no_hub": ("on a sensor hub board: mega_hub's hub.py not found", "接在集線板：找不到 mega_hub 的 hub.py"),
    "uarts": ("UARTs", "UART"),
    "port": ("Port", "序列埠"), "baud": ("Baud", "鮑率"), "auto": ("auto", "自動"),
    "refresh": ("Refresh", "重新整理"), "connect": ("Connect", "連線"), "disconnect": ("Disconnect", "斷線"),
    "lang_btn": ("中文", "English"),
    "not_connected": ("not connected", "未連線"),
    "conn_direct": ("{p} · {b} baud", "{p} · {b} baud"),
    "conn_hub": ("{p} · {v}", "{p} · {v}"),
    "hub_waiting": ("waiting for the board (about 2 s)", "等板子（約 2 s）"),
    "gps_direct": ("GPS", "GPS"),
    "f_fix": ("Fix", "定位"), "f_sats": ("Satellites in the fix", "參與定位的衛星"),
    "f_pos": ("Latitude, longitude", "緯度、經度"), "f_height": ("Height", "高度"),
    "f_acc": ("Accuracy", "精度"), "f_speed": ("Speed, heading", "速度、方向"),
    "f_dop": ("pDOP", "pDOP"), "f_utc": ("UTC", "UTC"), "f_rate": ("Messages", "訊息"),
    "fix_fmt": ("{t}, {ok}", "{t}，{ok}"),
    "fix_ok": ("valid", "有效"), "fix_bad": ("not valid", "無效"),
    "fix_types": ("no fix|dead reckoning|2D|3D|GNSS + dead reckoning|time only",
                  "沒有定位|航位推算|2D|3D|GNSS + 航位推算|只有時間"),
    "height_fmt": ("{e:.1f} m ellipsoid · {m:.1f} m sea level", "橢球高 {e:.1f} m · 海拔 {m:.1f} m"),
    "acc_fmt": ("±{h:.1f} m horizontal · ±{v:.1f} m vertical", "水平 ±{h:.1f} m · 垂直 ±{v:.1f} m"),
    "speed_fmt": ("{s:.2f} m/s · {d:.0f}°", "{s:.2f} m/s · {d:.0f}°"),
    "utc_fmt": ("{y:04d}-{mo:02d}-{d:02d} {h:02d}:{mi:02d}:{s:02d} ({v})",
                "{y:04d}-{mo:02d}-{d:02d} {h:02d}:{mi:02d}:{s:02d}（{v}）"),
    "utc_valid": ("date and time valid", "日期時間有效"), "utc_invalid": ("not yet valid", "還不可信"),
    "rate_fmt": ("NAV-PVT {r:.1f}/s ({a:.1f} s ago){n}", "NAV-PVT {r:.1f} 筆/s（{a:.1f} s 前）{n}"),
    "nmea_fmt": (" · NMEA {r:.0f}/s", " · NMEA {r:.0f} 句/s"),
    "sat_title": ("Satellites: C/N0 (dBHz), green = in the fix", "衛星：C/N0（dBHz），綠色 = 參與定位"),
    "sat_none": ("no NAV-SAT yet", "還沒有 NAV-SAT"),
    "sat_legend": ("{u} in the fix of {n} seen · G GPS, E Galileo, C BeiDou, J QZSS, S SBAS, R GLONASS",
                   "看到 {n} 顆，{u} 顆參與定位 · G GPS、E Galileo、C 北斗、J QZSS、S SBAS、R GLONASS"),
    "version": ("Version", "版本"),
    "hot": ("Hot start", "熱啟動"), "warm": ("Warm start", "溫啟動"), "cold": ("Cold start", "冷啟動"),
    "start_q": ("{k} {g}? It drops its fix and finds it again (a cold start forgets the satellites it knew: "
                "outdoors, about 30 s or more).",
                "{g}{k}？它會丟掉定位再重新找（冷啟動會忘掉已知的衛星：在室外約 30 s 以上）。"),
    "confirm": ("Confirm", "確認"),
    "no_data": ("no data", "無資料"),
    "note": ("Nothing here is set or saved on the GPS. While it doesn't send NAV-PVT by itself (from the factory "
             "it sends only NMEA), this window asks for it. On a sensor hub board the board only passes the bytes; "
             "its driver (mega_hub_node.py with hub_gps.py) sets the GPS up in its RAM.",
             "這裡不會改 GPS 的設定，也不會存。GPS 沒有自己送 NAV-PVT 時（出廠只送 NMEA），這個視窗會主動要。"
             "接在集線板上時，板子只轉送 bytes；它的驅動（mega_hub_node.py 加 hub_gps.py）才會把設定寫進 GPS 的 RAM。"),
    "log_ready": ("Ready. A driver that has the port open (mega_hub_node.py on a sensor hub board) has to let go "
                  "of it first.",
                  "就緒。有驅動開著序列埠時（集線板的 mega_hub_node.py），要先讓它放開。"),
    "log_connecting": ("Connecting to {p}…", "連線到 {p}…"),
    "log_listening": ("Listening for the GPS at each baud…", "在各個鮑率聽 GPS…"),
    "log_direct": ("{p}: a GPS at {b} baud", "{p}：{b} baud 有 GPS"),
    "log_hub": ("{p}: {v}", "{p}：{v}"),
    "log_disconnected": ("Disconnected", "已斷線"),
    "log_protocol": ("{p}: the board speaks protocol {v}, this tool {w}. Upload mega_hub firmware 0.3.0 to it "
                     "(mega_hub/firmware/firmware.sh build, then upload).",
                     "{p}：板子用的是協定 {v}，這個工具是協定 {w}。請燒 mega_hub 韌體 0.3.0"
                     "（mega_hub/firmware/firmware.sh build，再 upload）。"),
    "log_port_busy": ("{p} is held by another program (a driver such as mega_hub_node.py?): let it go first.",
                      "{p} 被別的程式佔用（mega_hub_node.py 之類的驅動？）：先讓它放開。"),
    "log_lost": ("Link lost: {e}", "連線中斷：{e}"),
    "log_error": ("Error: {e}", "錯誤：{e}"),
    "log_start": ("{g}: {k} sent", "{g}：已送出{k}"),
    "log_version": ("{g}: {v}", "{g}：{v}"),
    "log_unhandled": ("Unexpected error: {e}", "未預期的錯誤：{e}"),
}


def tr(key: str, **fmt) -> str:
    pair = STRINGS.get(key)
    text = pair[LANG] if pair else key
    return text.format(**fmt) if fmt else text


class SatBars(QWidget):
    """One bar per satellite: its C/N0; green when it is in the fix."""

    def __init__(self):
        super().__init__()
        self.sats = None
        self.setMinimumHeight(220)

    def set_sats(self, sats):
        self.sats = sats
        self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        left, top, bottom = 34, 18, 34
        plot_h = h - top - bottom
        p.fillRect(self.rect(), QColor("#ffffff"))
        for db in (10, 20, 30, 40, 50):
            y = top + plot_h * (1 - db / CNO_MAX)
            p.setPen(QPen(QColor("#dee2e6")))
            p.drawLine(left, int(y), w - 6, int(y))
            p.setPen(QPen(QColor("#868e96")))
            p.drawText(QRectF(0, y - 8, left - 4, 16), Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter, str(db))
        p.setPen(QPen(QColor("#495057")))
        p.drawText(QRectF(left, 0, w - left, top), Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter, tr("sat_title"))
        if not self.sats:
            p.drawText(QRectF(left, top, w - left, plot_h), Qt.AlignmentFlag.AlignCenter, tr("sat_none"))
            return
        sats = sorted(self.sats, key=lambda s: (s['gnss'], s['sv']))
        step = (w - left - 6) / len(sats)
        bar = max(2.0, min(22.0, step * 0.75))
        for i, s in enumerate(sats):
            x = left + i * step + (step - bar) / 2
            height = plot_h * min(s['cno'], CNO_MAX) / CNO_MAX
            colour = "#2f9e44" if s['used'] else "#74c0fc" if s['cno'] else "#ced4da"
            p.fillRect(QRectF(x, top + plot_h - height, bar, max(height, 1.0)), QColor(colour))
            p.setPen(QPen(QColor("#495057")))
            if s['cno'] and step >= 14:
                p.drawText(QRectF(x - 6, top + plot_h - height - 14, bar + 12, 14), Qt.AlignmentFlag.AlignCenter, str(s['cno']))
            if step >= 14:
                p.drawText(QRectF(x - 8, top + plot_h + 2, bar + 16, 14), Qt.AlignmentFlag.AlignCenter,
                           f"{SYSTEM_LETTER.get(s['gnss'], '?')}{s['sv']}")
        p.drawText(QRectF(left, h - 16, w - left, 16), Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
                   tr("sat_legend", u=sum(1 for s in sats if s['used']), n=len(sats)))


class GpsPanel(QGroupBox):
    """One GPS: its fields, its satellites and its buttons; `source` is a ublox.DirectGps or HubGps, or None."""

    def __init__(self, window):
        super().__init__()
        self.window, self.source, self.title_key = window, None, "gps_direct"
        self.polled = self.version_asked = 0.0
        col = QVBoxLayout(self)
        form = QFormLayout()
        self.fields, self.labels = {}, {}
        for key in FIELDS:
            self.labels[key], self.fields[key] = QLabel(), QLabel("—")
            self.fields[key].setFont(MONO)
            self.fields[key].setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            form.addRow(self.labels[key], self.fields[key])
        col.addLayout(form)
        self.bars = SatBars()
        col.addWidget(self.bars, 1)
        row = QHBoxLayout()
        self.buttons = {}
        for key in ("version", "hot", "warm", "cold"):
            b = QPushButton()
            b.clicked.connect(lambda _c=False, k=key: self.on_button(k))
            self.buttons[key] = b
            row.addWidget(b)
        row.addStretch(1)
        col.addLayout(row)

    def retranslate(self):
        self.setTitle(tr(self.title_key))
        for key in FIELDS:
            self.labels[key].setText(tr(key))
        for key, b in self.buttons.items():
            b.setText(tr(key))
        self.bars.update()

    def on_button(self, key):
        if self.source is None or not self.source.is_open:
            return
        if key == "version":
            self.source.send(ublox.ubx(*ublox.MON_VER))
            self.version_asked = time.monotonic()
        elif self.window.confirm(tr("start_q", k=tr(key), g=tr(self.title_key))):
            self.source.send(ublox.gps_restart(key))
            self.window.log(tr("log_start", g=tr(self.title_key), k=tr(key)))

    def tick(self, now):
        src = self.source
        if src is None or not src.is_open:
            for v in self.fields.values():
                v.setText("—")
            self.bars.set_sats(None)
            return
        got = src.pvt()
        if now - self.polled >= POLL:                       # its satellites, once a second
            src.send(ublox.ubx(*ublox.NAV_SAT))
            self.polled = now
        ver = src.latest(ublox.MON_VER)
        if ver and self.version_asked and ver[0] >= self.version_asked:
            self.version_asked = 0.0
            self.window.log(tr("log_version", g=tr(self.title_key), v=ublox.mon_ver(ver[1])))
        sat = src.latest(ublox.NAV_SAT)
        self.bars.set_sats(ublox.nav_sat(sat[1]) if sat and now - sat[0] < 3 * POLL else None)
        if not got or not got[1]:
            for v in self.fields.values():
                v.setText(tr("no_data"))
            nmea = src.nmea_rate()
            if nmea:
                self.fields["f_rate"].setText(tr("nmea_fmt", r=nmea).lstrip(' ·'))
            return
        at, pvt = got
        kinds = tr("fix_types").split('|')
        fixed = pvt['fix_ok'] and pvt['fix_type'] in (2, 3, 4)
        f = self.fields
        f["f_fix"].setText(tr("fix_fmt", t=kinds[pvt['fix_type']] if pvt['fix_type'] < len(kinds) else str(pvt['fix_type']),
                              ok=tr("fix_ok") if pvt['fix_ok'] else tr("fix_bad")))
        f["f_fix"].setStyleSheet("color:#2f9e44;" if fixed else "color:#e8590c;")
        f["f_sats"].setText(str(pvt['num_sv']))
        f["f_pos"].setText(f"{pvt['lat']:.7f}, {pvt['lon']:.7f}" if fixed else "—")
        f["f_height"].setText(tr("height_fmt", e=pvt['height_m'], m=pvt['h_msl_m']) if fixed else "—")
        f["f_acc"].setText(tr("acc_fmt", h=pvt['h_acc_m'], v=pvt['v_acc_m']) if fixed else "—")
        f["f_speed"].setText(tr("speed_fmt", s=pvt['ground_speed'], d=pvt['head_mot_deg']) if fixed else "—")
        f["f_dop"].setText(f"{pvt['p_dop']:.2f}" if fixed else "—")
        y, mo, d, h, mi, s = pvt['utc']
        f["f_utc"].setText(tr("utc_fmt", y=y, mo=mo, d=d, h=h, mi=mi, s=s,
                              v=tr("utc_valid") if pvt['valid'] & 0x03 == 0x03 else tr("utc_invalid")))
        nmea = src.nmea_rate()
        f["f_rate"].setText(tr("rate_fmt", r=src.pvt_rate(), a=now - at, n=tr("nmea_fmt", r=nmea) if nmea else ""))


class MainWindow(QMainWindow):

    def __init__(self):
        super().__init__()
        self.resize(1320, 840)
        self.hub = ublox.hub_module()
        self.link = None                # hub.Link while connected through a board
        self.direct = None              # ublox.DirectGps while connected directly
        self._hub_logged = self._hub_asked = False
        root = QWidget()
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.addLayout(self._build_topbar())
        self.panel_row = QHBoxLayout()
        self.panels = []                # one per GPS: made as many as needed (panels_for)
        self.hub_gps = []               # ublox.HubGps while connected through a board
        self.panels_for(1)
        outer.addLayout(self.panel_row, 1)
        self.note = QLabel()
        self.note.setWordWrap(True)
        self.note.setStyleSheet("color:#868e96;")
        outer.addWidget(self.note)
        self.log_view = QTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumHeight(110)
        self.log_view.setFont(MONO)
        outer.addWidget(self.log_view)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(100)
        self._how_changed()
        self.retranslate()
        self.refresh_ports()
        self.log(tr("log_ready"))

    # ---------------- helpers
    def log(self, message: str):
        self.log_view.append(f"[{time.strftime('%H:%M:%S')}] {message}")
        self.log_view.verticalScrollBar().setValue(self.log_view.verticalScrollBar().maximum())

    def confirm(self, text: str) -> bool:
        return QMessageBox.question(self, tr("confirm"), text) == QMessageBox.StandardButton.Yes

    def _build_topbar(self):
        bar = QHBoxLayout()
        self.lbl_how = QLabel()
        bar.addWidget(self.lbl_how)
        self.how_box = QComboBox()
        self.how_box.addItems(["", ""])
        self.how_box.currentIndexChanged.connect(self._how_changed)
        bar.addWidget(self.how_box)
        self.lbl_port = QLabel()
        bar.addWidget(self.lbl_port)
        self.port_box = QComboBox()
        self.port_box.setEditable(True)
        self.port_box.setMinimumWidth(260)
        bar.addWidget(self.port_box)
        self.lbl_baud = QLabel()
        bar.addWidget(self.lbl_baud)
        self.baud_box = QComboBox()
        self.baud_box.addItems([""] + [str(b) for b in ublox.BAUDS])
        bar.addWidget(self.baud_box)
        self.lbl_uarts = QLabel()
        bar.addWidget(self.lbl_uarts)
        self.uarts_edit = QLineEdit("1,2")
        self.uarts_edit.setMaximumWidth(70)
        self.uarts_edit.editingFinished.connect(self._how_changed)
        bar.addWidget(self.uarts_edit)
        self.btn_refresh = QPushButton()
        self.btn_refresh.clicked.connect(self.refresh_ports)
        bar.addWidget(self.btn_refresh)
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

    def via_hub(self) -> bool:
        return self.how_box.currentIndex() == 1

    def _how_changed(self, *_):
        if self.is_open():
            self.disconnect_()
            self.update_conn()
        hub = self.via_hub()
        self.lbl_uarts.setVisible(hub)
        self.uarts_edit.setVisible(hub)
        uarts = self.uarts() if hub else [None]
        self.panels_for(len(uarts))
        for k, p in enumerate(self.panels):
            p.setVisible(k < len(uarts))
            p.title_key = f"Serial{uarts[k]}" if hub and k < len(uarts) else "gps_direct"
            p.retranslate()

    def panels_for(self, n):
        """At least n panels (one per GPS shown)."""
        while len(self.panels) < n:
            panel = GpsPanel(self)
            self.panels.append(panel)
            self.panel_row.addWidget(panel, 1)

    def uarts(self):
        """The UARTs typed in (the board's: Serial1-3 on a Mega), each once, in that order."""
        board = self.hub.UARTS if self.hub else (1, 2, 3)
        out = []
        for part in self.uarts_edit.text().replace(" ", "").split(","):
            if part.isdigit() and int(part) in board and int(part) not in out:
                out.append(int(part))
        return out or [board[0]]

    # ---------------- language
    def toggle_language(self):
        global LANG
        LANG = ZH if LANG == EN else EN
        self.retranslate()

    def retranslate(self):
        self.setWindowTitle(tr("app_title"))
        self.lbl_how.setText(tr("how"))
        self.how_box.setItemText(0, tr("how_direct"))
        self.how_box.setItemText(1, tr("how_hub") if self.hub else tr("how_no_hub"))
        self.lbl_port.setText(tr("port"))
        self.lbl_baud.setText(tr("baud"))
        self.lbl_uarts.setText(tr("uarts"))
        self.baud_box.setItemText(0, tr("auto"))
        self.btn_refresh.setText(tr("refresh"))
        self.btn_lang.setText(tr("lang_btn"))
        self.note.setText(tr("note"))
        for p in self.panels:
            p.retranslate()
        self.update_conn()

    # ---------------- connection
    def refresh_ports(self):
        current = self.port_box.currentText()
        self.port_box.clear()
        for p in ublox.serial_ports():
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

    def is_open(self) -> bool:
        return bool((self.link and self.link.is_open) or (self.direct and self.direct.is_open))

    def disconnect_(self):
        for p in self.panels:
            p.source = None
        for g in self.hub_gps:
            g.close()
        self.hub_gps = []
        if self.link:
            self.link.close()
        if self.direct:
            self.direct.close()
        self.link = self.direct = None

    def toggle_connect(self):
        if self.is_open():
            self.disconnect_()
            self.log(tr("log_disconnected"))
            self.update_conn()
            return
        port = self.selected_port()
        if not port:
            return
        self.log(tr("log_connecting", p=port))
        try:
            if self.via_hub():
                if not self.hub:
                    return
                self._how_changed()
                baud = int(self.baud_box.currentText()) if self.baud_box.currentIndex() > 0 else 38400
                self.link = self.hub.Link()
                self.hub_gps = [ublox.HubGps(self.link, uart, baud) for uart in self.uarts()]
                for panel, gps in zip(self.panels, self.hub_gps):
                    panel.source = gps
                self.link.open(port)
                self._hub_logged = self._hub_asked = False
            else:
                baud = int(self.baud_box.currentText()) if self.baud_box.currentIndex() > 0 else 0
                if not baud:
                    self.log(tr("log_listening"))
                    QApplication.processEvents()
                self.direct = ublox.DirectGps()
                b = self.direct.open(port, baud)
                self.panels[0].source = self.direct
                self.log(tr("log_direct", p=port, b=b))
        except Exception as e:
            text = str(e)
            self.log(tr("log_port_busy", p=port) if "exclusively lock" in text or "Resource temporarily" in text
                     else tr("log_error", e=text))
            self.disconnect_()
        self.update_conn()

    def update_conn(self):
        self.btn_connect.setText(tr("disconnect") if self.is_open() else tr("connect"))
        if self.link and self.link.is_open:
            v = self.link.version
            self.lbl_conn.setText(tr("conn_hub", p=self.link.port, v=v[1] if v else tr("hub_waiting")))
        elif self.direct and self.direct.is_open:
            self.lbl_conn.setText(tr("conn_direct", p=self.direct.port, b=self.direct.baud))
        else:
            self.lbl_conn.setText(tr("not_connected"))

    def _tick(self):
        for src in (self.link, self.direct):
            if src and src.is_open and src.error:
                wrong = getattr(src, "wrong_protocol", None)
                self.log(tr("log_protocol", p=src.port, v=wrong, w=self.hub.PROTOCOL) if wrong is not None
                         else tr("log_lost", e=src.error))
                self.disconnect_()
                self.update_conn()
        if (self.link and self.link.is_open and not self.link.version and not self._hub_asked and
                time.monotonic() - self.link.opened_at > 3.0):
            self._hub_asked = True              # its start-up version went missing (or it didn't restart)
            self.link.ask_version()
        if self.link and self.link.is_open and self.link.version and not self._hub_logged:
            self._hub_logged = True
            self.log(tr("log_hub", p=self.link.port, v=self.link.version[1]))
            self.update_conn()
        now = time.monotonic()
        for p in self.panels:
            if p.isVisible():
                p.tick(now)

    def closeEvent(self, event):
        try:
            self.disconnect_()
        except Exception:
            pass
        event.accept()


def main():
    global LANG
    ap = argparse.ArgumentParser(description="u-blox MAX-M10S GPS console")
    ap.add_argument("--lang", choices=["en", "zh"], default="en", help="startup language (default: en)")
    ap.add_argument("--port", default="", help="connect to this port at start")
    ap.add_argument("--hub", action="store_true", help="the port is a sensor hub board's")
    ap.add_argument("--uarts", default="", help="on a board: the GPS's UARTs, e.g. 1,2 (default 1,2)")
    ap.add_argument("--baud", type=int, default=0,
                    help="the GPS's baud (default: direct, found by listening; on a board, 38400)")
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
    if args.uarts:
        window.uarts_edit.setText(args.uarts)
    if args.hub:
        window.how_box.setCurrentIndex(1)
    window._how_changed()
    if args.baud:
        i = window.baud_box.findText(str(args.baud))
        if i >= 0:
            window.baud_box.setCurrentIndex(i)
    if args.port:
        window.port_box.setEditText(args.port)
        QTimer.singleShot(0, window.toggle_connect)
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
