#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Arduino Mega (mega_hub) console: the board itself, in a PyQt6 window, laid out like ydlidar_tmini_plus's
tmini_ui.py.

    python3 mega_ui.py                                                # English (default)
    python3 mega_ui.py --lang zh --port /dev/ttyUSB0                  # 繁體中文, connect at start

Its firmware version and uptime; the link (bytes a second, packets with a bad CRC); how much its clock drifts
from this machine's. Each UART (Serial1-3) and the analog pins: start them here (a baud, the pins), and see
what comes: bytes a second here, the board's own counters (bytes, packets, times its input buffer was full),
the last bytes; the pins' volts. Ask it for its version, or restart it (connecting again restarts it). A
sensor's own window reads it through the board: ublox_max_m10s's gps_ui.py, gp2y0a02_ir's ir_ui.py.

The port is opened exclusively: a driver that has it open (mega_hub_node.py) has to let go of it first.
"""

from __future__ import annotations

import argparse
import os
import sys
import time
import traceback
from typing import Callable, Dict

try:
    from PyQt6.QtCore import Qt, QTimer
    from PyQt6.QtGui import QFont
    from PyQt6.QtWidgets import (
        QApplication, QComboBox, QFormLayout, QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QMainWindow,
        QMessageBox, QPushButton, QTextEdit, QVBoxLayout, QWidget,
    )
except ImportError as exc:  # pragma: no cover
    raise SystemExit(
        "PyQt6 not installed. Run `pip install PyQt6` or `sudo apt install python3-pyqt6`.\n"
        "On Ubuntu you may also need: sudo apt install libxcb-cursor0") from exc

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hub  # noqa: E402

MONO = QFont("monospace")
EN, ZH = 0, 1

COMMON: Dict[str, tuple] = {
    "port": ("Port", "序列埠"),
    "refresh": ("Refresh", "重新整理"),
    "connect": ("Connect", "連線"),
    "disconnect": ("Disconnect", "斷線"),
    "lang_btn": ("中文", "English"),
    "not_connected": ("not connected", "未連線"),
    "connected": ("{port} · {v}", "{port} · {v}"),
    "waiting": ("waiting for the Mega to restart (about 2 s)", "等 Mega 重開（約 2 s）"),
    "confirm": ("Confirm", "確認"),
    "yes": ("yes", "是"), "no": ("no", "否"),
    "log_ready": ("Ready. A driver that has the board's port open (mega_hub_node.py) has to let go of it first.",
                  "就緒。有驅動（mega_hub_node.py）開著板子的序列埠時，要先讓它放開。"),
    "log_connecting": ("Connecting to {p}… (the Mega restarts)", "連線到 {p}…（Mega 會重開）"),
    "log_connected": ("{p}: {v}", "{p}：{v}"),
    "log_disconnected": ("Disconnected", "已斷線"),
    "log_port_busy": ("{p} is held by another program (a driver such as mega_hub_node.py?): let it go first.",
                      "{p} 被別的程式佔用（mega_hub_node.py 之類的驅動？）：先讓它放開。"),
    "log_lost": ("Link lost: {e}", "連線中斷：{e}"),
    "log_protocol": ("{p}: the board speaks protocol {v}, this tool {w}. Upload mega_hub firmware 0.3.0: "
                     "mega_hub/firmware/firmware.sh build, then upload (with the port free).",
                     "{p}：板子用的是協定 {v}，這個工具是協定 {w}。請燒 mega_hub 韌體 0.3.0："
                     "mega_hub/firmware/firmware.sh build，再 upload（序列埠要空著）。"),
    "log_error": ("Error: {e}", "錯誤：{e}"),
    "log_unhandled": ("Unexpected error: {e}", "未預期的錯誤：{e}"),
    "no_data": ("no data", "無資料"),
}


class MegaWindow(QMainWindow):
    """The port bar, the log, the link and a 10 Hz tick; MegaUi adds STRINGS, build_body() and on_tick()."""

    STRINGS: Dict[str, tuple] = {}
    TITLE = "app_title"
    lang = EN

    def __init__(self):
        super().__init__()
        self.link = hub.Link()
        self.strings = {**COMMON, **self.STRINGS}
        self._texts: list = []             # (setter, key) for retranslate
        self._version_logged = False
        self._version_asked = False
        root = QWidget()
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.addLayout(self._build_topbar())
        outer.addWidget(self.build_body(), 1)
        self.log_view = QTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumHeight(110)
        self.log_view.setFont(MONO)
        outer.addWidget(self.log_view)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(100)
        self.retranslate()
        self.refresh_ports()
        self.log(self.tr_("log_ready"))

    # ---------------- texts
    def tr_(self, key: str, **fmt) -> str:
        pair = self.strings.get(key)
        text = pair[self.lang] if pair else key
        return text.format(**fmt) if fmt else text

    def t(self, setter: Callable, key: str):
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
        v.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        return v

    def log(self, message: str):
        self.log_view.append(f"[{time.strftime('%H:%M:%S')}] {message}")
        self.log_view.verticalScrollBar().setValue(self.log_view.verticalScrollBar().maximum())

    def confirm(self, text: str) -> bool:
        return QMessageBox.question(self, self.tr_("confirm"), text) == QMessageBox.StandardButton.Yes

    # ---------------- layout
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

    def build_body(self) -> QWidget:          # the UI's own part
        return QWidget()

    def on_tick(self):                         # every 100 ms
        pass

    def on_retranslate(self):                  # after the language changed
        pass

    # ---------------- language
    def toggle_language(self):
        type(self).lang = ZH if self.lang == EN else EN
        self.retranslate()

    def retranslate(self):
        self.setWindowTitle(self.tr_(self.TITLE))
        for setter, key in self._texts:
            setter(self.tr_(key))
        self.btn_lang.setText(self.tr_("lang_btn"))
        self.update_conn()
        self.on_retranslate()

    # ---------------- connection
    def refresh_ports(self):
        current = self.port_box.currentText()
        self.port_box.clear()
        for p in hub.find_ports():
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
        if self.link.is_open:
            self.link.close()
            self.log(self.tr_("log_disconnected"))
            self.update_conn()
            return
        port = self.selected_port()
        if not port:
            return
        self.log(self.tr_("log_connecting", p=port))
        try:
            self.link.open(port)
        except Exception as e:
            text = str(e)
            self.log(self.tr_("log_port_busy", p=port) if "exclusively lock" in text or "Resource temporarily" in text
                     else self.tr_("log_error", e=text))
        self._version_logged = self._version_asked = False
        self.update_conn()

    def update_conn(self):
        self.btn_connect.setText(self.tr_("disconnect") if self.link.is_open else self.tr_("connect"))
        if not self.link.is_open:
            self.lbl_conn.setText(self.tr_("not_connected"))
            return
        version = self.link.version
        self.lbl_conn.setText(self.tr_("connected", port=self.link.port,
                                       v=version[1] if version else self.tr_("waiting")))

    def _tick(self):
        if self.link.is_open and self.link.error:
            wrong = self.link.wrong_protocol
            self.log(self.tr_("log_protocol", p=self.link.port, v=wrong, w=hub.PROTOCOL) if wrong is not None
                     else self.tr_("log_lost", e=self.link.error))
            self.link.close()
            self.update_conn()
        if (self.link.is_open and not self.link.version and not self._version_asked and
                time.monotonic() - self.link.opened_at > 3.0):
            self._version_asked = True            # its start-up version went missing (or it didn't restart)
            self.link.ask_version()
        if self.link.is_open and self.link.version and not self._version_logged:
            self._version_logged = True
            self.log(self.tr_("log_connected", p=self.link.port, v=self.link.version[1]))
            self.update_conn()
        self.on_tick()

    def closeEvent(self, event):
        try:
            self.link.close()
        except Exception:
            pass
        event.accept()


def run(window_cls, description: str):
    """main() of a UI: --lang, --port (connect at start)."""
    ap = argparse.ArgumentParser(description=description)
    ap.add_argument("--lang", choices=["en", "zh"], default="en", help="startup language (default: en)")
    ap.add_argument("--port", default="", help="connect to this port at start (e.g. /dev/ttyUSB0)")
    args, qt_args = ap.parse_known_args()
    window_cls.lang = ZH if args.lang == "zh" else EN
    app = QApplication([sys.argv[0]] + qt_args)
    window = window_cls()

    def on_unhandled(exc_type, exc, tb):
        traceback.print_exception(exc_type, exc, tb)
        try:
            window.log(window.tr_("log_unhandled", e=f"{exc_type.__name__}: {exc}"))
        except Exception:
            pass
    sys.excepthook = on_unhandled
    if args.port:
        window.port_box.setEditText(args.port)
        QTimer.singleShot(0, window.toggle_connect)
    window.show()
    sys.exit(app.exec())


CHANNELS = [f'Serial{u}' for u in hub.UARTS] + ['analog']
COLUMNS = ['c_set', 'c_rate', 'c_board', 'c_last']


class MegaUi(MegaWindow):
    TITLE = "app_title"
    STRINGS = {
        "app_title": ("Arduino Mega Console (mega_hub)", "Arduino Mega 控制台（mega_hub）"),
        "grp_board": ("Board", "板子"),
        "b_version": ("Firmware", "韌體"),
        "b_protocol": ("Protocol", "協定版本"),
        "b_uptime": ("Running for", "已開機"),
        "b_link": ("Link", "傳輸"),
        "b_drift": ("Its clock", "它的時鐘"),
        "uptime_fmt": ("{s:.0f} s", "{s:.0f} s"),
        "link_fmt": ("{kb:.1f} kB/s · {e} packets with a bad CRC", "{kb:.1f} kB/s · {e} 個封包 CRC 錯誤"),
        "drift_slow": ("{p:.0f} ppm slower than this machine", "比這台電腦慢 {p:.0f} ppm"),
        "drift_fast": ("{p:.0f} ppm faster than this machine", "比這台電腦快 {p:.0f} ppm"),
        "drift_wait": ("measuring (a few s)", "量測中（幾秒）"),
        "protocol_bad": ("{v}: this tool speaks {w}", "{v}：這個工具用的是 {w}"),
        "grp_channels": ("UARTs and analog pins", "UART 和類比腳"),
        "grp_pins": ("Analog pins (each one's median of 3 reads)", "類比腳（每腳最近 3 次讀值的中位數）"),
        "pins_none": ("no pins read: set them above", "沒有讀任何腳：在上面設定"),
        "analog_last": ("{n} pins", "{n} 支腳"),
        "c_set": ("Run at", "設定"),
        "c_rate": ("Here", "這邊收到"),
        "c_board": ("The board's counts", "板子的計數"),
        "c_last": ("Last", "最後收到"),
        "off": ("off", "關"),
        "pins_hint": ("pins, e.g. 0-5", "腳位，例如 0-5"),
        "uart_rate": ("{b:.0f} B/s", "{b:.0f} B/s"),
        "uart_board": ("{n} bytes · {p} packets · buffer full {f}", "{n} bytes · {p} 包 · 緩衝滿 {f}"),
        "analog_rate": ("{r:.0f} /s", "{r:.0f} 筆/s"),
        "analog_board": ("{p} packets · every {s} ms, sent every {t} ms", "{p} 包 · 每 {s} ms 讀、每 {t} ms 送"),
        "ch_note": ("After a start nothing runs: set a UART's baud or the pins to see what comes (Serial1 RX1 D19 "
                    "TX1 D18, Serial2 RX2 D17 TX2 D16, Serial3 RX3 D15 TX3 D14; A0-A15). Buffer full: times its "
                    "64-byte input buffer was full, so bytes were lost. Last: a UART's last bytes as text (. for the "
                    "rest); the pins: how many, their volts below.",
                    "開機後什麼都不跑：設 UART 的鮑率或類比腳，才看得到資料（Serial1 RX1 D19、TX1 D18，Serial2 RX2 D17、"
                    "TX2 D16，Serial3 RX3 D15、TX3 D14；A0–A15）。緩衝滿：64 bytes 的輸入緩衝滿了的次數，有 byte 掉了。"
                    "最後收到：UART 最後的 bytes 當文字看（其他的是 .）；類比腳：幾支，電壓在下面。"),
        "ask_version": ("Ask its version", "問版本"),
        "restart": ("Restart the Mega", "重開 Mega"),
        "restart_q": ("Restart the Mega? Its data stops for about 2 s; what is set here starts again.",
                      "重開 Mega？資料會停約 2 s，這裡設的會重新開始。"),
        "fw_note": ("The firmware: mega_hub/firmware/firmware.sh build, then upload (disconnect here first). A sensor's "
                    "own window reads it through the board: ublox_max_m10s's gps_ui.py, gp2y0a02_ir's ir_ui.py.",
                    "韌體：mega_hub/firmware/firmware.sh build，再 upload（先在這裡斷線）。感測器自己的視窗也能經板子讀它："
                    "ublox_max_m10s 的 gps_ui.py、gp2y0a02_ir 的 ir_ui.py。"),
        "log_restarting": ("Restarting the Mega…", "重開 Mega…"),
        "log_asked": ("Asked for its version", "已經問版本"),
        "log_uart": ("Serial{u}: {b}", "Serial{u}：{b}"),
        "log_pins": ("Analog pins: {p}", "類比腳：{p}"),
        "log_bad_pins": ("Pins {t}: {e}", "腳位 {t}：{e}"),
    }

    def __init__(self):
        self._bytes = (time.monotonic(), 0)
        self._kbps = 0.0
        super().__init__()
        self.resize(1100, 780)

    def build_body(self) -> QWidget:
        body = QWidget()
        box = QVBoxLayout(body)
        g, form = self.group("grp_board", QFormLayout)
        self.board = {}
        for key, title in (("version", "b_version"), ("protocol", "b_protocol"), ("uptime", "b_uptime"),
                           ("link", "b_link"), ("drift", "b_drift")):
            self.board[key] = self.value()
            form.addRow(self.label(title), self.board[key])
        box.addWidget(g)

        g, grid = self.group("grp_channels", QGridLayout)
        for j, key in enumerate(COLUMNS):
            grid.addWidget(self.label(key), 0, j + 1)
        self.cells, self.baud_boxes = {}, {}
        for i, name in enumerate(CHANNELS):
            grid.addWidget(QLabel(name), i + 1, 0)
            if name == 'analog':
                self.pins_edit = QLineEdit()
                self.t(self.pins_edit.setPlaceholderText, "pins_hint")
                self.pins_edit.editingFinished.connect(self.set_pins)
                grid.addWidget(self.pins_edit, i + 1, 1)
            else:
                uart = int(name[-1])
                combo = QComboBox()
                combo.addItems([""] + [str(b) for b in hub.BAUDS])
                combo.setEditable(True)
                combo.activated.connect(lambda _i, u=uart: self.set_baud(u))
                combo.lineEdit().editingFinished.connect(lambda u=uart: self.set_baud(u))
                self.baud_boxes[uart] = combo
                grid.addWidget(combo, i + 1, 1)
            for j, key in enumerate(COLUMNS[1:], 2):
                self.cells[(name, key)] = self.value()
                grid.addWidget(self.cells[(name, key)], i + 1, j)
        grid.setColumnStretch(4, 1)
        grid.addWidget(self.hint("ch_note"), len(CHANNELS) + 1, 0, 1, len(COLUMNS) + 1)
        box.addWidget(g)

        g, self.pin_grid = self.group("grp_pins", QGridLayout)
        self.pin_cells = {}             # pin -> (its label, its value): as many as the board reads
        self.pin_none = self.value()
        self.pin_grid.addWidget(self.pin_none, 0, 0)
        box.addWidget(g)

        row = QHBoxLayout()
        row.addWidget(self.button("ask_version", self.ask_version))
        row.addWidget(self.button("restart", self.restart))
        row.addStretch(1)
        box.addLayout(row)
        box.addWidget(self.hint("fw_note"))
        box.addStretch(1)
        return body

    def set_baud(self, uart: int):
        text = self.baud_boxes[uart].currentText().strip()
        baud = int(text) if text.isdigit() else 0
        if baud != self.link.uarts.get(uart, 0):
            self.link.set_uart(uart, baud)
            self.log(self.tr_("log_uart", u=uart, b=baud or self.tr_("off")))

    def set_pins(self):
        text = self.pins_edit.text()
        try:
            pins = hub.parse_pins(text)
            hub.pins_mask(pins)
        except ValueError as e:
            self.log(self.tr_("log_bad_pins", t=text, e=e))
            return
        if pins != self.link.analog_pins:
            self.link.set_analog(pins)
            self.log(self.tr_("log_pins", p=", ".join(f"A{p}" for p in pins) or self.tr_("off")))

    def ask_version(self):
        if self.link.is_open:
            self.link.ask_version()
            self.log(self.tr_("log_asked"))

    def restart(self):
        if self.link.is_open and self.confirm(self.tr_("restart_q")):
            port = self.link.port
            self.log(self.tr_("log_restarting"))
            self.link.close()
            self.port_box.setEditText(port)
            self.toggle_connect()

    def on_retranslate(self):
        for combo in self.baud_boxes.values():
            combo.setItemText(0, self.tr_("off"))
        self.on_tick()

    def on_tick(self):
        link = self.link
        now = time.monotonic()
        t0, b0 = self._bytes
        if now - t0 >= 1.0:
            self._kbps = (link.bytes_in - b0) / (now - t0) / 1000.0
            self._bytes = (now, link.bytes_in)
        if not link.is_open:
            for v in list(self.board.values()) + list(self.cells.values()):
                v.setText("—")
            self.show_pins({})
            return
        with link.lock:
            version, st, crc = link.version, link.status, link.reader.crc_errors
            tails = {u: bytes(link.tail[u]) for u in hub.UARTS}
            last = link.analog[-1][1] if link.analog else None
        self.board["version"].setText(version[1] if version else self.tr_("waiting"))
        if version:
            bad = version[0] != hub.PROTOCOL
            self.board["protocol"].setText(self.tr_("protocol_bad", v=version[0], w=hub.PROTOCOL) if bad
                                           else str(version[0]))
            self.board["protocol"].setStyleSheet("color:#e03131;" if bad else "")
        self.board["uptime"].setText(self.tr_("uptime_fmt", s=st['uptime_ms'] / 1000) if st else "—")
        self.board["link"].setText(self.tr_("link_fmt", kb=self._kbps, e=crc))
        self.board["link"].setStyleSheet("color:#e03131;" if crc else "")
        drift = link.drift_ppm()
        self.board["drift"].setText(self.tr_("drift_wait") if drift is None else
                                    self.tr_("drift_slow", p=drift) if drift >= 0 else self.tr_("drift_fast", p=-drift))
        for uart in hub.UARTS:
            name, u = f'Serial{uart}', st['uarts'][uart] if st else None
            running = u and u['baud']
            self.cells[(name, "c_rate")].setText(self.tr_("uart_rate", b=link.byte_rate(uart)) if running else "—")
            self.cells[(name, "c_board")].setText(
                self.tr_("uart_board", n=u['bytes'], p=u['packets'], f=u['full']) if u else "—")
            self.cells[(name, "c_board")].setStyleSheet("color:#e03131;" if u and u['full'] else "")
            self.cells[(name, "c_last")].setText(hub.printable(tails[uart][-48:]) if tails[uart] else "—")
        a = st['analog'] if st else None
        self.cells[("analog", "c_rate")].setText(self.tr_("analog_rate", r=link.rate(hub.ANALOG, hub.ANALOG_SOURCE))
                                                 if a and a['pins'] else "—")
        self.cells[("analog", "c_board")].setText(
            self.tr_("analog_board", p=a['packets'], s=a['sample_ms'], t=a['period_ms']) if a and a['pins'] else "—")
        self.cells[("analog", "c_last")].setText(self.tr_("analog_last", n=len(last)) if last else "—")
        self.show_pins(last or {})

    def show_pins(self, volts):
        """A cell for each pin read (four to a row), its volts."""
        pins = sorted(volts)
        if pins != sorted(self.pin_cells):
            for tag, value in self.pin_cells.values():
                for w in (tag, value):
                    self.pin_grid.removeWidget(w)
                    w.deleteLater()
            self.pin_cells = {}
            for k, pin in enumerate(pins):
                tag, value = QLabel(f"A{pin}"), self.value()
                self.pin_grid.addWidget(tag, k // 4 + 1, (k % 4) * 2)
                self.pin_grid.addWidget(value, k // 4 + 1, (k % 4) * 2 + 1)
                self.pin_cells[pin] = (tag, value)
        self.pin_none.setText(self.tr_("pins_none") if self.link.is_open and not pins else "")
        self.pin_none.setVisible(not pins)
        for pin, (_, value) in self.pin_cells.items():
            value.setText(f"{volts[pin]:.3f} V")


def main():
    run(MegaUi, "Arduino Mega (mega_hub) console")


if __name__ == "__main__":
    main()
