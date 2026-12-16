#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SEN0581 (Sipeed MaixSense-A010) ToF console: a PyQt6 window for a010.py, laid out like
ydlidar_tmini_plus's tmini_ui.py.

    python3 a010_ui.py                                                # English (default)
    python3 a010_ui.py --lang zh --port /dev/ttyUSB0                  # 繁體中文, connect at start
    python3 a010_ui.py --config my_robot/a010.yaml                    # another settings file

The module's settings and its own lens (AT+COEFF?); the live depth image in colours (hover over a
pixel for its distance, drag a box for its statistics); the frame rate, lost frames and the link;
the settings (read, set: the module keeps them until it loses power) and a raw AT command; the
driver's settings file (--config; config/a010.yaml by default), which a driver reads when it starts;
saving frames; and a flat-wall check: is a pixel value the depth
along z or the distance along its ray, and how far is the wall from a tape measure's.

Connecting turns the USB output on (and ISP, if it was off: the driver turns it off on exit);
disconnecting puts both back as they were. The port is opened exclusively: a driver that has it open
(a010_node.py) has to let go of it first.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
import traceback
from typing import Callable, Dict, List, Optional, Tuple

try:
    import numpy as np
    from PyQt6.QtCore import QPointF, QRectF, Qt, QThread, QTimer, pyqtSignal
    from PyQt6.QtGui import QColor, QFont, QImage, QPainter, QPalette, QPen
    from PyQt6.QtWidgets import (
        QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QFormLayout, QGridLayout,
        QGroupBox, QHBoxLayout, QLabel, QLineEdit, QMainWindow, QMessageBox, QPushButton, QSpinBox,
        QSplitter, QTabWidget, QTextEdit, QVBoxLayout, QWidget,
    )
except ImportError as exc:  # pragma: no cover
    raise SystemExit(
        "PyQt6 and numpy are needed: `pip install PyQt6 numpy` or `sudo apt install python3-pyqt6 "
        "python3-numpy`.\nOn Ubuntu you may also need: sudo apt install libxcb-cursor0") from exc

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from a010 import (  # noqa: E402
    A010, ANSWER_END, BINNING, COEFF_END, CONFIG_PATH, DISP_LCD, DISP_UART, DISP_USB, LCD_FPS, RANGE_MAX,
    RANGE_MIN, UART_BAUDS, ToFError, colour_lut, find_ports, intrinsics, lost_frames, lut, max_fps,
    median_depth, new_frames, read_config, port_name, turbo, usb_serial, wall_fit, write_config,
)

MONO = QFont("monospace")
EN, ZH = 0, 1
LANG = EN
CONFIG_FILE = CONFIG_PATH      # --config: the settings file

STRINGS: Dict[str, tuple] = {
    "app_title": ("SEN0581 ToF Console", "SEN0581 ToF 控制台"),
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
    "d_name": ("Name", "名稱"), "d_sn": ("USB serial", "USB 序號"), "d_mode": ("Mode", "模式"),
    "d_lens": ("Lens (AT+COEFF?)", "鏡頭（AT+COEFF?）"),
    "mode_fmt": ("{n}×{n} · FPS {fps} · UNIT {unit} · ISP {isp}", "{n}×{n} · FPS {fps} · UNIT {unit} · ISP {isp}"),
    "lens_fmt": ("fx {fx:.2f} · fy {fy:.2f} · centre {cx:.2f}, {cy:.2f} (of 100×100)",
                 "fx {fx:.2f} · fy {fy:.2f} · 中心 {cx:.2f}, {cy:.2f}（100×100 的）"),
    "lens_none": ("no answer: the data sheet's field of view is used", "沒有回應：改用規格書的視角"),
    "grp_live": ("Live", "即時資料"),
    "l_out": ("USB output", "USB 輸出"),
    "l_rate": ("Frame rate", "幀率"),
    "l_lost": ("Lost (last 10 s)", "掉幀（最近 10 秒）"),
    "l_link": ("Link", "傳輸"),
    "l_valid": ("With a distance", "有距離的點"),
    "l_centre": ("Centre pixel", "中央的點"),
    "l_near": ("Nearest", "最近的點"),
    "l_raw": ("Temperatures, exposure, error (raw)", "溫度、曝光、錯誤碼（原始值）"),
    "on": ("on", "開"), "off": ("off", "關"),
    "rate_fmt": ("{r:.2f} new/s · {s:.2f} sent/s (the latest again when there's no new one) · FPS {fps}",
                 "每秒 {r:.2f} 幀新的 · 送了 {s:.2f} 幀（沒有新的時重送最新那幀）· FPS 設 {fps}"),
    "lost_fmt": ("{n} frames (frame ids) · {e} bad checksums in all", "{n} 幀（看幀編號）· 總共 {e} 個 checksum 錯誤"),
    "link_fmt": ("{kb:.1f} kB/s (it carries about 150)", "{kb:.1f} kB/s（上限約 150）"),
    "valid_fmt": ("{p:.0f} % of {n}", "{n} 點中 {p:.0f} %"),
    "near_fmt": ("{d:.3f} m at row {r}, col {c}", "{d:.3f} m，第 {r} 列、第 {c} 行"),
    "raw_fmt": ("sensor {s} · driver {d} · exposure {x} · error {e}", "感測器 {s} · 驅動 {d} · 曝光 {x} · 錯誤碼 {e}"),
    "start": ("Start", "開始"),
    "stop": ("Stop", "停止"),
    "no_data": ("no data", "無資料"),
    "none": ("no distance", "沒有距離"),
    # tabs
    "tab_depth": ("Depth", "深度圖"),
    "tab_settings": ("Settings", "設定"),
    "tab_wall": ("Flat wall", "平牆檢查"),
    # depth
    "v_near": ("red at ", "紅色 "),
    "v_far": ("blue at ", "藍色 "),
    "v_pause": ("Pause", "暫停"),
    "v_save": ("Save frames…", "存下影像…"),
    "v_hover": ("row {r}, col {c} · value {p} · {d}", "第 {r} 列、第 {c} 行 · 值 {p} · {d}"),
    "v_xyz": ("{z:.3f} m · x {x:+.3f} y {y:+.3f} m", "{z:.3f} m · x {x:+.3f} y {y:+.3f} m"),
    "v_box": ("box rows {r0}-{r1}, cols {c0}-{c1}: {v} of {n} with a distance · median {med:.3f} m · "
              "mean {mean:.3f} m · sd {sd:.1f} mm · {lo:.3f}-{hi:.3f} m",
              "框（第 {r0}–{r1} 列、第 {c0}–{c1} 行）：{n} 點中 {v} 點有距離 · 中位數 {med:.3f} m · "
              "平均 {mean:.3f} m · 標準差 {sd:.1f} mm · {lo:.3f}–{hi:.3f} m"),
    "v_box_none": ("box rows {r0}-{r1}, cols {c0}-{c1}: no distance", "框（第 {r0}–{r1} 列、第 {c0}–{c1} 行）：沒有距離"),
    "v_note": ("As the driver's depth/colored shows it: row 0 at the top; near red, far blue, black no distance; "
               "the cross is the lens centre. Hover over a pixel for its distance and x y (optical frame: z "
               "forward, x right, y down; the value read as the depth along z, as the driver does). Drag a box "
               "for its statistics; right-click puts it back in the middle.",
               "跟驅動的 depth/colored 一樣：第 0 列在上面；近的紅、遠的藍，黑色是沒有距離；十字是鏡頭中心。"
               "滑鼠移到點上看距離和 x y（光學座標：z 朝前、x 朝右、y 朝下；像素值當成沿 z 的深度，跟驅動一樣）。"
               "拖一個框看框裡的統計；按右鍵回到中間。"),
    # settings
    "grp_mod": ("On the module (it keeps them until it loses power)", "模組上的設定（斷電前都會留著）"),
    "s_isp": ("ISP", "ISP"),
    "isp_0": ("0: stop (IR off)", "0：停止（紅外線關）"), "isp_1": ("1: run", "1：測距"),
    "s_binn": ("BINN", "BINN（解析度）"),
    "s_unit": ("UNIT", "UNIT（量化）"),
    "unit_auto": ("0: auto, (p / 5.1)² mm", "0：自動，(p ÷ 5.1)² mm"),
    "s_fps": ("FPS", "FPS"),
    "s_anti": ("ANTIMMI", "ANTIMMI（防干擾）"),
    "anti_off": ("-1: off", "-1：關"),
    "s_disp": ("DISP", "DISP（輸出）"),
    "disp_lcd": ("LCD", "小螢幕"), "disp_usb": ("USB (Start, Stop)", "USB（開始、停止）"),
    "disp_uart": ("UART (4 pin)", "UART（4 pin）"),
    "s_baud": ("BAUD (the 4-pin UART only)", "BAUD（只影響 4 pin UART）"),
    "s_read": ("Read", "讀取"),
    "s_apply": ("Set on the module", "設定到模組"),
    "s_cfg": ("The config file's BINN, FPS, UNIT, ANTIMMI, LCD", "填入設定檔的 BINN、FPS、UNIT、ANTIMMI、小螢幕"),
    "s_link": ("At {n}×{n} the USB link carries about {f:.0f} frames/s{over}",
               "{n}×{n} 時 USB 每秒約傳得動 {f:.0f} 幀{over}"),
    "s_over": (": FPS {fps} loses frames", "：FPS {fps} 會掉幀"),
    "s_lcd": ("; with the LCD on too the module sends only about {f} at 100×100 and loses the rest",
              "；小螢幕也開著時，100×100 模組每秒只送得出約 {f} 幀，其他的掉了"),
    "s_note": ("Only what you change is sent, and ANTIMMI every time, after FPS: reading it back gives the FPS "
               "value, whatever was set, so what the module has can't be read. ANTIMMI: -1 off, 0 auto (sent by "
               "way of manual 10), 1-41 manual. ToFs facing the same place disturb each other in manual, and in "
               "auto too when their ISPs started at the same moment (README). The driver (a010_node.py) sets BINN, "
               "UNIT, FPS, ANTIMMI and the LCD output (lcd) from the settings file at every start, starts ISP in "
               "its turn and turns the USB output on.",
               "只送出有改的項目，ANTIMMI 每次都送（在 FPS 後面）：讀回來的是 FPS 的值，不是設的值，所以讀不出模組現在"
               "是哪個。ANTIMMI：-1 關、0 自動（先送手動 10 再送 0）、1–41 手動。好幾顆照同一個地方時，手動會互相干擾，"
               "自動但 ISP 同時啟動也會（README）。驅動（a010_node.py）每次啟動都會照設定檔設 BINN、UNIT、FPS、ANTIMMI "
               "和小螢幕輸出（lcd），輪流打開 ISP，並打開 USB 輸出。"),
    "grp_cfg": ("Settings file (the driver's)", "設定檔（驅動的）"),
    "c_file": ("File", "檔案"),
    "c_values": ("In the file", "檔案裡"),
    "c_write_mode": ("Write BINN, FPS, UNIT, ANTIMMI, LCD from above", "寫入上面的 BINN、FPS、UNIT、ANTIMMI、小螢幕"),
    "c_write_range": ("Write the colour range (Depth)", "寫入顏色範圍（深度圖）"),
    "c_reload": ("Re-read", "重新讀取"),
    "c_note": ("A driver reads the file when it starts (from an image: once the image is built again).",
               "驅動啟動時才會讀這個檔案（在 image 裡跑的：要重建 image）。"),
    "c_missing": ("{p} not found", "找不到 {p}"),
    "grp_raw": ("AT command", "AT 指令"),
    "raw_send": ("Send", "送出"),
    "raw_hint": ("Sent as AT<text>\\r, e.g. +COEFF? or +FPS?; the answer goes to the log below.",
                 "送出 AT<文字>\\r，例如 +COEFF?、+FPS?；回應顯示在下面的紀錄。"),
    # flat wall
    "grp_wall": ("Flat wall: the depth along z or the distance along the ray, and how far off",
                 "平牆：像素值是沿 z 的深度還是沿光線的距離，差多少"),
    "w_hint": ("Point the ToF square at a flat, matte wall 0.5-1.5 m away, the wall filling the view (pixels "
               "off the wall are dropped from the fit). Measure: each pixel's median over the frames, then a "
               "plane through them read two ways: the value as the depth along z (what the driver does) and as "
               "the distance along the pixel's ray. The flatter one (smaller rms) is how the module measures. "
               "With a tape measurement (lens to wall, square to it) the fitted distance is compared with it.",
               "ToF 正對一面平的、不反光的牆，0.5–1.5 m，讓牆佔滿畫面（不在牆上的點會被剔除）。量測：每個點取這段"
               "時間的中位數，再用兩種讀法擬合平面：像素值當成沿 z 的深度（驅動現在的讀法），或沿那個點的光線的"
               "距離。比較平（rms 小）的就是模組的量法。填了捲尺量的距離（鏡頭到牆，垂直量）會跟擬合出的距離比較。"),
    "w_secs": ("Measure for", "量測"),
    "w_tape": ("Tape", "捲尺量的"),
    "w_tape_none": ("not measured", "沒量"),
    "w_run": ("Measure", "量測"),
    "w_running": ("measuring, {s:.1f} s left …", "量測中，還有 {s:.1f} 秒 …"),
    "w_lens": ("Pixel rays from", "光線方向用"),
    "w_lens_on": ("the module's lens (AT+COEFF?)", "模組自己的鏡頭參數（AT+COEFF?）"),
    "w_lens_off": ("the data sheet's field of view (no AT+COEFF? answer)", "規格書的視角（AT+COEFF? 沒有回應）"),
    "w_col_read": ("Pixel value read as", "像素值當成"),
    "w_col_rms": ("Off the plane (rms)", "離平面（rms）"),
    "w_col_pts": ("Pixels", "點數"),
    "w_col_dist": ("Wall distance", "到牆的距離"),
    "w_col_tilt": ("Tilt", "傾斜"),
    "w_col_axis": ("On the axis", "光軸上"),
    "w_col_tape": ("− tape", "− 捲尺"),
    "w_z": ("depth along z (the driver)", "沿 z 的深度（驅動現在的）"),
    "w_ray": ("distance along the ray", "沿光線的距離"),
    "w_z_better": ("Along z is flatter ({a:.1f} vs {b:.1f} mm): the driver reads it right.",
                   "沿 z 比較平（{a:.1f} 對 {b:.1f} mm）：驅動的讀法是對的。"),
    "w_ray_better": ("Along the ray is flatter ({b:.1f} vs {a:.1f} mm): the driver should take z = value / "
                     "√(1 + x'² + y'²).",
                     "沿光線比較平（{b:.1f} 對 {a:.1f} mm）：驅動要換算成 z = 值 ÷ √(1 + x'² + y'²)。"),
    "w_unclear": ("Too close to tell ({a:.1f} vs {b:.1f} mm): fill more of the view with the wall.",
                  "差不多，分不出來（{a:.1f} 對 {b:.1f} mm）：讓牆佔滿畫面再量一次。"),
    "w_frames": ("{n} frames, {v} pixels with a distance", "{n} 幀，{v} 個點有距離"),
    "w_save": ("Save the measurement…", "存下量測…"),
    # dialogs, log
    "confirm": ("Confirm", "確認"),
    "q_write": ("Write to {p}:\n{c}\n\nA driver uses it from its next start.",
                "寫進 {p}：\n{c}\n\n驅動下次啟動時才會用到。"),
    "log_ready": ("ready", "就緒"),
    "log_connecting": ("connecting to {p} …", "連線到 {p} …"),
    "log_connected": ("connected: {s}", "已連線：{s}"),
    "log_error": ("error: {e}", "錯誤：{e}"),
    "log_busy": ("busy, try again in a moment", "忙碌中，稍後再試"),
    "log_port_busy": ("{p} is in use: another program has it (a driver such as a010_node.py?): let it go first.",
                      "{p} 被佔用：別的程式開著它（a010_node.py 之類的驅動？），先讓它放開。"),
    "log_lost": ("connection lost: {e}", "連線中斷：{e}"),
    "log_started": ("USB output on: frames coming", "USB 輸出已打開：開始收影像"),
    "log_stopped": ("USB output off", "USB 輸出已關閉"),
    "log_restored": ("disconnected; as before connecting: USB output {u}, ISP {i}",
                     "已斷線；改回連線前的樣子：USB 輸出{u}、ISP {i}"),
    "log_disconnected": ("disconnected", "已斷線"),
    "log_set": ("set: {c}", "已設定：{c}"),
    "log_nothing": ("nothing changed", "沒有要改的"),
    "log_settings": ("on the module: {s}", "模組目前：{s}"),
    "log_answer": ("AT{c} → {a}", "AT{c} → {a}"),
    "log_written": ("written: {p}", "已寫入：{p}"),
    "log_saved": ("saved {n} frames to {p}", "已存 {n} 幀到 {p}"),
    "log_saved_wall": ("saved to {p}", "已存到 {p}"),
    "log_no_frames": ("no frames: is the USB output on?", "沒有影像：USB 輸出有開嗎？"),
    "log_wall": ("flat wall, {n} frames: {r}", "平牆，{n} 幀：{r}"),
    "log_wall_few": ("too few pixels with a distance for a plane", "有距離的點太少，擬合不出平面"),
    "log_unhandled": ("unexpected error: {e}", "未預期的錯誤：{e}"),
}


def tr(key: str, **fmt) -> str:
    pair = STRINGS.get(key)
    text = pair[LANG] if pair else key
    return text.format(**fmt) if fmt else text


def settings_text(s: dict) -> str:
    return ", ".join(f"{k} {v}" for k, v in s.items())


# --------------------------------------------------------------------------
class Worker(QThread):
    """Runs a blocking ToF operation off the UI thread."""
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
class DepthView(QWidget):
    """One frame in colours, nearest-neighbour scaled, with a colour bar, the lens centre and a box."""
    hovered = pyqtSignal(int, int)          # row, col under the mouse (-1, -1: off the image)
    boxed = pyqtSignal()
    BAR = 70                                # px on the right for the colour bar

    def __init__(self):
        super().__init__()
        self.frame = None
        self.image: Optional[QImage] = None
        self._data = b""                    # QImage's buffer: kept alive here
        self.rgb = [b"\0\0\0"] * 256
        self.near, self.far = RANGE_MIN, RANGE_MAX
        self.centre: Optional[Tuple[float, float]] = None     # (cx, cy) of the shown size
        self.box: Optional[Tuple[int, int, int, int]] = None  # r0, c0, r1, c1 inclusive; None: the middle
        self._drag: Optional[Tuple[int, int]] = None
        self.setMinimumSize(380, 320)
        self.setMouseTracking(True)

    def set_colours(self, lut_m, near: float, far: float):
        self.near, self.far = near, far
        self.rgb = [bytes(c) for c in colour_lut(lut_m, near, far)]
        self._recolour()

    def set_frame(self, frame):
        if self.frame is None or (frame.rows, frame.cols) != (self.frame.rows, self.frame.cols):
            self.box = None
        self.frame = frame
        self._recolour()

    def _recolour(self):
        f = self.frame
        if f is None:
            self.image = None
        else:
            self._data = b"".join(self.rgb[p] for p in f.pixels)
            self.image = QImage(self._data, f.cols, f.rows, 3 * f.cols, QImage.Format.Format_RGB888)
        self.update()

    def current_box(self) -> Optional[Tuple[int, int, int, int]]:
        f = self.frame
        if f is None:
            return None
        if self.box:
            return self.box
        h, w = max(1, f.rows // 10), max(1, f.cols // 10)
        r0, c0 = (f.rows - h) // 2, (f.cols - w) // 2
        return r0, c0, r0 + h - 1, c0 + w - 1

    def image_rect(self) -> Tuple[QRectF, float]:
        rows, cols = (self.frame.rows, self.frame.cols) if self.frame else (100, 100)
        w, h = self.width() - self.BAR - 16, self.height() - 16
        s = max(1.0, min(w / cols, h / rows))
        return QRectF(8 + (w - cols * s) / 2, 8 + (h - rows * s) / 2, cols * s, rows * s), s

    def pixel_at(self, pos, clamp=False) -> Optional[Tuple[int, int]]:
        f = self.frame
        if f is None:
            return None
        rect, s = self.image_rect()
        c, r = int((pos.x() - rect.left()) // s), int((pos.y() - rect.top()) // s)
        if clamp:
            return min(max(r, 0), f.rows - 1), min(max(c, 0), f.cols - 1)
        return (r, c) if 0 <= r < f.rows and 0 <= c < f.cols else None

    def paintEvent(self, _event):
        p = QPainter(self)
        pal = self.palette()
        fg, grid = pal.color(QPalette.ColorRole.Text), pal.color(QPalette.ColorRole.Mid)
        p.fillRect(self.rect(), pal.color(QPalette.ColorRole.Base))
        rect, s = self.image_rect()
        if self.image is None:
            p.setPen(grid)
            p.drawRect(rect)
            p.drawText(rect, Qt.AlignmentFlag.AlignCenter, tr("no_data"))
        else:
            p.drawImage(rect, self.image)           # no smooth transform: nearest neighbour
            if self.centre:
                x = rect.left() + (self.centre[0] + 0.5) * s
                y = rect.top() + (self.centre[1] + 0.5) * s
                for colour, width in ((QColor("black"), 3), (QColor("white"), 1)):
                    p.setPen(QPen(colour, width))
                    p.drawLine(QPointF(x - 8, y), QPointF(x + 8, y))
                    p.drawLine(QPointF(x, y - 8), QPointF(x, y + 8))
            r0, c0, r1, c1 = self.current_box()
            box = QRectF(rect.left() + c0 * s, rect.top() + r0 * s, (c1 - c0 + 1) * s, (r1 - r0 + 1) * s)
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.setPen(QPen(QColor("black"), 3))
            p.drawRect(box)
            p.setPen(QPen(QColor("white"), 1, Qt.PenStyle.DashLine))
            p.drawRect(box)
        # the colour bar: far at the top
        x0, top, bottom = self.width() - self.BAR + 4, rect.top(), rect.bottom()
        height = max(1.0, bottom - top)
        span = max(self.far - self.near, 1e-3)
        for i in range(int(height)):
            m = self.far - span * i / height
            r, g, b = turbo(0.95 - 0.85 * (m - self.near) / span)
            p.setPen(QColor(int(r * 255), int(g * 255), int(b * 255)))
            p.drawLine(QPointF(x0, top + i), QPointF(x0 + 14, top + i))
        p.setPen(grid)
        p.drawRect(QRectF(x0, top, 14, height))
        step = 0.25 if span <= 1.0 else 0.5
        m = step * int(self.near / step + 0.999)
        p.setPen(fg)
        while m <= self.far + 1e-9:
            y = top + (self.far - m) / span * height
            p.drawLine(QPointF(x0 + 14, y), QPointF(x0 + 18, y))
            p.drawText(QPointF(x0 + 21, y + 4), f"{m:g} m")
            m += step

    def mousePressEvent(self, event):
        if event.button() == Qt.MouseButton.RightButton:
            self.box = None
        else:
            px = self.pixel_at(event.position())
            if px is None:
                return
            self._drag = px
            self.box = (px[0], px[1], px[0], px[1])
        self.update()
        self.boxed.emit()

    def mouseMoveEvent(self, event):
        px = self.pixel_at(event.position(), clamp=self._drag is not None)
        if self._drag and px:
            (a, b), (c, d) = self._drag, px
            self.box = (min(a, c), min(b, d), max(a, c), max(b, d))
            self.update()
            self.boxed.emit()
        self.hovered.emit(*(px or (-1, -1)))

    def mouseReleaseEvent(self, _event):
        self._drag = None

    def leaveEvent(self, _event):
        self.hovered.emit(-1, -1)


# --------------------------------------------------------------------------
class MainWindow(QMainWindow):

    def __init__(self):
        super().__init__()
        self.resize(1320, 900)
        self.tof = A010()
        self.module: Dict[str, Optional[int]] = {}      # the settings last read
        self.lens = None                                # a010.Lens, or None: the data sheet's view
        self._before: Optional[Tuple[int, int]] = None  # (DISP, ISP) when connected, put back on disconnect
        self.lut_m = lut(0)
        self.lut_np = np.array([np.nan if m is None else m for m in self.lut_m])
        self._workers: list = []
        self._busy = False
        self._texts: List[tuple] = []                   # (setter, key) for retranslate
        self._shown: Optional[float] = None
        self._hover = (-1, -1)
        self._bytes = (time.monotonic(), 0)
        self._kbps = 0.0
        self._wall_from = 0.0
        self._wall_until = 0.0
        self._wall: Optional[dict] = None
        self._tick_count = 0

        root = QWidget()
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.addLayout(self._build_topbar())
        split = QSplitter(Qt.Orientation.Horizontal)
        split.addWidget(self._build_left())
        split.addWidget(self._build_tabs())
        split.setSizes([420, 900])
        outer.addWidget(split, 1)
        self.log_view = QTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumHeight(120)
        self.log_view.setFont(MONO)
        outer.addWidget(self.log_view)

        cfg = read_config(CONFIG_FILE)
        near, far = cfg.get("color_range", [RANGE_MIN, RANGE_MAX])
        self.near_spin.setValue(near)
        self.far_spin.setValue(far)
        self.anti_spin.setValue(cfg.get("anti_mmi", 0))       # the module can't say its own
        self._colours_changed()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(50)
        self.retranslate()
        self.refresh_ports()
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

    def check(self, key):
        c = QCheckBox()
        self.t(c.setText, key)
        return c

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
            self._busy = False
            if on_done:
                on_done(result)

        def failed(message):
            self._busy = False
            if "in use" in message:
                message = tr("log_port_busy", p=self.selected_port())
            self.log(tr("log_error", e=message))
            self.update_conn()
        worker.done.connect(done)
        worker.failed.connect(failed)
        worker.finished.connect(lambda: self._workers.remove(worker) if worker in self._workers else None)
        self._workers.append(worker)
        worker.start()

    def require(self) -> bool:
        if not self.tof.is_open:
            self.log(tr("log_error", e=tr("not_connected")))
            return False
        return True

    def confirm(self, text: str) -> bool:
        return QMessageBox.question(self, tr("confirm"), text) == QMessageBox.StandardButton.Yes

    def save_path(self, key, name) -> str:
        path, _ = QFileDialog.getSaveFileName(self, tr(key), f"{name}_{time.strftime('%Y%m%d_%H%M%S')}.json",
                                              "JSON (*.json)")
        return path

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
        for key, title in (("name", "d_name"), ("sn", "d_sn"), ("mode", "d_mode"), ("lens", "d_lens")):
            self.dev[key] = self.value()
            form.addRow(self.label(title), self.dev[key])
        box.addWidget(g)

        g, grid = self.group("grp_live", QGridLayout)
        self.live: Dict[str, QLabel] = {}
        rows = [("out", "l_out"), ("rate", "l_rate"), ("lost", "l_lost"), ("link", "l_link"),
                ("valid", "l_valid"), ("centre", "l_centre"), ("near", "l_near"), ("raw", "l_raw")]
        for i, (key, title) in enumerate(rows):
            grid.addWidget(self.label(title), 2 * i, 0)
            self.live[key] = self.value()
            grid.addWidget(self.live[key], 2 * i + 1, 0)
        row = QHBoxLayout()
        row.addWidget(self.button("start", self.start_output, "background:#2f9e44;color:white;"))
        row.addWidget(self.button("stop", self.stop_output))
        grid.addLayout(row, 2 * len(rows), 0)
        box.addWidget(g)
        box.addStretch(1)
        return panel

    def _build_tabs(self):
        self.tabs = QTabWidget()
        for build, key in ((self._build_depth, "tab_depth"), (self._build_settings, "tab_settings"),
                           (self._build_wall, "tab_wall")):
            i = self.tabs.addTab(build(), "")
            self.t(lambda text, i=i: self.tabs.setTabText(i, text), key)
        return self.tabs

    def _range_spin(self, key):
        s = QDoubleSpinBox()
        s.setRange(0.0, RANGE_MAX + 0.5)
        s.setSingleStep(0.1)
        s.setDecimals(2)
        s.setSuffix(" m")
        self.t(s.setPrefix, key)
        s.valueChanged.connect(self._colours_changed)
        return s

    def _build_depth(self):
        page = QWidget()
        box = QVBoxLayout(page)
        row = QHBoxLayout()
        self.near_spin = self._range_spin("v_near")
        self.far_spin = self._range_spin("v_far")
        row.addWidget(self.near_spin)
        row.addWidget(self.far_spin)
        self.chk_pause = self.check("v_pause")
        row.addWidget(self.chk_pause)
        row.addStretch(1)
        row.addWidget(self.button("v_save", self.save_frames))
        box.addLayout(row)
        self.view = DepthView()
        self.view.hovered.connect(self._hovered)
        self.view.boxed.connect(self._update_box)
        box.addWidget(self.view, 1)
        self.lbl_hover = QLabel(" ")
        self.lbl_hover.setFont(MONO)
        box.addWidget(self.lbl_hover)
        self.lbl_box = QLabel(" ")
        self.lbl_box.setFont(MONO)
        self.lbl_box.setWordWrap(True)
        box.addWidget(self.lbl_box)
        box.addWidget(self.hint("v_note"))
        return page

    def _build_settings(self):
        page = QWidget()
        box = QVBoxLayout(page)
        g, form = self.group("grp_mod", QFormLayout)
        self.isp_box = QComboBox()
        self.isp_box.addItems(["", ""])
        form.addRow(self.label("s_isp"), self.isp_box)
        self.binn_box = QComboBox()
        for b, n in BINNING.items():
            self.binn_box.addItem(f"{b}: {n}×{n}", b)
        self.binn_box.currentIndexChanged.connect(self._update_link_hint)
        form.addRow(self.label("s_binn"), self.binn_box)
        self.unit_spin = QSpinBox()
        self.unit_spin.setRange(0, 10)
        self.unit_spin.setSuffix(" mm")
        form.addRow(self.label("s_unit"), self.unit_spin)
        self.fps_spin = QSpinBox()
        self.fps_spin.setRange(1, 19)
        self.fps_spin.setValue(10)
        self.fps_spin.valueChanged.connect(self._update_link_hint)
        form.addRow(self.label("s_fps"), self.fps_spin)
        self.anti_spin = QSpinBox()
        self.anti_spin.setRange(-1, 41)
        form.addRow(self.label("s_anti"), self.anti_spin)
        row = QHBoxLayout()
        self.chk_lcd, self.chk_usb, self.chk_uart = (self.check(k) for k in ("disp_lcd", "disp_usb", "disp_uart"))
        self.chk_usb.setEnabled(False)
        self.chk_lcd.toggled.connect(self._update_link_hint)
        for c in (self.chk_lcd, self.chk_usb, self.chk_uart):
            row.addWidget(c)
        row.addStretch(1)
        form.addRow(self.label("s_disp"), row)
        self.baud_box = QComboBox()
        for i, b in enumerate(UART_BAUDS):
            self.baud_box.addItem(f"{i}: {b}", i)
        form.addRow(self.label("s_baud"), self.baud_box)
        row = QHBoxLayout()
        row.addWidget(self.button("s_read", self.read_settings))
        row.addWidget(self.button("s_apply", self.apply_settings))
        row.addWidget(self.button("s_cfg", self.fill_from_config))
        row.addStretch(1)
        form.addRow(row)
        self.lbl_link = self.value()
        form.addRow(self.lbl_link)
        form.addRow(self.hint("s_note"))
        box.addWidget(g)

        g, form = self.group("grp_cfg", QFormLayout)
        self.lbl_cfg_path = self.value()
        form.addRow(self.label("c_file"), self.lbl_cfg_path)
        self.lbl_cfg_values = self.value()
        form.addRow(self.label("c_values"), self.lbl_cfg_values)
        row = QHBoxLayout()
        self.btn_cfg_mode = self.button("c_write_mode", self.write_mode)
        self.btn_cfg_range = self.button("c_write_range", self.write_range)
        row.addWidget(self.btn_cfg_mode)
        row.addWidget(self.btn_cfg_range)
        row.addWidget(self.button("c_reload", self.load_config))
        row.addStretch(1)
        form.addRow(row)
        form.addRow(self.hint("c_note"))
        box.addWidget(g)

        g, grid = self.group("grp_raw", QGridLayout)
        self.raw_edit = QLineEdit("+COEFF?")
        self.raw_edit.setFont(MONO)
        self.raw_edit.returnPressed.connect(self.send_raw)
        grid.addWidget(QLabel("AT"), 0, 0)
        grid.addWidget(self.raw_edit, 0, 1)
        grid.addWidget(self.button("raw_send", self.send_raw), 0, 2)
        grid.addWidget(self.hint("raw_hint"), 1, 0, 1, 3)
        box.addWidget(g)
        box.addStretch(1)
        return page

    def _build_wall(self):
        page = QWidget()
        box = QVBoxLayout(page)
        g, grid = self.group("grp_wall", QGridLayout)
        grid.addWidget(self.hint("w_hint"), 0, 0, 1, 7)
        self.wall_secs = QDoubleSpinBox()
        self.wall_secs.setRange(1.0, 20.0)      # A010.HISTORY keeps 30 s at 10/s
        self.wall_secs.setValue(3.0)
        self.wall_secs.setSuffix(" s")
        self.wall_tape = QDoubleSpinBox()
        self.wall_tape.setRange(0.0, 3.0)
        self.wall_tape.setDecimals(3)
        self.wall_tape.setSingleStep(0.005)
        self.wall_tape.setSuffix(" m")
        self.wall_tape.valueChanged.connect(lambda _v: self._show_wall())
        row = QHBoxLayout()
        for key, w in (("w_secs", self.wall_secs), ("w_tape", self.wall_tape)):
            row.addWidget(self.label(key))
            row.addWidget(w)
        row.addWidget(self.button("w_run", self.measure_wall))
        self.lbl_wall_state = QLabel()
        row.addWidget(self.lbl_wall_state, 1)
        grid.addLayout(row, 1, 0, 1, 7)
        grid.addWidget(self.label("w_lens"), 2, 0)
        self.lbl_wall_lens = self.value()
        grid.addWidget(self.lbl_wall_lens, 2, 1, 1, 6)
        for col, key in enumerate(("w_col_read", "w_col_rms", "w_col_pts", "w_col_dist", "w_col_tilt",
                                   "w_col_axis", "w_col_tape")):
            lbl = self.label(key)
            lbl.setStyleSheet("font-weight:bold;")
            grid.addWidget(lbl, 3, col)
        self.wall_cells: Dict[str, List[QLabel]] = {}
        for r, along in ((4, "z"), (5, "ray")):
            grid.addWidget(self.label(f"w_{along}"), r, 0)
            self.wall_cells[along] = []
            for col in range(1, 7):
                v = self.value()
                grid.addWidget(v, r, col)
                self.wall_cells[along].append(v)
        self.lbl_wall_verdict = QLabel()
        self.lbl_wall_verdict.setWordWrap(True)
        grid.addWidget(self.lbl_wall_verdict, 6, 0, 1, 7)
        self.lbl_wall_frames = self.value()
        grid.addWidget(self.lbl_wall_frames, 7, 0, 1, 5)
        grid.addWidget(self.button("w_save", self.save_wall), 7, 5, 1, 2)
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
        self.isp_box.setItemText(0, tr("isp_0"))
        self.isp_box.setItemText(1, tr("isp_1"))
        self.unit_spin.setSpecialValueText(tr("unit_auto"))
        self.anti_spin.setSpecialValueText(tr("anti_off"))
        self.wall_tape.setSpecialValueText(tr("w_tape_none"))
        self.update_conn()
        self.load_config()
        self._show_device()
        self._update_link_hint()
        self._show_wall()
        self._update_box()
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
        tof = self.tof
        if tof.is_open:
            before = self._before

            def task():
                put = None
                if before is not None:
                    try:
                        put = self._put_back(before)
                    except ToFError:
                        put = None
                tof.close()
                return put

            def done(put):
                self.log(tr("log_disconnected") if put is None else
                         tr("log_restored", u=tr("on") if put[0] else tr("off"), i=put[1]))
                self.update_conn()
                self._show_device()
            self.run_async(task, on_done=done)
            return
        port = self.selected_port()
        if not port:
            return
        self.log(tr("log_connecting", p=port))

        def task():
            tof.open(port)
            s = tof.settings()
            try:
                lens = tof.lens()
            except ToFError:
                lens = None
            before = (s["DISP"], s["ISP"])
            if s["ISP"] != 1:
                tof.isp_on()
            tof.usb_output(True)
            return tof.settings(), lens, before
        self.run_async(task, on_done=self._connected)

    def _put_back(self, before) -> Tuple[bool, int]:
        """The USB output and ISP as they were when connected: -> (USB output on, ISP)."""
        disp0, isp0 = before
        self.tof.usb_output(bool(disp0 & DISP_USB))
        if self.tof.get("ISP") != isp0:
            if isp0 == 1:
                self.tof.isp_on()
            else:
                self.tof.set("ISP", isp0)
        return bool(disp0 & DISP_USB), isp0

    def _connected(self, result):
        s, lens, before = result
        self._before = before
        self.lens = lens
        self._set_module(s)
        self.log(tr("log_connected", s=settings_text(s)))
        self.log(tr("log_started"))
        self.update_conn()

    def update_conn(self):
        self.btn_connect.setText(tr("disconnect") if self.tof.is_open else tr("connect"))
        if self.tof.is_open:
            self.lbl_conn.setText(tr("connected", port=self.tof.port, name=port_name(self.tof.port) or tr("unnamed")))
        else:
            self.lbl_conn.setText(tr("not_connected"))

    def _show_device(self):
        if not self.tof.is_open:
            for v in self.dev.values():
                v.setText("—")
            return
        port, s = self.tof.port, self.module
        self.dev["name"].setText(port_name(port) or tr("unnamed"))
        self.dev["sn"].setText(usb_serial(port) or "—")
        n = BINNING.get(s.get("BINN"), "?")
        self.dev["mode"].setText(tr("mode_fmt", n=n, fps=s.get("FPS"), unit=s.get("UNIT"), isp=s.get("ISP")))
        lens = self.lens
        self.dev["lens"].setText(tr("lens_fmt", fx=lens.fx, fy=lens.fy, cx=lens.cx, cy=lens.cy) if lens
                                 else tr("lens_none"))
        self.lbl_wall_lens.setText(tr("w_lens_on") if lens else tr("w_lens_off"))

    def _set_module(self, s: dict):
        """The settings just read: the form, the device box, the distances (UNIT)."""
        self.module = dict(s)
        unit = s.get("UNIT") or 0
        self.lut_m = lut(unit)
        self.lut_np = np.array([np.nan if m is None else m for m in self.lut_m])
        self._colours_changed()
        if s.get("ISP") in (0, 1):
            self.isp_box.setCurrentIndex(s["ISP"])
        i = self.binn_box.findData(s.get("BINN"))
        if i >= 0:
            self.binn_box.setCurrentIndex(i)
        for spin, key in ((self.unit_spin, "UNIT"), (self.fps_spin, "FPS")):    # not ANTIMMI: it isn't read
            if s.get(key) is not None:
                spin.setValue(s[key])
        disp = s.get("DISP") or 0
        self.chk_lcd.setChecked(bool(disp & DISP_LCD))
        self.chk_usb.setChecked(bool(disp & DISP_USB))
        self.chk_uart.setChecked(bool(disp & DISP_UART))
        i = self.baud_box.findData(s.get("BAUD"))
        if i >= 0:
            self.baud_box.setCurrentIndex(i)
        self._show_device()

    # ---------------- output and settings ----------------
    def start_output(self):
        if not self.require():
            return

        def task():
            if self.tof.get("ISP") != 1:
                self.tof.isp_on()
            self.tof.usb_output(True)
            return self.tof.settings()
        self.run_async(task, on_done=lambda s: (self._set_module(s), self.log(tr("log_started"))))

    def stop_output(self):
        if not self.require():
            return

        def task():
            self.tof.usb_output(False)
            return self.tof.settings()
        self.run_async(task, on_done=lambda s: (self._set_module(s), self.log(tr("log_stopped"))))

    def read_settings(self):
        if self.require():
            self.run_async(self.tof.settings,
                           on_done=lambda s: (self._set_module(s), self.log(tr("log_settings", s=settings_text(s)))))

    def apply_settings(self):
        if not self.require():
            return
        before = dict(self.module)
        disp = (DISP_LCD if self.chk_lcd.isChecked() else 0) | (DISP_UART if self.chk_uart.isChecked() else 0)
        want = {"ISP": self.isp_box.currentIndex(), "BINN": self.binn_box.currentData(),
                "UNIT": self.unit_spin.value(), "FPS": self.fps_spin.value(), "ANTIMMI": self.anti_spin.value(),
                "DISP": disp | ((before.get("DISP") or 0) & DISP_USB), "BAUD": self.baud_box.currentData()}
        # in this order: FPS before ANTIMMI, which goes every time (it isn't read, so never in `before`)
        changes = [(k, v) for k, v in want.items() if v != before.get(k)]
        if not changes:
            self.log(tr("log_nothing"))
            return

        def task():
            for key, value in changes:
                if key == "ANTIMMI":
                    self.tof.anti_mmi(value)            # 0 by way of a manual value
                elif key == "ISP" and value == 1:
                    self.tof.isp_on()                   # in its turn
                else:
                    self.tof.set(key, value)
            return self.tof.settings()

        def done(s):
            self._set_module(s)
            self.log(tr("log_set", c=", ".join(f"{k} {before.get(k, '?')} → {v}" for k, v in changes)))
            self.log(tr("log_settings", s=settings_text(s)))
        self.run_async(task, on_done=done)

    def fill_from_config(self):
        cfg = read_config(CONFIG_FILE)
        i = self.binn_box.findData(cfg.get("binn"))
        if i >= 0:
            self.binn_box.setCurrentIndex(i)
        if "fps" in cfg:
            self.fps_spin.setValue(cfg["fps"])
        if "unit" in cfg:
            self.unit_spin.setValue(cfg["unit"])
        if "anti_mmi" in cfg:
            self.anti_spin.setValue(cfg["anti_mmi"])
        if "lcd" in cfg:
            self.chk_lcd.setChecked(cfg["lcd"])

    def send_raw(self):
        if not self.require():
            return
        text = self.raw_edit.text().strip()
        command = text[2:] if text.upper().startswith("AT") else text
        if not command:
            return

        def task():
            answer = self.tof.at(command, timeout=2.0, until=COEFF_END if "COEFF" in command.upper() else ANSWER_END)
            return answer, self.tof.settings()

        def done(result):
            answer, s = result
            self.log(tr("log_answer", c=command, a=" ".join(answer.split())))
            self._set_module(s)
        self.run_async(task, on_done=done)

    def _update_link_hint(self, *_):
        b = self.binn_box.currentData()
        if b not in BINNING:
            return
        f = max_fps(b)
        fps = self.fps_spin.value()
        over = fps > round(f)
        lcd = self.chk_lcd.isChecked() and b == 1
        text = tr("s_link", n=BINNING[b], f=f, over=tr("s_over", fps=fps) if over else "")
        self.lbl_link.setText(text + (tr("s_lcd", f=LCD_FPS) if lcd else ""))
        self.lbl_link.setStyleSheet("color:#e03131;" if over or lcd else "")

    # ---------------- config file ----------------
    def load_config(self):
        ok = os.path.isfile(CONFIG_FILE)
        self.lbl_cfg_path.setText(CONFIG_FILE if ok else tr("c_missing", p=CONFIG_FILE))
        self.btn_cfg_mode.setEnabled(ok)
        self.btn_cfg_range.setEnabled(ok)
        if not ok:
            self.lbl_cfg_values.setText("—")
            return
        cfg = read_config(CONFIG_FILE)
        self.lbl_cfg_values.setText(" · ".join(f"{k} {cfg.get(k, '—')}" for k in
                                              ("binn", "fps", "unit", "anti_mmi", "lcd", "point_cloud",
                                               "color_range")))

    def _write(self, **values):
        cfg = read_config(CONFIG_FILE)
        change = "\n".join(f"{k}: {cfg.get(k, '—')} → {v}" for k, v in values.items())
        if not self.confirm(tr("q_write", p=CONFIG_FILE, c=change)):
            return
        try:
            write_config(CONFIG_FILE, **values)
            self.log(tr("log_written", p=CONFIG_FILE) + "  " + change.replace("\n", "; "))
        except Exception as e:
            self.log(tr("log_error", e=e))
        self.load_config()

    def write_mode(self):
        self._write(binn=self.binn_box.currentData(), fps=self.fps_spin.value(), unit=self.unit_spin.value(),
                    anti_mmi=self.anti_spin.value(), lcd=self.chk_lcd.isChecked())

    def write_range(self):
        self._write(color_range=[round(self.near_spin.value(), 2), round(self.far_spin.value(), 2)])

    # ---------------- depth view ----------------
    def _colours_changed(self, *_):
        self.view.set_colours(self.lut_m, self.near_spin.value(), self.far_spin.value())

    def _hovered(self, r, c):
        self._hover = (r, c)
        self._update_hover()

    def _update_hover(self):
        r, c = self._hover
        f = self.view.frame
        if f is None or not (0 <= r < f.rows and 0 <= c < f.cols):
            self.lbl_hover.setText(" ")
            return
        p = f.at(r, c)
        m = self.lut_m[p]
        if m is None:
            d = tr("none")
        else:
            fx, fy, cx, cy = intrinsics(f.rows, f.cols, self.lens)
            d = tr("v_xyz", z=m, x=(c - cx) / fx * m, y=(r - cy) / fy * m)
        self.lbl_hover.setText(tr("v_hover", r=r, c=c, p=p, d=d))

    def _update_box(self):
        f = self.view.frame
        box = self.view.current_box()
        if f is None or box is None:
            self.lbl_box.setText(" ")
            return
        r0, c0, r1, c1 = box
        px = np.frombuffer(f.pixels, dtype=np.uint8).reshape(f.rows, f.cols)[r0:r1 + 1, c0:c1 + 1].ravel()
        m = self.lut_np[px]
        m = m[np.isfinite(m)]
        if not len(m):
            self.lbl_box.setText(tr("v_box_none", r0=r0, r1=r1, c0=c0, c1=c1))
            return
        self.lbl_box.setText(tr("v_box", r0=r0, r1=r1, c0=c0, c1=c1, v=len(m), n=px.size, med=float(np.median(m)),
                                mean=float(m.mean()), sd=float(m.std()) * 1000.0, lo=float(m.min()),
                                hi=float(m.max())))

    def save_frames(self):
        frames = list(self.tof.frames)[-20:]
        if not frames:
            self.log(tr("log_no_frames"))
            return
        path = self.save_path("v_save", "a010")
        if not path:
            return
        lens = self.lens
        data = {"port": self.tof.port, "tof": port_name(self.tof.port), "usb_serial": usb_serial(self.tof.port),
                "saved": time.time(), "settings": self.module,
                "lens": None if lens is None else {"fx": lens.fx, "fy": lens.fy, "cx": lens.cx, "cy": lens.cy},
                "distance": "pixel p: UNIT 0: (p / 5.1)^2 mm, UNIT u: p * u mm; 0 and 255: none",
                "frames": [{"t": f.t, "frame_id": f.frame_id, "rows": f.rows, "cols": f.cols,
                            "sensor_temp": f.sensor_temp, "driver_temp": f.driver_temp, "exposure": f.exposure,
                            "error": f.error, "pixels": list(f.pixels)} for f in frames]}
        with open(path, "w", encoding="utf-8") as fh:
            json.dump(data, fh)
        self.log(tr("log_saved", n=len(frames), p=path))

    # ---------------- flat wall ----------------
    def measure_wall(self):
        if not self.require():
            return
        if not self.tof.frames or time.monotonic() - self.tof.frames[-1].t > 1.0:
            self.log(tr("log_no_frames"))
            return
        self._wall_from = time.monotonic()
        self._wall_until = self._wall_from + self.wall_secs.value()

    def _finish_wall(self):
        self._wall_until = 0.0
        self.lbl_wall_state.setText("")
        frames = new_frames([f for f in list(self.tof.frames) if f.t >= self._wall_from])
        if len(frames) < 2:
            self.log(tr("log_no_frames"))
            return
        unit = self.module.get("UNIT") or 0
        depth, n = median_depth(frames, unit)
        fits = {along: wall_fit(depth, self.lens, along) for along in ("z", "ray")}
        if fits["z"] is None or fits["ray"] is None:
            self.log(tr("log_wall_few"))
            return
        self._wall = {"frames": n, "valid": int(np.isfinite(depth).sum()), "depth": depth, "fits": fits,
                      "unit": unit, "lens": self.lens}
        self._show_wall()
        self.log(tr("log_wall", n=n, r=self.lbl_wall_verdict.text()))

    def _show_wall(self):
        w = self._wall
        if w is None:
            for cells in self.wall_cells.values():
                for v in cells:
                    v.setText("—")
            self.lbl_wall_verdict.setText("")
            self.lbl_wall_frames.setText("")
            return
        tape = self.wall_tape.value()
        for along, cells in self.wall_cells.items():
            fit = w["fits"][along]
            texts = (f"{fit.rms_mm:.1f} mm", str(fit.points), f"{fit.distance_m:.3f} m", f"{fit.tilt_deg:.1f}°",
                     f"{fit.on_axis_m:.3f} m", f"{(fit.distance_m - tape) * 1000:+.0f} mm" if tape > 0 else "—")
            for v, text in zip(cells, texts):
                v.setText(text)
        a, b = w["fits"]["z"].rms_mm, w["fits"]["ray"].rms_mm
        key, colour = (("w_z_better", "#2f9e44") if a < 0.8 * b else ("w_ray_better", "#e03131") if b < 0.8 * a
                       else ("w_unclear", "#f08c00"))
        self.lbl_wall_verdict.setText(tr(key, a=a, b=b))
        self.lbl_wall_verdict.setStyleSheet(f"color:{colour};font-weight:bold;")
        self.lbl_wall_frames.setText(tr("w_frames", n=w["frames"], v=w["valid"]))

    def save_wall(self):
        w = self._wall
        if w is None:
            return
        path = self.save_path("w_save", "a010_wall")
        if not path:
            return
        lens = w["lens"]
        depth = w["depth"]
        data = {"port": self.tof.port, "tof": port_name(self.tof.port), "usb_serial": usb_serial(self.tof.port),
                "saved": time.time(), "frames": w["frames"], "unit": w["unit"],
                "lens": None if lens is None else {"fx": lens.fx, "fy": lens.fy, "cx": lens.cx, "cy": lens.cy},
                "tape_m": self.wall_tape.value() or None,
                "fits": {k: vars(f) for k, f in w["fits"].items()},
                "median_depth_m": [[None if not np.isfinite(v) else round(float(v), 4) for v in row] for row in depth]}
        with open(path, "w", encoding="utf-8") as fh:
            json.dump(data, fh)
        self.log(tr("log_saved_wall", p=path))

    # ---------------- periodic ----------------
    def _tick(self):
        tof = self.tof
        if tof.reader_error and tof.is_open:
            self.log(tr("log_lost", e=tof.reader_error))
            tof.close()
            self.update_conn()
            self._show_device()
        f = tof.frames[-1] if tof.frames else None
        if f is not None and f.t != self._shown and not self.chk_pause.isChecked():
            self._shown = f.t
            self.view.centre = intrinsics(f.rows, f.cols, self.lens)[2:]
            self.view.set_frame(f)
            self._update_hover()
        if self._wall_until:
            left = self._wall_until - time.monotonic()
            if left <= 0:
                self._finish_wall()
            else:
                self.lbl_wall_state.setText(tr("w_running", s=left))
        if self._tick_count % 5 == 0:
            self._update_live(f)
            self._update_box()
        self._tick_count += 1

    def _update_live(self, f):
        tof = self.tof
        now = time.monotonic()
        t0, b0 = self._bytes
        if now - t0 >= 1.0:
            self._kbps = (tof.bytes_in - b0) / (now - t0) / 1000.0
            self._bytes = (now, tof.bytes_in)
        if not tof.is_open:
            for v in self.live.values():
                v.setText("—")
            return
        s = self.module
        self.live["out"].setText(tr("on") if (s.get("DISP") or 0) & DISP_USB else tr("off"))
        self.live["rate"].setText(tr("rate_fmt", r=tof.rate(), s=tof.rate(new_only=False), fps=s.get("FPS")))
        ids = [x.frame_id for x in list(tof.frames) if x.t > now - 10.0]
        self.live["lost"].setText(tr("lost_fmt", n=lost_frames(ids), e=tof.parser.checksum_errors))
        self.live["link"].setText(tr("link_fmt", kb=self._kbps))
        if f is None or now - f.t > 1.0:
            for key in ("valid", "centre", "near", "raw"):
                self.live[key].setText(tr("no_data"))
            return
        m = self.lut_np[np.frombuffer(f.pixels, dtype=np.uint8)]
        ok = np.isfinite(m)
        self.live["valid"].setText(tr("valid_fmt", p=100.0 * ok.sum() / len(m), n=len(m)))
        centre = self.lut_m[f.at(f.rows // 2, f.cols // 2)]
        self.live["centre"].setText(tr("none") if centre is None else f"{centre:.3f} m")
        if ok.any():
            i = int(np.nanargmin(m))
            self.live["near"].setText(tr("near_fmt", d=float(m[i]), r=i // f.cols, c=i % f.cols))
        else:
            self.live["near"].setText(tr("none"))
        self.live["raw"].setText(tr("raw_fmt", s=f.sensor_temp, d=f.driver_temp, x=f.exposure, e=f.error))

    def closeEvent(self, event):
        try:
            if self.tof.is_open and self._before is not None:
                self._put_back(self._before)
        except Exception:
            pass
        try:
            self.tof.close()
        except Exception:
            pass
        event.accept()


def main():
    global LANG
    ap = argparse.ArgumentParser(description="SEN0581 (MaixSense-A010) ToF console")
    ap.add_argument("--lang", choices=["en", "zh"], default="en", help="startup language (default: en)")
    ap.add_argument("--port", default="", help="connect to this port at start (e.g. /dev/ttyUSB0)")
    ap.add_argument("--config", default=CONFIG_PATH, help=f"the settings file to write (default {CONFIG_PATH})")
    args, qt_args = ap.parse_known_args()
    global CONFIG_FILE
    LANG = ZH if args.lang == "zh" else EN
    CONFIG_FILE = os.path.abspath(args.config)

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
