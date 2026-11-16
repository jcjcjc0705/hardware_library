#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""OIDelec wheel driver console — GUI front-end for oid_wheel.py.

    python3 oid_wheel_ui.py            # English (default)
    python3 oid_wheel_ui.py --lang zh  # 繁體中文

Modelled on dm_motor_ui.py. Connect/scan, heartbeat, six control modes
(velocity, current, duty, current ramp, position, brake), live feedback polled
from the driver at 20 Hz (speed) and about 2 Hz (everything else), software
limits and wheel geometry, driver settings (closed-loop current limit, config
table, set position, homing) and a full diagnostic read.

Safety: the red EMERGENCY STOP button (top right) stops every wheel (current
0), stops periodic sending and stops the heartbeat. Closing the window does
the same. The speed guard in oid_wheel.py stops the wheel when a polled speed
exceeds the limit by 25 % + 2 rad/s.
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
from typing import Callable, Dict, Optional

try:
    from PyQt6.QtCore import Qt, QThread, QTimer, pyqtSignal
    from PyQt6.QtGui import QFont
    from PyQt6.QtWidgets import (
        QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout,
        QGridLayout, QGroupBox, QHBoxLayout, QHeaderView, QLabel, QMainWindow,
        QMessageBox, QPushButton, QSpinBox, QSplitter, QTableWidget,
        QTableWidgetItem, QTabWidget, QTextEdit, QVBoxLayout, QWidget,
    )
except ImportError as exc:  # pragma: no cover
    raise SystemExit(
        "PyQt6 not installed. Run `pip install PyQt6`.\n"
        "On Ubuntu you may also need: sudo apt install libxcb-cursor0") from exc

from oid_wheel import (
    FAULT_TEXT, HOMING_METHODS, HOMING_RESULT, POLE_PAIRS, QUERY_INFO, WHEEL_RADIUS,
    GuardTripped, HeartbeatOff, OidBus, OidError, OidWheel, Query, find_ports,
)

MONO = QFont("monospace")

#: 遙測快照檔。UI 持有序列埠時外部程式無法同時讀取，由 UI 自己寫出即時狀態
TELEMETRY_PATH = os.environ.get(
    "OID_WHEEL_TELEMETRY", os.path.join(tempfile.gettempdir(), "oid_wheel_ui_telemetry.json"))
TELEMETRY_HISTORY = 100     # 保留最近 100 筆（20Hz -> 5 秒）
TELEMETRY_EVERY = 4         # 每 4 個 tick 寫一次檔（20Hz -> 5Hz）

#: 每個 tick 除了轉速以外輪流查一項，約 2 Hz 更新一次
POLL_ROTATION = [Query.MOTOR_CURRENT, Query.BUS_CURRENT, Query.POWER, Query.VOLTAGE,
                 Query.TEMPERATURE, Query.POSITION, Query.DUTY, Query.FAULT,
                 Query.ANGLE, Query.IO, Query.Z_FOUND]

VEL, CUR, DUTY, RAMP, POS, BRAKE = range(6)

# --------------------------------------------------------------------------
# i18n：0 = English, 1 = 中文
# --------------------------------------------------------------------------
EN, ZH = 0, 1
LANG = EN

STRINGS: Dict[str, tuple] = {
    "app_title": ("OIDelec Wheel Console", "歐艾迪輪子控制台"),
    # top bar
    "port": ("Port", "序列埠"),
    "refresh": ("Refresh", "重新整理"),
    "connect": ("Connect", "連線"),
    "disconnect": ("Disconnect", "斷線"),
    "estop": ("EMERGENCY STOP", "緊急停止"),
    "lang_btn": ("中文", "English"),
    "no_ports": ("(no ttyACM/ttyUSB found)", "(找不到 ttyACM/ttyUSB)"),
    # scan
    "grp_scan": ("Bus Scan", "總線掃描"),
    "scan_to": ("scan to ID ", "掃到 ID "),
    "scan": ("Scan", "掃描"),
    "add_manual": ("Add", "手動加入"),
    "wheel_item": ("ID {i}  ·  fault {f}", "ID {i}  ·  故障碼 {f}"),
    "wheel_manual": ("ID {i}  ·  added by hand", "ID {i}  ·  手動加入"),
    # heartbeat
    "grp_hb": ("Heartbeat", "心跳"),
    "hb_on": ("Heartbeat on", "開啟心跳"),
    "hb_rate": ("{hz:.0f} Hz", "{hz:.0f} Hz"),
    "hb_off": ("off", "關閉"),
    "hb_note": ("Without the heartbeat the driver ignores commands and releases the motor "
                "(timeout about 1 s, set in U-FOC). Turning it on sends stop first.",
                "沒有心跳時驅動器不理會命令並放開馬達（逾時約 1 秒，在 U-FOC 設定）。"
                "開啟時會先送一次停止。"),
    # feedback
    "grp_feedback": ("Live Feedback", "即時回授"),
    "fb_vel": ("Velocity", "速度"),
    "fb_rpm": ("Speed", "轉速"),
    "fb_erpm": ("Electrical speed", "電氣轉速"),
    "fb_mps": ("Tyre speed", "輪面速度"),
    "fb_duty": ("Duty", "占空比"),
    "fb_imotor": ("Motor current |I|", "電機電流 |I|"),
    "fb_ibus": ("Bus current", "母線電流"),
    "fb_power": ("Power", "功率"),
    "fb_volt": ("Voltage", "電壓"),
    "fb_temp": ("Temperature", "溫度"),
    "fb_pos": ("Position", "位置"),
    "fb_angle": ("Single-turn angle", "單圈角度"),
    "fb_z": ("Encoder Z", "編碼器 Z"),
    "fb_io": ("IO in / out", "IO 輸入 / 輸出"),
    "z_yes": ("found", "已找到"),
    "z_no": ("not found", "未找到"),
    "no_data": ("No data", "無資料"),
    "stale": ("{txt}  (stale {n:.0f}s)", "{txt}  (資料 {n:.0f}s 未更新)"),
    "st_hb_off": ("heartbeat off: commands ignored", "心跳關閉：命令無效"),
    "st_guard": ("GUARD TRIPPED: {r}", "速度保護觸發：{r}"),
    "last_cmd": ("Last command: {c}", "最後命令：{c}"),
    # tabs
    "tab_control": ("Control", "控制"),
    "tab_settings": ("Settings", "設定"),
    "tab_diag": ("Diagnostics", "診斷"),
    "mode_vel": ("Velocity", "速度"),
    "mode_cur": ("Current", "電流"),
    "mode_duty": ("Duty", "占空比"),
    "mode_ramp": ("Current ramp", "電流爬升"),
    "mode_pos": ("Position", "位置"),
    "mode_brake": ("Brake", "剎車"),
    # control fields
    "f_vel": ("Target velocity (rad/s)", "目標速度 (rad/s)"),
    "f_acc": ("Acceleration (rad/s²)", "加速度 (rad/s²)"),
    "f_dec": ("Deceleration (rad/s²)", "減速度 (rad/s²)"),
    "chk_ramp": ("Send acceleration / deceleration first", "先送加減速度"),
    "f_cur": ("Current (A)", "電流 (A)"),
    "f_duty": ("Duty (‰, 1000 = full speed)", "占空比 (‰，1000 = 最高速)"),
    "f_ramp_acc": ("Ramp rate (‰ of max current per s)", "爬升速度 (‰ 最大電流 / 秒)"),
    "f_ramp_target": ("Target (‰ of max current)", "目標 (‰ 最大電流)"),
    "f_pos": ("Target / distance (deg)", "目標 / 距離 (deg)"),
    "pos_kind": ("Kind", "方式"),
    "pos_abs": ("Absolute", "絕對位置"),
    "pos_rel_target": ("Relative to last target", "相對上一次目標"),
    "pos_rel_now": ("Relative to present position", "相對目前位置"),
    "f_traj_vel": ("Max velocity (rad/s)", "最高速度 (rad/s)"),
    "f_traj_acc": ("Acceleration (rad/s²)", "加速度 (rad/s²)"),
    "f_traj_dec": ("Deceleration (rad/s²)", "減速度 (rad/s²)"),
    "chk_traj": ("Send trajectory limits first", "先送軌跡參數"),
    "f_brake": ("Brake current (A)", "剎車電流 (A)"),
    "hint_vel": (
        "Closed-loop speed. The driver does not save the ramps; without them it uses\n"
        "the U-FOC values. On a bench supply keep the deceleration low: braking energy\n"
        "flows back into the supply.",
        "速度閉環。加減速度驅動器不會保存，沒送時用 U-FOC 存的值。\n"
        "用電供時減速度要小，煞車的能量會灌回電源。"),
    "hint_cur": (
        "Torque control. An unloaded wheel has no speed limit: 1 A for 0.3 s reached\n"
        "12 rad/s on the bench. While polling runs, the speed guard stops it.",
        "扭矩控制。空載時轉速沒有上限：測試台上 1 A 持續 0.3 秒就到 12 rad/s。\n"
        "輪詢進行中，速度超過保護值會自動停止。"),
    "hint_duty": (
        "Open-loop speed: ±1000 = full speed in either direction. Torque drops at low\n"
        "speed. 50 ‰ gave about 2.1 rad/s at 24 V.",
        "開迴路速度：±1000 = 正反向最高速。低速時扭矩小。\n24 V 時 50 ‰ 約 2.1 rad/s。"),
    "hint_ramp": (
        "Current control that ramps up, in ‰ of the driver's max current\n"
        "(30 ‰ read about 0.39 A). No speed limit when unloaded.",
        "有斜坡的電流控制，單位是驅動器最大電流的 ‰（30 ‰ 量到約 0.39 A）。\n"
        "空載時轉速沒有上限。"),
    "hint_pos": (
        "Position from the Hall sensors, about 6° per step. Relative-to-last-target\n"
        "moves add up on every send, so periodic sending is refused for relative moves.",
        "位置來自霍爾感測器，約 6° 一格。相對上一次目標每送一次就累加一次，\n"
        "所以相對移動不能定時發送。"),
    "hint_brake": (
        "Regenerative brake: it pushes energy back into the supply and raises its\n"
        "voltage. A bench supply cannot absorb it.",
        "再生剎車：能量灌回電源、電壓會上升。電供吸收不了。"),
    # send
    "grp_send": ("Send", "發送"),
    "send_once": ("Send once", "發送一次"),
    "periodic": ("Send periodically", "定時發送"),
    "rate_actual": ("actual — Hz", "實際 — Hz"),
    "rate_actual_v": ("actual {hz:.0f} Hz", "實際 {hz:.0f} Hz"),
    "stop_wheel": ("STOP (current 0)", "停止（電流 0）"),
    # estimate
    "est_vel": ("{w:+.2f} rad/s = {rpm:+.1f} rpm = {erpm:+.0f} erpm = {mps:+.3f} m/s",
                "{w:+.2f} rad/s = {rpm:+.1f} rpm = {erpm:+.0f} erpm = {mps:+.3f} m/s"),
    "est_pos": ("{d:+.2f}° = {r:+.4f} rad = {t:+.3f} turns; trajectory {v:.2f} rad/s = {rpm:.1f} rpm",
                "{d:+.2f}° = {r:+.4f} rad = {t:+.3f} 圈；軌跡最高 {v:.2f} rad/s = {rpm:.1f} rpm"),
    "est_unbounded": ("No speed limit when unloaded. Guard trips above {g:.1f} rad/s.",
                      "空載時轉速沒有上限。超過 {g:.1f} rad/s 速度保護會觸發。"),
    "est_brake": ("Regenerative: watch the supply voltage.", "再生剎車：注意電源電壓。"),
    "est_limits": ("Limits: velocity ±{v:.1f} rad/s, current ±{i:.2f} A, duty ±{d} ‰, "
                   "ramp ±{r} ‰. Guard {g}.",
                   "上限：速度 ±{v:.1f} rad/s、電流 ±{i:.2f} A、占空比 ±{d} ‰、"
                   "爬升 ±{r} ‰。速度保護 {g}。"),
    "guard_on_v": ("trips above {g:.1f} rad/s", "超過 {g:.1f} rad/s 觸發"),
    "guard_off": ("OFF", "關閉"),
    # settings
    "grp_limits": ("Software limits and wheel geometry", "軟體上限與輪子參數"),
    "lim_vel": ("Max velocity (rad/s)", "最高速度 (rad/s)"),
    "lim_cur": ("Max current (A)", "最大電流 (A)"),
    "lim_duty": ("Max duty (‰)", "最大占空比 (‰)"),
    "lim_ramp": ("Max ramp target (‰)", "最大爬升目標 (‰)"),
    "lim_npp": ("Pole pairs", "極對數"),
    "lim_radius": ("Wheel radius (m)", "輪子半徑 (m)"),
    "chk_guard": ("Speed guard", "速度保護"),
    "grp_driver": ("Driver settings (not saved by the driver)", "驅動器設定（驅動器不保存）"),
    "l_maxcur": ("Closed-loop current limit (A)", "閉環最大電流 (A)"),
    "send": ("Send", "送出"),
    "l_table": ("Config table", "配置表"),
    "switch": ("Switch", "切換"),
    "table_n": ("No.{n}", "{n} 號"),
    "grp_setpos": ("Set present position", "設定目前位置"),
    "l_setpos": ("Position (deg)", "位置 (deg)"),
    "set_btn": ("Set (does not move)", "設定（不會動）"),
    "grp_homing": ("Homing", "回零"),
    "homing_start": ("Start", "開始"),
    "homing_abort": ("Abort", "中止"),
    "homing_status": ("Status", "查詢狀態"),
    "homing_note": ("Needs the IO functions or the stall current set in U-FOC; "
                    "the homing speed and stall settings live there too.",
                    "需要先在 U-FOC 設定 IO 功能或堵轉電流；回零速度和堵轉設定也在那裡。"),
    "homing_state": ("{d}, result {r}", "{d}，結果 {r}"),
    "homing_done": ("done", "完成"),
    "homing_running": ("homing or idle", "回零中或閒置"),
    "homing_none": ("no reply", "沒有回覆"),
    # diagnostics
    "read_all": ("Read all", "全部讀取"),
    "col_item": ("Item", "項目"),
    "col_value": ("Value", "數值"),
    "col_unit": ("Unit", "單位"),
    "fault_hist": ("Fault history (newest first): {h}", "歷史故障（最新在前）：{h}"),
    # log
    "log_ready": ("Ready. Connect to a port first.", "就緒，請先連線序列埠"),
    "log_connected": ("Connected {p} @ {b}", "已連線 {p} @ {b}"),
    "log_disconnected": ("Disconnected (wheels stopped, heartbeat off)", "已斷線（輪子已停止、心跳已關）"),
    "log_connect_fail": ("Connect failed: {e}", "連線失敗：{e}"),
    "log_no_port": ("No port to connect", "沒有可連線的序列埠"),
    "log_scanning": ("Scanning ID 1 ~ {n} with fault queries (keep DM motors on this bus disabled) ...",
                     "用故障查詢掃描 ID 1 ~ {n}（同一條匯流排上的 DM 馬達請保持失能）..."),
    "log_scan_none": ("No wheel driver answered. Check power, CAN wiring, CAN mode and bitrate (U-FOC).",
                      "沒有驅動器回應。請檢查電源、CAN 接線、CAN 模式和速率（U-FOC）。"),
    "log_scan_found": ("Found {n}: {ids}", "找到 {n} 個：{ids}"),
    "log_not_connected": ("Not connected", "尚未連線"),
    "log_no_wheel": ("No wheel selected — scan or add one first", "尚未選擇輪子，請先掃描或手動加入"),
    "log_hb_on": ("Heartbeat on, every {ms} ms (stop sent first)", "心跳開啟，每 {ms} ms（已先送停止）"),
    "log_hb_off": ("Heartbeat off: the driver releases the motor after its timeout",
                   "心跳關閉：逾時後驅動器會放開馬達"),
    "log_hb_died": ("Heartbeat stopped: {e}", "心跳停止：{e}"),
    "log_sent": ("Sent: {c}", "已送出：{c}"),
    "log_refused": ("Refused: {e}", "被拒：{e}"),
    "log_periodic_on": ("Periodic sending at {hz} Hz", "開始定時發送 {hz} Hz"),
    "log_periodic_died": ("Periodic sending stopped: {e}", "定時發送已停止：{e}"),
    "log_periodic_rel": ("Relative moves add up on every send; periodic sending refused",
                         "相對移動每送一次就累加一次，不能定時發送"),
    "log_stop": ("Stop sent (current 0), periodic sending off", "已送停止（電流 0），定時發送已關"),
    "log_estop": ("EMERGENCY STOP: every wheel stopped, periodic sending and heartbeat off",
                  "緊急停止：所有輪子已停止，定時發送和心跳已關閉"),
    "log_fault": ("Driver fault: {e}", "驅動器故障：{e}"),
    "log_guard": ("Speed guard tripped: {r}. Wheel stopped.", "速度保護觸發：{r}。輪子已停止"),
    "log_guard_cleared": ("Speed guard cleared", "速度保護已解除"),
    "log_guard_still": ("Guard still tripped: wheel at {v} rad/s, not below the limit yet",
                        "速度保護仍在觸發：輪子 {v} rad/s，還沒降到上限以下"),
    "log_error": ("Error: {e}", "錯誤：{e}"),
    "log_unhandled": ("Unhandled error, emergency stop done: {e}", "未處理的錯誤，已緊急停止：{e}"),
    "log_rx_error": ("Serial read stopped: {e}. Reconnect.", "序列埠讀取中斷：{e}。請重新連線"),
    "log_maxcur": ("Closed-loop current limit {a:.2f} A sent", "閉環最大電流 {a:.2f} A 已送出"),
    "log_table": ("Switched to config table No.{n}", "已切換到 {n} 號配置表"),
    "log_setpos": ("Present position set to {d:.2f} deg", "目前位置已設為 {d:.2f} deg"),
    "log_homing": ("Homing method {m} started", "回零方式 {m} 已開始"),
    "log_homing_abort": ("Homing abort sent", "已送中止回零"),
    "log_homing_status": ("Homing: {s}", "回零：{s}"),
    "log_read_all": ("Read {n}/13 items", "讀到 {n}/13 項"),
    # dialogs
    "dlg_conn_fail": ("Connection failed", "連線失敗"),
    "dlg_guard_title": ("Speed guard", "速度保護"),
    "dlg_guard": ("The wheel exceeded the speed guard and was stopped:\n{r}\n\n"
                  "Commands are refused until it slows below the limit and you send again.",
                  "輪子超過速度保護，已停止：\n{r}\n\n降到上限以下後再按發送才會解除。"),
    "dlg_table_title": ("Switch config table", "切換配置表"),
    "dlg_table": ("Switch to config table No.{n}?\n\nOnly tables identified in U-FOC are valid. "
                  "The driver goes back to No.1 at power-up.",
                  "切換到 {n} 號配置表？\n\n只有在 U-FOC 辨識過的配置表才能用。驅動器開機時會回到 1 號。"),
    "dlg_setpos_title": ("Set position", "設定位置"),
    "dlg_setpos": ("Declare the present position to be {d:.2f} deg?\nThe wheel does not move.",
                   "把目前位置設為 {d:.2f} deg？\n輪子不會動。"),
    "dlg_homing_title": ("Start homing", "開始回零"),
    "dlg_homing": ("Start homing with method {m}:\n{t}\n\nThe wheel moves until a switch or a stall.",
                   "用方式 {m} 回零：\n{t}\n\n輪子會一直轉到碰到開關或堵轉。"),
}

#: 中文語系用的字典。oid_wheel.py 一律英文，中文對照全部集中在這裡。
FAULT_ZH = {
    0: "無故障", 1: "過壓", 2: "欠壓", 3: "超過絕對最大電流", 4: "MOS 過溫",
    5: "MCU 欠壓", 6: "看門狗重啟", 7: "SPI 驅動器錯誤", 8: "FLASH 損毀",
    9: "U 相電流感測偏移過大", 10: "V 相電流感測偏移過大", 11: "W 相電流感測偏移過大",
    12: "三相電流不平衡", 13: "FLASH 中電機配置損毀", 14: "FLASH 中應用配置損毀",
    15: "CANopen 心跳錯誤", 16: "堵轉", 17: "失速", 18: "超差", 19: "編碼器未找到 Z 訊號",
}

HOMING_ZH = {
    1: "負極限開關有效電平為零點",
    2: "正極限開關有效電平為零點",
    3: "負極限開關有效後反向，到無效電平為零點",
    4: "正極限開關有效後反向，到無效電平為零點",
    5: "負方向堵轉為零點",
    6: "正方向堵轉為零點",
    7: "零點開關（往負方向）有效電平為零點",
    8: "零點開關（往負方向）有效後反向，到無效電平為零點",
    9: "零點開關（往正方向）有效電平為零點",
    10: "零點開關（往正方向）有效後反向，到無效電平為零點",
}

HOMING_RESULT_ZH = {0: "成功", -1: "相應 IO 未設定功能", -2: "已中止"}

QUERY_ZH = {
    Query.FAULT: "故障", Query.SPEED: "轉速", Query.DUTY: "占空比", Query.POWER: "功率",
    Query.VOLTAGE: "電壓", Query.MOTOR_CURRENT: "電機電流", Query.BUS_CURRENT: "母線電流",
    Query.TEMPERATURE: "溫度", Query.POSITION: "位置", Query.ANGLE: "單圈角度",
    Query.Z_FOUND: "編碼器 Z", Query.FAULT_HISTORY: "歷史故障", Query.IO: "IO 輸入 / 輸出",
}


def tr(key: str, **fmt) -> str:
    pair = STRINGS.get(key)
    text = pair[LANG] if pair else key
    return text.format(**fmt) if fmt else text


def fault_text(code: Optional[int]) -> str:
    if code is None:
        return "—"
    if LANG == ZH:
        return FAULT_ZH.get(code, f"未知故障 {code}")
    return FAULT_TEXT.get(code, f"Unknown fault {code}")


def homing_text(method: int) -> str:
    return HOMING_ZH[method] if LANG == ZH else HOMING_METHODS[method]


def homing_result_text(code: int) -> str:
    table = HOMING_RESULT_ZH if LANG == ZH else HOMING_RESULT
    return table.get(code, str(code))


def query_label(item: Query) -> str:
    return QUERY_ZH[item] if LANG == ZH else QUERY_INFO[item][0]


def guard_limit(wheel: OidWheel) -> float:
    """與 oid_wheel.OidBus._check_guard 相同的門檻。"""
    return wheel.max_velocity * 1.25 + 2.0


# --------------------------------------------------------------------------
class Worker(QThread):
    """在背景跑會阻塞的匯流排操作，避免 UI 卡住。"""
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
class FeedbackPanel(QGroupBox):
    FIELDS = [("vel", "fb_vel", "rad/s"), ("rpm", "fb_rpm", "rpm"), ("erpm", "fb_erpm", "erpm"),
              ("mps", "fb_mps", "m/s"), ("duty", "fb_duty", "‰"),
              ("i_motor", "fb_imotor", "A"), ("i_bus", "fb_ibus", "A"),
              ("power", "fb_power", "W"), ("volt", "fb_volt", "V"),
              ("temp", "fb_temp", "°C"), ("pos", "fb_pos", "deg"),
              ("angle", "fb_angle", "deg"), ("z", "fb_z", ""), ("io", "fb_io", "")]

    def __init__(self):
        super().__init__()
        grid = QGridLayout(self)
        self.labels: Dict[str, QLabel] = {}
        self.titles: Dict[str, QLabel] = {}
        for row, (key, title_key, unit) in enumerate(self.FIELDS):
            title = QLabel()
            grid.addWidget(title, row, 0)
            self.titles[title_key] = title
            value = QLabel("—")
            value.setFont(MONO)
            value.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            grid.addWidget(value, row, 1)
            grid.addWidget(QLabel(unit), row, 2)
            self.labels[key] = value
        self.status = QLabel()
        self.status.setFont(QFont("sans", 11, QFont.Weight.Bold))
        self.status.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.status.setWordWrap(True)
        grid.addWidget(self.status, len(self.FIELDS), 0, 1, 3)
        self.extra = QLabel()
        self.extra.setFont(MONO)
        self.extra.setWordWrap(True)
        grid.addWidget(self.extra, len(self.FIELDS) + 1, 0, 1, 3)
        self.retranslate()

    def retranslate(self):
        self.setTitle(tr("grp_feedback"))
        for key, label in self.titles.items():
            label.setText(tr(key))

    def update_view(self, wheel: Optional[OidWheel], heartbeat_on: bool):
        if wheel is None or Query.SPEED not in wheel.values:
            for label in self.labels.values():
                label.setText("—")
            self.status.setText(tr("no_data"))
            self.status.setStyleSheet("color:#888;")
            self.extra.setText("")
            return

        def fmt(value, spec):
            return "—" if value is None else format(value, spec)

        g = wheel.get
        self.labels["vel"].setText(fmt(wheel.velocity, "+8.3f"))
        self.labels["rpm"].setText(fmt(wheel.rpm, "+8.1f"))
        self.labels["erpm"].setText(fmt(g(Query.SPEED), "+8d"))
        self.labels["mps"].setText(fmt(wheel.linear_speed, "+8.3f"))
        self.labels["duty"].setText(fmt(g(Query.DUTY), "+8d"))
        self.labels["i_motor"].setText(fmt(g(Query.MOTOR_CURRENT), "8.2f"))
        self.labels["i_bus"].setText(fmt(g(Query.BUS_CURRENT), "+8.2f"))
        self.labels["power"].setText(fmt(g(Query.POWER), "+8d"))
        self.labels["volt"].setText(fmt(g(Query.VOLTAGE), "8d"))
        self.labels["temp"].setText(fmt(g(Query.TEMPERATURE), "8d"))
        self.labels["pos"].setText(fmt(g(Query.POSITION), "+10.2f"))
        self.labels["angle"].setText(fmt(g(Query.ANGLE), "8.2f"))
        z = g(Query.Z_FOUND)
        self.labels["z"].setText("—" if z is None else tr("z_yes" if z else "z_no"))
        io = g(Query.IO)
        self.labels["io"].setText("—" if io is None else f"{io[0]:08b} / {io[1]:08b}")

        code = wheel.fault
        text = f"{code if code is not None else '?'}  {fault_text(code)}"
        colour = "#1a7f37" if code == 0 else ("#888" if code is None else "#c92a2a")
        if not heartbeat_on:
            text += "  ·  " + tr("st_hb_off")
            if code == 0:
                colour = "#e67700"
        if wheel.guard_tripped:
            text = tr("st_guard", r=wheel.guard_reason)
            colour = "#c92a2a"
        age = wheel.age(Query.SPEED)
        if age is not None and age > 1.0:
            text = tr("stale", txt=text, n=age)
            colour = "#888"
        self.status.setText(text)
        self.status.setStyleSheet(f"color:{colour};")
        self.extra.setText(tr("last_cmd", c=wheel.last_command or "—"))


# --------------------------------------------------------------------------
class ControlTab(QWidget):
    def __init__(self, fields, hint_key: str, window: "MainWindow"):
        super().__init__()
        self.hint_key = hint_key
        self.spins: Dict[str, QDoubleSpinBox] = {}
        self.row_labels: Dict[str, QLabel] = {}
        self.form = QFormLayout(self)
        for key, label_key, lo, hi, step, default, decimals in fields:
            spin = QDoubleSpinBox()
            spin.setRange(lo, hi)
            spin.setSingleStep(step)
            spin.setDecimals(decimals)
            spin.setValue(default)
            spin.valueChanged.connect(window.on_command_changed)
            label = QLabel()
            self.form.addRow(label, spin)
            self.spins[key] = spin
            self.row_labels[label_key] = label
        self.hint = QLabel()
        self.hint.setWordWrap(True)
        self.hint.setStyleSheet("color:#666; font-size:11px;")
        self._hint_added = False
        self.retranslate()

    def add_hint(self):
        """把說明放在最下面（額外的勾選框、下拉選單加完之後再呼叫）。"""
        if not self._hint_added:
            self.form.addRow(self.hint)
            self._hint_added = True

    def retranslate(self):
        for key, label in self.row_labels.items():
            label.setText(tr(key))
        self.hint.setText(tr(self.hint_key))

    def values(self) -> Dict[str, float]:
        return {k: s.value() for k, s in self.spins.items()}


# --------------------------------------------------------------------------
class MainWindow(QMainWindow):

    def __init__(self):
        super().__init__()
        self.resize(1200, 820)
        self.bus = OidBus()
        self.wheel: Optional[OidWheel] = None
        self._workers: list = []
        self._cache: dict = {}             # 目前的命令值；定時發送的執行緒只讀這份，不碰 widget
        self._last_fault = None
        self._guard_seen = False
        self._rx_error_logged = False
        self._telemetry = collections.deque(maxlen=TELEMETRY_HISTORY)
        self._tick_count = 0
        self._poll_index = 0

        root = QWidget()
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.addLayout(self._build_topbar())
        split = QSplitter(Qt.Orientation.Horizontal)
        split.addWidget(self._build_left())
        split.addWidget(self._build_tabs())
        split.setSizes([360, 840])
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
        self._set_connected(False)
        self.on_command_changed()
        self.log(tr("log_ready"))
        self.log(f"telemetry -> {TELEMETRY_PATH}")

    # ---------------- 版面 ----------------
    def _build_topbar(self):
        bar = QHBoxLayout()
        self.lbl_port = QLabel()
        bar.addWidget(self.lbl_port)
        self.port_box = QComboBox()
        self.port_box.setMinimumWidth(190)
        bar.addWidget(self.port_box)
        self.btn_refresh = QPushButton()
        self.btn_refresh.clicked.connect(self.refresh_ports)
        bar.addWidget(self.btn_refresh)
        self.btn_connect = QPushButton()
        self.btn_connect.clicked.connect(self.toggle_connect)
        bar.addWidget(self.btn_connect)
        bar.addStretch(1)
        self.btn_lang = QPushButton()
        self.btn_lang.setMinimumWidth(90)
        self.btn_lang.clicked.connect(self.toggle_language)
        bar.addWidget(self.btn_lang)
        self.btn_estop = QPushButton()
        self.btn_estop.setMinimumSize(190, 40)
        self.btn_estop.setStyleSheet(
            "QPushButton{background:#c92a2a;color:white;font-weight:bold;"
            "font-size:14px;border-radius:5px;}"
            "QPushButton:hover{background:#e03131;}")
        self.btn_estop.clicked.connect(self.emergency_stop)
        bar.addWidget(self.btn_estop)
        return bar

    def _build_left(self):
        panel = QWidget()
        box = QVBoxLayout(panel)

        self.grp_scan = QGroupBox()
        scan_layout = QVBoxLayout(self.grp_scan)
        row = QHBoxLayout()
        self.scan_max = QSpinBox()
        self.scan_max.setRange(1, 0x7FF)
        self.scan_max.setValue(0x10)
        row.addWidget(self.scan_max)
        self.btn_scan = QPushButton()
        self.btn_scan.clicked.connect(self.do_scan)
        row.addWidget(self.btn_scan)
        scan_layout.addLayout(row)
        self.wheel_box = QComboBox()
        self.wheel_box.currentIndexChanged.connect(self.select_wheel)
        scan_layout.addWidget(self.wheel_box)
        manual = QHBoxLayout()
        self.id_spin = QSpinBox()
        self.id_spin.setRange(1, 0x7FF)
        self.id_spin.setValue(5)
        self.id_spin.setPrefix("ID ")
        manual.addWidget(self.id_spin)
        self.btn_add = QPushButton()
        self.btn_add.clicked.connect(self.add_manual)
        manual.addWidget(self.btn_add)
        scan_layout.addLayout(manual)
        box.addWidget(self.grp_scan)

        self.grp_hb = QGroupBox()
        hb = QVBoxLayout(self.grp_hb)
        hrow = QHBoxLayout()
        self.chk_hb = QCheckBox()
        self.chk_hb.setStyleSheet("font-weight:bold;")
        self.chk_hb.toggled.connect(self.toggle_heartbeat)
        hrow.addWidget(self.chk_hb)
        self.hb_period = QSpinBox()
        self.hb_period.setRange(10, 1000)
        self.hb_period.setValue(50)
        self.hb_period.setSuffix(" ms")
        self.hb_period.valueChanged.connect(lambda ms: self.bus.set_heartbeat_period(ms / 1000))
        hrow.addWidget(self.hb_period)
        self.lbl_hb_rate = QLabel()
        self.lbl_hb_rate.setFont(MONO)
        hrow.addWidget(self.lbl_hb_rate)
        hrow.addStretch(1)
        hb.addLayout(hrow)
        self.lbl_hb_note = QLabel()
        self.lbl_hb_note.setWordWrap(True)
        self.lbl_hb_note.setStyleSheet("color:#666; font-size:11px;")
        hb.addWidget(self.lbl_hb_note)
        box.addWidget(self.grp_hb)

        self.feedback_panel = FeedbackPanel()
        box.addWidget(self.feedback_panel)
        box.addStretch(1)
        return panel

    def _build_tabs(self):
        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_control(), "")
        self.tabs.addTab(self._build_settings(), "")
        self.tabs.addTab(self._build_diag(), "")
        return self.tabs

    def _build_control(self):
        page = QWidget()
        box = QVBoxLayout(page)
        self.mode_tabs = QTabWidget()
        self.tab_vel = ControlTab([
            ("velocity", "f_vel", -30, 30, 0.5, 0.0, 2),
            ("accel", "f_acc", 0.5, 500, 1, 10.0, 1),
            ("decel", "f_dec", 0.5, 500, 1, 10.0, 1)], "hint_vel", self)
        self.chk_ramp = QCheckBox()
        self.chk_ramp.setChecked(True)
        self.chk_ramp.toggled.connect(self.on_command_changed)
        self.tab_vel.form.addRow(self.chk_ramp)
        self.tab_cur = ControlTab([
            ("current", "f_cur", -1.5, 1.5, 0.05, 0.0, 2)], "hint_cur", self)
        self.tab_duty = ControlTab([
            ("duty", "f_duty", -300, 300, 10, 0, 0)], "hint_duty", self)
        self.tab_ramp = ControlTab([
            ("ramp_acc", "f_ramp_acc", 1, 1000, 10, 100, 0),
            ("ramp_target", "f_ramp_target", -300, 300, 5, 0, 0)], "hint_ramp", self)
        self.tab_pos = ControlTab([
            ("position", "f_pos", -360000, 360000, 15, 90.0, 2),
            ("traj_vel", "f_traj_vel", 0.1, 30, 0.5, 3.0, 2),
            ("traj_acc", "f_traj_acc", 0.5, 500, 1, 10.0, 1),
            ("traj_dec", "f_traj_dec", 0.5, 500, 1, 10.0, 1)], "hint_pos", self)
        self.pos_kind = QComboBox()
        self.pos_kind.addItems(["", "", ""])
        self.pos_kind.currentIndexChanged.connect(self.on_command_changed)
        self.lbl_pos_kind = QLabel()
        self.tab_pos.form.insertRow(0, self.lbl_pos_kind, self.pos_kind)
        self.chk_traj = QCheckBox()
        self.chk_traj.setChecked(True)
        self.chk_traj.toggled.connect(self.on_command_changed)
        self.tab_pos.form.addRow(self.chk_traj)
        self.tab_brake = ControlTab([
            ("brake", "f_brake", 0, 1.5, 0.05, 0.3, 2)], "hint_brake", self)
        self.control_tabs = [self.tab_vel, self.tab_cur, self.tab_duty,
                             self.tab_ramp, self.tab_pos, self.tab_brake]
        for tab in self.control_tabs:
            tab.add_hint()
            self.mode_tabs.addTab(tab, "")
        self.mode_tabs.currentChanged.connect(self.on_mode_tab)
        box.addWidget(self.mode_tabs)

        self.grp_send = QGroupBox()
        row = QHBoxLayout(self.grp_send)
        self.btn_once = QPushButton()
        self.btn_once.clicked.connect(self.send_once)
        row.addWidget(self.btn_once)
        self.chk_periodic = QCheckBox()
        self.chk_periodic.toggled.connect(self.toggle_periodic)
        row.addWidget(self.chk_periodic)
        self.rate_spin = QSpinBox()
        self.rate_spin.setRange(1, 100)
        self.rate_spin.setValue(10)
        self.rate_spin.setSuffix(" Hz")
        self.rate_spin.valueChanged.connect(lambda hz: self.bus.set_periodic_rate(hz))
        row.addWidget(self.rate_spin)
        self.lbl_rate = QLabel()
        self.lbl_rate.setFont(MONO)
        row.addWidget(self.lbl_rate)
        row.addStretch(1)
        self.btn_stop_wheel = QPushButton()
        self.btn_stop_wheel.setMinimumHeight(34)
        self.btn_stop_wheel.setStyleSheet(
            "QPushButton{background:#e67700;color:white;font-weight:bold;border-radius:4px;"
            "padding:0 12px;}QPushButton:hover{background:#f08c00;}")
        self.btn_stop_wheel.clicked.connect(self.stop_wheel)
        row.addWidget(self.btn_stop_wheel)
        box.addWidget(self.grp_send)

        self.lbl_estimate = QLabel()
        self.lbl_estimate.setWordWrap(True)
        self.lbl_estimate.setStyleSheet(
            "background:#fff9db;border:1px solid #ffe066;padding:8px;")
        box.addWidget(self.lbl_estimate)
        box.addStretch(1)
        return page

    def _build_settings(self):
        page = QWidget()
        box = QVBoxLayout(page)

        self.grp_limits = QGroupBox()
        grid = QGridLayout(self.grp_limits)
        self.limit_spins: Dict[str, QDoubleSpinBox] = {}
        self.limit_labels: Dict[str, QLabel] = {}
        specs = [("lim_vel", 0.5, 110, 1, 30.0, 1), ("lim_cur", 0.1, 8, 0.1, 1.5, 2),
                 ("lim_duty", 10, 1000, 10, 300, 0), ("lim_ramp", 10, 1000, 10, 300, 0),
                 ("lim_npp", 1, 100, 1, POLE_PAIRS, 0), ("lim_radius", 0.01, 0.5, 0.001, WHEEL_RADIUS, 4)]
        for i, (key, lo, hi, step, default, dec) in enumerate(specs):
            spin = QDoubleSpinBox()
            spin.setRange(lo, hi)
            spin.setSingleStep(step)
            spin.setDecimals(dec)
            spin.setValue(default)
            spin.valueChanged.connect(self.apply_limits)
            label = QLabel()
            grid.addWidget(label, i // 2, (i % 2) * 2)
            grid.addWidget(spin, i // 2, (i % 2) * 2 + 1)
            self.limit_spins[key] = spin
            self.limit_labels[key] = label
        self.chk_guard = QCheckBox()
        self.chk_guard.setChecked(True)
        self.chk_guard.toggled.connect(self.apply_limits)
        grid.addWidget(self.chk_guard, 3, 0, 1, 2)
        box.addWidget(self.grp_limits)

        self.grp_driver = QGroupBox()
        form = QFormLayout(self.grp_driver)
        mrow = QHBoxLayout()
        self.maxcur_spin = QDoubleSpinBox()
        self.maxcur_spin.setRange(0.1, 8.0)
        self.maxcur_spin.setSingleStep(0.1)
        self.maxcur_spin.setDecimals(2)
        self.maxcur_spin.setValue(4.0)
        mrow.addWidget(self.maxcur_spin)
        self.btn_maxcur = QPushButton()
        self.btn_maxcur.clicked.connect(self.send_max_current)
        mrow.addWidget(self.btn_maxcur)
        mrow.addStretch(1)
        self.lbl_maxcur = QLabel()
        form.addRow(self.lbl_maxcur, mrow)
        trow = QHBoxLayout()
        self.table_box = QComboBox()
        self.table_box.addItems(["", "", "", ""])
        trow.addWidget(self.table_box)
        self.btn_table = QPushButton()
        self.btn_table.clicked.connect(self.switch_table)
        trow.addWidget(self.btn_table)
        trow.addStretch(1)
        self.lbl_table = QLabel()
        form.addRow(self.lbl_table, trow)
        box.addWidget(self.grp_driver)

        self.grp_setpos = QGroupBox()
        srow = QHBoxLayout(self.grp_setpos)
        self.lbl_setpos = QLabel()
        srow.addWidget(self.lbl_setpos)
        self.setpos_spin = QDoubleSpinBox()
        self.setpos_spin.setRange(-1e7, 1e7)
        self.setpos_spin.setDecimals(2)
        self.setpos_spin.setValue(0.0)
        srow.addWidget(self.setpos_spin)
        self.btn_setpos = QPushButton()
        self.btn_setpos.clicked.connect(self.set_position)
        srow.addWidget(self.btn_setpos)
        srow.addStretch(1)
        box.addWidget(self.grp_setpos)

        self.grp_homing = QGroupBox()
        hbox = QVBoxLayout(self.grp_homing)
        self.homing_box = QComboBox()
        for method in HOMING_METHODS:
            self.homing_box.addItem("", method)
        hbox.addWidget(self.homing_box)
        hrow = QHBoxLayout()
        self.btn_homing_start = QPushButton()
        self.btn_homing_start.clicked.connect(self.start_homing)
        self.btn_homing_abort = QPushButton()
        self.btn_homing_abort.clicked.connect(self.abort_homing)
        self.btn_homing_status = QPushButton()
        self.btn_homing_status.clicked.connect(self.homing_status)
        for btn in (self.btn_homing_start, self.btn_homing_abort, self.btn_homing_status):
            hrow.addWidget(btn)
        self.lbl_homing = QLabel("—")
        self.lbl_homing.setFont(MONO)
        hrow.addWidget(self.lbl_homing)
        hrow.addStretch(1)
        hbox.addLayout(hrow)
        self.lbl_homing_note = QLabel()
        self.lbl_homing_note.setWordWrap(True)
        self.lbl_homing_note.setStyleSheet("color:#666; font-size:11px;")
        hbox.addWidget(self.lbl_homing_note)
        box.addWidget(self.grp_homing)
        box.addStretch(1)
        return page

    def _build_diag(self):
        page = QWidget()
        box = QVBoxLayout(page)
        row = QHBoxLayout()
        self.btn_read_all = QPushButton()
        self.btn_read_all.clicked.connect(self.read_all)
        row.addWidget(self.btn_read_all)
        row.addStretch(1)
        box.addLayout(row)
        self.diag_table = QTableWidget(len(Query), 3)
        header = self.diag_table.horizontalHeader()
        for col in range(3):
            header.setSectionResizeMode(col, QHeaderView.ResizeMode.ResizeToContents)
        header.setStretchLastSection(True)
        self.diag_table.setFont(MONO)
        for row_i, item in enumerate(Query):
            for col in range(3):
                cell = QTableWidgetItem("—")
                cell.setFlags(cell.flags() & ~Qt.ItemFlag.ItemIsEditable)
                self.diag_table.setItem(row_i, col, cell)
            self.diag_table.item(row_i, 2).setText(QUERY_INFO[item][3])
        box.addWidget(self.diag_table)
        self.lbl_fault_hist = QLabel()
        self.lbl_fault_hist.setWordWrap(True)
        box.addWidget(self.lbl_fault_hist)
        return page

    # ---------------- 語言 ----------------
    def toggle_language(self):
        global LANG
        LANG = ZH if LANG == EN else EN
        self.retranslate()

    def retranslate(self):
        self.setWindowTitle(tr("app_title"))
        self.lbl_port.setText(tr("port"))
        self.btn_refresh.setText(tr("refresh"))
        self.btn_connect.setText(tr("disconnect") if self.bus.is_open else tr("connect"))
        self.btn_lang.setText(tr("lang_btn"))
        self.btn_estop.setText(tr("estop"))
        self.grp_scan.setTitle(tr("grp_scan"))
        self.scan_max.setPrefix(tr("scan_to"))
        self.btn_scan.setText(tr("scan"))
        self.btn_add.setText(tr("add_manual"))
        self.grp_hb.setTitle(tr("grp_hb"))
        self.chk_hb.setText(tr("hb_on"))
        self.lbl_hb_note.setText(tr("hb_note"))
        self.feedback_panel.retranslate()
        for i, key in enumerate(("tab_control", "tab_settings", "tab_diag")):
            self.tabs.setTabText(i, tr(key))
        for i, key in enumerate(("mode_vel", "mode_cur", "mode_duty",
                                 "mode_ramp", "mode_pos", "mode_brake")):
            self.mode_tabs.setTabText(i, tr(key))
        for tab in self.control_tabs:
            tab.retranslate()
        self.chk_ramp.setText(tr("chk_ramp"))
        self.lbl_pos_kind.setText(tr("pos_kind"))
        for i, key in enumerate(("pos_abs", "pos_rel_target", "pos_rel_now")):
            self.pos_kind.setItemText(i, tr(key))
        self.chk_traj.setText(tr("chk_traj"))
        self.grp_send.setTitle(tr("grp_send"))
        self.btn_once.setText(tr("send_once"))
        self.chk_periodic.setText(tr("periodic"))
        if not self.bus.periodic_running:
            self.lbl_rate.setText(tr("rate_actual"))
        self.btn_stop_wheel.setText(tr("stop_wheel"))
        self.grp_limits.setTitle(tr("grp_limits"))
        for key, label in self.limit_labels.items():
            label.setText(tr(key))
        self.chk_guard.setText(tr("chk_guard"))
        self.grp_driver.setTitle(tr("grp_driver"))
        self.lbl_maxcur.setText(tr("l_maxcur"))
        self.btn_maxcur.setText(tr("send"))
        self.lbl_table.setText(tr("l_table"))
        for i in range(4):
            self.table_box.setItemText(i, tr("table_n", n=i + 1))
        self.btn_table.setText(tr("switch"))
        self.grp_setpos.setTitle(tr("grp_setpos"))
        self.lbl_setpos.setText(tr("l_setpos"))
        self.btn_setpos.setText(tr("set_btn"))
        self.grp_homing.setTitle(tr("grp_homing"))
        for i in range(self.homing_box.count()):
            method = self.homing_box.itemData(i)
            self.homing_box.setItemText(i, f"{method}: {homing_text(method)}")
        self.btn_homing_start.setText(tr("homing_start"))
        self.btn_homing_abort.setText(tr("homing_abort"))
        self.btn_homing_status.setText(tr("homing_status"))
        self.lbl_homing_note.setText(tr("homing_note"))
        self.btn_read_all.setText(tr("read_all"))
        self.diag_table.setHorizontalHeaderLabels(
            [tr("col_item"), tr("col_value"), tr("col_unit")])
        for row_i, item in enumerate(Query):
            self.diag_table.item(row_i, 0).setText(query_label(item))
        self.diag_table.resizeColumnsToContents()
        self.refresh_ports()
        self.refresh_estimate()

    # ---------------- 工具 ----------------
    def log(self, message: str):
        self.log_view.append(f"[{time.strftime('%H:%M:%S')}] {message}")
        self.log_view.verticalScrollBar().setValue(
            self.log_view.verticalScrollBar().maximum())

    def run_async(self, fn, *args, on_done=None, **kwargs):
        worker = Worker(fn, *args, **kwargs)
        if on_done:
            worker.done.connect(on_done)
        worker.failed.connect(lambda m: self.log(tr("log_error", e=m)))
        worker.finished.connect(
            lambda: self._workers.remove(worker) if worker in self._workers else None)
        self._workers.append(worker)
        worker.start()

    def require_wheel(self) -> Optional[OidWheel]:
        if not self.bus.is_open:
            self.log(tr("log_not_connected"))
            return None
        if self.wheel is None:
            self.log(tr("log_no_wheel"))
            return None
        return self.wheel

    def _set_connected(self, connected: bool):
        self.btn_connect.setText(tr("disconnect") if connected else tr("connect"))
        self.port_box.setEnabled(not connected)
        for widget in (self.btn_scan, self.btn_add, self.chk_hb, self.btn_once,
                       self.chk_periodic, self.btn_stop_wheel, self.btn_maxcur,
                       self.btn_table, self.btn_setpos, self.btn_homing_start,
                       self.btn_homing_abort, self.btn_homing_status, self.btn_read_all):
            widget.setEnabled(connected)

    def _uncheck(self, box: QCheckBox):
        """取消勾選但不觸發處理函式（停止的動作已經做過了）。"""
        box.blockSignals(True)
        box.setChecked(False)
        box.blockSignals(False)

    # ---------------- 連線 ----------------
    def refresh_ports(self):
        current = self.port_box.currentText()
        self.port_box.clear()
        ports = find_ports()
        self.port_box.addItems(ports or [tr("no_ports")])
        if current in ports:
            self.port_box.setCurrentText(current)

    def toggle_connect(self):
        if self.bus.is_open:
            self.bus.close()              # 停止、關定時發送、關心跳、關序列埠
            self._uncheck(self.chk_periodic)
            self._uncheck(self.chk_hb)
            self.wheel = None
            self.wheel_box.clear()
            self._set_connected(False)
            self.log(tr("log_disconnected"))
            return
        port = self.port_box.currentText()
        if port.startswith("("):
            self.log(tr("log_no_port"))
            return
        try:
            self.bus.open(port)
        except OidError as exc:
            QMessageBox.critical(self, tr("dlg_conn_fail"), str(exc))
            self.log(tr("log_connect_fail", e=exc))
            return
        self._rx_error_logged = False
        self._set_connected(True)
        self.log(tr("log_connected", p=port, b=self.bus.baudrate))
        self.do_scan()

    # ---------------- 掃描 ----------------
    def do_scan(self):
        if not self.bus.is_open:
            return
        self.btn_scan.setEnabled(False)
        self.log(tr("log_scanning", n=self.scan_max.value()))
        self.run_async(self.bus.scan, range(1, self.scan_max.value() + 1),
                       on_done=self._scan_done)

    def _scan_done(self, found: Dict[int, int]):
        self.btn_scan.setEnabled(True)
        if not found:
            self.log(tr("log_scan_none"))
            return
        self.wheel_box.blockSignals(True)
        self.wheel_box.clear()
        self.wheel_box.blockSignals(False)
        for node, fault in found.items():
            wheel = self.bus.add_wheel(node)
            self.wheel_box.addItem(tr("wheel_item", i=node, f=fault), wheel)
        self.log(tr("log_scan_found", n=len(found),
                    ids=", ".join(f"ID {n} ({fault_text(f)})" for n, f in found.items())))

    def add_manual(self):
        if not self.bus.is_open:
            return
        wheel = self.bus.add_wheel(self.id_spin.value())
        self.wheel_box.addItem(tr("wheel_manual", i=wheel.node_id), wheel)
        self.wheel_box.setCurrentIndex(self.wheel_box.count() - 1)

    def select_wheel(self, index: int):
        self.wheel = self.wheel_box.itemData(index) if index >= 0 else None
        self._last_fault = None
        self._guard_seen = False
        self.apply_limits()

    # ---------------- 心跳 ----------------
    def toggle_heartbeat(self, checked: bool):
        if checked:
            if not self.require_wheel():
                self._uncheck(self.chk_hb)
                return
            try:
                self.bus.start_heartbeat(self.hb_period.value() / 1000)
            except OidError as exc:
                self._uncheck(self.chk_hb)
                self.log(tr("log_error", e=exc))
                return
            self.log(tr("log_hb_on", ms=self.hb_period.value()))
        else:
            # 先停輪子、關定時發送，再關心跳（關了心跳之後命令就無效了）
            if self.bus.is_open:
                self.bus.stop_all()
            self._uncheck(self.chk_periodic)
            self.bus.stop_periodic()
            self.bus.stop_heartbeat()
            self.log(tr("log_hb_off"))

    # ---------------- 停止 ----------------
    def stop_wheel(self):
        wheel = self.require_wheel()
        if not wheel:
            return
        # 先送停止，再關定時發送，最後再送一次，蓋掉定時發送可能剛送出的命令
        self.bus.stop(wheel)
        self._uncheck(self.chk_periodic)
        self.bus.stop_periodic()
        self.bus.stop(wheel)
        self.lbl_rate.setText(tr("rate_actual"))
        self.log(tr("log_stop"))

    def emergency_stop(self):
        if self.bus.is_open:
            self.bus.emergency_stop()
        else:
            self.bus.stop_periodic()
            self.bus.stop_heartbeat()
        self._uncheck(self.chk_periodic)
        self._uncheck(self.chk_hb)
        self.lbl_rate.setText(tr("rate_actual"))
        self.log(tr("log_estop"))

    # ---------------- 控制 ----------------
    def on_mode_tab(self, _index: int):
        if self.chk_periodic.isChecked():
            self.stop_wheel()
        self.on_command_changed()

    def on_command_changed(self, *_):
        """在 GUI 執行緒把命令值存成一份新的 dict，定時發送的執行緒只讀它。"""
        if not hasattr(self, "control_tabs") or not hasattr(self, "chk_periodic"):
            return
        self._cache = {"mode": self.mode_tabs.currentIndex(),
                       "values": self.control_tabs[self.mode_tabs.currentIndex()].values(),
                       "ramp": self.chk_ramp.isChecked(),
                       "traj": self.chk_traj.isChecked(),
                       "kind": self.pos_kind.currentIndex()}
        # 定時發送中改成相對移動：每送一次就累加，立刻停下來
        if (self.chk_periodic.isChecked() and self._cache["mode"] == POS
                and self._cache["kind"] != 0):
            self.stop_wheel()
            self.log(tr("log_periodic_rel"))
        self.refresh_estimate()

    def _send_command(self, cache: dict, first: bool) -> str:
        bus, wheel = self.bus, self.wheel
        if wheel is None:
            raise OidError("no wheel selected")
        mode, v = cache["mode"], cache["values"]
        if mode == VEL:
            if first and cache["ramp"]:
                bus.set_speed_ramp(wheel, v["accel"], v["decel"])
            bus.set_velocity(wheel, v["velocity"])
        elif mode == CUR:
            bus.set_current(wheel, v["current"])
        elif mode == DUTY:
            bus.set_duty(wheel, v["duty"])
        elif mode == RAMP:
            if first:
                bus.set_current_ramp(wheel, v["ramp_acc"])
            bus.ramp_current_to(wheel, v["ramp_target"])
        elif mode == POS:
            if first and cache["traj"]:
                bus.set_trajectory(wheel, v["traj_vel"], v["traj_acc"], v["traj_dec"])
            rad = math.radians(v["position"])
            (bus.move_to, bus.move_by_target, bus.move_by)[cache["kind"]](wheel, rad)
        else:
            bus.brake(wheel, v["brake"])
        return wheel.last_command

    def _guard_allows(self, wheel: OidWheel) -> bool:
        """速度保護觸發後，輪子慢下來才在下一次發送時解除。"""
        if not wheel.guard_tripped:
            return True
        speed = wheel.velocity
        age = wheel.age(Query.SPEED)
        fresh = age is not None and age < 0.5
        if fresh and speed is not None and abs(speed) < wheel.max_velocity:
            self.bus.clear_guard(wheel)
            self._guard_seen = False
            self.log(tr("log_guard_cleared"))
            return True
        self.log(tr("log_guard_still", v="—" if speed is None else f"{speed:+.1f}"))
        return False

    def send_once(self):
        wheel = self.require_wheel()
        if not wheel or not self._guard_allows(wheel):
            return
        try:
            note = self._send_command(dict(self._cache), first=True)
            self.log(tr("log_sent", c=note))
        except OidError as exc:
            self.log(tr("log_refused", e=exc))

    def toggle_periodic(self, checked: bool):
        if not checked:
            self.bus.stop_periodic()
            self.lbl_rate.setText(tr("rate_actual"))
            return
        wheel = self.require_wheel()
        if not wheel or not self._guard_allows(wheel):
            self._uncheck(self.chk_periodic)
            return
        if self._cache.get("mode") == POS and self._cache.get("kind") != 0:
            self.log(tr("log_periodic_rel"))
            self._uncheck(self.chk_periodic)
            return
        try:
            self._send_command(dict(self._cache), first=True)   # 先送一次（含加減速設定）
        except OidError as exc:
            self.log(tr("log_refused", e=exc))
            self._uncheck(self.chk_periodic)
            return
        self.bus.start_periodic(lambda: self._send_command(self._cache, first=False),
                                self.rate_spin.value())
        self.log(tr("log_periodic_on", hz=self.rate_spin.value()))

    def refresh_estimate(self):
        if not hasattr(self, "lbl_estimate") or not self._cache:
            return
        wheel = self.wheel or OidWheel(0, **self._limit_kwargs())
        mode, v = self._cache["mode"], self._cache["values"]
        lines = []
        if mode == VEL:
            w = max(-wheel.max_velocity, min(wheel.max_velocity, v["velocity"]))
            lines.append(tr("est_vel", w=w, rpm=w * 60 / (2 * math.pi),
                            erpm=wheel.rad_s_to_erpm(w), mps=w * wheel.radius))
        elif mode == POS:
            d = v["position"]
            tv = min(v["traj_vel"], wheel.max_velocity)
            lines.append(tr("est_pos", d=d, r=math.radians(d), t=d / 360.0,
                            v=tv, rpm=tv * 60 / (2 * math.pi)))
        elif mode in (CUR, DUTY, RAMP):
            lines.append(tr("est_unbounded", g=guard_limit(wheel)))
        else:
            lines.append(tr("est_brake"))
        guard = (tr("guard_on_v", g=guard_limit(wheel)) if self.bus.guard_enabled
                 else tr("guard_off"))
        lines.append(tr("est_limits", v=wheel.max_velocity, i=wheel.max_current,
                        d=wheel.max_duty, r=wheel.max_ramp, g=guard))
        self.lbl_estimate.setText("\n".join(lines))

    # ---------------- 設定 ----------------
    def _limit_kwargs(self) -> dict:
        s = self.limit_spins
        return {"max_velocity": s["lim_vel"].value(), "max_current": s["lim_cur"].value(),
                "max_duty": int(s["lim_duty"].value()), "max_ramp": int(s["lim_ramp"].value()),
                "pole_pairs": int(s["lim_npp"].value()), "radius": s["lim_radius"].value()}

    def apply_limits(self, *_):
        if not hasattr(self, "chk_guard"):
            return
        kw = self._limit_kwargs()
        if self.wheel is not None:
            for key, value in kw.items():
                setattr(self.wheel, key, value)
        self.bus.guard_enabled = self.chk_guard.isChecked()
        vmax, imax = kw["max_velocity"], kw["max_current"]
        self.tab_vel.spins["velocity"].setRange(-vmax, vmax)
        self.tab_pos.spins["traj_vel"].setRange(0.1, vmax)
        self.tab_cur.spins["current"].setRange(-imax, imax)
        self.tab_brake.spins["brake"].setRange(0, imax)
        self.tab_duty.spins["duty"].setRange(-kw["max_duty"], kw["max_duty"])
        self.tab_ramp.spins["ramp_target"].setRange(-kw["max_ramp"], kw["max_ramp"])
        self.on_command_changed()

    def send_max_current(self):
        wheel = self.require_wheel()
        if wheel:
            amps = self.bus.set_max_current(wheel, self.maxcur_spin.value())
            self.log(tr("log_maxcur", a=amps))

    def switch_table(self):
        wheel = self.require_wheel()
        if not wheel:
            return
        index = self.table_box.currentIndex()
        if QMessageBox.question(self, tr("dlg_table_title"), tr("dlg_table", n=index + 1)) \
                != QMessageBox.StandardButton.Yes:
            return
        self.bus.set_config_table(wheel, index)
        self.log(tr("log_table", n=index + 1))

    def set_position(self):
        wheel = self.require_wheel()
        if not wheel:
            return
        deg = self.setpos_spin.value()
        if QMessageBox.question(self, tr("dlg_setpos_title"), tr("dlg_setpos", d=deg)) \
                != QMessageBox.StandardButton.Yes:
            return
        self.bus.set_position(wheel, math.radians(deg))
        self.log(tr("log_setpos", d=deg))

    def start_homing(self):
        wheel = self.require_wheel()
        if not wheel:
            return
        method = self.homing_box.currentData()
        if QMessageBox.warning(
                self, tr("dlg_homing_title"), tr("dlg_homing", m=method, t=homing_text(method)),
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No) != QMessageBox.StandardButton.Yes:
            return
        try:
            self.bus.start_homing(wheel, method)
            self.log(tr("log_homing", m=method))
        except OidError as exc:
            self.log(tr("log_refused", e=exc))

    def abort_homing(self):
        wheel = self.require_wheel()
        if wheel:
            self.bus.abort_homing(wheel)
            self.log(tr("log_homing_abort"))

    def homing_status(self):
        wheel = self.require_wheel()
        if wheel:
            self.run_async(self.bus.homing_status, wheel, on_done=self._homing_done)

    def _homing_done(self, result):
        if result is None:
            text = tr("homing_none")
        else:
            done, code = result
            text = tr("homing_state", d=tr("homing_done" if done else "homing_running"),
                      r=f"{code} ({homing_result_text(code)})")
        self.lbl_homing.setText(text)
        self.log(tr("log_homing_status", s=text))

    # ---------------- 診斷 ----------------
    def read_all(self):
        wheel = self.require_wheel()
        if wheel:
            self.btn_read_all.setEnabled(False)
            self.run_async(self.bus.read_all, wheel, on_done=self._read_all_done)

    def _read_all_done(self, values: Dict[Query, object]):
        self.btn_read_all.setEnabled(self.bus.is_open)
        got = 0
        for row_i, item in enumerate(Query):
            value = values.get(item)
            if value is not None:
                got += 1
            if value is None:
                text = "—"
            elif item is Query.FAULT:
                text = f"{value}  {fault_text(value)}"
            elif item is Query.IO:
                text = f"{value[0]:08b} / {value[1]:08b}"
            elif item is Query.FAULT_HISTORY:
                text = ", ".join(str(c) for c in value)
            elif isinstance(value, float):
                text = f"{value:.2f}"
            else:
                text = str(value)
            self.diag_table.item(row_i, 1).setText(text)
        hist = values.get(Query.FAULT_HISTORY)
        self.lbl_fault_hist.setText(tr("fault_hist", h="—" if hist is None else
                                       ", ".join(f"{c} {fault_text(c)}" for c in hist)))
        self.diag_table.resizeColumnsToContents()
        self.log(tr("log_read_all", n=got))

    # ---------------- 遙測 ----------------
    def _sample(self) -> dict:
        """把當下的命令與回授打包成一筆紀錄。"""
        rec = {"t": round(time.time(), 3), "connected": self.bus.is_open,
               "heartbeat": self.bus.heartbeat_running,
               "heartbeat_hz": round(self.bus.heartbeat_rate, 1),
               "periodic": self.bus.periodic_running,
               "rate_hz": round(self.bus.periodic_rate, 1),
               "command": {k: (round(v, 5) if isinstance(v, float) else v)
                           for k, v in self._cache.get("values", {}).items()},
               "mode": ["velocity", "current", "duty", "ramp", "position", "brake"][
                   self._cache.get("mode", 0)]}
        wheel = self.wheel
        if wheel is not None:
            def rnd(x, n=4):
                return None if x is None else round(x, n)
            rec["wheel"] = wheel.node_id
            rec["limits"] = {"max_velocity": wheel.max_velocity, "max_current": wheel.max_current,
                             "max_duty": wheel.max_duty, "max_ramp": wheel.max_ramp,
                             "pole_pairs": wheel.pole_pairs, "radius": wheel.radius}
            rec["feedback"] = {
                "vel": rnd(wheel.velocity), "erpm": wheel.get(Query.SPEED),
                "i_motor": wheel.get(Query.MOTOR_CURRENT), "i_bus": wheel.get(Query.BUS_CURRENT),
                "power": wheel.get(Query.POWER), "volt": wheel.get(Query.VOLTAGE),
                "temp": wheel.get(Query.TEMPERATURE), "pos_deg": wheel.get(Query.POSITION),
                "duty": wheel.get(Query.DUTY), "fault": wheel.fault,
                "speed_age": rnd(wheel.age(Query.SPEED), 3),
            }
            rec["guard"] = wheel.guard_reason if wheel.guard_tripped else None
            rec["last_command"] = wheel.last_command
        return rec

    def _write_telemetry(self):
        """原子寫入，避免旁觀者讀到寫到一半的檔案。"""
        payload = {"now": self._telemetry[-1] if self._telemetry else {},
                   "history": list(self._telemetry)}
        try:
            tmp = TELEMETRY_PATH + ".tmp"
            with open(tmp, "w", encoding="utf-8") as fh:
                json.dump(payload, fh, ensure_ascii=False)
            os.replace(tmp, TELEMETRY_PATH)
        except Exception:
            pass        # 遙測失敗不該影響控制

    # ---------------- 週期更新 ----------------
    def _poll(self):
        """每個 tick 查轉速（速度保護靠它），再輪流查一項其他的。"""
        wheel = self.wheel
        if not (self.bus.is_open and wheel is not None):
            return
        try:
            self.bus.request(wheel, Query.SPEED)
            self.bus.request(wheel, POLL_ROTATION[self._poll_index % len(POLL_ROTATION)])
            self._poll_index += 1
        except OidError as exc:
            if not self._rx_error_logged:
                self._rx_error_logged = True
                self.log(tr("log_error", e=exc))

    def _tick(self):
        self._poll()
        wheel = self.wheel
        self.feedback_panel.update_view(wheel, self.bus.heartbeat_running)

        if self.chk_hb.isChecked() and not self.bus.heartbeat_running:
            self._uncheck(self.chk_hb)
            self.log(tr("log_hb_died", e=self.bus.heartbeat_error))
        self.lbl_hb_rate.setText(tr("hb_rate", hz=self.bus.heartbeat_rate)
                                 if self.bus.heartbeat_running else tr("hb_off"))

        periodic = self.bus._periodic
        if self.chk_periodic.isChecked() and periodic is not None and not periodic.is_alive():
            # 送命令時出錯（例如速度保護觸發），執行緒已停；告訴使用者並取消勾選
            self._uncheck(self.chk_periodic)
            self.lbl_rate.setText(tr("rate_actual"))
            if not isinstance(periodic.error, GuardTripped):
                self.log(tr("log_periodic_died", e=periodic.error))
        if self.bus.periodic_running:
            self.lbl_rate.setText(tr("rate_actual_v", hz=self.bus.periodic_rate))

        if wheel is not None:
            if wheel.guard_tripped and not self._guard_seen:
                self._guard_seen = True
                self._uncheck(self.chk_periodic)
                self.log(tr("log_guard", r=wheel.guard_reason))
                QMessageBox.warning(self, tr("dlg_guard_title"), tr("dlg_guard", r=wheel.guard_reason))
            fault = wheel.fault
            if fault not in (None, 0) and fault != self._last_fault:
                self.log(tr("log_fault", e=f"{fault} {fault_text(fault)}"))
            self._last_fault = fault

        if self.bus.rx_error and not self._rx_error_logged:
            self._rx_error_logged = True
            self.log(tr("log_rx_error", e=self.bus.rx_error))

        if self._tick_count % 4 == 0:
            self.refresh_estimate()
        self._telemetry.append(self._sample())
        self._tick_count += 1
        if self._tick_count % TELEMETRY_EVERY == 0:
            self._write_telemetry()

    def closeEvent(self, event):
        try:
            self.bus.close()          # 停止輪子、關定時發送、關心跳、關序列埠
        except Exception:
            pass
        event.accept()


def main():
    global LANG
    ap = argparse.ArgumentParser(description="OIDelec wheel driver console")
    ap.add_argument("--lang", choices=["en", "zh"], default="en",
                    help="startup language (default: en)")
    args, qt_args = ap.parse_known_args()
    LANG = ZH if args.lang == "zh" else EN

    app = QApplication([sys.argv[0]] + qt_args)
    window = MainWindow()

    # PyQt 預設遇到未處理的例外會直接 abort，轉動中的輪子就沒人管了。
    # 改成：印出錯誤、緊急停止、寫進紀錄，視窗繼續開著。
    def on_unhandled(exc_type, exc, tb):
        traceback.print_exception(exc_type, exc, tb)
        try:
            window.emergency_stop()
        except Exception:
            pass
        try:
            window.log(tr("log_unhandled", e=f"{exc_type.__name__}: {exc}"))
        except Exception:
            pass
    sys.excepthook = on_unhandled
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
