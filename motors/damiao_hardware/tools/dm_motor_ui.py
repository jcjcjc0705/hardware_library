#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""DAMIAO motor control console — GUI front-end for dm_motor.py.

    python3 dm_motor_ui.py            # English (default)
    python3 dm_motor_ui.py --lang zh  # 繁體中文

Adapted from damiao_ui.py (DM-J8009P-2EC) for the DM-J10010-2EC. Current and
copper-loss estimates now use the torque constant and phase resistance read
from the motor, and the feedback panel polls the status at 5 Hz while nothing
is being sent, so it stays live with the motor disabled.

Connect/scan, parameter read-write and flash save, ID and baud rate,
four control modes, live feedback, periodic send rate, limit settings.

Safety: the red EMERGENCY STOP button (top right) stops periodic sending
and disables every motor. Closing the window disables automatically.
"""

from __future__ import annotations

import argparse
import collections
import json
import os
import sys
import tempfile
import time
import traceback
from typing import Callable, Dict, List, Optional

try:
    from PyQt6.QtCore import Qt, QThread, QTimer, pyqtSignal
    from PyQt6.QtGui import QColor, QFont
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

from dm_motor import (
    CAN_BAUD, ERROR_TEXT, REG_INFO, ControlMode, DamiaoBus, DamiaoError,
    LimitsNotSynced, PositionUnsafe,
    DamiaoMotor, Reg, find_ports,
)

MONO = QFont("monospace")

#: 遙測快照檔。UI 持有序列埠時外部程式無法同時讀取，
#: 因此由 UI 自己把即時狀態寫成檔案供旁觀者讀取。
TELEMETRY_PATH = os.environ.get(
    "DM_MOTOR_TELEMETRY", os.path.join(tempfile.gettempdir(), "dm_motor_ui_telemetry.json"))
TELEMETRY_HISTORY = 100     # 保留最近 100 筆（20Hz -> 5 秒）
TELEMETRY_EVERY = 4         # 每 4 個 tick 寫一次檔（20Hz -> 5Hz）

# --------------------------------------------------------------------------
# i18n：0 = English, 1 = 中文
# --------------------------------------------------------------------------
EN, ZH = 0, 1
LANG = EN

STRINGS: Dict[str, tuple] = {
    "app_title": ("DAMIAO Motor Console", "達妙電機控制台"),
    # top bar
    "port": ("Port", "序列埠"),
    "refresh": ("Refresh", "重新整理"),
    "connect": ("Connect", "連線"),
    "disconnect": ("Disconnect", "斷線"),
    "estop": ("EMERGENCY STOP", "緊急停止"),
    "lang_btn": ("中文", "English"),
    # scan
    "grp_scan": ("Bus Scan", "總線掃描"),
    "scan_to": ("scan to ID ", "掃到 ID "),
    "scan": ("Scan", "掃描"),
    "add_manual": ("Add", "手動加入"),
    # power
    "grp_power": ("Enable / Disable", "上電 / 斷電"),
    "enable": ("Enable", "使能"),
    "disable": ("Disable", "失能"),
    "set_zero": ("Set Zero", "保存零點"),
    "clear_faults": ("Clear Faults", "清除故障"),
    # feedback
    "grp_feedback": ("Live Feedback", "即時回授"),
    "fb_pos": ("Position", "位置"),
    "fb_vel": ("Velocity", "速度"),
    "fb_tau": ("Torque", "扭矩"),
    "fb_cur": ("Current (est.)", "電流(推算)"),
    "fb_tmos": ("MOS temp", "MOS 溫度"),
    "fb_trotor": ("Coil temp", "線圈溫度"),
    "not_connected": ("Not connected", "未連線"),
    "no_data": ("No data", "無資料"),
    "stale": ("{txt}  (stale {n:.0f}s)", "{txt}  (資料 {n:.0f}s 未更新)"),
    "extra": ("Current base {i}  (set motor.ibase from the datasheet if blank)",
              "標幺電流基準 {i}  （空白時請依規格書設定 motor.ibase）"),
    # tabs
    "tab_control": ("Control", "控制"),
    "tab_params": ("Parameters", "參數"),
    "tab_ids": ("ID / Baud / Limits", "ID / 波特率 / 上下限"),
    "mode_mit": ("MIT", "MIT"),
    "mode_posvel": ("Position-Velocity", "位置速度"),
    "mode_vel": ("Velocity", "速度"),
    "mode_pvt": ("Force-Position PVT", "力位混控 PVT"),
    # control fields
    "f_kp": ("Kp (N·m/rad)", "Kp (N·m/rad)"),
    "f_kd": ("Kd (N·m·s/rad)", "Kd (N·m·s/rad)"),
    "f_q": ("Target position (rad)", "目標位置 (rad)"),
    "f_dq": ("Target velocity (rad/s)", "目標速度 (rad/s)"),
    "f_tau": ("Feedforward torque (N·m)", "前饋力矩 (N·m)"),
    "f_pos": ("Target position (rad)", "目標位置 (rad)"),
    "f_vmax": ("Max velocity (rad/s)", "最高速度 (rad/s)"),
    "f_vel": ("Target velocity (rad/s)", "目標速度 (rad/s)"),
    "f_rpm": ("Velocity (rpm)", "速度 (rpm)"),
    "f_ipu": ("Current limit (0~1 pu)", "電流標幺值 (0~1)"),
    "hint_mit": (
        "Kd must not be 0 for position control. Set target velocity to 0 so Kd\n"
        "acts as pure damping. Torque = Kp x position error — a large step\n"
        "saturates the current instantly.",
        "位置控制時 Kd 不可為 0。目標速度填 0 讓 Kd 變成純阻尼。\n"
        "力矩 = Kp × 位置誤差，階躍太大會瞬間拉滿電流。"),
    "hint_posvel": (
        "The drive generates its own trapezoidal profile; torque is bounded by\n"
        "ACC/DEC rather than by error. Best for long moves on a small supply.",
        "驅動器自己做梯形加減速，力矩由 ACC/DEC 決定而非誤差。\n"
        "大行程移動建議用這個模式，對小電源友善。"),
    "hint_vel": ("Continuous rotation. Set velocity to 0 before stopping.",
                 "等速連續旋轉。停止前先把速度改成 0。"),
    "hint_pvt": (
        "The only mode with an explicit current cap — good for contact moves\n"
        "and protecting a small supply. Current is per-unit, not percent:\n"
        "0.1 = 10% = one tenth of IBase.",
        "唯一能明確設定電流上限的模式，適合接觸式動作與小電源保護。\n"
        "電流是標幺值不是百分比：0.1 = 10% = IBase 的十分之一。"),
    # send
    "grp_send": ("Send", "發送"),
    "switch_mode": ("Switch to this mode", "切換到此模式"),
    "send_once": ("Send once", "送一次"),
    "periodic": ("Periodic send", "定時發送"),
    "rate_actual": ("actual — Hz", "實際 — Hz"),
    "rate_actual_v": ("actual {hz:6.1f} Hz", "實際 {hz:6.1f} Hz"),
    "est_idle": ("Connect and select a motor to see torque and current estimates.",
                 "連線並選定電機後這裡會顯示力矩與電流估算。"),
    "est_torque": ("Position error {e:+.3f} rad, velocity error {ve:+.3f} rad/s → "
                   "torque ≈ Kp×{e:+.3f} + Kd×{ve:+.3f} + t_ff = {t:+.2f} N·m",
                   "位置誤差 {e:+.3f} rad、速度誤差 {ve:+.3f} rad/s → "
                   "力矩 ≈ Kp×{e:+.3f} + Kd×{ve:+.3f} + t_ff = {t:+.2f} N·m"),
    "est_amps": ("Needs about {a:.1f} A (copper loss ≈ {w:.0f} W)",
                 "約需相電流 {a:.1f} A（銅損約 {w:.0f} W）"),
    "est_warn": ("⚠ Over 10 N·m — a small (3 A class) supply may sag into undervoltage",
                 "⚠ 超過 10 N·m，小電源（3A 級）可能被拉垮觸發欠壓"),
    "est_pvt": ("Current cap {pu:.2f} pu ≈ {a:.1f} A (copper loss ≈ {w:.0f} W)",
                "電流上限 {pu:.2f} pu ≈ {a:.1f} A（銅損約 {w:.0f} W）"),
    # parameters
    "read_all": ("Read all", "讀取全部"),
    "write_edited": ("Write edited", "寫入修改過的"),
    "save_flash": ("Save to flash", "存入 flash"),
    "col_addr": ("Addr", "位址"),
    "col_name": ("Name", "名稱"),
    "col_rw": ("R/W", "讀寫"),
    "col_type": ("Type", "型別"),
    "col_value": ("Value", "數值"),
    "col_range": ("Range", "範圍"),
    "param_note": (
        "Read-only rows cannot be edited. Disable the motor before writing —\n"
        "writing parameters can trigger a soft reset. Writes go to RAM only;\n"
        "use \"Save to flash\" to persist. Never modify pole pairs or gear ratio.",
        "唯讀欄位不可編輯。寫入前請先失能——寫參數可能讓驅動器軟重啟。\n"
        "寫入只進 RAM，要掉電不失需按「存入 flash」。切勿修改極對數與減速比。"),
    # ids
    "grp_ident": ("ID settings (save to flash afterwards)", "ID 設定（改完建議存入 flash）"),
    "l_canid": ("CAN ID (keep below 0x10)", "CAN ID (建議 < 0x10)"),
    "l_mstid": ("Master ID (must not be 0)", "Master ID (不可為 0)"),
    "write_ids": ("Write IDs", "寫入 ID"),
    "grp_baud": ("CAN baud rate", "CAN 波特率"),
    "write_baud": ("Write baud rate", "寫入波特率"),
    "baud_now": ("current —", "目前 —"),
    "baud_now_v": ("current {k} Kbps", "目前 {k} Kbps"),
    "grp_modes": ("Control modes", "控制模式"),
    "probe": ("Probe supported modes", "探測支援哪些模式"),
    "grp_limits": ("Limits and protection", "上下限與保護"),
    "read_limits": ("Read limits", "讀取上下限"),
    "write_limits": ("Write limits", "寫入上下限"),
    "lim_PMAX": ("PMAX position map (rad)", "PMAX 位置映射 (rad)"),
    "lim_VMAX": ("VMAX velocity map (rad/s)", "VMAX 速度映射 (rad/s)"),
    "lim_TMAX": ("TMAX torque map (N·m)", "TMAX 扭矩映射 (N·m)"),
    "lim_MAX_SPD": ("Max speed (rotor)", "最大速度 (轉子)"),
    "lim_ACC": ("Acceleration", "加速度"),
    "lim_DEC": ("Deceleration (negative)", "減速度 (負)"),
    "lim_UV": ("Undervoltage (V)", "欠壓保護 (V)"),
    "lim_OV": ("Overvoltage (V)", "過壓保護 (V)"),
    "lim_OT": ("Over-temperature (°C)", "過溫保護 (°C)"),
    "lim_OC": ("Over-current (0~1 pu)", "過流保護 (標幺 0~1)"),
    "lim_TIMEOUT": ("CAN timeout (×50µs)", "CAN 逾時 (×50µs)"),
    "lim_GREF": ("Gear torque efficiency", "齒輪力矩效率"),
    # logs / dialogs
    "log_ready": ("Ready. Pick a port and connect. Close DMTool first if it is open.",
                  "就緒。請先選序列埠並連線。若 DMTool 開著請先關閉。"),
    "log_connected": ("Connected {p} @ {b}", "已連線 {p} @ {b}"),
    "log_disconnected": ("Disconnected", "已斷線"),
    "log_connect_fail": ("Connect failed: {e}", "連線失敗: {e}"),
    "log_no_port": ("No serial port available", "沒有可用序列埠"),
    "log_scanning": ("Scanning CAN ID 1 ~ 0x{n:02X} ...", "掃描 CAN ID 1 ~ 0x{n:02X} ..."),
    "log_scan_none": ("No motor found. Check power, CAN wiring and termination.",
                      "沒有找到電機。檢查電源、CAN 接線與終端電阻。"),
    "log_scan_found": ("Found {n} motor(s)", "找到 {n} 顆電機"),
    "log_mst_zero": ("⚠ CAN 0x{s:02X} has Master ID 0x00 — must not be 0, "
                     "change it to CAN_ID + 0x10 on the ID tab",
                     "⚠ CAN 0x{s:02X} 的 Master ID 是 0x00，官方要求不可為 0，"
                     "請到 ID 分頁改成 CAN_ID + 0x10"),
    "log_limits": ("Mapping PMAX={p} VMAX={v} TMAX={t}  ·  mode {m}",
                   "映射範圍 PMAX={p} VMAX={v} TMAX={t}  ·  模式 {m}"),
    "log_enabled": ("{n} enabled", "{n} 已使能"),
    "log_disabled": ("{n} disabled", "{n} 已失能"),
    "log_zero_done": ("Zero position set", "已設定零點"),
    "log_clear_ok": ("Faults cleared", "故障已清除"),
    "log_clear_fail": ("Still faulted: {e} — let it cool down first",
                       "仍在故障中: {e} —— 請先等它降溫"),
    "log_estop": ("!! EMERGENCY STOP: sending stopped, all motors disabled",
                  "!! 緊急停止：已停止發送並失能所有電機"),
    "log_switch": ("Switch to {m}: {r}", "切換 {m}: {r}"),
    "ok": ("OK", "成功"),
    "fail_unsupported": ("failed (firmware may not support it)", "失敗（韌體可能不支援）"),
    "log_periodic_on": ("Periodic send started @ {hz} Hz", "開始定時發送 @ {hz} Hz"),
    "log_reading": ("Reading all parameters (about 10 s) ...", "讀取全部參數中（約 10 秒）..."),
    "log_read_done": ("Parameter read complete ({a}/{b} responded)",
                      "參數讀取完成（{a}/{b} 個有回應）"),
    "log_no_change": ("No edits detected", "沒有偵測到修改"),
    "log_read_first": ("Read all parameters first", "請先讀取全部參數"),
    "log_write_one": ("Write 0x{r:02X} {n} = {v:g}: {res}", "寫入 0x{r:02X} {n} = {v:g}: {res}"),
    "log_saved": ("Saved to flash", "已存入 flash"),
    "log_flash_hint": ("Remember to \"Save to flash\" to make it persist",
                       "記得按「存入 flash」才會掉電不失"),
    "log_baud_set": ("Baud rate → {k} Kbps: {r}", "波特率 → {k} Kbps: {r}"),
    "log_probing": ("Probing supported control modes ...", "探測支援的控制模式..."),
    "log_supported": ("Supported: {m}", "支援: {m}"),
    "log_limits_read_first": ("Read the limits first, then edit and write",
                              "請先按「讀取上下限」，再修改、寫入"),
    "log_unhandled": ("Unexpected error, all motors disabled: {e}",
                      "發生未預期的錯誤，已讓所有電機失能：{e}"),
    "log_pos_bad": ("Internal position {p} rad vs fed-back {f} rad: outside ±{m:g} or "
                    "not equal. MIT with Kp > 0 would see a wrong error; power-cycle the motor.",
                    "驅動器內部位置 {p} rad、回授 {f} rad：超出 ±{m:g} 或不一致。"
                    "Kp > 0 的 MIT 會算錯誤差，請把馬達斷電重開。"),
    "pos_unknown": ("· position not checked", "· 位置未確認"),
    "pos_out": ("· internal {p:+.2f} rad, out of range", "· 內部位置 {p:+.2f} rad 越界"),
    "log_pos_unread": ("Could not read the internal position yet; retrying every 2 s",
                       "還讀不到驅動器內部位置，每 2 秒自動重試"),
    "dlg_unread_title": ("Position not confirmed yet", "位置還沒確認"),
    "dlg_unread": ("The driver's internal position has not been read yet, so a Kp > 0 command "
                   "could not be checked and was refused; the motor was disabled.\n\n"
                   "The UI retries the read every 2 s and the log says when it succeeds. "
                   "Kp = 0 and velocity mode work meanwhile. If it never succeeds, power-cycle the motor.",
                   "還沒讀到驅動器內部位置，無法確認 Kp > 0 的指令是否安全，所以拒絕送出，馬達已失能。\n\n"
                   "UI 每 2 秒會自動重讀，成功時紀錄會顯示「內部位置與回授一致」。"
                   "在那之前 Kp = 0 和速度模式都能用。如果一直讀不到，請把馬達斷電重開。"),
    "dlg_limits_unread_title": ("Mapping range not read yet", "映射範圍還沒讀到"),
    "dlg_limits_unread": ("PMAX / VMAX / TMAX have not been read from the motor yet. Every MIT "
                          "value is scaled by them, so the command was refused and the motor "
                          "was disabled.\n\nThe UI re-reads them in the background every 2 s; "
                          "the log shows the mapping range when it succeeds.",
                          "還沒從馬達讀到 PMAX / VMAX / TMAX。MIT 的每個數值都要用它們換算，"
                          "所以指令被拒絕，馬達已失能。\n\nUI 每 2 秒會在背景重讀，"
                          "成功時紀錄會顯示映射範圍。"),
    "log_stale": ("USB2CAN adapter is returning old frames ({n} so far): replies and feedback "
                  "arrive late. Close this window, unplug and replug the adapter's USB, then reconnect.",
                  "USB 轉 CAN 轉接器送回的是舊幀（目前 {n} 筆）：回覆和回授都會晚到。"
                  "請關掉視窗、重新插拔轉接器的 USB，再重新連線。"),
    "log_refused": ("Command refused: {e}", "指令被拒絕：{e}"),
    "log_pos_ok": ("Internal position matches the fed-back one", "內部位置與回授一致"),
    "dlg_pos_title": ("Position out of range", "位置超出範圍"),
    "dlg_pos": ("The driver's internal position is {p} rad, the fed-back position is {f} rad.\n\n"
                "MIT computes Kp x (target - internal position). Once the internal position "
                "leaves ±{m:g} rad the fed-back value has wrapped, so a target taken from it "
                "is off by whole multiples of {m:g}x2 rad and the motor would get a huge torque.\n\n"
                "Power-cycle the motor (it restarts from the single-turn absolute angle), "
                "or use Kp = 0 / velocity mode.",
                "驅動器內部位置 {p} rad，回授位置 {f} rad。\n\n"
                "MIT 算的是 Kp ×（目標 − 內部位置）。內部位置超出 ±{m:g} rad 後，回授已經換算過，"
                "照回授填的目標會差 {m:g}×2 rad 的整數倍，馬達會收到巨大的扭矩。\n\n"
                "請把馬達斷電重開（會從單圈絕對角度重新算起），或改用 Kp = 0、速度模式。"),
    "log_periodic_died": ("Periodic sending stopped: {e}", "定時發送已停止：{e}"),
    "log_limits_done": ("Limits read", "上下限讀取完成"),
    "log_limits_written": ("Limits written", "上下限寫入完成"),
    "log_limits_failed": (", failed: {f}", "，失敗: {f}"),
    "log_error": ("Error: {e}", "錯誤: {e}"),
    "log_motor_fault": ("!! Motor fault: {e}", "!! 電機回報錯誤: {e}"),
    "log_not_connected": ("Not connected yet", "尚未連線"),
    "log_no_motor": ("No motor selected — scan or add one first",
                     "尚未選擇電機，請先掃描或手動加入"),
    # message boxes
    "dlg_conn_fail": ("Connection failed", "連線失敗"),
    "dlg_far_title": ("Target far from current position", "位置差距過大"),
    "dlg_far": (
        "Current position {c:.3f} rad, commanded {t:.3f} rad — a gap of {d:.3f} rad.\n\n"
        "On enable the motor will slam to the target, which can collapse the "
        "supply or shock the mechanism.\nPress \"Set Zero\" first, or move the "
        "command close to the current position.\n\nEnable anyway?",
        "目前位置 {c:.3f} rad，命令位置 {t:.3f} rad，相差 {d:.3f} rad。\n\n"
        "使能後馬達會立刻全力衝過去，可能拉爆電源或造成衝擊。\n"
        "建議先按「保存零點」或把命令位置改成接近目前位置。\n\n仍要使能嗎？"),
    "dlg_zero_title": ("Set zero position", "保存零點"),
    "dlg_zero": ("Set the current position {p:.4f} rad as the new zero?\n"
                 "This shifts the position reference (RAM only until saved to flash).",
                 "將目前位置 {p:.4f} rad 設為新的零點？\n"
                 "這會改變位置基準（暫存，需存入 flash 才永久保留）。"),
    "dlg_write_title": ("Write parameters", "寫入參數"),
    "dlg_write": ("About to write {n} parameter(s):\n\n{s}\n\n"
                  "The motor will be disabled first (writing can trigger a soft "
                  "reset). Continue?",
                  "即將寫入 {n} 個參數：\n\n{s}\n\n"
                  "電機會先失能（寫參數可能觸發軟重啟）。繼續嗎？"),
    "dlg_flash_title": ("Save to flash", "存入 flash"),
    "dlg_flash": ("Write the current parameters permanently to the motor's flash?\n"
                  "The motor will be disabled first.",
                  "把目前參數永久寫入電機 flash？電機會先失能。"),
    "dlg_mst_zero_title": ("Not allowed", "不允許"),
    "dlg_mst_zero": ("Master ID must not be 0x00 — feedback from multiple motors "
                     "becomes indistinguishable.",
                     "Master ID 不可為 0x00，多顆電機的反饋會分不出來。"),
    "dlg_canid_title": ("Note", "提醒"),
    "dlg_canid": ("CAN ID is best kept below 0x10 so it cannot collide with the "
                  "fault codes 8~E.",
                  "CAN ID 建議設在 0x10 以下，避免與錯誤碼 8~E 衝突。"),
    "dlg_baud_title": ("Change CAN baud rate", "修改 CAN 波特率"),
    "dlg_baud": ("About to set the motor to {k} Kbps and save to flash.\n\n"
                 "After this the motor talks at the new rate, so the USB2CAN "
                 "module must be changed to match or you will lose contact.\n\n"
                 "Continue?",
                 "即將把電機波特率改成 {k} Kbps 並存入 flash。\n\n"
                 "改完之後電機會用新波特率通訊，USB2CAN 模組那邊也必須改成一樣，"
                 "否則會失聯。\n\n確定要繼續嗎？"),
    "dlg_limits_title": ("Write limits", "寫入上下限"),
    "dlg_limits": ("Write the protection and mapping limits? The motor will be "
                   "disabled first.\nNote: changing PMAX/VMAX/TMAX rescales every "
                   "position, velocity and torque value.",
                   "寫入保護與映射上下限？電機會先失能。\n"
                   "注意：改 PMAX/VMAX/TMAX 會改變所有位置速度扭矩的換算比例。"),
    "no_ports": ("(no ttyACM/ttyUSB found)", "(找不到 ttyACM/ttyUSB)"),
}


#: 中文語系用的字典。dm_motor.py 一律英文，中文對照全部集中在這裡。
ERROR_ZH = {
    0x0: "失能", 0x1: "使能 (正常)",
    0x2: "電機側未識別", 0x3: "輸出軸未識別",
    0x5: "讀取編碼器錯誤", 0x7: "讀取編碼器錯誤",
    0x8: "過壓", 0x9: "欠壓", 0xA: "過流",
    0xB: "MOS 過溫", 0xC: "線圈過溫",
    0xD: "通訊丟失", 0xE: "過載",
}

REG_ZH = {
    0x00: "低壓保護值", 0x01: "扭矩係數 KT", 0x02: "過溫保護值",
    0x03: "過流保護值(標幺)", 0x04: "加速度", 0x05: "減速度",
    0x06: "最大速度(轉子)", 0x07: "Master ID", 0x08: "CAN ID",
    0x09: "超時時間(x50us)", 0x0A: "控制模式", 0x0B: "粘滯係數",
    0x0C: "轉動慣量", 0x0D: "保留", 0x0E: "軟體版本號", 0x0F: "SN 碼",
    0x10: "極對數", 0x11: "相電阻", 0x12: "相電感", 0x13: "磁鏈",
    0x14: "減速比", 0x15: "PMAX 位置映射", 0x16: "VMAX 速度映射",
    0x17: "TMAX 扭矩映射", 0x18: "電流環帶寬", 0x19: "速度環 Kp",
    0x1A: "速度環 Ki", 0x1B: "位置環 Kp", 0x1C: "位置環 Ki",
    0x1D: "過壓保護值", 0x1E: "齒輪力矩效率", 0x1F: "速度環阻尼係數",
    0x20: "速度環濾波帶寬", 0x21: "電流環增強係數", 0x22: "速度環增強係數",
    0x23: "CAN 波特率代碼", 0x24: "軟體子版本號", 0x36: "輸出軸角度偏移", 0x37: "方向", 0x38: "電機側角度偏移",
    0x50: "電機當前位置", 0x51: "輸出軸位置",
    }


def error_text(code: int) -> str:
    """反饋幀 ERR 欄位的文字。英文直接取自 dm_motor.ERROR_TEXT。"""
    if LANG == ZH:
        return ERROR_ZH.get(code, f"未知 0x{code:X}")
    return ERROR_TEXT.get(code, f"Unknown 0x{code:X}")


def tr(key: str, **fmt) -> str:
    pair = STRINGS.get(key)
    text = pair[LANG] if pair else key
    return text.format(**fmt) if fmt else text


def reg_label(rid: int) -> str:
    """暫存器名稱。英文取 dm_motor.REG_INFO，中文取本檔的 REG_ZH。"""
    if LANG == ZH:
        return REG_ZH.get(rid, REG_INFO[rid][0])
    return REG_INFO[rid][0]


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
    FIELDS = [("position", "fb_pos", "rad"), ("position_deg", "", "deg"),
              ("velocity", "fb_vel", "rad/s"), ("torque", "fb_tau", "N·m"),
              ("current", "fb_cur", "A"),
              ("t_mos", "fb_tmos", "°C"), ("t_rotor", "fb_trotor", "°C")]

    def __init__(self):
        super().__init__()
        grid = QGridLayout(self)
        self.labels: Dict[str, QLabel] = {}
        self.titles: Dict[str, QLabel] = {}
        for row, (key, title_key, unit) in enumerate(self.FIELDS):
            if title_key:
                title = QLabel()
                grid.addWidget(title, row, 0)
                self.titles[title_key] = title
            value = QLabel("—")
            value.setFont(MONO)
            value.setAlignment(Qt.AlignmentFlag.AlignRight
                               | Qt.AlignmentFlag.AlignVCenter)
            grid.addWidget(value, row, 1)
            grid.addWidget(QLabel(unit), row, 2)
            self.labels[key] = value
        self.status = QLabel()
        self.status.setFont(QFont("sans", 11, QFont.Weight.Bold))
        self.status.setAlignment(Qt.AlignmentFlag.AlignCenter)
        grid.addWidget(self.status, len(self.FIELDS), 0, 1, 3)
        self.extra = QLabel()
        self.extra.setFont(MONO)
        self.extra.setWordWrap(True)
        grid.addWidget(self.extra, len(self.FIELDS) + 1, 0, 1, 3)
        self._ibase = None
        self.retranslate()

    def retranslate(self):
        self.setTitle(tr("grp_feedback"))
        for key, label in self.titles.items():
            label.setText(tr(key))
        self.set_extra(self._ibase)

    def update_view(self, motor: Optional[DamiaoMotor]):
        if motor is None or not motor.feedback.valid:
            for label in self.labels.values():
                label.setText("—")
            self.status.setText(tr("no_data"))
            self.status.setStyleSheet("color:#888;")
            return
        fb = motor.feedback
        self.labels["position"].setText(f"{fb.position:+8.4f}")
        self.labels["position_deg"].setText(f"{fb.position_deg:+8.2f}")
        self.labels["velocity"].setText(f"{fb.velocity:+8.3f}")
        self.labels["torque"].setText(f"{fb.torque:+8.3f}")
        cur = fb.current
        self.labels["current"].setText("—" if cur is None else f"{cur:+8.3f}")
        self.labels["t_mos"].setText(f"{fb.t_mos:d}")
        self.labels["t_rotor"].setText(f"{fb.t_rotor:d}")
        text = f"0x{fb.error:X}  {error_text(fb.error)}"
        colour = "#1a7f37" if fb.enabled else ("#666" if fb.error == 0 else "#c92a2a")
        if not motor.position_ok:          # 內部位置越界或還沒確認，Kp > 0 會被擋
            internal = motor.internal_position
            text += "  " + (tr("pos_unknown") if internal is None
                            else tr("pos_out", p=internal))
            colour = "#e67700"
        stale = time.time() - fb.timestamp
        if stale > 1.0:
            text = tr("stale", txt=text, n=stale)
            colour = "#888"
        self.status.setText(text)
        self.status.setStyleSheet(f"color:{colour};")

    def set_extra(self, ibase):
        self._ibase = ibase
        self.extra.setText(tr("extra", i=f"{ibase:.1f} A" if ibase else "—"))


# --------------------------------------------------------------------------
class ControlTab(QWidget):
    def __init__(self, mode: ControlMode, fields, hint_key: str,
                 window: "MainWindow"):
        super().__init__()
        self.mode = mode
        self.hint_key = hint_key
        self.spins: Dict[str, QDoubleSpinBox] = {}
        self.row_labels: Dict[str, QLabel] = {}
        form = QFormLayout(self)
        for key, label_key, lo, hi, step, default, decimals in fields:
            spin = QDoubleSpinBox()
            spin.setRange(lo, hi)
            spin.setSingleStep(step)
            spin.setValue(default)
            spin.setDecimals(decimals)
            spin.valueChanged.connect(window.refresh_estimate)
            label = QLabel()
            form.addRow(label, spin)
            self.spins[key] = spin
            self.row_labels[label_key] = label
        self.hint = QLabel()
        self.hint.setWordWrap(True)
        self.hint.setStyleSheet("color:#666; font-size:11px;")
        form.addRow(self.hint)
        self.retranslate()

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
        self.resize(1200, 800)
        self.bus = DamiaoBus()
        self.motor: Optional[DamiaoMotor] = None
        self._workers: list = []
        self._active_mode = ControlMode.MIT
        self._baseline: Dict[int, Optional[float]] = {}
        self._limits_baseline: Dict[str, float] = {}   # 上次「讀取上下限」的值
        self._pos_state = ""          # 位置檢查的上一個結果：ok / unread / bad，避免紀錄洗版
        self._last_err = None
        self._telemetry = collections.deque(maxlen=TELEMETRY_HISTORY)
        self._tick_count = 0

        root = QWidget()
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.addLayout(self._build_topbar())
        split = QSplitter(Qt.Orientation.Horizontal)
        split.addWidget(self._build_left())
        split.addWidget(self._build_tabs())
        split.setSizes([340, 860])
        outer.addWidget(split, 1)
        self.log_view = QTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumHeight(110)
        self.log_view.setFont(MONO)
        outer.addWidget(self.log_view)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(50)

        self.retranslate()
        self.refresh_ports()
        self._set_connected(False)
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
        self.btn_stop = QPushButton()
        self.btn_stop.setMinimumSize(190, 40)
        self.btn_stop.setStyleSheet(
            "QPushButton{background:#c92a2a;color:white;font-weight:bold;"
            "font-size:14px;border-radius:5px;}"
            "QPushButton:hover{background:#e03131;}")
        self.btn_stop.clicked.connect(self.emergency_stop)
        bar.addWidget(self.btn_stop)
        return bar

    def _build_left(self):
        panel = QWidget()
        box = QVBoxLayout(panel)

        self.grp_scan = QGroupBox()
        scan_layout = QVBoxLayout(self.grp_scan)
        row = QHBoxLayout()
        self.scan_max = QSpinBox()
        self.scan_max.setRange(1, 0x7FF)
        self.scan_max.setValue(0x40)
        row.addWidget(self.scan_max)
        self.btn_scan = QPushButton()
        self.btn_scan.clicked.connect(self.do_scan)
        row.addWidget(self.btn_scan)
        scan_layout.addLayout(row)
        self.motor_box = QComboBox()
        self.motor_box.currentIndexChanged.connect(self.select_motor)
        scan_layout.addWidget(self.motor_box)
        manual = QHBoxLayout()
        self.can_id_spin = QSpinBox()
        self.can_id_spin.setRange(0, 0x7FF)
        self.can_id_spin.setValue(1)
        self.can_id_spin.setPrefix("CAN ")
        self.mst_id_spin = QSpinBox()
        self.mst_id_spin.setRange(0, 0x7FF)
        self.mst_id_spin.setValue(0x11)
        self.mst_id_spin.setPrefix("MST ")
        manual.addWidget(self.can_id_spin)
        manual.addWidget(self.mst_id_spin)
        self.btn_add = QPushButton()
        self.btn_add.clicked.connect(self.add_manual)
        manual.addWidget(self.btn_add)
        scan_layout.addLayout(manual)
        box.addWidget(self.grp_scan)

        self.grp_power = QGroupBox()
        grid = QGridLayout(self.grp_power)
        self.btn_enable = QPushButton()
        self.btn_enable.setStyleSheet("background:#2f9e44;color:white;font-weight:bold;")
        self.btn_enable.clicked.connect(self.do_enable)
        self.btn_disable = QPushButton()
        self.btn_disable.clicked.connect(self.do_disable)
        self.btn_zero = QPushButton()
        self.btn_zero.clicked.connect(self.do_zero)
        self.btn_clear = QPushButton()
        self.btn_clear.clicked.connect(self.do_clear_faults)
        grid.addWidget(self.btn_enable, 0, 0)
        grid.addWidget(self.btn_disable, 0, 1)
        grid.addWidget(self.btn_zero, 1, 0)
        grid.addWidget(self.btn_clear, 1, 1)
        box.addWidget(self.grp_power)

        self.feedback_panel = FeedbackPanel()
        box.addWidget(self.feedback_panel)
        box.addStretch(1)
        return panel

    def _build_tabs(self):
        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_control(), "")
        self.tabs.addTab(self._build_params(), "")
        self.tabs.addTab(self._build_ids(), "")
        return self.tabs

    def _build_control(self):
        page = QWidget()
        box = QVBoxLayout(page)
        self.mode_tabs = QTabWidget()
        self.tab_mit = ControlTab(ControlMode.MIT, [
            ("kp", "f_kp", 0, 500, 1, 10.0, 2),
            ("kd", "f_kd", 0, 5, 0.1, 1.5, 2),
            ("q", "f_q", -12.5, 12.5, 0.05, 0.0, 4),
            ("dq", "f_dq", -20, 20, 0.1, 0.0, 3),
            ("tau", "f_tau", -200, 200, 0.1, 0.0, 3)], "hint_mit", self)
        self.tab_posvel = ControlTab(ControlMode.POS_VEL, [
            ("position", "f_pos", -12.5, 12.5, 0.1, 0.0, 4),
            ("velocity", "f_vmax", 0, 45, 0.1, 1.0, 3)], "hint_posvel", self)
        self.tab_vel = ControlTab(ControlMode.VEL, [
            ("velocity", "f_vel", -45, 45, 0.1, 0.0, 3)], "hint_vel", self)
        self.tab_pvt = ControlTab(ControlMode.TORQUE_POS, [
            ("position", "f_pos", -12.5, 12.5, 0.1, 0.0, 4),
            ("velocity_rpm", "f_rpm", 0, 3000, 1, 10.0, 1),
            ("current_pu", "f_ipu", 0, 1, 0.01, 0.10, 3)], "hint_pvt", self)
        for tab in (self.tab_mit, self.tab_posvel, self.tab_vel, self.tab_pvt):
            self.mode_tabs.addTab(tab, "")
        self.mode_tabs.currentChanged.connect(self.on_mode_tab)
        box.addWidget(self.mode_tabs)

        self.grp_send = QGroupBox()
        row = QHBoxLayout(self.grp_send)
        self.btn_switch = QPushButton()
        self.btn_switch.clicked.connect(self.do_switch_mode)
        row.addWidget(self.btn_switch)
        self.btn_once = QPushButton()
        self.btn_once.clicked.connect(self.send_once)
        row.addWidget(self.btn_once)
        self.chk_periodic = QCheckBox()
        self.chk_periodic.toggled.connect(self.toggle_periodic)
        row.addWidget(self.chk_periodic)
        self.rate_spin = QSpinBox()
        self.rate_spin.setRange(1, 1000)
        self.rate_spin.setValue(200)
        self.rate_spin.setSuffix(" Hz")
        self.rate_spin.valueChanged.connect(lambda hz: self.bus.set_periodic_rate(hz))
        row.addWidget(self.rate_spin)
        self.lbl_rate = QLabel()
        self.lbl_rate.setFont(MONO)
        row.addWidget(self.lbl_rate)
        row.addStretch(1)
        box.addWidget(self.grp_send)

        self.lbl_estimate = QLabel()
        self.lbl_estimate.setWordWrap(True)
        self.lbl_estimate.setStyleSheet(
            "background:#fff9db;border:1px solid #ffe066;padding:8px;")
        box.addWidget(self.lbl_estimate)
        box.addStretch(1)
        return page

    def _build_params(self):
        page = QWidget()
        box = QVBoxLayout(page)
        row = QHBoxLayout()
        self.btn_read_all = QPushButton()
        self.btn_read_all.clicked.connect(self.read_all_params)
        self.btn_write_edited = QPushButton()
        self.btn_write_edited.clicked.connect(self.write_edited)
        self.btn_save_flash = QPushButton()
        self.btn_save_flash.clicked.connect(self.save_flash)
        for btn in (self.btn_read_all, self.btn_write_edited, self.btn_save_flash):
            row.addWidget(btn)
        row.addStretch(1)
        box.addLayout(row)
        self.table = QTableWidget(0, 6)
        header = self.table.horizontalHeader()
        # 每一欄都依內容自動調寬，避免名稱或數值被截掉；
        # 由最後一欄吸收剩餘空間，視窗太窄時整表可橫向捲動
        for col in range(6):
            header.setSectionResizeMode(col, QHeaderView.ResizeMode.ResizeToContents)
        header.setStretchLastSection(True)
        self.table.setFont(MONO)
        box.addWidget(self.table)
        self.lbl_param_note = QLabel()
        self.lbl_param_note.setStyleSheet("color:#c92a2a;")
        box.addWidget(self.lbl_param_note)
        self._populate_table()
        return page

    def _build_ids(self):
        page = QWidget()
        box = QVBoxLayout(page)
        self.grp_ident = QGroupBox()
        form = QFormLayout(self.grp_ident)
        self.new_can_id = QSpinBox()
        self.new_can_id.setRange(0, 0x7FF)
        self.new_can_id.setValue(1)
        self.new_mst_id = QSpinBox()
        self.new_mst_id.setRange(0, 0x7FF)
        self.new_mst_id.setValue(0x11)
        self.lbl_canid = QLabel()
        self.lbl_mstid = QLabel()
        form.addRow(self.lbl_canid, self.new_can_id)
        form.addRow(self.lbl_mstid, self.new_mst_id)
        self.btn_write_ids = QPushButton()
        self.btn_write_ids.clicked.connect(self.write_ids)
        form.addRow(self.btn_write_ids)
        box.addWidget(self.grp_ident)

        self.grp_baud = QGroupBox()
        brow = QHBoxLayout(self.grp_baud)
        self.baud_box = QComboBox()
        for code, value in sorted(CAN_BAUD.items()):
            self.baud_box.addItem(f"{value // 1000} Kbps (code {code})", value)
        self.baud_box.setCurrentIndex(4)
        brow.addWidget(self.baud_box)
        self.btn_baud = QPushButton()
        self.btn_baud.clicked.connect(self.write_baudrate)
        brow.addWidget(self.btn_baud)
        self.lbl_baud = QLabel()
        brow.addWidget(self.lbl_baud)
        brow.addStretch(1)
        box.addWidget(self.grp_baud)

        self.grp_modes = QGroupBox()
        mrow = QHBoxLayout(self.grp_modes)
        self.btn_probe = QPushButton()
        self.btn_probe.clicked.connect(self.probe_modes)
        mrow.addWidget(self.btn_probe)
        self.lbl_modes = QLabel("—")
        self.lbl_modes.setFont(MONO)
        mrow.addWidget(self.lbl_modes)
        mrow.addStretch(1)
        box.addWidget(self.grp_modes)

        self.grp_limits = QGroupBox()
        grid = QGridLayout(self.grp_limits)
        self.limit_spins: Dict[str, QDoubleSpinBox] = {}
        self.limit_labels: Dict[str, QLabel] = {}
        specs = [("PMAX", 0, 1000, 4), ("VMAX", 0, 1000, 3), ("TMAX", 0, 1000, 3),
                 ("MAX_SPD", 0, 10000, 1), ("ACC", 0, 10000, 2), ("DEC", -10000, 0, 2),
                 ("UV", 0, 100, 1), ("OV", 0, 100, 1), ("OT", 0, 200, 1),
                 ("OC", 0, 1, 3), ("TIMEOUT", 0, 1e9, 0), ("GREF", 0, 1, 3)]
        for i, (key, lo, hi, dec) in enumerate(specs):
            spin = QDoubleSpinBox()
            spin.setRange(lo, hi)
            spin.setDecimals(dec)
            label = QLabel()
            grid.addWidget(label, i // 2, (i % 2) * 2)
            grid.addWidget(spin, i // 2, (i % 2) * 2 + 1)
            self.limit_spins[key] = spin
            self.limit_labels[key] = label
        self.btn_read_limits = QPushButton()
        self.btn_read_limits.clicked.connect(self.read_limits)
        self.btn_write_limits = QPushButton()
        self.btn_write_limits.clicked.connect(self.write_limits)
        grid.addWidget(self.btn_read_limits, 99, 0, 1, 2)
        grid.addWidget(self.btn_write_limits, 99, 2, 1, 2)
        box.addWidget(self.grp_limits)
        box.addStretch(1)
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
        self.btn_stop.setText(tr("estop"))
        self.grp_scan.setTitle(tr("grp_scan"))
        self.scan_max.setPrefix(tr("scan_to"))
        self.btn_scan.setText(tr("scan"))
        self.btn_add.setText(tr("add_manual"))
        self.grp_power.setTitle(tr("grp_power"))
        self.btn_enable.setText(tr("enable"))
        self.btn_disable.setText(tr("disable"))
        self.btn_zero.setText(tr("set_zero"))
        self.btn_clear.setText(tr("clear_faults"))
        self.feedback_panel.retranslate()
        for i, key in enumerate(("tab_control", "tab_params", "tab_ids")):
            self.tabs.setTabText(i, tr(key))
        for i, key in enumerate(("mode_mit", "mode_posvel", "mode_vel", "mode_pvt")):
            self.mode_tabs.setTabText(i, tr(key))
        for tab in (self.tab_mit, self.tab_posvel, self.tab_vel, self.tab_pvt):
            tab.retranslate()
        self.grp_send.setTitle(tr("grp_send"))
        self.btn_switch.setText(tr("switch_mode"))
        self.btn_once.setText(tr("send_once"))
        self.chk_periodic.setText(tr("periodic"))
        if not self.bus.periodic_running:
            self.lbl_rate.setText(tr("rate_actual"))
        self.btn_read_all.setText(tr("read_all"))
        self.btn_write_edited.setText(tr("write_edited"))
        self.btn_save_flash.setText(tr("save_flash"))
        self.table.setHorizontalHeaderLabels(
            [tr(k) for k in ("col_addr", "col_name", "col_rw", "col_type",
                             "col_value", "col_range")])
        for row, rid in enumerate(sorted(REG_INFO)):
            self.table.item(row, 1).setText(reg_label(rid))
        self.table.resizeColumnsToContents()
        self.lbl_param_note.setText(tr("param_note"))
        self.grp_ident.setTitle(tr("grp_ident"))
        self.lbl_canid.setText(tr("l_canid"))
        self.lbl_mstid.setText(tr("l_mstid"))
        self.btn_write_ids.setText(tr("write_ids"))
        self.grp_baud.setTitle(tr("grp_baud"))
        self.btn_baud.setText(tr("write_baud"))
        if "Kbps" not in self.lbl_baud.text():
            self.lbl_baud.setText(tr("baud_now"))
        self.grp_modes.setTitle(tr("grp_modes"))
        self.btn_probe.setText(tr("probe"))
        self.grp_limits.setTitle(tr("grp_limits"))
        for key, label in self.limit_labels.items():
            label.setText(tr(f"lim_{key}"))
        self.btn_read_limits.setText(tr("read_limits"))
        self.btn_write_limits.setText(tr("write_limits"))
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

    def require_motor(self) -> Optional[DamiaoMotor]:
        if not self.bus.is_open:
            self.log(tr("log_not_connected"))
            return None
        if self.motor is None:
            self.log(tr("log_no_motor"))
            return None
        return self.motor

    def _set_connected(self, connected: bool):
        self.btn_connect.setText(tr("disconnect") if connected else tr("connect"))
        self.port_box.setEnabled(not connected)
        for widget in (self.btn_scan, self.btn_enable, self.btn_disable,
                       self.btn_zero, self.btn_clear, self.btn_once,
                       self.chk_periodic, self.btn_switch):
            widget.setEnabled(connected)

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
            self.bus.close()
            self.motor = None
            self.motor_box.clear()
            self._set_connected(False)
            self.log(tr("log_disconnected"))
            return
        port = self.port_box.currentText()
        if port.startswith("("):
            self.log(tr("log_no_port"))
            return
        try:
            self.bus.open(port)
        except DamiaoError as exc:
            QMessageBox.critical(self, tr("dlg_conn_fail"), str(exc))
            self.log(tr("log_connect_fail", e=exc))
            return
        self._set_connected(True)
        self._stale_logged = 0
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
        self.motor_box.clear()
        if not found:
            self.log(tr("log_scan_none"))
            return
        for slave, master in found.items():
            motor = self.bus.add_motor(slave, master)
            self.motor_box.addItem(f"CAN 0x{slave:02X}  ·  MST 0x{master:02X}", motor)
            if master == 0:
                self.log(tr("log_mst_zero", s=slave))
        self.log(tr("log_scan_found", n=len(found)))

    def add_manual(self):
        if not self.bus.is_open:
            return
        motor = self.bus.add_motor(self.can_id_spin.value(), self.mst_id_spin.value())
        self.motor_box.addItem(
            f"CAN 0x{motor.slave_id:02X}  ·  MST 0x{motor.master_id:02X}", motor)
        self.motor_box.setCurrentIndex(self.motor_box.count() - 1)

    def select_motor(self, index: int):
        if index < 0:
            self.motor = None
            return
        self.motor = self.motor_box.itemData(index)
        if self.motor is None:
            return
        self.new_can_id.setValue(self.motor.slave_id)
        self.new_mst_id.setValue(self.motor.master_id)
        self.run_async(self._load_motor_info, self.motor, on_done=self._motor_info_done)

    def _load_motor_info(self, motor):
        return {"limits": self.bus.sync_limits(motor),
                "mode": self.bus.get_control_mode(motor),
                "baud": self.bus.get_can_baudrate(motor)}

    def _motor_info_done(self, info):
        pmax, vmax, tmax = info["limits"]
        self.log(tr("log_limits", p=pmax, v=vmax, t=tmax,
                    m=info["mode"].name if info["mode"] else "?"))
        if info["baud"]:
            self.lbl_baud.setText(tr("baud_now_v", k=info["baud"] // 1000))
        for tab in (self.tab_mit, self.tab_posvel, self.tab_pvt):
            if "q" in tab.spins:
                tab.spins["q"].setRange(-pmax, pmax)
            if "position" in tab.spins:
                tab.spins["position"].setRange(-pmax, pmax)
        self.tab_mit.spins["dq"].setRange(-vmax, vmax)
        self.tab_mit.spins["tau"].setRange(-tmax, tmax)
        self.tab_posvel.spins["velocity"].setRange(0, vmax)
        self.tab_vel.spins["velocity"].setRange(-vmax, vmax)
        self.refresh_estimate()

    # ---------------- 使能 ----------------
    def do_enable(self):
        motor = self.require_motor()
        if not motor:
            return
        # 使能本身不出力，不擋；越界的危險在送出 Kp > 0 的那一刻，由 control_mit 擋
        fb = self.bus.feedback(motor)
        target = self._current_target_position()
        if fb.valid and target is not None and abs(target - fb.position) > 0.5:
            answer = QMessageBox.warning(
                self, tr("dlg_far_title"),
                tr("dlg_far", c=fb.position, t=target, d=abs(target - fb.position)),
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No)
            if answer != QMessageBox.StandardButton.Yes:
                return
        self.bus.enable(motor)
        self.log(tr("log_enabled", n=motor.name))
        if not (motor.position_ok and motor.limits_synced):
            self.check_position_async(motor)

    def check_position_async(self, motor, quiet: bool = False):
        """背景讀驅動器內部位置；讀不到或越界時寫紀錄（quiet 時只在恢復時寫）。"""
        if getattr(self, "_pos_checking", False):
            return
        self._pos_checking = True

        def done(result):
            self._pos_checking = False
            ok, p_m, fb_pos = result
            if ok:
                if self._pos_state != "ok":
                    self.log(tr("log_pos_ok"))
                self._pos_state = "ok"
            elif p_m is None:
                if not quiet and self._pos_state != "unread":
                    self.log(tr("log_pos_unread"))
                self._pos_state = "unread"
            else:
                if self._pos_state != "bad":
                    self.log(tr("log_pos_bad", p=f"{p_m:+.3f}",
                                f="—" if fb_pos is None else f"{fb_pos:+.3f}", m=motor.pmax))
                self._pos_state = "bad"

        def task():
            try:
                newly = False
                if not motor.limits_synced:          # 映射範圍也還沒讀到：一起補讀
                    self.bus.sync_limits(motor)
                    newly = motor.limits_synced
                ok, p_m, fb_pos = self.bus.check_position(motor)
                return ok, p_m, fb_pos, newly
            except Exception:
                return (False, None, None, False)

        def done_all(result):
            ok, p_m, fb_pos, newly = result
            if newly:                                # 跟選馬達時一樣更新欄位範圍
                self._motor_info_done({"limits": (motor.pmax, motor.vmax, motor.tmax),
                                       "mode": None, "baud": None})
            done((ok, p_m, fb_pos))
        self.run_async(task, on_done=done_all)

    def do_disable(self):
        motor = self.require_motor()
        if motor:
            # 先失能再停定時發送，停止時出錯也不會漏掉失能
            self.bus.disable(motor)
            self.chk_periodic.setChecked(False)
            self.log(tr("log_disabled", n=motor.name))

    def do_zero(self):
        motor = self.require_motor()
        if not motor:
            return
        fb = self.bus.refresh_status(motor)
        if QMessageBox.question(self, tr("dlg_zero_title"),
                                tr("dlg_zero", p=fb.position)) \
                == QMessageBox.StandardButton.Yes:
            self.bus.set_zero(motor)
            self.log(tr("log_zero_done"))
            QTimer.singleShot(500, lambda: self.check_position_async(motor))

    def do_clear_faults(self):
        motor = self.require_motor()
        if not motor:
            return
        ok = self.bus.clear_faults(motor)
        fb = self.bus.feedback(motor)
        self.log(tr("log_clear_ok") if ok
                 else tr("log_clear_fail", e=error_text(fb.error)))

    def emergency_stop(self):
        # 先失能，之後的步驟出錯也不影響
        if self.bus.is_open:
            self.bus.disable_all()
        self.chk_periodic.setChecked(False)
        self.bus.stop_periodic()
        self.log(tr("log_estop"))

    # ---------------- 控制 ----------------
    def on_mode_tab(self, index: int):
        self._active_mode = [ControlMode.MIT, ControlMode.POS_VEL,
                             ControlMode.VEL, ControlMode.TORQUE_POS][index]
        if self.chk_periodic.isChecked():
            self.chk_periodic.setChecked(False)
        self.refresh_estimate()

    def _current_tab(self) -> ControlTab:
        return [self.tab_mit, self.tab_posvel,
                self.tab_vel, self.tab_pvt][self.mode_tabs.currentIndex()]

    def _current_target_position(self) -> Optional[float]:
        values = self._current_tab().values()
        return values.get("q", values.get("position"))

    def do_switch_mode(self):
        motor = self.require_motor()
        if not motor:
            return
        mode = self._active_mode
        self.bus.disable(motor)
        ok = self.bus.set_control_mode(motor, mode)
        self.log(tr("log_switch", m=mode.name,
                    r=tr("ok") if ok else tr("fail_unsupported")))

    def _send_current(self):
        motor = self.motor
        if motor is None:
            return
        v = self._current_tab().values()
        mode = self._active_mode
        if mode is ControlMode.MIT:
            self.bus.control_mit(motor, v["kp"], v["kd"], v["q"], v["dq"], v["tau"])
        elif mode is ControlMode.POS_VEL:
            self.bus.control_pos_vel(motor, v["position"], v["velocity"])
        elif mode is ControlMode.VEL:
            self.bus.control_vel(motor, v["velocity"])
        else:
            self.bus.control_pos_force(motor, v["position"],
                                       v["velocity_rpm"], v["current_pu"])

    def send_once(self):
        if self.require_motor():
            try:
                self._send_current()
            except (LimitsNotSynced, PositionUnsafe) as exc:   # 被拒，馬達已失能
                self.show_position_refusal(exc)

    def show_position_refusal(self, exc):
        motor = self.motor
        internal = motor.internal_position if motor else None
        p_text = "—" if internal is None else f"{internal:+.3f}"
        fb = motor.feedback if motor else None
        f_text = "—" if not (fb and fb.valid) else f"{fb.position:+.3f}"
        self.log(tr("log_refused", e=exc))
        if isinstance(exc, LimitsNotSynced):
            QMessageBox.warning(self, tr("dlg_limits_unread_title"), tr("dlg_limits_unread"))
            return
        if internal is None:                # 還沒讀到內部位置，不是越界
            QMessageBox.warning(self, tr("dlg_unread_title"), tr("dlg_unread"))
        else:
            QMessageBox.critical(self, tr("dlg_pos_title"),
                                 tr("dlg_pos", p=p_text, f=f_text, m=motor.pmax if motor else 12.5))

    def toggle_periodic(self, checked: bool):
        if checked:
            if not self.require_motor():
                self.chk_periodic.setChecked(False)
                return
            self.bus.start_periodic(self._send_current, self.rate_spin.value())
            self.log(tr("log_periodic_on", hz=self.rate_spin.value()))
        else:
            self.bus.stop_periodic()
            self.lbl_rate.setText(tr("rate_actual"))

    def refresh_estimate(self):
        values = self._current_tab().values()
        motor = self.motor
        lines: List[str] = []
        if self._active_mode is ControlMode.MIT and motor is not None:
            fb = motor.feedback
            pos, vel = (fb.position, fb.velocity) if fb.valid else (0.0, 0.0)
            error = values["q"] - pos
            vel_error = values["dq"] - vel
            # 跟驅動器算的一樣：τ = Kp×位置誤差 + Kd×速度誤差 + t_ff
            torque = values["kp"] * error + values["kd"] * vel_error + values["tau"]
            lines.append(tr("est_torque", e=error, ve=vel_error, t=torque))
            if motor.kt_output:
                amps = abs(torque) / motor.kt_output
                lines.append(tr("est_amps", a=amps, w=1.5 * amps ** 2 * motor.rs))
            if abs(torque) > 10:
                lines.append(tr("est_warn"))
        elif self._active_mode is ControlMode.TORQUE_POS and motor is not None:
            amps = self.bus.current_pu_to_amps(motor, values["current_pu"])
            if amps:
                lines.append(tr("est_pvt", pu=values["current_pu"], a=amps,
                                w=1.5 * amps ** 2 * motor.rs))
        self.lbl_estimate.setText("\n".join(lines) if lines else tr("est_idle"))

    # ---------------- 參數表 ----------------
    def _populate_table(self):
        self.table.setRowCount(len(REG_INFO))
        for row, rid in enumerate(sorted(REG_INFO)):
            name, rw, kind, rng = REG_INFO[rid]
            for col, text in enumerate([f"0x{rid:02X}", reg_label(rid), rw, kind, "", rng]):
                item = QTableWidgetItem(text)
                if col != 4 or rw == "RO":
                    item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
                if rw == "RO":
                    item.setForeground(QColor("#888"))
                self.table.setItem(row, col, item)
        self.table.resizeColumnsToContents()

    def read_all_params(self):
        motor = self.require_motor()
        if not motor:
            return
        self.log(tr("log_reading"))
        self.run_async(self.bus.read_all_params, motor, on_done=self._params_done)

    def _params_done(self, values: Dict[int, Optional[float]]):
        for row, rid in enumerate(sorted(REG_INFO)):
            value = values.get(rid)
            if value is None:
                text = "—"
            elif REG_INFO[rid][2] == "uint32":
                text = str(int(value))
            else:
                text = f"{value:.6g}"
            self.table.item(row, 4).setText(text)
        self._baseline = {rid: values.get(rid) for rid in REG_INFO}
        self.table.resizeColumnsToContents()   # 填完值才知道真正需要的寬度
        got = sum(1 for v in values.values() if v is not None)
        self.log(tr("log_read_done", a=got, b=len(values)))

    def write_edited(self):
        motor = self.require_motor()
        if not motor:
            return
        if not self._baseline:
            self.log(tr("log_read_first"))
            return
        changes = []
        for row, rid in enumerate(sorted(REG_INFO)):
            if REG_INFO[rid][1] == "RO":
                continue
            text = self.table.item(row, 4).text().strip()
            if not text or text == "—":
                continue
            try:
                new = float(int(text.split()[0]) if REG_INFO[rid][2] == "uint32"
                            else float(text))
            except ValueError:
                continue
            old = self._baseline.get(rid)
            if old is None or abs(new - float(old)) > 1e-6:
                changes.append((rid, new))
        if not changes:
            self.log(tr("log_no_change"))
            return
        summary = "\n".join(f"  0x{r:02X} {reg_label(r)} → {v:g}" for r, v in changes)
        if QMessageBox.question(self, tr("dlg_write_title"),
                                tr("dlg_write", n=len(changes), s=summary)) \
                != QMessageBox.StandardButton.Yes:
            return
        self.bus.disable(motor)
        for rid, value in changes:
            ok = self.bus.write_param(motor, rid, value)
            self.log(tr("log_write_one", r=rid, n=reg_label(rid), v=value,
                        res=tr("ok") if ok else tr("fail_unsupported")))
        # 重新同步 PMAX/VMAX/TMAX/GREF 等換算用的值，否則函式庫還在用舊的
        self.run_async(self._load_motor_info, motor, on_done=self._motor_info_done)
        self.read_all_params()

    def save_flash(self):
        motor = self.require_motor()
        if not motor:
            return
        if QMessageBox.question(self, tr("dlg_flash_title"), tr("dlg_flash")) \
                == QMessageBox.StandardButton.Yes:
            self.bus.save_params(motor)
            self.log(tr("log_saved"))

    # ---------------- ID / 波特率 / 上下限 ----------------
    def write_ids(self):
        motor = self.require_motor()
        if not motor:
            return
        can_id, mst_id = self.new_can_id.value(), self.new_mst_id.value()
        if mst_id == 0:
            QMessageBox.critical(self, tr("dlg_mst_zero_title"), tr("dlg_mst_zero"))
            return
        if can_id >= 0x10:
            QMessageBox.information(self, tr("dlg_canid_title"), tr("dlg_canid"))
        self.bus.disable(motor)
        if mst_id != motor.master_id:
            ok = self.bus.set_master_id(motor, mst_id)
            self.log(f"Master ID → 0x{mst_id:02X}: "
                     f"{tr('ok') if ok else tr('fail_unsupported')}")
        if can_id != motor.slave_id:
            ok = self.bus.set_can_id(motor, can_id)
            self.log(f"CAN ID → 0x{can_id:02X}: "
                     f"{tr('ok') if ok else tr('fail_unsupported')}")
        self.log(tr("log_flash_hint"))

    def write_baudrate(self):
        motor = self.require_motor()
        if not motor:
            return
        value = self.baud_box.currentData()
        if QMessageBox.warning(
                self, tr("dlg_baud_title"), tr("dlg_baud", k=value // 1000),
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No) != QMessageBox.StandardButton.Yes:
            return
        ok = self.bus.set_can_baudrate(motor, value)
        self.log(tr("log_baud_set", k=value // 1000,
                    r=tr("ok") if ok else tr("fail_unsupported")))

    def probe_modes(self):
        motor = self.require_motor()
        if not motor:
            return
        self.log(tr("log_probing"))
        self.run_async(self.bus.probe_modes, motor, on_done=self._modes_done)

    def _modes_done(self, result):
        self.lbl_modes.setText(
            "  ".join(f"{m.name}{'✓' if ok else '✗'}" for m, ok in result.items()))
        self.log(tr("log_supported",
                    m=", ".join(m.name for m, ok in result.items() if ok)))

    def read_limits(self):
        motor = self.require_motor()
        if motor:
            self.run_async(self.bus.get_limits, motor, on_done=self._limits_done)

    def _limits_done(self, limits):
        self._limits_baseline = {}
        for key, spin in self.limit_spins.items():
            value = limits.get(key)
            if value is not None:
                spin.setValue(float(value))
                self._limits_baseline[key] = spin.value()
        self.log(tr("log_limits_done"))

    def write_limits(self):
        motor = self.require_motor()
        if not motor:
            return
        # 只寫跟上次讀取不同的欄位；沒讀過就不寫，否則還是 0 的欄位會把保護值寫成 0
        if len(self._limits_baseline) != len(self.limit_spins):
            self.log(tr("log_limits_read_first"))
            return
        changes = {k: s.value() for k, s in self.limit_spins.items()
                   if s.value() != self._limits_baseline[k]}
        if not changes:
            self.log(tr("log_no_change"))
            return
        summary = "\n".join(f"  {k}: {self._limits_baseline[k]:g} → {v:g}"
                            for k, v in changes.items())
        if QMessageBox.question(self, tr("dlg_limits_title"),
                                tr("dlg_limits") + "\n\n" + summary) \
                != QMessageBox.StandardButton.Yes:
            return
        self.bus.disable(motor)
        result = self.bus.set_limits(motor, **changes)
        failed = [k for k, ok in result.items() if not ok]
        self.log(tr("log_limits_written")
                 + (tr("log_limits_failed", f=", ".join(failed)) if failed else ""))
        self.read_limits()

    # ---------------- 遙測 ----------------
    def _sample(self) -> dict:
        """把當下的命令與回授打包成一筆紀錄。"""
        rec = {"t": round(time.time(), 3), "connected": self.bus.is_open,
               "tab": self._active_mode.name,
               "periodic": self.bus.periodic_running,
               "rate_hz": round(self.bus._periodic.actual_hz, 1)
                          if self.bus._periodic else 0.0}
        try:
            rec["command"] = {k: round(v, 5)
                              for k, v in self._current_tab().values().items()}
        except Exception:
            rec["command"] = {}
        motor = self.motor
        if motor is not None:
            fb = motor.feedback
            rec["motor"] = f"0x{motor.slave_id:02X}"
            cur = fb.current
            rec["limits"] = {"PMAX": motor.pmax, "VMAX": motor.vmax,
                             "TMAX": motor.tmax, "ibase": motor.ibase,
                             # Kt 是電流換算的分母，記下來才能事後複算
                             "kt_output": round(motor.kt_output, 5),
                             "flux": motor.flux, "npp": motor.pole_pairs,
                             "gear": motor.gear_ratio, "gref": motor.gref}
            rec["feedback"] = {
                "valid": fb.valid, "pos": round(fb.position, 5),
                "vel": round(fb.velocity, 5), "tau": round(fb.torque, 5),
                "cur": None if cur is None else round(cur, 5),
                "t_mos": fb.t_mos, "t_rotor": fb.t_rotor,
                "err": fb.error, "err_text": error_text(fb.error),
                "age": round(time.time() - fb.timestamp, 3) if fb.timestamp else None,
            }
            # 功率估算，方便跟電源面板對照
            rec["power"] = {
                "mech_w": round(abs(fb.torque * fb.velocity), 3),
                "copper_w": round(1.5 * cur * cur * motor.rs, 4) if cur else None,
            }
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
    def _tick(self):
        # 沒有在送命令時，每 4 個 tick（5 Hz）要一次狀態，失能時面板也會更新
        if (self.bus.is_open and self.motor is not None
                and not self.bus.periodic_running and self._tick_count % 4 == 0):
            try:
                self.bus.request_status(self.motor)
            except Exception:
                pass
        self.feedback_panel.update_view(self.motor)
        if self._tick_count % 4 == 0:      # 估算框跟著回授更新（5 Hz）
            self.refresh_estimate()
        stale = getattr(self.bus, "stale_replies", 0)
        if stale and stale != getattr(self, "_stale_logged", 0):
            self._stale_logged = stale     # 轉接器卡著舊幀：回覆和回授都會晚到
            self.log(tr("log_stale", n=stale))
        if (self._tick_count % 40 == 0 and self.bus.is_open and self.motor is not None
                and not (self.motor.position_ok and self.motor.limits_synced)
                and not self.bus.periodic_running):
            self.check_position_async(self.motor, quiet=True)   # 每 2 秒在背景重試
        if self.motor:
            self.feedback_panel.set_extra(self.motor.ibase)
        periodic = self.bus._periodic
        if self.chk_periodic.isChecked() and periodic is not None and not periodic.is_alive():
            # 送命令時出錯（例如位置越界被拒），執行緒已停；告訴使用者並取消勾選
            self.chk_periodic.setChecked(False)
            if isinstance(periodic.error, (LimitsNotSynced, PositionUnsafe)):
                self.show_position_refusal(periodic.error)
            else:
                self.log(tr("log_periodic_died", e=periodic.error))
        if self.bus.periodic_running and self.bus._periodic:
            self.lbl_rate.setText(tr("rate_actual_v", hz=self.bus._periodic.actual_hz))
        if self.motor and self.motor.feedback.valid:
            error = self.motor.feedback.error
            if error not in (0x0, 0x1) and self._last_err != error:
                self.log(tr("log_motor_fault", e=error_text(error)))
            self._last_err = error

        self._telemetry.append(self._sample())
        self._tick_count += 1
        if self._tick_count % TELEMETRY_EVERY == 0:
            self._write_telemetry()

    def closeEvent(self, event):
        try:
            self.bus.close()          # 先失能、再停定時發送、最後關序列埠
        except Exception:
            pass
        event.accept()


def main():
    global LANG
    ap = argparse.ArgumentParser(description="DAMIAO motor control console")
    ap.add_argument("--lang", choices=["en", "zh"], default="en",
                    help="startup language (default: en)")
    args, qt_args = ap.parse_known_args()
    LANG = ZH if args.lang == "zh" else EN

    app = QApplication([sys.argv[0]] + qt_args)
    window = MainWindow()

    # PyQt 預設遇到未處理的例外會直接 abort，使能中的馬達就沒人管了。
    # 改成：印出錯誤、全部失能、寫進紀錄，視窗繼續開著。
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