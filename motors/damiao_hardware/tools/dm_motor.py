#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""DAMIAO motor CAN control library, set up for the DM-J10010-2EC.

Drives DM-series motors through a DAMIAO USB2CAN module (virtual serial
port at 921600 baud). The protocol is reconstructed from the official
DM_CAN.py plus the register table in the DMTool host-software manual.

Adapted from damiao.py (written for a DM-J8009P-2EC). Read from the
DM-J10010-2EC on 2026-10-15: firmware sub_ver 52 (same as the J8009P),
CAN ID 0x01, Master ID 0x00, PMAX/VMAX/TMAX 12.5 rad / 20 rad/s / 200 N*m,
TIMEOUT 0 (communication-loss protection off), 21 pole pairs, 10:1 gear.

Basic usage::

    from dm_motor import DamiaoBus, ControlMode, Reg

    bus = DamiaoBus()                 # auto-detect the serial port
    bus.open()
    motors = bus.scan()               # scan the bus
    m = bus.add_motor(0x01, 0x11)
    bus.sync_limits(m)                # read PMAX/VMAX/TMAX (do this first)
    bus.enable(m)
    bus.control_mit(m, kp=25, kd=2, q=0.5, dq=0, tau=0)
    print(bus.feedback(m))
    bus.disable(m)
    bus.close()

Safety: the DM-J10010-2EC is a 10:1 geared joint motor, 40 N*m rated and
150 N*m peak. Clamp the motor down and remove the load before testing.
control_mit() refuses to send until sync_limits() has read PMAX/VMAX/TMAX
from the motor, because every MIT value is scaled by them.

本檔所有輸出字串一律使用英文；中文說明放在註解裡。
需要中文介面請用 dm_motor_ui.py，語言切換在那邊實作。
"""

from __future__ import annotations

import math
import struct
import threading
import time
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Callable, Dict, List, Optional, Tuple

import serial
from serial.tools import list_ports

__all__ = [
    "DamiaoBus", "DamiaoMotor", "MotorFeedback", "ControlMode", "Reg",
    "REG_INFO", "ERROR_TEXT", "CAN_BAUD", "MotorType", "MOTOR_LIMITS",
    "find_ports", "DamiaoError", "LimitsNotSynced", "PositionUnsafe",
]

BAUDRATE = 921600
_TX_LEN = 30          # 送出幀長度：0x55 0xAA 開頭的 30 byte 封包
_RX_LEN = 16          # 回應幀長度：0xAA 開頭、0x55 結尾的 16 byte 封包
_BROADCAST = 0x7FF    # 讀寫參數一律送到這個廣播 ID


class DamiaoError(Exception):
    """Library-level error."""


class LimitsNotSynced(DamiaoError):
    """MIT refused: PMAX/VMAX/TMAX have not been read from the motor yet."""


class PositionUnsafe(DamiaoError):
    """MIT with Kp > 0 refused: internal position unknown or outside ±PMAX."""


# --------------------------------------------------------------------------
# Enums and constants
# --------------------------------------------------------------------------
class ControlMode(IntEnum):
    """Values of the CTRL_MODE register (0x0A).

    DM-J8009P-2EC 與 DM-J10010-2EC 實測都支援 1~4；5~7 是諧波 JH11 專用，
    一般減速電機寫不進去。
    """
    MIT = 1
    POS_VEL = 2
    VEL = 3
    TORQUE_POS = 4          # force-position mix, DMTool calls it PVT
    POS_VEL_CSP = 5         # cyclic position
    VEL_CSP = 6             # cyclic velocity
    TORQUE_CSP = 7          # cyclic torque


#: Control frame ID = mode offset + SlaveID
#: 高 3 位被驅動器忽略，所以偏移量只是用來區分模式
MODE_FRAME_OFFSET = {
    ControlMode.MIT: 0x000,
    ControlMode.POS_VEL: 0x100,
    ControlMode.VEL: 0x200,
    ControlMode.TORQUE_POS: 0x300,
    ControlMode.POS_VEL_CSP: 0x400,
    ControlMode.VEL_CSP: 0x500,
    ControlMode.TORQUE_CSP: 0x600,
}


class MotorType(IntEnum):
    """Factory default mapping groups.

    僅作為 sync_limits() 讀不到時的備援，實際值一律以馬達回報為準。
    """
    DM4310 = 0
    DM4310_48V = 1
    DM4340 = 2
    DM4340_48V = 3
    DM6006 = 4
    DM8006 = 5
    DM8009 = 6
    DM10010L = 7
    DM10010 = 8
    DMH3510 = 9
    DMH6215 = 10
    DMG6220 = 11


#: [PMAX, VMAX, TMAX] typical factory values, fallback only
MOTOR_LIMITS = {
    MotorType.DM4310: (12.5, 30, 10),
    MotorType.DM4310_48V: (12.5, 50, 10),
    MotorType.DM4340: (12.5, 10, 28),
    MotorType.DM4340_48V: (12.5, 10, 28),
    MotorType.DM6006: (12.5, 45, 20),
    MotorType.DM8006: (12.5, 45, 40),
    MotorType.DM8009: (12.5, 45, 54),
    MotorType.DM10010L: (12.5, 25, 200),
    MotorType.DM10010: (12.5, 20, 200),
    MotorType.DMH3510: (12.5, 280, 1),
    MotorType.DMH6215: (12.5, 45, 10),
    MotorType.DMG6220: (12.5, 45, 10),
}


class Reg(IntEnum):
    """Register addresses, from the DMTool manual register table."""
    UV_Value = 0x00       # 低壓保護值
    KT_Value = 0x01       # 扭矩係數，參數辨識準確時設 0 表示用辨識值
    OT_Value = 0x02       # 過溫保護值
    OC_Value = 0x03       # 過流保護值，標幺值 0~1 而非安培
    ACC = 0x04            # 加速度
    DEC = 0x05            # 減速度，必須為負值
    MAX_SPD = 0x06        # 最大速度，轉子側（減速前）
    MST_ID = 0x07         # 反饋幀 ID，官方要求不可設 0
    ESC_ID = 0x08         # 接收幀 ID，建議設在 0x10 以下避開錯誤碼 8~E
    TIMEOUT = 0x09        # 通訊逾時，單位為 50us 的計數週期
    CTRL_MODE = 0x0A      # 控制模式
    Damp = 0x0B           # 電機粘滯係數（唯讀，出廠辨識）
    Inertia = 0x0C        # 電機轉動慣量（唯讀，轉子側）
    hw_ver = 0x0D        # 手冊標為「保留」，但實際有值，DMTool 匯出叫 hw_ver
    sw_ver = 0x0E
    SN = 0x0F
    NPP = 0x10            # 極對數，切勿修改
    Rs = 0x11             # 相電阻
    Ls = 0x12             # 相電感
    Flux = 0x13           # 磁鏈，可推算扭矩常數 Kt = 1.5 * NPP * Flux
    Gr = 0x14             # 減速比，切勿修改
    PMAX = 0x15           # 位置映射範圍，定點換算的分母
    VMAX = 0x16           # 速度映射範圍
    TMAX = 0x17           # 扭矩映射範圍
    I_BW = 0x18           # 電流環控制帶寬
    KP_ASR = 0x19         # 速度環 Kp
    KI_ASR = 0x1A         # 速度環 Ki
    KP_APR = 0x1B         # 位置環 Kp
    KI_APR = 0x1C         # 位置環 Ki
    OV_Value = 0x1D       # 過壓保護值
    GREF = 0x1E           # 齒輪力矩效率，1.0 代表假設無損耗
    Deta = 0x1F           # 速度環阻尼係數
    V_BW = 0x20           # 速度環濾波帶寬
    IQ_c1 = 0x21          # 電流環增強係數
    VL_c1 = 0x22          # 速度環增強係數
    can_br = 0x23         # CAN 波特率代碼，範圍 0~4
    sub_ver = 0x24        # 軟體子版本號
    x_off = 0x36          # 輸出軸角度偏移
    dir = 0x37            # 方向
    m_off = 0x38          # 電機側角度偏移
    p_m = 0x50            # 電機側當前位置
    xout = 0x51           # 輸出軸位置

    # --- 以下位址在手冊表上有，但 sub_ver 52 韌體未實作 ---
    # 實測一律回 0，跟讀 0x70 這種根本不存在的位址回應相同。
    # 位址保留在這裡供韌體更新後使用，但不放進 REG_INFO。
    Boot_ver = 0x25       # Boot 版本號
    IBase = 0x3B          # 相電流基準峰值（PVT 標幺值的分母）
    VBus = 0x3C           # 電源電壓
    TMOS = 0x3D           # MOS 溫度（改用反饋幀的 t_mos）
    T_CEL = 0x3E          # 線圈溫度（改用反饋幀的 t_rotor）
    I_U_OFF = 0x3F        # U 相電流偏置
    I_V_OFF = 0x40        # V 相電流偏置
    I_W_OFF = 0x41        # W 相電流偏置
    isen_app_ver = 0x46
    isen_boot_ver = 0x47
    osen_app_ver = 0x48
    osen_boot_ver = 0x49
    Xin_raw_d = 0x52
    Xout_raw_d = 0x53


#: RID -> (name, access, type, range)
#: 只列出韌體確實有實作的暫存器。手冊表裡另外那 14 個
#: （見 Reg 底下的「未實作」區塊）在 sub_ver 52 上一律回 0，
#: 留在表裡只會讓 read_all_params() 和 UI 多出一堆假的 0。
REG_INFO: Dict[int, Tuple[str, str, str, str]] = {
    0x00: ("Undervoltage protection", "RW", "float", "(10.0, max]"),      # 電壓低於此值拒絕運轉
    0x01: ("Torque constant KT", "RW", "float", "[0.0, max]"),            # 扭矩係數，建議設 0 讓驅動器用辨識值
    0x02: ("Over-temperature protection", "RW", "float", "[80.0, 200)"),  # 過溫保護，建議低於100
    0x03: ("Over-current protection (pu)", "RW", "float", "(0.0, 1.0)"),  # 過流保護，最大電流幾％
    0x04: ("Acceleration", "RW", "float", "(0.0, max)"),                  # 位置模式加速度
    0x05: ("Deceleration", "RW", "float", "[-max, 0.0)"),                 # 位置模式減速度，必須為負值 
    0x06: ("Max speed (rotor side)", "RW", "float", "(0.0, max]"),        # 速度模式限速
    0x07: ("Master ID (feedback)", "RW", "uint32", "[0, 0x7FF] never 0"), # 回授用ID 
    0x08: ("CAN ID (command)", "RW", "uint32", "[0, 0x7FF] keep < 0x10"), # 命令用ID
    0x09: ("CAN timeout (x50us)", "RW", "uint32", "[0, 2^32-1]"),         # 通訊逾時
    0x0A: ("Control mode", "RW", "uint32", "[0, 7]"),                     # 控制模式
    0x0B: ("Viscous friction coeff.", "RO", "float", "/"),                # 電機粘滯係數，出廠辨識
    0x0C: ("Rotor inertia", "RO", "float", "/"),                          # 電機轉動慣量，轉子側
    0x0D: ("Hardware version", "RO", "uint32", "/"),                      # 硬體版本
    0x0E: ("Firmware version", "RO", "uint32", "/"),                      # 軟體版本
    0x0F: ("Serial number", "RO", "uint32", "/"),                         # 序列號
    0x10: ("Pole pairs", "RO", "uint32", "/"),                            # 轉子極對數，切勿修改
    0x11: ("Phase resistance", "RO", "float", "/"),                       # 相電阻
    0x12: ("Phase inductance", "RO", "float", "/"),                       # 相電感
    0x13: ("Flux linkage", "RO", "float", "/"),                           # 磁鏈
    0x14: ("Gear ratio", "RO", "float", "/"),                             # 減速比，切勿修改
    0x15: ("PMAX position mapping", "RW", "float", "(0.0, max]"),         # 位置映射範圍，定點換算的分母
    0x16: ("VMAX velocity mapping", "RW", "float", "(0.0, max]"),         # 速度映射範圍，定點換算的分母
    0x17: ("TMAX torque mapping", "RW", "float", "(0.0, max]"),           # 扭矩映射範圍，定點換算的分母
    0x18: ("Current loop bandwidth", "RW", "float", "[100.0, 1e4]"),      # 電流環控制帶寬
    0x19: ("Velocity loop Kp", "RW", "float", "[0.0, max]"),              # 速度環 Kp
    0x1A: ("Velocity loop Ki", "RW", "float", "[0.0, max]"),              # 速度環 Ki
    0x1B: ("Position loop Kp", "RW", "float", "[0.0, max]"),              # 位置環 Kp
    0x1C: ("Position loop Ki", "RW", "float", "[0.0, max]"),              # 位置環 Ki
    0x1D: ("Overvoltage protection", "RW", "float", "TBD"),               # 過壓保護
    0x1E: ("Gear torque efficiency", "RW", "float", "(0.0, 1.0]"),        # 減速比 扭矩效率
    0x1F: ("Velocity loop damping", "RW", "float", "[1.0, 30.0]"),        # 速度環阻尼係數
    0x20: ("Velocity filter bandwidth", "RW", "float", "(0.0, 500.0)"),   # 速度環濾波帶寬
    0x21: ("Current loop boost coeff.", "RW", "float", "[100.0, 1e4]"),   # 電流環增益係數
    0x22: ("Velocity loop boost coeff.", "RW", "float", "(0.0, 1e4]"),    # 速度環增益係數
    0x23: ("CAN baud rate code", "RW", "uint32", "[0, 4]"),               # CAN 波特率代碼，範圍 0~4
    0x24: ("Firmware sub-version", "RO", "uint32", "/"),                  # 軟體子版本號
    0x36: ("Output shaft angle offset", "RO", "float", "/"),              # 輸出軸角度偏移
    0x37: ("Direction", "RO", "float", "/"),                              # 方向
    0x38: ("Motor-side angle offset", "RO", "float", "/"),                # 電機側角度偏移
    0x50: ("Motor-side position", "RO", "float", "/"),                    # 電機側當前位置
    0x51: ("Output shaft position", "RO", "float", "/"),                  # 輸出軸位置
}

#: ERR field of the feedback frame
#: 0x0/0x1 是正常狀態，0x8 以上都是故障
ERROR_TEXT = {
    0x0: "Disabled",
    0x1: "Enabled (OK)",
    0x2: "Motor-side encoder not recognized",
    0x3: "Output-shaft encoder not recognized",
    0x5: "Encoder read error",
    0x7: "Encoder read error",
    0x8: "Overvoltage",
    0x9: "Undervoltage",
    0xA: "Overcurrent",
    0xB: "MOS over-temperature",
    0xC: "Coil over-temperature",
    0xD: "Communication loss",
    0xE: "Overload",
}

#: can_br register code -> actual baud rate.
#: 暫存器範圍限制在 [0,4]，也就是最高 1 Mbps。手冊說明 >1M 會切成 CAN FD，
#: 那時 USB2CAN(非 FD) 收不到反饋幀，而且驅動器會持續報錯。
CAN_BAUD = {0: 125_000, 1: 200_000, 2: 250_000, 3: 500_000, 4: 1_000_000}


def _reg_is_uint(rid: int) -> bool:
    info = REG_INFO.get(int(rid))
    return bool(info and info[2] == "uint32")


# --------------------------------------------------------------------------
# Fixed-point mapping
# --------------------------------------------------------------------------
def float_to_uint(x: float, x_min: float, x_max: float, bits: int) -> int:
    """Linearly map a float into an unsigned integer of `bits` width."""
    span = x_max - x_min
    if span <= 0:
        return 0
    x = max(x_min, min(x_max, float(x)))
    return int((x - x_min) * ((1 << bits) - 1) / span)


def uint_to_float(x: int, x_min: float, x_max: float, bits: int) -> float:
    """Inverse of float_to_uint()."""
    span = x_max - x_min
    return float(x) * span / ((1 << bits) - 1) + x_min


# --------------------------------------------------------------------------
# Data structures
# --------------------------------------------------------------------------
@dataclass
class MotorFeedback:
    """One feedback frame. Position, velocity and torque are output-shaft units."""
    position: float = 0.0      # rad
    velocity: float = 0.0      # rad/s
    torque: float = 0.0        # N*m，由電流推算而非量測，含齒輪效率假設
    t_mos: int = 0             # driver MOS temperature, C
    t_rotor: int = 0           # coil temperature, C
    error: int = 0             # ERR field
    timestamp: float = 0.0
    valid: bool = False
    kt_output: float = 0.0     # 建立這筆回授時馬達的 Kt，供 current 反推用

    @property
    def error_text(self) -> str:
        return ERROR_TEXT.get(self.error, f"Unknown 0x{self.error:X}")

    @property
    def enabled(self) -> bool:
        return self.error == 0x1

    @property
    def position_deg(self) -> float:
        return math.degrees(self.position)

    @property
    def current(self) -> Optional[float]:
        """Estimated q-axis phase current in amps, derived from the torque field.

        驅動器沒有在 CAN 上提供電流，但回報的扭矩本來就是
        「量測電流 x Kt x 減速比 x GREF」算出來的，除回去即可還原。

        這個值比扭矩少一層齒輪效率假設（GREF），但仍有三個限制：
        1. 假設驅動器內部用 Kt = 1.5 x 極對數 x 磁鏈，未經實測驗證
        2. 這是 q 軸電流，高速弱磁時實際相電流會更大
        3. 與扭矩共用同一筆 12-bit 資料，不提供額外資訊
        """
        return None if not self.kt_output else self.torque / self.kt_output


@dataclass
class DamiaoMotor:
    """One motor on the bus."""
    slave_id: int                       # CAN ID，送命令用
    master_id: int                      # Master ID，收反饋用
    name: str = ""
    # 預設值是 DM-J10010-2EC 的實測值；sync_limits() 會改成馬達回報的值
    pmax: float = 12.5
    vmax: float = 20.0
    tmax: float = 200.0
    ibase: float = 0.0                  # phase current base (A), PVT pu denominator
    gear_ratio: float = 0.0
    flux: float = 0.0                   # 磁鏈 Wb，由 sync_limits 讀入
    pole_pairs: int = 0                 # 極對數
    gref: float = 1.0                   # 齒輪力矩效率
    rs: float = 0.0                     # 相電阻 Ω，估算銅損用，由 sync_limits 讀入
    limits_synced: bool = False         # PMAX/VMAX/TMAX 讀到了才能送 MIT
    # 驅動器內部位置 = 回授位置 + turn_offset（2×PMAX 的整數倍）。check_position() 讀暫存器
    # 定出起點，之後每幀回授跳過 ±PMAX 就加減一次。None 代表還沒對過。
    turn_offset: Optional[float] = None
    # turn_offset 為 0（內部位置在 ±PMAX 內）才能送 Kp > 0 的 MIT
    position_ok: bool = False
    feedback: MotorFeedback = field(default_factory=MotorFeedback)

    def __post_init__(self):
        if not self.name:
            self.name = f"Motor_0x{self.slave_id:02X}"

    @property
    def internal_position(self) -> Optional[float]:
        """The driver's own (unfolded) position, rad. None until check_position()."""
        if self.turn_offset is None or not self.feedback.valid:
            return None
        return self.feedback.position + self.turn_offset

    @property
    def kt_output(self) -> float:
        """Torque constant referred to the output shaft, N*m/A.

        Kt = 1.5 x 極對數 x 磁鏈 x 減速比 x GREF
        讀不到必要參數時回 0，代表無法換算。
        """
        if not (self.flux and self.pole_pairs and self.gear_ratio):
            return 0.0
        return 1.5 * self.pole_pairs * self.flux * self.gear_ratio * self.gref


def find_ports() -> List[str]:
    """List candidate USB2CAN serial ports.

    只認 ttyACM/ttyUSB，主機板內建的 ttyS* 全部忽略，
    否則自動偵測會抓到一堆不存在的假序列埠。
    """
    ports = list(list_ports.comports())
    acm = [p.device for p in ports if "ttyACM" in p.device or "COM" in p.device.upper()]
    usb = [p.device for p in ports if "ttyUSB" in p.device]
    return acm + usb


# --------------------------------------------------------------------------
# Main class
# --------------------------------------------------------------------------
class DamiaoBus:
    """One CAN bus, i.e. one USB2CAN module.

    背景執行緒持續解析反饋幀，所以 feedback() 隨時可讀；
    read_param() 以輪詢等待回應，不會擋住收包。
    """

    # 送出幀樣板：[13][14] 放 CAN ID（小端），[21:29] 放 8 byte 資料
    _TX_TEMPLATE = bytes([
        0x55, 0xAA, 0x1E, 0x03, 0x01, 0x00, 0x00, 0x00,
        0x0A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    ])

    def __init__(self, port: Optional[str] = None, baudrate: int = BAUDRATE):
        self.port = port
        self.baudrate = baudrate
        self._ser: Optional[serial.Serial] = None
        self._lock = threading.RLock()
        self._tx_lock = threading.Lock()
        self._motors: Dict[int, DamiaoMotor] = {}      # slave_id -> motor
        self._by_master: Dict[int, DamiaoMotor] = {}   # master_id -> motor
        self._params: Dict[Tuple[int, int], float] = {}
        self._param_event = threading.Event()
        # 一次只處理一筆暫存器請求（避免回覆對不上時更難判斷）
        self._param_lock = threading.RLock()
        # 正在等的暫存器回覆；收到別的回覆代表轉接器把舊幀卡住了（見 _handle_param）
        self._waiting_key: Optional[Tuple[int, int]] = None
        self.stale_replies = 0
        self._rx_thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._periodic: Optional[_PeriodicSender] = None
        self._scan_hits: Dict[int, int] = {}
        self._scanning = False
        self.on_feedback: Optional[Callable[[DamiaoMotor], None]] = None
        self.rx_count = 0
        self.tx_count = 0

    # ---------------- Connection ----------------
    def open(self, port: Optional[str] = None) -> str:
        """Open the serial port and start the receive thread.

        Returns the port actually used.
        """
        if self.is_open:
            return self.port or ""
        port = port or self.port
        if not port:
            found = find_ports()
            if not found:
                raise DamiaoError(
                    "No USB2CAN found. Check that it is plugged in, and that "
                    "DMTool is not holding the serial port.")
            port = found[0]
        try:
            # 獨佔：Linux 允許兩個程式同時開同一個序列埠，兩邊會把收到的幀分走，
            # 讀取失敗、回覆對不上，而且兩個程式都能控制同一顆馬達
            self._ser = serial.Serial(port, self.baudrate, timeout=0.02, exclusive=True)
        except serial.SerialException as exc:
            raise DamiaoError(
                f"Failed to open {port}: {exc}. Is another program (a second UI window "
                f"or a script) using it? Check with: fuser -v {port}") from exc
        self.port = port
        self.stale_replies = 0
        self._stop.clear()
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()
        return port

    def _disable_all_quietly(self) -> None:
        if self._ser and self._ser.is_open:
            for motor in list(self._motors.values()):
                try:
                    self.disable(motor)
                except Exception:
                    pass

    def close(self) -> None:
        """Disable every motor, stop periodic sending, close the port."""
        # 關閉前一定要失能，否則馬達會用最後一筆命令繼續跑。
        # 先失能再停定時發送：停止時就算出錯，馬達也已經失能（失能後 MIT 命令不會執行）。
        self._disable_all_quietly()
        try:
            self.stop_periodic()
        except Exception:
            pass
        self._disable_all_quietly()
        # 等失能的回覆都收進來再停止讀取：回覆若在關閉後才到，會卡在 DM USB2CAN 裡，
        # 之後每收到一幀新的才推出一幀舊的，下次連線所有回覆都會晚幾幀（2026-10-15 實測）
        time.sleep(0.1)
        self._stop.set()
        if self._rx_thread and self._rx_thread.is_alive():
            self._rx_thread.join(timeout=1.0)
        if self._ser:
            try:
                self._ser.close()
            except Exception:
                pass
        self._ser = None

    @property
    def is_open(self) -> bool:
        return bool(self._ser and self._ser.is_open)

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, *exc):
        self.close()

    # ---------------- Motor management ----------------
    def add_motor(self, slave_id: int, master_id: Optional[int] = None,
                  name: str = "") -> DamiaoMotor:
        """Register a motor. master_id defaults to slave_id + 0x10."""
        if master_id is None:
            master_id = slave_id + 0x10
        motor = DamiaoMotor(slave_id=slave_id, master_id=master_id, name=name)
        with self._lock:
            self._motors[slave_id] = motor
            if master_id:
                self._by_master[master_id] = motor
        return motor

    def remove_motor(self, motor: DamiaoMotor) -> None:
        with self._lock:
            self._motors.pop(motor.slave_id, None)
            self._by_master.pop(motor.master_id, None)

    @property
    def motors(self) -> List[DamiaoMotor]:
        with self._lock:
            return list(self._motors.values())

    # ---------------- Low-level transport ----------------
    def _send(self, can_id: int, data: bytes) -> None:
        if not self.is_open:
            raise DamiaoError("Serial port is not open")
        if len(data) != 8:
            raise ValueError("CAN payload must be exactly 8 bytes")
        frame = bytearray(self._TX_TEMPLATE)
        frame[13] = can_id & 0xFF
        frame[14] = (can_id >> 8) & 0xFF
        frame[21:29] = data
        with self._tx_lock:
            self._ser.write(bytes(frame))
            self.tx_count += 1

    def _rx_loop(self) -> None:
        buf = b""
        while not self._stop.is_set():
            try:
                # 先阻塞等 1 byte，再把已到達的一次收完。
                # 用 read(256) 會等到湊滿 256 bytes 或逾時才返回，
                # 由於一幀只有十幾 bytes 永遠湊不滿，等於每次都等滿逾時，
                # 讓回授看起來只有 1/timeout 的更新率（實際上幀早就到了）。
                chunk = self._ser.read(1)
                if chunk:
                    waiting = self._ser.in_waiting
                    if waiting:
                        chunk += self._ser.read(waiting)
            except Exception:
                break
            if not chunk:
                continue
            buf += chunk
            buf = self._consume(buf)
            # 防止殘料無限累積（例如收到不成幀的雜訊）
            if len(buf) > 4096:
                buf = buf[-_RX_LEN:]

    def _consume(self, buf: bytes) -> bytes:
        """Extract complete frames, return the leftover bytes."""
        i = 0
        while i + _RX_LEN <= len(buf):
            if buf[i] == 0xAA and buf[i + _RX_LEN - 1] == 0x55:
                self._handle(buf[i:i + _RX_LEN])
                i += _RX_LEN
            else:
                i += 1
        return buf[i:]

    def _handle(self, frame: bytes) -> None:
        self.rx_count += 1
        cmd = frame[1]
        can_id = int.from_bytes(frame[3:7], "little")
        data = frame[7:15]
        if cmd != 0x11:
            return
        # 讀/寫參數的回應：data[2] 是 0x33/0x55，data[0..1] 是馬達的 CAN ID。
        # 反饋幀的 data[2] 是位置低位元組，約 1/128 的機率也是 0x33/0x55，
        # 所以還要 data[0..1] 對得上一顆已登錄的馬達（掃描時馬達還沒登錄，例外）。
        # 反饋幀的 data[0..1] 是「ID|狀態」和位置高位元組，幾乎不會剛好對上。
        slave = data[0] | (data[1] << 8)
        if data[2] in (0x33, 0x55) and (self._scanning or slave in self._motors):
            self._handle_param(can_id, data)
        else:
            self._handle_feedback(can_id, data)

    def _handle_param(self, can_id: int, data: bytes) -> None:
        slave = data[0] | (data[1] << 8)
        rid = data[3]
        raw = bytes(data[4:8])
        value = (struct.unpack("<I", raw)[0] if _reg_is_uint(rid)
                 else struct.unpack("<f", raw)[0])
        with self._lock:
            self._params[(slave, rid)] = value
            if (self._waiting_key is not None and (slave, rid) != self._waiting_key
                    and not self._scanning):
                self.stale_replies += 1     # 不是正在等的那筆：轉接器裡有卡住的舊幀
            # 掃描時順便記下回應幀的 ID，那就是該馬達真正的 Master ID
            if self._scanning:
                self._scan_hits[slave] = can_id
        self._param_event.set()

    def _handle_feedback(self, can_id: int, data: bytes) -> None:
        with self._lock:
            motor = self._by_master.get(can_id)
            if motor is None and can_id == 0:
                # Master ID 設成 0 時回應幀 ID 也是 0，
                # 只能從 data[0] 低 4 bit 取得發送者，因此 CAN ID 必須 <= 0x0F。
                # 其他沒登錄的 ID（輪子、夾爪等同一條匯流排上的裝置）不能拿來猜，直接忽略。
                motor = self._motors.get(data[0] & 0x0F)
            if motor is None:
                return
            q = (data[1] << 8) | data[2]           # 位置 16 bit
            dq = (data[3] << 4) | (data[4] >> 4)   # 速度 12 bit
            tau = ((data[4] & 0x0F) << 8) | data[5]  # 扭矩 12 bit
            # 回授位置被壓在 ±PMAX 內，驅動器內部的位置卻會一直累積。相鄰兩幀跳超過
            # PMAX 就是越過了邊界，跟著加減 2×PMAX，電腦端就一直知道內部位置。
            # 前提是兩幀之間轉不到 PMAX（12.5 rad），以 200 Hz 或 UI 閒置時 5 Hz 輪詢都成立。
            new_pos = uint_to_float(q, -motor.pmax, motor.pmax, 16)
            if motor.turn_offset is not None and motor.feedback.valid:
                jump = new_pos - motor.feedback.position
                if jump < -motor.pmax:          # 往正方向越過 +PMAX
                    motor.turn_offset += 2 * motor.pmax
                elif jump > motor.pmax:         # 往負方向越過 -PMAX
                    motor.turn_offset -= 2 * motor.pmax
            motor.position_ok = (motor.turn_offset is not None
                                 and abs(motor.turn_offset) < 1e-6)
            motor.feedback = MotorFeedback(
                position=uint_to_float(q, -motor.pmax, motor.pmax, 16),
                velocity=uint_to_float(dq, -motor.vmax, motor.vmax, 12),
                torque=uint_to_float(tau, -motor.tmax, motor.tmax, 12),
                t_mos=data[6],
                t_rotor=data[7],
                error=(data[0] >> 4) & 0x0F,
                timestamp=time.time(),
                valid=True,
                kt_output=motor.kt_output,
            )
        if self.on_feedback:
            try:
                self.on_feedback(motor)
            except Exception:
                pass

    # ---------------- Parameter access ----------------
    def read_param(self, motor: DamiaoMotor, rid: int,
                   timeout: float = 0.3) -> Optional[float]:
        """Read one register. Returns None on timeout."""
        with self._param_lock:
            try:
                return self._read_param(motor, rid, timeout)
            finally:
                with self._lock:
                    self._waiting_key = None

    def _read_param(self, motor: DamiaoMotor, rid: int, timeout: float) -> Optional[float]:
        rid = int(rid)
        key = (motor.slave_id, rid)
        with self._lock:
            self._params.pop(key, None)
            self._waiting_key = key
        self._send(_BROADCAST, bytes([
            motor.slave_id & 0xFF, (motor.slave_id >> 8) & 0xFF,
            0x33, rid, 0, 0, 0, 0]))
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self._lock:
                if key in self._params:
                    return self._params[key]
            self._param_event.wait(0.005)
            self._param_event.clear()
        return None

    def write_param(self, motor: DamiaoMotor, rid: int, value: float,
                    timeout: float = 0.3) -> bool:
        """Write one register and verify by reading it back.

        寫參數前應先失能，驅動器可能會軟重啟。
        寫入只進 RAM，要永久保存必須再呼叫 save_params()。
        """
        with self._param_lock:
            try:
                return self._write_param(motor, rid, value, timeout)
            finally:
                with self._lock:
                    self._waiting_key = None

    def _write_param(self, motor: DamiaoMotor, rid: int, value: float, timeout: float) -> bool:
        rid = int(rid)
        info = REG_INFO.get(rid)
        if info and info[1] == "RO":
            raise DamiaoError(f"Register 0x{rid:02X} ({info[0]}) is read-only")
        raw = (struct.pack("<I", int(value)) if _reg_is_uint(rid)
               else struct.pack("<f", float(value)))
        key = (motor.slave_id, rid)
        with self._lock:
            self._params.pop(key, None)
            self._waiting_key = key
        self._send(_BROADCAST, bytes([
            motor.slave_id & 0xFF, (motor.slave_id >> 8) & 0xFF,
            0x55, rid]) + raw)
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self._lock:
                got = self._params.get(key)
            if got is not None:
                if _reg_is_uint(rid):
                    return int(got) == int(value)
                # float32 精度有限，例如 0.8 會存成 0.800000011920929
                return abs(got - float(value)) < max(1e-3, abs(value) * 1e-3)
            self._param_event.wait(0.005)
            self._param_event.clear()
        return False

    def read_all_params(self, motor: DamiaoMotor,
                        timeout: float = 0.15) -> Dict[int, Optional[float]]:
        """Read every register listed in REG_INFO."""
        out: Dict[int, Optional[float]] = {}
        for rid in sorted(REG_INFO):
            out[rid] = self.read_param(motor, rid, timeout=timeout)
        return out

    def save_params(self, motor: DamiaoMotor) -> None:
        """Persist the current parameters to flash. Disables the motor first."""
        self.disable(motor)
        time.sleep(0.02)
        self._send(_BROADCAST, bytes([
            motor.slave_id & 0xFF, (motor.slave_id >> 8) & 0xFF,
            0xAA, 0, 0, 0, 0, 0]))
        time.sleep(0.05)

    def request_status(self, motor: DamiaoMotor) -> None:
        """Ask for one feedback frame without waiting. 不下控制命令，馬達不會動。"""
        self._send(_BROADCAST, bytes([
            motor.slave_id & 0xFF, (motor.slave_id >> 8) & 0xFF,
            0xCC, 0, 0, 0, 0, 0]))

    def refresh_status(self, motor: DamiaoMotor,
                       timeout: float = 0.15) -> MotorFeedback:
        """Request one feedback frame. 不下控制命令，馬達不會動。

        會等到真的收到新的一幀才回傳；固定 sleep 太短會拿到上一筆舊資料，
        第一次呼叫時甚至會拿到 valid=False 的空白值。
        """
        before = self.feedback(motor).timestamp
        self.request_status(motor)
        deadline = time.time() + timeout
        while time.time() < deadline:
            fb = self.feedback(motor)
            if fb.valid and fb.timestamp > before:
                return fb
            time.sleep(0.002)
        return self.feedback(motor)

    def check_position(self, motor: DamiaoMotor) -> Tuple[bool, Optional[float], Optional[float]]:
        """Is the driver's internal position inside ±PMAX and equal to the fed-back one?

        回授位置是內部位置壓進 ±PMAX 的結果，但 MIT 的位置誤差是用內部位置算的
        （2026-10-15 實測：內部 +14.95、回授 -10.06 時送 Kp 30，指令約 -750 N·m，
        3 A 電源被拉垮、驅動器重開機）。內部位置超出 ±PMAX 時，照回授填的目標
        位置會差 2×PMAX 的整數倍。重新上電後位置從單圈絕對值重算，就會恢復。

        讀到的內部位置也設定 motor.turn_offset 的起點，之後由回授追蹤圈數，
        轉回範圍內時 position_ok 會自動恢復。

        Returns (ok, internal position, fed-back position) and updates motor.position_ok.
        """
        p_m = None
        for _ in range(3):              # 剛失能、剛設零點時驅動器偶爾不回應，重試
            p_m = self.read_param(motor, Reg.p_m)
            if p_m is not None:
                break
            time.sleep(0.1)
        fb = self.refresh_status(motor)
        ok = False
        with self._lock:
            if p_m is not None and fb.valid:
                period = 2 * motor.pmax
                k = round((p_m - fb.position) / period)
                if abs(p_m - fb.position - k * period) < 0.05:
                    motor.turn_offset = k * period
                    ok = k == 0
                else:                               # 對不上：不知道差幾圈
                    motor.turn_offset = None
            else:
                motor.turn_offset = None
            motor.position_ok = ok
        return ok, p_m, (fb.position if fb.valid else None)

    def _read_retry(self, motor: DamiaoMotor, rid: int, tries: int = 3) -> Optional[float]:
        for _ in range(tries):
            value = self.read_param(motor, rid)
            if value is not None:
                return value
            time.sleep(0.05)
        return None

    def sync_limits(self, motor: DamiaoMotor) -> Tuple[float, float, float]:
        """Read PMAX/VMAX/TMAX/IBase/gear ratio from the motor and apply them.

        映射範圍錯了的話位置、速度、扭矩換算全部會有比例誤差，
        所以連上馬達後應該先呼叫這個，不要相信函式庫內建的預設值。
        """
        pmax, vmax, tmax = (self._read_retry(motor, r) for r in (Reg.PMAX, Reg.VMAX, Reg.TMAX))
        ibase = self.read_param(motor, Reg.IBase)
        gr = self.read_param(motor, Reg.Gr)
        flux = self.read_param(motor, Reg.Flux)
        npp = self.read_param(motor, Reg.NPP)
        gref = self.read_param(motor, Reg.GREF)
        rs = self.read_param(motor, Reg.Rs)
        with self._lock:
            if pmax:
                motor.pmax = float(pmax)
            if vmax:
                motor.vmax = float(vmax)
            if tmax:
                motor.tmax = float(tmax)
            if ibase:
                motor.ibase = float(ibase)
            if gr:
                motor.gear_ratio = float(gr)
            if flux:
                motor.flux = float(flux)
            if npp:
                motor.pole_pairs = int(npp)
            if gref:
                motor.gref = float(gref)
            if rs:
                motor.rs = float(rs)
            motor.limits_synced = bool(pmax and vmax and tmax)
        self.check_position(motor)
        return motor.pmax, motor.vmax, motor.tmax

    # ---------------- ID and baud rate ----------------
    def scan(self, id_range=range(1, 0x41), settle: float = 0.35) -> Dict[int, int]:
        """Scan the bus. Returns {CAN ID: Master ID}.

        Master ID 是從回應幀的 ID 欄位讀出來的，不是用 +0x10 推測，
        所以就算有人改過設定也掃得出真實值。
        """
        with self._param_lock:
            return self._scan(id_range, settle)

    def _scan(self, id_range, settle: float) -> Dict[int, int]:
        with self._lock:
            self._scan_hits = {}
            self._scanning = True
        try:
            for cid in id_range:
                self._send(_BROADCAST, bytes([
                    cid & 0xFF, (cid >> 8) & 0xFF, 0x33, int(Reg.ESC_ID), 0, 0, 0, 0]))
                time.sleep(0.005)
            time.sleep(settle)
        finally:
            with self._lock:
                self._scanning = False
                hits = dict(self._scan_hits)
        return dict(sorted(hits.items()))

    def get_can_id(self, motor: DamiaoMotor) -> Optional[int]:
        v = self.read_param(motor, Reg.ESC_ID)
        return None if v is None else int(v)

    def set_can_id(self, motor: DamiaoMotor, can_id: int, save: bool = False) -> bool:
        """Change the CAN ID. 建議設 <0x10，避免與錯誤碼 8~E 衝突。"""
        if not 0 <= can_id <= 0x7FF:
            raise ValueError("CAN ID must be within [0, 0x7FF]")
        ok = self.write_param(motor, Reg.ESC_ID, can_id)
        if not ok:
            # The motor answers the write from its new ID, so the read-back above never matches:
            # ask the new ID instead (seen on a DM-J4310, sub_ver 53, 2026-11-19).
            probe = DamiaoMotor(slave_id=can_id, master_id=motor.master_id)
            ok = self.read_param(probe, Reg.ESC_ID) == can_id
        if ok:
            with self._lock:
                self._motors.pop(motor.slave_id, None)
                motor.slave_id = can_id
                self._motors[can_id] = motor
            if save:
                self.save_params(motor)
        return ok

    def get_master_id(self, motor: DamiaoMotor) -> Optional[int]:
        v = self.read_param(motor, Reg.MST_ID)
        return None if v is None else int(v)

    def set_master_id(self, motor: DamiaoMotor, master_id: int,
                      save: bool = False) -> bool:
        """Change the Master ID. 官方明確要求不可為 0x00。"""
        if master_id == 0:
            raise ValueError(
                "Master ID must not be 0x00 (feedback from multiple motors "
                "becomes indistinguishable)")
        if not 0 <= master_id <= 0x7FF:
            raise ValueError("Master ID must be within [0, 0x7FF]")
        ok = self.write_param(motor, Reg.MST_ID, master_id)
        if ok:
            if save:
                self.save_params(motor)
            with self._lock:
                self._by_master.pop(motor.master_id, None)
                motor.master_id = master_id
                self._by_master[master_id] = motor
        return ok

    def get_can_baudrate(self, motor: DamiaoMotor) -> Optional[int]:
        """Return the actual baud rate in bps, or None if unreadable."""
        code = self.read_param(motor, Reg.can_br)
        return None if code is None else CAN_BAUD.get(int(code))

    def set_can_baudrate(self, motor: DamiaoMotor, baudrate: int,
                         save: bool = True) -> bool:
        """Change the CAN baud rate.

        改完馬達會用新波特率通訊，模組那邊也要跟著改，否則直接失聯。
        暫存器只接受代碼 0~4（125K~1M）；超過 1M 會切成 CAN FD，
        非 FD 版的 USB2CAN 就收不到反饋幀了。
        """
        code = next((c for c, b in CAN_BAUD.items() if b == baudrate), None)
        if code is None:
            raise ValueError(
                f"Unsupported baud rate {baudrate}; choose from "
                f"{sorted(CAN_BAUD.values())}")
        ok = self.write_param(motor, Reg.can_br, code)
        if ok and save:
            self.save_params(motor)
        return ok

    # ---------------- Enable / zero ----------------
    def _cmd(self, motor: DamiaoMotor, code: int) -> None:
        # 特殊命令的格式固定是 7 個 0xFF 加上命令碼
        self._send(motor.slave_id, bytes([0xFF] * 7 + [code]))

    def _disable_quietly(self, motor: DamiaoMotor) -> None:
        try:
            self.disable(motor)
        except Exception:
            pass

    def enable(self, motor: DamiaoMotor) -> None:
        """Enable the motor. 建議上電後隔幾秒再使能。"""
        self._cmd(motor, 0xFC)
        time.sleep(0.05)

    def disable(self, motor: DamiaoMotor) -> None:
        """Disable the motor."""
        self._cmd(motor, 0xFD)
        time.sleep(0.01)

    def set_zero(self, motor: DamiaoMotor) -> None:
        """Set the current position as zero. 要永久保存需再 save_params()。"""
        self._cmd(motor, 0xFE)
        time.sleep(0.05)

    def clear_faults(self, motor: DamiaoMotor) -> bool:
        """Clear a latched fault (over-temperature, over-current, ...).

        手冊「Clear Faults」章節：酬載為 7 個 0xFF 加 0xFB。

        溫度還沒降下來就清除的話會立刻再跳，所以先確認 t_rotor / t_mos
        已經低於 OT_Value 才有意義。回傳清除後是否已無故障。
        """
        self._cmd(motor, 0xFB)
        time.sleep(0.1)
        fb = self.refresh_status(motor)
        return fb.error in (0x0, 0x1)

    def enable_all(self) -> None:
        for m in self.motors:
            self.enable(m)

    def disable_all(self) -> None:
        for m in self.motors:
            self.disable(m)

    # ---------------- Control modes ----------------
    def get_control_mode(self, motor: DamiaoMotor) -> Optional[ControlMode]:
        v = self.read_param(motor, Reg.CTRL_MODE)
        if v is None:
            return None
        try:
            return ControlMode(int(v))
        except ValueError:
            return None

    def set_control_mode(self, motor: DamiaoMotor, mode: ControlMode,
                         save: bool = False) -> bool:
        """Switch control mode. 回傳 False 代表韌體不支援該模式。"""
        ok = self.write_param(motor, Reg.CTRL_MODE, int(mode))
        if ok and save:
            self.save_params(motor)
        return ok

    def probe_modes(self, motor: DamiaoMotor) -> Dict[ControlMode, bool]:
        """Probe which control modes the firmware accepts.

        原理是寫入再讀回，不支援的模式寫不進去。測完會還原原本的模式。
        """
        original = self.get_control_mode(motor)
        result: Dict[ControlMode, bool] = {}
        self.disable(motor)
        for mode in ControlMode:
            result[mode] = self.set_control_mode(motor, mode)
            time.sleep(0.05)
        if original is not None:
            self.set_control_mode(motor, original)
        return result

    def control_mit(self, motor: DamiaoMotor, kp: float, kd: float,
                    q: float, dq: float = 0.0, tau: float = 0.0) -> None:
        """MIT impedance control.

        T_ref = kp*(q - theta) + kd*(dq - omega) + tau

        kp: [0, 500] N*m/rad, kd: [0, 5] N*m*s/rad

        位置控制時 kd 不可為 0，否則系統沒有阻尼會震盪甚至失控。
        力矩等於 kp 乘上位置誤差，階躍給太大會瞬間拉滿電流。
        """
        if not motor.limits_synced:
            # 已使能的馬達可能還在執行上一筆命令，先失能再報錯
            self._disable_quietly(motor)
            raise LimitsNotSynced(
                "PMAX/VMAX/TMAX not read from the motor yet (sync_limits); "
                "MIT values are scaled by them. Motor disabled")
        if kp > 0 and not motor.position_ok:
            self._disable_quietly(motor)
            where = ("not checked yet (call check_position)" if motor.turn_offset is None
                     else f"{motor.internal_position:+.3f} rad, outside ±{motor.pmax:g}")
            raise PositionUnsafe(
                f"Kp > 0 refused and motor disabled: the driver's internal position is "
                f"{where}. Rotate back into range with Kp = 0, or power-cycle the motor")
        q_u = float_to_uint(q, -motor.pmax, motor.pmax, 16)
        dq_u = float_to_uint(dq, -motor.vmax, motor.vmax, 12)
        kp_u = float_to_uint(kp, 0, 500, 12)
        kd_u = float_to_uint(kd, 0, 5, 12)
        tau_u = float_to_uint(tau, -motor.tmax, motor.tmax, 12)
        # 五個參數壓進 8 byte：位置 16、速度 12、Kp 12、Kd 12、力矩 12
        self._send(motor.slave_id, bytes([
            (q_u >> 8) & 0xFF,
            q_u & 0xFF,
            (dq_u >> 4) & 0xFF,
            ((dq_u & 0x0F) << 4) | ((kp_u >> 8) & 0x0F),
            kp_u & 0xFF,
            (kd_u >> 4) & 0xFF,
            ((kd_u & 0x0F) << 4) | ((tau_u >> 8) & 0x0F),
            tau_u & 0xFF,
        ]))

    def control_pos_vel(self, motor: DamiaoMotor, position: float,
                        velocity: float) -> None:
        """Position-velocity mode.

        驅動器自己做梯形加減速，velocity 是過程中的最高速度而非目標速度。
        """
        self._send(0x100 + motor.slave_id,
                   struct.pack("<ff", float(position), float(velocity)))

    def control_vel(self, motor: DamiaoMotor, velocity: float) -> None:
        """Velocity mode, constant speed in rad/s."""
        self._send(0x200 + motor.slave_id,
                   struct.pack("<f", float(velocity)) + b"\x00\x00\x00\x00")

    def control_pos_force(self, motor: DamiaoMotor, position: float,
                          velocity_rpm: float, current_pu: float) -> None:
        """Force-position mix (PVT).

        position: rad
        velocity_rpm: rpm, sent as uint16
        current_pu: current limit as per-unit 0.0~1.0 (actual current / IBase)

        三個參數裡只有位置是目標，速度和電流都是上限。
        這是唯一能逐幀改變電流上限的模式，適合接觸式動作與小電源保護。

        注意：速度單位在官方文件裡有矛盾——DMTool 手冊範例寫 rpm，
        官方 SDK 的 docstring 卻寫 rad/s 放大 100 倍。這裡採用手冊的 rpm。
        若實測速度與命令差約 9.55 倍，就要改成 round(rad_per_s * 100)。
        """
        if not 0.0 <= current_pu <= 1.0:
            raise ValueError(
                "current_pu must be within 0.0~1.0 (per-unit, not percent)")
        vel_u = int(max(0, min(0xFFFF, round(velocity_rpm))))
        i_u = int(max(0, min(10000, round(current_pu * 10000))))
        self._send(0x300 + motor.slave_id,
                   struct.pack("<f", float(position))
                   + struct.pack("<HH", vel_u, i_u))

    def current_pu_to_amps(self, motor: DamiaoMotor, pu: float) -> Optional[float]:
        """Convert a PVT per-unit current into amps.

        分母是 motor.ibase。sync_limits() 會試著從 IBase 暫存器讀，
        但 sub_ver 52 韌體沒實作那個暫存器，讀到的 0 不會覆寫既有值。
        這種情況請照規格書手動指定峰值相電流，例如 DM-J10010-2EC::

            motor.ibase = 70.0        # 規格書的峰值電流
            bus.current_pu_to_amps(motor, 0.1)   # -> 7.0 A
        """
        return None if not motor.ibase else pu * motor.ibase

    # ---------------- Live feedback ----------------
    def feedback(self, motor: DamiaoMotor) -> MotorFeedback:
        """Most recent feedback, updated by the background thread."""
        with self._lock:
            return motor.feedback

    def read_live(self, motor: DamiaoMotor) -> Dict[str, Optional[float]]:
        """Read live quantities. Slow (register round-trips), never in a control loop.

        溫度取自反饋幀而非暫存器 0x3D/0x3E——sub_ver 52 的韌體沒有實作
        那兩個暫存器（實測回 0）。匯流排電壓 0x3C 同樣未實作，因此不提供，
        要監看電源是否被拉垮只能看電源供應器面板。
        """
        fb = self.refresh_status(motor)
        return {
            "t_mos": fb.t_mos if fb.valid else None,
            "t_coil": fb.t_rotor if fb.valid else None,
            "current": fb.current if fb.valid else None,
            "motor_pos": self.read_param(motor, Reg.p_m),
            "output_pos": self.read_param(motor, Reg.xout),
        }

    # ---------------- Limits ----------------
    def get_limits(self, motor: DamiaoMotor) -> Dict[str, Optional[float]]:
        """Read every protection and mapping limit."""
        return {
            "PMAX": self.read_param(motor, Reg.PMAX),
            "VMAX": self.read_param(motor, Reg.VMAX),
            "TMAX": self.read_param(motor, Reg.TMAX),
            "MAX_SPD": self.read_param(motor, Reg.MAX_SPD),
            "ACC": self.read_param(motor, Reg.ACC),
            "DEC": self.read_param(motor, Reg.DEC),
            "UV": self.read_param(motor, Reg.UV_Value),
            "OV": self.read_param(motor, Reg.OV_Value),
            "OT": self.read_param(motor, Reg.OT_Value),
            "OC": self.read_param(motor, Reg.OC_Value),
            "TIMEOUT": self.read_param(motor, Reg.TIMEOUT),
            "GREF": self.read_param(motor, Reg.GREF),
        }

    def set_limits(self, motor: DamiaoMotor, save: bool = False,
                   **kwargs) -> Dict[str, bool]:
        """Set limits. Keywords match the keys of get_limits().

        Example::

            bus.set_limits(m, OT=95, OC=0.5, TIMEOUT=2000)
        """
        mapping = {
            "PMAX": Reg.PMAX, "VMAX": Reg.VMAX, "TMAX": Reg.TMAX,
            "MAX_SPD": Reg.MAX_SPD, "ACC": Reg.ACC, "DEC": Reg.DEC,
            "UV": Reg.UV_Value, "OV": Reg.OV_Value, "OT": Reg.OT_Value,
            "OC": Reg.OC_Value, "TIMEOUT": Reg.TIMEOUT, "GREF": Reg.GREF,
        }
        result = {}
        for key, value in kwargs.items():
            if key not in mapping:
                raise KeyError(f"Unknown limit {key}; available: {sorted(mapping)}")
            result[key] = self.write_param(motor, mapping[key], value)
        if save and any(result.values()):
            self.save_params(motor)
        self.sync_limits(motor)
        return result

    # ---------------- Periodic sending ----------------
    def start_periodic(self, func: Callable[[], None], hz: float = 200.0) -> None:
        """Call func repeatedly at a fixed rate.

        MIT 這類串流模式必須持續發送，停了馬達會維持最後一筆命令，
        或在 CAN 逾時保護生效後失能。
        """
        self.stop_periodic()
        self._periodic = _PeriodicSender(func, hz)
        self._periodic.start()

    def stop_periodic(self) -> None:
        if self._periodic:
            self._periodic.stop()
            self._periodic = None

    def set_periodic_rate(self, hz: float) -> None:
        if self._periodic:
            self._periodic.set_rate(hz)

    @property
    def periodic_rate(self) -> float:
        return self._periodic.hz if self._periodic else 0.0

    @property
    def periodic_running(self) -> bool:
        return bool(self._periodic and self._periodic.is_alive())


class _PeriodicSender(threading.Thread):
    """Thread that calls a function at a fixed rate."""

    def __init__(self, func: Callable[[], None], hz: float):
        super().__init__(daemon=True)
        self.func = func
        self.error: Optional[Exception] = None   # 讓 UI 知道為什麼停了
        self._hz = max(1.0, float(hz))
        # 不能叫 _stop：threading.Thread 自己有 _stop() 方法，Python 3.12 以前的
        # join() 會呼叫它，被 Event 蓋掉後 join() 會丟 TypeError
        self._stop_event = threading.Event()
        self.actual_hz = 0.0

    @property
    def hz(self) -> float:
        return self._hz

    def set_rate(self, hz: float) -> None:
        self._hz = max(1.0, float(hz))

    def stop(self) -> None:
        self._stop_event.set()
        if self.is_alive():
            self.join(timeout=1.0)

    def run(self) -> None:
        next_t = time.perf_counter()
        count, t0 = 0, time.perf_counter()
        while not self._stop_event.is_set():
            try:
                self.func()
            except Exception as exc:
                self.error = exc
                break
            count += 1
            now = time.perf_counter()
            if now - t0 >= 1.0:
                self.actual_hz = count / (now - t0)
                count, t0 = 0, now
            # 用絕對時間推進，避免每輪的執行時間累積成漂移
            next_t += 1.0 / self._hz
            delay = next_t - time.perf_counter()
            if delay > 0:
                self._stop_event.wait(delay)
            else:
                next_t = time.perf_counter()


if __name__ == "__main__":
    bus = DamiaoBus()
    print("Port:", bus.open())
    try:
        found = bus.scan()
        if not found:
            print("No motor found on the bus")
        for slave, master in found.items():
            print(f"  CAN ID 0x{slave:02X}  Master ID 0x{master:02X}")
            m = bus.add_motor(slave, master)
            print("  PMAX/VMAX/TMAX:", bus.sync_limits(m))
            print("  Control mode:", bus.get_control_mode(m))
            print("  Baud rate:", bus.get_can_baudrate(m))
            print("  Live:", bus.read_live(m))
    finally:
        bus.close()