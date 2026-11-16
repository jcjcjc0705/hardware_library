#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""OIDelec OID-MINI-CAN wheel driver library (CAN programming manual V1.2).

Drives the 4-inch hub-motor wheel through the same DAMIAO USB2CAN module the
DM joint motors use (virtual serial port at 921600 baud). The protocol comes
from the vendor manual next to this file (4-17-CAN编程手册.pdf).

Hardware (2026-11-16): OID-MINI-CAN driver, 12-60 V, 4 A continuous, 8 A max,
200 W. 4-inch hub motor, 36 V / 150 W rated, Hall sensors, 105 mm tyre,
10 pole pairs. CAN ID 5 at 1 Mbps, set with U-FOC (runs on Windows only).

Basic usage::

    from oid_wheel import OidBus, Query

    bus = OidBus()                    # auto-detect the serial port
    bus.open()
    print(bus.scan())                 # {5: 0} -> ID 5 answers, fault code 0
    w = bus.add_wheel(5)
    bus.start_heartbeat()             # without it the driver ignores commands
    bus.set_speed_ramp(w, accel=20, decel=20)   # rad/s^2 at the wheel
    bus.set_velocity(w, 5.0)          # rad/s at the wheel
    print(bus.query(w, Query.SPEED))  # erpm
    bus.stop(w)                       # current 0: the wheel coasts
    bus.close()                       # stop, heartbeat off, close the port

Sharing one USB2CAN with DM motors (one program must own the port)::

    from dm_motor import DamiaoBus
    dm = DamiaoBus(); dm.open()
    wheels = OidBus(shared=dm); wheels.open()   # rides on dm's port and RX thread
    ...
    wheels.close(); dm.close()                  # wheels first

Protocol summary (integers are big-endian):
  * Control frames: DATA[0] is the command, then the value. No reply.
  * Queries: DATA = 0F <item>. The reply comes back on the same CAN ID.
  * Heartbeat: DATA = 00. Without it the driver releases the motor and
    ignores control commands. There is no enable/disable; stop = current 0.

Measured on the bench (2026-11-16, 24 V supply, wheel unloaded on a stand):
  * Velocity mode tracks well: 5 rad/s commanded -> 4.9-5.2 measured.
  * Position comes from the Hall sensors: about 6 deg per step (60 per turn).
    Moves of +-90 deg settle within 0.01 deg of the target.
  * The heartbeat timeout set in U-FOC is about 1 s: the wheel kept running
    1.0-1.25 s after the heartbeat stopped, then coasted.
  * 0.3 A in current mode does not overcome friction; 1 A for 0.3 s spins the
    free wheel to 12 rad/s. Duty 50 permille gives about 2.1 rad/s.
  * The motor-current query reads positive in both directions (a magnitude,
    with offsets near -0.07 A at rest), so it does not give the torque sign.
  * Homing status reads (False, 0) when no homing was ever started.

Safety:
  * A current, duty or current-ramp command on an unloaded wheel has no
    speed limit. The bus trips a speed guard (stop + refuse further commands)
    when a polled speed exceeds wheel.max_velocity by 25 % + 2 rad/s. It only
    works while something polls Query.SPEED.
  * Braking and fast deceleration regenerate. A bench supply cannot absorb
    it, so ramp the speed down (set_speed_ramp) instead of stepping to zero.
  * handbrake() is for pole-pair identification only. The manual warns three
    times that it burns the motor in normal use.

本檔所有輸出字串一律使用英文；中文說明放在註解裡。
需要中文介面請用 oid_wheel_ui.py，語言切換在那邊實作。
"""

from __future__ import annotations

import math
import struct
import threading
import time
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Callable, Dict, Iterable, List, Optional, Tuple

import serial
from serial.tools import list_ports

__all__ = [
    "OidBus", "OidWheel", "Cmd", "Query", "QUERY_INFO", "FAULT_TEXT",
    "HOMING_METHODS", "HOMING_RESULT", "encode", "encode_query", "decode_reply",
    "find_ports", "OidError", "HeartbeatOff", "GuardTripped",
    "POLE_PAIRS", "WHEEL_RADIUS",
]

BAUDRATE = 921600
_RX_LEN = 16          # 回應幀長度：0xAA 開頭、0x55 結尾的 16 byte 封包
POLE_PAIRS = 10       # 4 吋輪轂馬達，U-FOC 辨識值
WHEEL_RADIUS = 0.0525  # m，帶胎直徑 105 mm
_RAD_S_PER_RPM = 2.0 * math.pi / 60.0


class OidError(Exception):
    """Library-level error."""


class HeartbeatOff(OidError):
    """Control refused: the heartbeat is not running, so the driver would ignore it."""


class GuardTripped(OidError):
    """Control refused: the speed guard tripped. Slow down, then clear_guard()."""


# --------------------------------------------------------------------------
# Commands and queries
# --------------------------------------------------------------------------
class Cmd(IntEnum):
    """DATA[0] of a control frame (manual chapters 6 and 7)."""
    HEARTBEAT = 0x00
    CURRENT = 0x01            # int16, 10 mA
    SPEED = 0x02              # int32, erpm (= rpm x pole pairs)
    DUTY = 0x03               # int16, -1000..1000 = full reverse..full forward speed
    POS_ABS = 0x04            # int32, 0.01 deg
    POS_REL_TARGET = 0x05     # int32, 0.01 deg, added to the last target
    POS_REL_CURRENT = 0x06    # int32, 0.01 deg, added to the present position
    SET_POSITION = 0x07       # int32, 0.01 deg; 0 = set zero here
    BRAKE = 0x08              # int16, 10 mA, > 0 only; regenerative
    HANDBRAKE = 0x09          # int16, 10 mA; pole-pair test only, burns the motor
    SPEED_ACCEL = 0x0A        # int32, erpm/s^2 (velocity mode)
    TRAJ_MAX_SPEED = 0x0B     # int32, erpm (position modes)
    TRAJ_ACCEL = 0x0C         # int32, erpm/s^2 (position modes)
    TRAJ_DECEL = 0x0D         # int32, erpm/s^2 (position modes)
    CONFIG_TABLE = 0x0E       # uint8, 0..3; not saved, power-up uses 0 (table No.1)
    QUERY = 0x0F
    SPEED_DECEL = 0x10        # int32, erpm/s^2 (velocity mode)
    HOMING = 0x11             # uint8, method 1..10
    HOMING_ABORT = 0x12
    HOMING_STATUS = 0x13      # reply: 13 <0 homing / 1 done> <int8 result>
    MAX_CURRENT = 0x14        # int16, 10 mA, current limit in closed-loop modes
    RAMP_ACCEL = 0x15         # int16, permille of max current per second
    RAMP_TARGET = 0x16        # int16, permille of max current


#: 每個命令的資料格式；None 代表只有命令位元組
_CMD_FORMAT: Dict[Cmd, Optional[str]] = {
    Cmd.HEARTBEAT: None, Cmd.CURRENT: ">h", Cmd.SPEED: ">i", Cmd.DUTY: ">h",
    Cmd.POS_ABS: ">i", Cmd.POS_REL_TARGET: ">i", Cmd.POS_REL_CURRENT: ">i",
    Cmd.SET_POSITION: ">i", Cmd.BRAKE: ">h", Cmd.HANDBRAKE: ">h",
    Cmd.SPEED_ACCEL: ">i", Cmd.TRAJ_MAX_SPEED: ">i", Cmd.TRAJ_ACCEL: ">i",
    Cmd.TRAJ_DECEL: ">i", Cmd.CONFIG_TABLE: ">B", Cmd.SPEED_DECEL: ">i",
    Cmd.HOMING: ">B", Cmd.HOMING_ABORT: None, Cmd.HOMING_STATUS: None,
    Cmd.MAX_CURRENT: ">h", Cmd.RAMP_ACCEL: ">h", Cmd.RAMP_TARGET: ">h",
}
_FORMAT_RANGE = {">h": (-32768, 32767), ">i": (-2 ** 31, 2 ** 31 - 1), ">B": (0, 255)}


class Query(IntEnum):
    """DATA[1] of a query frame (manual 6.2 and 8.3)."""
    FAULT = 0
    SPEED = 1
    DUTY = 2
    POWER = 3
    VOLTAGE = 4
    MOTOR_CURRENT = 5
    BUS_CURRENT = 6
    TEMPERATURE = 7
    POSITION = 8
    ANGLE = 9
    Z_FOUND = 10
    FAULT_HISTORY = 11
    IO = 12


#: item -> (name, struct format of the reply after "0F xx", scale, unit)
#: 回覆長度依手冊範例：轉速、位置 4 byte，其餘 2 byte；Z 訊號 1 byte；歷史錯誤 5 byte
QUERY_INFO: Dict[Query, Tuple[str, str, float, str]] = {
    Query.FAULT: ("Fault", ">H", 1, ""),
    Query.SPEED: ("Speed", ">i", 1, "erpm"),
    Query.DUTY: ("Duty", ">h", 1, "permille"),
    Query.POWER: ("Power", ">h", 1, "W"),
    Query.VOLTAGE: ("Voltage", ">H", 1, "V"),
    Query.MOTOR_CURRENT: ("Motor current", ">h", 0.01, "A"),
    Query.BUS_CURRENT: ("Bus current", ">h", 0.01, "A"),
    Query.TEMPERATURE: ("Temperature", ">h", 1, "C"),
    Query.POSITION: ("Position", ">i", 0.01, "deg"),
    Query.ANGLE: ("Single-turn angle", ">H", 0.01, "deg"),
    Query.Z_FOUND: ("Encoder Z found", ">B", 1, ""),
    Query.FAULT_HISTORY: ("Fault history", ">5B", 1, ""),
    Query.IO: ("IO in / out", ">BB", 1, ""),
}

#: 故障碼（手冊第 5 章）
FAULT_TEXT = {
    0: "No fault",
    1: "Overvoltage",
    2: "Undervoltage",
    3: "Current above absolute maximum",
    4: "MOSFET over-temperature",
    5: "MCU undervoltage",
    6: "Restarted by watchdog",
    7: "SPI gate-driver error",
    8: "Flash corrupted",
    9: "Phase U current-sensor offset too large",
    10: "Phase V current-sensor offset too large",
    11: "Phase W current-sensor offset too large",
    12: "Unbalanced phase currents",
    13: "Motor config in flash corrupted",
    14: "Application config in flash corrupted",
    15: "CANopen heartbeat error",
    16: "Stall",
    17: "Lost speed control",
    18: "Following error too large",
    19: "Encoder Z signal not found",
}

#: 回零方式（手冊 7.12，即 CANopen 6027 的值）。速度、堵轉電流與時間在 U-FOC 設定
HOMING_METHODS = {
    1: "Negative limit switch, active edge",
    2: "Positive limit switch, active edge",
    3: "Negative limit switch, back off to inactive edge",
    4: "Positive limit switch, back off to inactive edge",
    5: "Stall in the negative direction",
    6: "Stall in the positive direction",
    7: "Home switch moving negative, active edge",
    8: "Home switch moving negative, back off to inactive edge",
    9: "Home switch moving positive, active edge",
    10: "Home switch moving positive, back off to inactive edge",
}

HOMING_RESULT = {0: "Success", -1: "IO function not configured", -2: "Aborted"}


def encode(cmd: Cmd, value: Optional[float] = None) -> bytes:
    """Build the data bytes of a control frame. The value is rounded and clamped."""
    cmd = Cmd(cmd)
    fmt = _CMD_FORMAT[cmd]
    if fmt is None:
        return bytes([cmd])
    if value is None:
        raise ValueError(f"{cmd.name} needs a value")
    lo, hi = _FORMAT_RANGE[fmt]
    return bytes([cmd]) + struct.pack(fmt, max(lo, min(hi, int(round(value)))))


def encode_query(item: Query) -> bytes:
    return bytes([Cmd.QUERY, int(item)])


def decode_reply(data: bytes):
    """Decode a frame the driver sent. Returns (Query, value), ("homing", (done, result)) or None.

    值已換成常用單位：電流 A、位置與角度 deg；轉速保持 erpm。
    """
    if len(data) >= 2 and data[0] == Cmd.QUERY:
        try:
            item = Query(data[1])
        except ValueError:
            return None
        _name, fmt, scale, _unit = QUERY_INFO[item]
        payload = data[2:]
        if len(payload) < struct.calcsize(fmt):
            return None
        raw = struct.unpack_from(fmt, payload)
        if item is Query.FAULT_HISTORY:
            return item, list(raw)
        if item is Query.IO:
            return item, (raw[0], raw[1])
        if item is Query.Z_FOUND:
            return item, bool(raw[0])
        value = raw[0] * scale if scale != 1 else raw[0]
        return item, value
    if len(data) >= 3 and data[0] == Cmd.HOMING_STATUS:
        return "homing", (data[1] == 1, struct.unpack("b", data[2:3])[0])
    return None


# --------------------------------------------------------------------------
# Data structures
# --------------------------------------------------------------------------
@dataclass
class OidWheel:
    """One wheel driver on the bus, with its latest query results."""
    node_id: int
    name: str = ""
    pole_pairs: int = POLE_PAIRS
    radius: float = WHEEL_RADIUS        # m
    # 軟體上限，所有命令都會被夾在這些範圍內。預設值給測試台用，上機器人再調
    max_velocity: float = 30.0          # rad/s at the wheel (driver rated about 105.8 at 36 V)
    # 空載輪子 1 A 持續 0.3 s 就到 12 rad/s（2026-11-16 實測），所以預設給低
    max_current: float = 1.5            # A (driver: 4 A continuous, 8 A max)
    max_duty: int = 300                 # permille; 1000 = full speed
    max_ramp: int = 300                 # permille of the driver's max current
    values: Dict[Query, object] = field(default_factory=dict)
    stamps: Dict[Query, float] = field(default_factory=dict)
    homing: Optional[Tuple[bool, int]] = None
    homing_stamp: float = 0.0
    guard_tripped: bool = False
    guard_reason: str = ""
    last_command: str = ""

    def __post_init__(self):
        if not self.name:
            self.name = f"Wheel_{self.node_id}"

    # ---- unit conversion ----
    def rad_s_to_erpm(self, rad_s: float) -> float:
        return rad_s / _RAD_S_PER_RPM * self.pole_pairs

    def erpm_to_rad_s(self, erpm: float) -> float:
        return erpm / self.pole_pairs * _RAD_S_PER_RPM

    # ---- latest values ----
    def get(self, item: Query, max_age: Optional[float] = None):
        """Latest value of a query item, or None if never read (or older than max_age s)."""
        if item not in self.values:
            return None
        if max_age is not None and time.time() - self.stamps.get(item, 0.0) > max_age:
            return None
        return self.values[item]

    def age(self, item: Query) -> Optional[float]:
        stamp = self.stamps.get(item)
        return None if stamp is None else time.time() - stamp

    @property
    def velocity(self) -> Optional[float]:
        """Wheel speed, rad/s."""
        erpm = self.values.get(Query.SPEED)
        return None if erpm is None else self.erpm_to_rad_s(erpm)

    @property
    def rpm(self) -> Optional[float]:
        erpm = self.values.get(Query.SPEED)
        return None if erpm is None else erpm / self.pole_pairs

    @property
    def linear_speed(self) -> Optional[float]:
        """Tyre surface speed, m/s."""
        v = self.velocity
        return None if v is None else v * self.radius

    @property
    def position(self) -> Optional[float]:
        """Accumulated position, rad."""
        deg = self.values.get(Query.POSITION)
        return None if deg is None else math.radians(deg)

    @property
    def fault(self) -> Optional[int]:
        return self.values.get(Query.FAULT)

    @property
    def fault_text(self) -> str:
        code = self.fault
        return "Unknown" if code is None else FAULT_TEXT.get(code, f"Unknown fault {code}")


def find_ports() -> List[str]:
    """List candidate USB2CAN serial ports (ttyACM first, then ttyUSB)."""
    ports = list(list_ports.comports())
    acm = [p.device for p in ports if "ttyACM" in p.device or "COM" in p.device.upper()]
    usb = [p.device for p in ports if "ttyUSB" in p.device]
    return acm + usb


def _clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, float(x)))


# --------------------------------------------------------------------------
# Main class
# --------------------------------------------------------------------------
class OidBus:
    """One CAN bus (one DAMIAO USB2CAN module) with OID wheel drivers on it.

    背景執行緒持續解析回覆，wheel.values 隨時是最新查到的值；
    query() 送出查詢後等回覆，request() 只送不等。
    """

    # 送出幀樣板（與 dm_motor.DamiaoBus 相同）：[13][14] CAN ID（小端），
    # [18] 資料長度 DLC，[21:29] 資料。驅動器依手冊用實際長度，不補到 8 byte
    _TX_TEMPLATE = bytes([
        0x55, 0xAA, 0x1E, 0x03, 0x01, 0x00, 0x00, 0x00,
        0x0A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    ])

    def __init__(self, port: Optional[str] = None, baudrate: int = BAUDRATE, shared=None):
        """port: USB2CAN serial port. shared: an open dm_motor.DamiaoBus on the same
        adapter; the wheel then rides on its serial port and receive thread.

        同一個 USB2CAN 只能被一個程式獨佔開啟。腳上 DM 馬達和輪子同一條匯流排時，
        先開 DamiaoBus，再用 OidBus(shared=dm_bus).open() 共用它的序列埠。
        """
        self.port = port
        self.baudrate = baudrate
        self._shared = shared
        self._unhook: Optional[Callable[[], None]] = None
        self._ser: Optional[serial.Serial] = None
        self._lock = threading.RLock()
        self._reply = threading.Condition(self._lock)
        self._tx_lock = threading.Lock()
        self._wheels: Dict[int, OidWheel] = {}
        self._rx_thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._heartbeat: Optional[_PeriodicSender] = None
        self._periodic: Optional[_PeriodicSender] = None
        self._scanning = False
        self._scan_hits: Dict[int, int] = {}
        self.guard_enabled = True
        #: called from the receive thread with (can_id, data) for every frame
        self.on_frame: Optional[Callable[[int, bytes], None]] = None
        self.rx_count = 0
        self.tx_count = 0
        self.unmatched = 0          # 收到但不是已登錄輪子的回覆
        self.rx_error: Optional[str] = None

    # ---------------- Connection ----------------
    def open(self, port: Optional[str] = None) -> str:
        """Open the serial port and start the receive thread. Returns the port used."""
        if self.is_open:
            return self.port or ""
        if self._shared is not None:
            return self._open_shared()
        port = port or self.port
        if not port:
            found = find_ports()
            if not found:
                raise OidError("No USB2CAN found. Check that it is plugged in.")
            port = found[0]
        try:
            # 獨佔：兩個程式同時開同一個序列埠會把收到的幀分走。
            # write_timeout：轉接器卡住時寫入會一直擋著，設上限才能報錯而不是整個卡死
            self._ser = serial.Serial(port, self.baudrate, timeout=0.02,
                                      write_timeout=0.5, exclusive=True)
        except serial.SerialException as exc:
            raise OidError(
                f"Failed to open {port}: {exc}. Is another program (dm_motor_ui, "
                f"a script) using it? Check with: fuser -v {port}") from exc
        self.port = port
        self.rx_error = None
        self._stop.clear()
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()
        return port

    def _open_shared(self) -> str:
        owner = self._shared
        if not owner.is_open:
            raise OidError("Open the shared DamiaoBus before OidBus(shared=...).open()")
        self._ser = owner._ser
        self._tx_lock = owner._tx_lock      # 兩邊的寫入用同一把鎖，一次一幀
        self.port = owner.port
        self.rx_error = None
        # 接在 DamiaoBus 的收包處理後面：它照常處理 DM 的幀（輪子的幀它會忽略），
        # 每一幀再交給這裡解析輪子的回覆
        previous = owner._handle

        def handle(frame: bytes) -> None:
            previous(frame)
            self._handle(frame)

        owner._handle = handle
        self._unhook = lambda: setattr(owner, "_handle", previous)
        return self.port or ""

    def close(self) -> None:
        """Stop every wheel, stop periodic sending and the heartbeat, close the port.

        共用 DamiaoBus 時不關序列埠（由 DamiaoBus.close() 關），只停輪子並解除掛鉤。
        要先關 OidBus 再關 DamiaoBus，否則心跳執行緒會寫到已關閉的序列埠。
        """
        if self.is_open:
            self.emergency_stop()
            # 等最後的回覆收進來再停止讀取，避免回覆卡在 USB2CAN 裡（見 dm_motor.close）
            time.sleep(0.1)
        else:
            self.stop_periodic()
            self.stop_heartbeat()
        if self._shared is not None:
            if self._unhook:
                self._unhook()
                self._unhook = None
            self._ser = None
            return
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

    # ---------------- Wheel management ----------------
    def add_wheel(self, node_id: int, **kwargs) -> OidWheel:
        """Register a wheel driver. Keywords go to OidWheel (pole_pairs, radius, limits)."""
        wheel = OidWheel(node_id=node_id, **kwargs)
        with self._lock:
            self._wheels[node_id] = wheel
        return wheel

    def remove_wheel(self, wheel: OidWheel) -> None:
        with self._lock:
            self._wheels.pop(wheel.node_id, None)

    @property
    def wheels(self) -> List[OidWheel]:
        with self._lock:
            return list(self._wheels.values())

    # ---------------- Low-level transport ----------------
    def send_raw(self, can_id: int, data: bytes) -> None:
        """Send one standard frame; the DLC is len(data). One frame per serial write."""
        if not self.is_open:
            raise OidError("Serial port is not open")
        if not 0 <= len(data) <= 8:
            raise ValueError("CAN payload must be 0-8 bytes")
        frame = bytearray(self._TX_TEMPLATE)
        frame[13] = can_id & 0xFF
        frame[14] = (can_id >> 8) & 0xFF
        frame[18] = len(data)
        frame[21:21 + len(data)] = data
        with self._tx_lock:
            try:
                # 一次只寫一幀：同一次 write 塞多幀，USB2CAN 會全部丟掉（2026-10-15 實測）
                self._ser.write(bytes(frame))
            except serial.SerialTimeoutException as exc:
                raise OidError(
                    "USB2CAN did not accept the frame within 0.5 s. When no device on the "
                    "bus acknowledges frames, its buffer fills and it stops responding; "
                    "check the CAN wiring and replug its USB cable.") from exc
            self.tx_count += 1

    def _rx_loop(self) -> None:
        buf = b""
        while not self._stop.is_set():
            try:
                # 先阻塞等 1 byte，再把已到的全部收完（理由見 dm_motor._rx_loop）
                chunk = self._ser.read(1)
                if chunk:
                    waiting = self._ser.in_waiting
                    if waiting:
                        chunk += self._ser.read(waiting)
            except Exception as exc:
                self.rx_error = str(exc)
                break
            if not chunk:
                continue
            buf += chunk
            buf = self._consume(buf)
            if len(buf) > 4096:
                buf = buf[-_RX_LEN:]

    def _consume(self, buf: bytes) -> bytes:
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
        if frame[1] != 0x11:              # 0x11 = 收到的 CAN 幀
            return
        dlc = min(frame[2] & 0x0F, 8)     # [2] 是 DLC（實測查詢回覆為 4 或 6）
        can_id = int.from_bytes(frame[3:7], "little")
        data = bytes(frame[7:7 + dlc])
        if self.on_frame:
            try:
                self.on_frame(can_id, data)
            except Exception:
                pass
        decoded = decode_reply(data)
        guard_check = None
        with self._lock:
            if self._scanning and decoded and decoded[0] is Query.FAULT:
                self._scan_hits[can_id] = decoded[1]
            wheel = self._wheels.get(can_id)
            if wheel is None or decoded is None:
                self.unmatched += 1
                return
            item, value = decoded
            now = time.time()
            if item == "homing":
                wheel.homing, wheel.homing_stamp = value, now
            else:
                wheel.values[item] = value
                wheel.stamps[item] = now
                if item is Query.SPEED:
                    guard_check = (wheel, value)
            self._reply.notify_all()
        if guard_check:
            self._check_guard(*guard_check)

    # ---------------- Speed guard ----------------
    def _check_guard(self, wheel: OidWheel, erpm: int) -> None:
        if not self.guard_enabled or wheel.guard_tripped:
            return
        speed = abs(wheel.erpm_to_rad_s(erpm))
        limit = wheel.max_velocity * 1.25 + 2.0
        if speed <= limit:
            return
        wheel.guard_tripped = True
        wheel.guard_reason = f"speed {speed:.1f} rad/s above guard {limit:.1f} rad/s"
        # 在接收執行緒裡：先送停止，定時發送只設停止旗標不等它結束（join 會卡住接收）
        try:
            self.send_raw(wheel.node_id, encode(Cmd.CURRENT, 0))
        except Exception:
            pass
        if self._periodic:
            self._periodic.request_stop()

    def clear_guard(self, wheel: OidWheel) -> None:
        """Allow commands again after a guard trip. Check the wheel has slowed down first."""
        wheel.guard_tripped = False
        wheel.guard_reason = ""

    # ---------------- Queries ----------------
    def request(self, wheel: OidWheel, item: Query) -> None:
        """Send one query without waiting; the reply lands in wheel.values."""
        self.send_raw(wheel.node_id, encode_query(item))

    def query(self, wheel: OidWheel, item: Query, timeout: float = 0.2):
        """Send one query and wait for the reply. Returns the value or None on timeout."""
        item = Query(item)
        t0 = time.time()
        self.request(wheel, item)
        deadline = t0 + timeout
        with self._reply:
            while True:
                if wheel.stamps.get(item, 0.0) >= t0:
                    return wheel.values[item]
                remaining = deadline - time.time()
                if remaining <= 0:
                    return None
                self._reply.wait(remaining)

    def read_all(self, wheel: OidWheel, timeout: float = 0.2) -> Dict[Query, object]:
        """Query every item once. Slow-ish (13 round trips); not for a control loop."""
        return {item: self.query(wheel, item, timeout) for item in Query}

    def scan(self, id_range: Iterable[int] = range(1, 0x11), skip: Iterable[int] = (),
             settle: float = 0.3) -> Dict[int, int]:
        """Send a fault query to each ID and collect answers. Returns {CAN ID: fault code}.

        查詢幀 0F 00（DLC 2）也會送到同一條匯流排上其他裝置的 ID。DM 馬達的 MIT
        命令收在 CAN ID 上，所以有 DM 使能中時請用 skip 跳過它們的 CAN ID。
        """
        skip = set(skip)
        with self._lock:
            self._scan_hits = {}
            self._scanning = True
        try:
            for cid in id_range:
                if cid in skip:
                    continue
                self.send_raw(cid, encode_query(Query.FAULT))
                time.sleep(0.003)
            time.sleep(settle)
        finally:
            with self._lock:
                self._scanning = False
                hits = dict(self._scan_hits)
        return dict(sorted(hits.items()))

    def homing_status(self, wheel: OidWheel, timeout: float = 0.3) -> Optional[Tuple[bool, int]]:
        """Ask the homing state. Returns (done, result) or None; result codes in HOMING_RESULT."""
        t0 = time.time()
        self.send_raw(wheel.node_id, encode(Cmd.HOMING_STATUS))
        deadline = t0 + timeout
        with self._reply:
            while True:
                if wheel.homing_stamp >= t0:
                    return wheel.homing
                remaining = deadline - time.time()
                if remaining <= 0:
                    return None
                self._reply.wait(remaining)

    # ---------------- Heartbeat ----------------
    def start_heartbeat(self, period: float = 0.05) -> None:
        """Send the heartbeat to every registered wheel every `period` seconds.

        週期要小於 U-FOC 設的心跳逾時的一半。開始前先對每個輪子送停止（電流 0），
        清掉驅動器裡上一筆目標，免得心跳一恢復就照舊指令轉起來。
        """
        self.stop_heartbeat()
        for wheel in self.wheels:
            self.stop(wheel)
        self._heartbeat = _PeriodicSender(self._send_heartbeats, 1.0 / max(0.005, period))
        self._heartbeat.start()

    def _send_heartbeats(self) -> None:
        for wheel in self.wheels:
            self.send_raw(wheel.node_id, encode(Cmd.HEARTBEAT))

    def stop_heartbeat(self) -> None:
        """Stop the heartbeat. After the driver's timeout it releases the motor."""
        if self._heartbeat:
            self._heartbeat.stop()
            self._heartbeat = None

    def set_heartbeat_period(self, period: float) -> None:
        if self._heartbeat:
            self._heartbeat.set_rate(1.0 / max(0.005, period))

    @property
    def heartbeat_running(self) -> bool:
        return bool(self._heartbeat and self._heartbeat.is_alive())

    @property
    def heartbeat_rate(self) -> float:
        return self._heartbeat.actual_hz if self._heartbeat else 0.0

    @property
    def heartbeat_error(self) -> Optional[Exception]:
        return self._heartbeat.error if self._heartbeat else None

    # ---------------- Control ----------------
    def _send_cmd(self, wheel: OidWheel, cmd: Cmd, value: Optional[float] = None) -> None:
        self.send_raw(wheel.node_id, encode(cmd, value))

    def _control(self, wheel: OidWheel, cmd: Cmd, value: Optional[float], note: str) -> None:
        """Send a command that can move the wheel: needs the heartbeat and no guard trip."""
        if wheel.guard_tripped:
            raise GuardTripped(f"{wheel.name}: {wheel.guard_reason}")
        if not self.heartbeat_running:
            raise HeartbeatOff(f"{wheel.name}: start the heartbeat first; "
                               "the driver ignores commands without it")
        self._send_cmd(wheel, cmd, value)
        wheel.last_command = note

    def stop(self, wheel: OidWheel) -> None:
        """Current 0: the driver stops driving and the wheel coasts. Always allowed."""
        self._send_cmd(wheel, Cmd.CURRENT, 0)
        wheel.last_command = "stop"

    def stop_all(self) -> None:
        for wheel in self.wheels:
            try:
                self.stop(wheel)
            except Exception:
                pass

    def emergency_stop(self) -> None:
        """Stop every wheel, stop periodic sending, then stop the heartbeat."""
        # 先停輪子再停定時發送：停止時出錯也已經送了停止；停完再送一次，蓋掉最後一筆命令
        self.stop_all()
        self.stop_periodic()
        self.stop_all()
        self.stop_heartbeat()

    def set_current(self, wheel: OidWheel, amps: float) -> float:
        """Current (torque) control, A. No speed limit when unloaded. Returns the value sent."""
        a = _clamp(amps, -wheel.max_current, wheel.max_current)
        self._control(wheel, Cmd.CURRENT, a * 100, f"current {a:+.2f} A")
        return a

    def set_velocity(self, wheel: OidWheel, rad_s: float) -> float:
        """Velocity control, rad/s at the wheel. Returns the value sent (after clamping)."""
        w = _clamp(rad_s, -wheel.max_velocity, wheel.max_velocity)
        self._control(wheel, Cmd.SPEED, wheel.rad_s_to_erpm(w), f"velocity {w:+.2f} rad/s")
        return w

    def set_speed_erpm(self, wheel: OidWheel, erpm: float) -> int:
        """Velocity control in the driver's own unit, erpm (= rpm x pole pairs)."""
        lim = wheel.rad_s_to_erpm(wheel.max_velocity)
        e = int(round(_clamp(erpm, -lim, lim)))
        self._control(wheel, Cmd.SPEED, e, f"speed {e:+d} erpm")
        return e

    def set_duty(self, wheel: OidWheel, permille: float) -> int:
        """Duty control, permille: +-1000 = full speed. Torque falls with speed."""
        lim = min(1000, wheel.max_duty)
        d = int(round(_clamp(permille, -lim, lim)))
        self._control(wheel, Cmd.DUTY, d, f"duty {d:+d} permille")
        return d

    def move_to(self, wheel: OidWheel, rad: float) -> None:
        """Absolute position, rad (resolution 0.01 deg). Uses the trajectory settings."""
        self._control(wheel, Cmd.POS_ABS, math.degrees(rad) * 100,
                      f"move to {math.degrees(rad):+.2f} deg")

    def move_by_target(self, wheel: OidWheel, rad: float) -> None:
        """Move relative to the previous target (repeated calls add up), rad."""
        self._control(wheel, Cmd.POS_REL_TARGET, math.degrees(rad) * 100,
                      f"move {math.degrees(rad):+.2f} deg from last target")

    def move_by(self, wheel: OidWheel, rad: float) -> None:
        """Move relative to the present position, rad."""
        self._control(wheel, Cmd.POS_REL_CURRENT, math.degrees(rad) * 100,
                      f"move {math.degrees(rad):+.2f} deg from here")

    def set_position(self, wheel: OidWheel, rad: float = 0.0) -> None:
        """Declare the present position to be `rad` (0 = set zero). Does not move."""
        self._send_cmd(wheel, Cmd.SET_POSITION, math.degrees(rad) * 100)

    def brake(self, wheel: OidWheel, amps: float) -> float:
        """Electronic (regenerative) brake, A > 0. Raises the supply voltage."""
        a = _clamp(amps, 0.0, wheel.max_current)
        self._control(wheel, Cmd.BRAKE, a * 100, f"brake {a:.2f} A")
        return a

    def handbrake(self, wheel: OidWheel, amps: float, *,
                  i_accept_motor_damage: bool = False) -> float:
        """Lock to an electrical angle. Pole-pair identification ONLY.

        手冊 7.10 連寫三次：手剎電流只用來測磁極對數，應用中不能使用，會燒毀電機。
        """
        if not i_accept_motor_damage:
            raise OidError("handbrake() burns the motor in normal use (manual 7.10). "
                           "Pass i_accept_motor_damage=True only for a pole-pair test.")
        a = _clamp(amps, 0.0, wheel.max_current)
        self._control(wheel, Cmd.HANDBRAKE, a * 100, f"handbrake {a:.2f} A")
        return a

    def set_speed_ramp(self, wheel: OidWheel, accel: Optional[float] = None,
                       decel: Optional[float] = None) -> None:
        """Velocity-mode ramps, rad/s^2 at the wheel (positive). Not saved by the driver.

        沒設的話驅動器用 U-FOC 存的值。測試台電源吸收不了回生電流，減速度要給小一點。
        """
        if accel is not None:
            self._send_cmd(wheel, Cmd.SPEED_ACCEL, wheel.rad_s_to_erpm(abs(accel)))
        if decel is not None:
            self._send_cmd(wheel, Cmd.SPEED_DECEL, wheel.rad_s_to_erpm(abs(decel)))

    def set_trajectory(self, wheel: OidWheel, max_velocity: Optional[float] = None,
                       accel: Optional[float] = None, decel: Optional[float] = None) -> None:
        """Position-mode trajectory limits: rad/s and rad/s^2 at the wheel."""
        if max_velocity is not None:
            v = _clamp(abs(max_velocity), 0.0, wheel.max_velocity)
            self._send_cmd(wheel, Cmd.TRAJ_MAX_SPEED, wheel.rad_s_to_erpm(v))
        if accel is not None:
            self._send_cmd(wheel, Cmd.TRAJ_ACCEL, wheel.rad_s_to_erpm(abs(accel)))
        if decel is not None:
            self._send_cmd(wheel, Cmd.TRAJ_DECEL, wheel.rad_s_to_erpm(abs(decel)))

    def set_max_current(self, wheel: OidWheel, amps: float) -> float:
        """Current limit for the closed-loop (speed/position) modes, A."""
        a = _clamp(amps, 0.0, 8.0)
        self._send_cmd(wheel, Cmd.MAX_CURRENT, a * 100)
        return a

    def set_current_ramp(self, wheel: OidWheel, permille_per_s: float) -> None:
        """Ramp rate for ramp_current_to(), permille of max current per second."""
        self._send_cmd(wheel, Cmd.RAMP_ACCEL, abs(permille_per_s))

    def ramp_current_to(self, wheel: OidWheel, permille: float) -> int:
        """Current control with a ramp, permille of max current. No speed limit unloaded."""
        lim = min(1000, wheel.max_ramp)
        p = int(round(_clamp(permille, -lim, lim)))
        self._control(wheel, Cmd.RAMP_TARGET, p, f"current ramp to {p:+d} permille")
        return p

    def set_config_table(self, wheel: OidWheel, index: int) -> None:
        """Switch motor config table 0..3 (0 = table No.1). Not saved; only identified tables work."""
        if not 0 <= int(index) <= 3:
            raise ValueError("config table index must be 0..3")
        self._send_cmd(wheel, Cmd.CONFIG_TABLE, int(index))

    def start_homing(self, wheel: OidWheel, method: int) -> None:
        """Start homing with method 1..10 (HOMING_METHODS). Needs IO/stall setup in U-FOC."""
        if int(method) not in HOMING_METHODS:
            raise ValueError("homing method must be 1..10")
        self._control(wheel, Cmd.HOMING, int(method), f"homing method {int(method)}")

    def abort_homing(self, wheel: OidWheel) -> None:
        self._send_cmd(wheel, Cmd.HOMING_ABORT)

    # ---------------- Periodic sending ----------------
    def start_periodic(self, func: Callable[[], None], hz: float = 20.0) -> None:
        """Call func repeatedly at a fixed rate (for live-updated commands)."""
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
        return self._periodic.actual_hz if self._periodic else 0.0

    @property
    def periodic_running(self) -> bool:
        return bool(self._periodic and self._periodic.is_alive())

    @property
    def periodic_error(self) -> Optional[Exception]:
        return self._periodic.error if self._periodic else None


class _PeriodicSender(threading.Thread):
    """Thread that calls a function at a fixed rate (same as dm_motor._PeriodicSender)."""

    def __init__(self, func: Callable[[], None], hz: float):
        super().__init__(daemon=True)
        self.func = func
        self.error: Optional[Exception] = None   # 讓 UI 知道為什麼停了
        self._hz = max(1.0, float(hz))
        # 不能叫 _stop：threading.Thread 自己有 _stop() 方法
        self._stop_event = threading.Event()
        self.actual_hz = 0.0

    @property
    def hz(self) -> float:
        return self._hz

    def set_rate(self, hz: float) -> None:
        self._hz = max(1.0, float(hz))

    def request_stop(self) -> None:
        """Ask the thread to stop without waiting (safe from any thread)."""
        self._stop_event.set()

    def stop(self) -> None:
        self._stop_event.set()
        if self.is_alive() and threading.current_thread() is not self:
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
            next_t += 1.0 / self._hz
            delay = next_t - time.perf_counter()
            if delay > 0:
                self._stop_event.wait(delay)
            else:
                next_t = time.perf_counter()


if __name__ == "__main__":
    # 唯讀：掃描並查詢每個找到的驅動器，不送任何控制命令
    bus = OidBus()
    print("Port:", bus.open())
    try:
        found = bus.scan()
        if not found:
            print("No OID driver answered on IDs 1-16")
        for node, fault in found.items():
            w = bus.add_wheel(node)
            print(f"  ID {node}: fault {fault} ({FAULT_TEXT.get(fault, '?')})")
            for item, value in bus.read_all(w).items():
                name, _fmt, _scale, unit = QUERY_INFO[item]
                print(f"    {name:20s} {value} {unit}")
    finally:
        bus.close()
