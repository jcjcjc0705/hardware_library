#!/usr/bin/env python3
"""Yahboom CMP10A IMU (WitMotion standard protocol) over USB serial: the library behind cmp10a_ui.py.

    python3 cmp10a.py [--port /dev/ttyUSB0] [--baud 230400]    read-only: settings, rates, 2 s still stats

Packets are 11 bytes, 55 TYPE D0..D7 SUM (four little-endian int16). Register reads
(FF AA 27 <reg> 00) answer with a 0x5F packet holding reg..reg+3; writes are FF AA <reg> <lo> <hi>
after an unlock (FF AA 69 88 B5, valid about 10 s). Writes change the module's RAM and take
effect at once; save() (FF AA 00 00 00) stores everything to flash.

The port is opened exclusively, like the ros2_control driver does: while one has it the other
can't. To use the tools while the driver runs, first
    ros2 control set_hardware_component_state <its component> unconfigured
and afterwards set it back to active.
"""
from __future__ import annotations

import argparse
import collections
import glob
import math
import os
import queue
import re
import statistics
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, Iterable, List, Optional, Tuple

import serial

G = 9.80665
ACC_SCALE = 16.0 / 32768.0          # LSB -> g (+-16 g)
GYRO_SCALE = 2000.0 / 32768.0       # LSB -> deg/s (+-2000 deg/s)
ANGLE_SCALE = 180.0 / 32768.0       # LSB -> deg
QUAT_SCALE = 1.0 / 32768.0

UNLOCK = bytes([0xFF, 0xAA, 0x69, 0x88, 0xB5])
BAUDS = [230400, 9600, 115200, 460800, 921600, 57600, 38400, 19200, 4800]
HISTORY_S = 30.0                    # seconds of packets kept for plots and statistics

PACKETS = {0x50: 'time', 0x51: 'acceleration', 0x52: 'angular velocity', 0x53: 'angle',
           0x54: 'magnetic field', 0x55: 'port status', 0x56: 'pressure', 0x57: 'GPS',
           0x58: 'velocity', 0x59: 'quaternion', 0x5A: 'GPS accuracy'}
RATES = {0x01: 0.2, 0x02: 0.5, 0x03: 1, 0x04: 2, 0x05: 5, 0x06: 10, 0x07: 20, 0x08: 50,
         0x09: 100, 0x0B: 200, 0x0C: 'single', 0x0D: 'off'}
BAUD_CODES = {0x01: 4800, 0x02: 9600, 0x03: 19200, 0x04: 38400, 0x05: 57600, 0x06: 115200,
              0x07: 230400, 0x08: 460800, 0x09: 921600}
BANDWIDTHS = {0x00: 256, 0x01: 188, 0x02: 98, 0x03: 42, 0x04: 20, 0x05: 10, 0x06: 5}
ALGORITHMS = {0: '9-axis', 1: '6-axis'}
ORIENTS = {0: 'horizontal', 1: 'vertical'}
GYRO_RANGES = {0: 250, 1: 500, 2: 1000, 3: 2000}
ACC_RANGES = {0: 2, 1: 4, 2: 8, 3: 16}

CAL_NORMAL, CAL_ACCEL, CAL_HEADING = 0x00, 0x01, 0x04
REG_SAVE, REG_CALSW, REG_RSW, REG_RRATE, REG_BAUD = 0x00, 0x01, 0x02, 0x03, 0x04
REG_LEDOFF, REG_BANDWIDTH, REG_ORIENT, REG_AXIS6 = 0x1B, 0x1F, 0x23, 0x24
REG_GYROCALITHR, REG_GYROCALTIME, REG_WZTIME, REG_WZSTATIC = 0x61, 0x63, 0x6E, 0x6F
OFFSETS = [0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D]

#: The settings the README recommends for the ros2_control driver.
RECOMMENDED = {REG_RSW: 0x020E, REG_RRATE: 0x0B, REG_BAUD: 0x07, REG_BANDWIDTH: 0x01,
                  REG_AXIS6: 1, REG_GYROCALITHR: 0}


@dataclass(frozen=True)
class Reg:
    addr: int
    name: str
    rw: str            # 'RW' or 'RO'
    signed: bool
    en: str
    zh: str
    show: Callable[[int], str] = lambda v: ''


def _enum(table, unit=''):
    return lambda v: f'{table[v]}{unit}' if v in table else '?'


def _rsw(v):
    return ', '.join(PACKETS[0x50 + b] for b in range(11) if v >> b & 1) or 'nothing'


def _ascii(v):
    return ''.join(chr(c) if 32 <= c < 127 else '.' for c in (v & 0xFF, v >> 8))


REGISTERS: List[Reg] = [
    Reg(0x02, 'RSW', 'RW', False, 'output packets (bit n = 0x50+n)', '輸出封包（bit n = 0x50+n）', _rsw),
    Reg(0x03, 'RRATE', 'RW', False, 'output rate', '輸出頻率', _enum(RATES, ' Hz')),
    Reg(0x04, 'BAUD', 'RW', False, 'baud rate (the tools follow it)', '序列埠速率（工具會跟著切換）',
        _enum(BAUD_CODES)),
    Reg(0x05, 'AXOFFSET', 'RW', True, 'accelerometer offset x (LSB)', '加速度計偏移 x（LSB）'),
    Reg(0x06, 'AYOFFSET', 'RW', True, 'accelerometer offset y (LSB)', '加速度計偏移 y（LSB）'),
    Reg(0x07, 'AZOFFSET', 'RW', True, 'accelerometer offset z (LSB)', '加速度計偏移 z（LSB）'),
    Reg(0x08, 'GXOFFSET', 'RW', True, 'gyroscope offset x (LSB; the module updates it when still)',
        '陀螺儀偏移 x（LSB；靜止時模組自己更新）'),
    Reg(0x09, 'GYOFFSET', 'RW', True, 'gyroscope offset y (LSB)', '陀螺儀偏移 y（LSB）'),
    Reg(0x0A, 'GZOFFSET', 'RW', True, 'gyroscope offset z (LSB)', '陀螺儀偏移 z（LSB）'),
    Reg(0x0B, 'HXOFFSET', 'RW', True, 'magnetometer offset x (LSB)', '磁力計偏移 x（LSB）'),
    Reg(0x0C, 'HYOFFSET', 'RW', True, 'magnetometer offset y (LSB)', '磁力計偏移 y（LSB）'),
    Reg(0x0D, 'HZOFFSET', 'RW', True, 'magnetometer offset z (LSB)', '磁力計偏移 z（LSB）'),
    Reg(0x1A, 'IICADDR', 'RO', False, 'I2C address', 'I2C 位址', lambda v: f'0x{v:02X}'),
    Reg(0x1B, 'LEDOFF', 'RW', False, 'LED (1 = off)', 'LED（1 = 關）', _enum({0: 'on', 1: 'off'})),
    Reg(0x1C, 'MAGRANGX', 'RO', False, 'magnetometer range x (from its calibration)', '磁力計範圍 x（校正得到）'),
    Reg(0x1D, 'MAGRANGY', 'RO', False, 'magnetometer range y', '磁力計範圍 y'),
    Reg(0x1E, 'MAGRANGZ', 'RO', False, 'magnetometer range z', '磁力計範圍 z'),
    Reg(0x1F, 'BANDWIDTH', 'RW', False, 'internal filter bandwidth', '內部濾波頻寬', _enum(BANDWIDTHS, ' Hz')),
    Reg(0x20, 'GYRORANGE', 'RO', False, 'gyroscope range (fixed)', '陀螺儀量程（固定）', _enum(GYRO_RANGES, ' deg/s')),
    Reg(0x21, 'ACCRANGE', 'RO', False, 'accelerometer range (fixed)', '加速度計量程（固定）', _enum(ACC_RANGES, ' g')),
    Reg(0x23, 'ORIENT', 'RW', False, 'mounting', '安裝方向', _enum(ORIENTS)),
    Reg(0x24, 'AXIS6', 'RW', False, 'fusion algorithm', '融合演算法', _enum(ALGORITHMS)),
    Reg(0x2E, 'VERSION', 'RO', False, 'firmware version', '韌體版本', lambda v: f'0x{v:04X}'),
    Reg(0x40, 'TEMP', 'RO', True, 'temperature', '溫度', lambda v: f'{v / 100:.2f} °C'),
    Reg(0x61, 'GYROCALITHR', 'RW', False, 'gyro still threshold (0 does not turn the still zeroing off)',
        '陀螺儀靜止門檻（設 0 也關不掉靜止歸零）'),
    Reg(0x63, 'GYROCALTIME', 'RW', False, 'gyro still time: still this long, the module re-estimates the '
        'gyro offsets (0x08-0x0A) and all three axes read 0',
        '陀螺儀靜止判定時間：靜止這麼久，模組重新估陀螺儀偏移（0x08–0x0A），三軸輸出 0', lambda v: f'{v} ms'),
    Reg(0x6B, 'TIMEZONE', 'RO', False, 'GPS time zone (12 = UTC)', 'GPS 時區（12 = UTC）',
        lambda v: f'UTC{v - 12:+d}'),
    Reg(0x6E, 'WZTIME', 'RW', False, 'z rate zeroing time (inferred name)', 'z 軸角速度歸零判定時間（名稱推測）',
        lambda v: f'{v} ms'),
    Reg(0x6F, 'WZSTATIC', 'RW', False, 'z rate zeroing threshold (inferred name)', 'z 軸角速度歸零門檻（名稱推測）'),
    Reg(0x79, 'XREFROLL', 'RO', True, 'roll reference', 'roll 參考值'),
    Reg(0x7A, 'YREFPITCH', 'RO', True, 'pitch reference', 'pitch 參考值'),
] + [Reg(0x7F + i, f'NUMBERID{i + 1}', 'RO', False, 'serial number', '序號', _ascii) for i in range(6)]
REG = {r.addr: r for r in REGISTERS}


class ImuError(RuntimeError):
    pass


def frames(buf: bytearray, errors: List[int]) -> List[Tuple[int, Tuple[int, int, int, int]]]:
    """Take every checksum-valid packet out of buf (in place); errors[0] counts bad checksums."""
    out, pos, n = [], 0, len(buf)
    while pos < n:
        if buf[pos] != 0x55:
            pos += 1
            continue
        if n - pos < 2:
            break
        if not 0x50 <= buf[pos + 1] <= 0x5F:
            pos += 1
            continue
        if n - pos < 11:
            break
        f = buf[pos:pos + 11]
        if sum(f[:10]) & 0xFF != f[10]:
            errors[0] += 1
            pos += 1
            continue
        d = [f[2 + 2 * i] | f[3 + 2 * i] << 8 for i in range(4)]
        out.append((f[1], tuple(x - 65536 if x & 0x8000 else x for x in d)))
        pos += 11
    del buf[:pos]
    return out


def command(reg: int, value: int) -> bytes:
    value &= 0xFFFF
    return bytes([0xFF, 0xAA, reg, value & 0xFF, value >> 8])


def decode(kind: int, d) -> Optional[Tuple[float, ...]]:
    """A packet's values in SI-ish units, or None for the types the tools don't use."""
    if kind == 0x51:    # m/s^2 and deg C
        return d[0] * ACC_SCALE * G, d[1] * ACC_SCALE * G, d[2] * ACC_SCALE * G, d[3] / 100.0
    if kind == 0x52:    # deg/s
        return d[0] * GYRO_SCALE, d[1] * GYRO_SCALE, d[2] * GYRO_SCALE
    if kind == 0x53:    # roll, pitch, yaw deg
        return d[0] * ANGLE_SCALE, d[1] * ANGLE_SCALE, d[2] * ANGLE_SCALE
    if kind == 0x54:    # LSB
        return float(d[0]), float(d[1]), float(d[2])
    if kind == 0x59:    # w x y z
        return tuple(x * QUAT_SCALE for x in d)
    return None


def find_ports() -> List[str]:
    """Every USB serial port, each once: the names udev rules give (a link in a /dev folder) first, then
    /dev/serial/by-id, then ttyUSB / ttyACM."""
    links = [p for p in sorted(glob.glob('/dev/*/*')) if os.path.islink(p)
             and not p.startswith(('/dev/char/', '/dev/serial/'))
             and re.fullmatch(r'tty(USB|ACM)\d+', os.path.basename(os.path.realpath(p)))]
    seen, out = set(), []
    for p in links + sorted(glob.glob('/dev/serial/by-id/*')) + sorted(glob.glob('/dev/ttyUSB*') +
                                                                       glob.glob('/dev/ttyACM*')):
        real = os.path.realpath(p)
        if real not in seen:
            seen.add(real)
            out.append(p)
    return out


def count_frames(port: str, baud: int, seconds: float = 0.35) -> int:
    try:
        with serial.Serial(port, baud, timeout=0.05, exclusive=True) as s:
            s.reset_input_buffer()
            buf, errors, n, end = bytearray(), [0], 0, time.time() + seconds
            while time.time() < end:
                buf += s.read(4096)
                n += len(frames(buf, errors))
            return n
    except serial.SerialException as e:
        raise ImuError(busy_hint(port, e)) from e


def busy_hint(port: str, e: Exception) -> str:
    text = str(e)
    if 'lock' in text.lower() or 'busy' in text.lower():
        return (f'{port} is in use (the ros2_control IMU? ros2 control set_hardware_component_state '
                f'imu unconfigured): {text}')
    return f'{port}: {text}'


def detect(port: str, bauds: Iterable[int] = BAUDS) -> int:
    for b in bauds:
        if count_frames(port, b) >= 3:
            return b
    raise ImuError(f'{port}: no WitMotion packets at any of {", ".join(map(str, bauds))} baud')


@dataclass
class Stats:
    n: int
    mean: List[float]
    std: List[float]
    lo: List[float]
    hi: List[float]
    zero: float = 0.0           # fraction of samples with every component exactly 0


class Cmp10a:
    """One module. A reader thread decodes everything it sends; register reads and writes go
    through the same port between packets."""

    def __init__(self):
        self.ser: Optional[serial.Serial] = None
        self.port = ''
        self.baud = 0
        self.latest: Dict[int, Tuple[float, Tuple[float, ...]]] = {}
        self.history: Dict[int, collections.deque] = collections.defaultdict(
            lambda: collections.deque(maxlen=int(HISTORY_S * 220)))
        self.checksum_errors = 0
        self.frames_total = 0
        self._replies: 'queue.Queue[Tuple[int, ...]]' = queue.Queue()
        self._io = threading.Lock()       # one command / register exchange at a time
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self.reader_error: Optional[str] = None

    # ---------------- connection ----------------
    @property
    def is_open(self) -> bool:
        return self.ser is not None and self.ser.is_open

    def open(self, port: str, baud: Optional[int] = None) -> int:
        self.close()
        baud = baud or detect(port)
        try:
            self.ser = serial.Serial(port, baud, timeout=0.02, exclusive=True)
        except serial.SerialException as e:
            raise ImuError(busy_hint(port, e)) from e
        self.port, self.baud = port, baud
        self.latest.clear()
        self.history.clear()
        self.checksum_errors = self.frames_total = 0
        self.reader_error = None
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        return baud

    def close(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        self._thread = None
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def _reader(self):
        buf, errors = bytearray(), [0]
        while not self._stop.is_set():
            try:    # whatever has arrived, as soon as anything has: each packet gets its own time
                chunk = self.ser.read(max(1, self.ser.in_waiting))
            except Exception as e:      # unplugged
                self.reader_error = str(e)
                return
            if not chunk:
                continue
            now = time.time()
            buf += chunk
            for kind, d in frames(buf, errors):
                self.frames_total += 1
                if kind == 0x5F:
                    self._replies.put(tuple(x & 0xFFFF for x in d))
                    continue
                values = decode(kind, d)
                if values is not None:
                    self.latest[kind] = (now, values)
                    self.history[kind].append((now, values))
            self.checksum_errors = errors[0]

    def _require(self):
        if not self.is_open:
            raise ImuError('not connected')

    # ---------------- registers ----------------
    def read_block(self, start: int, retries: int = 3) -> Tuple[int, int, int, int]:
        """Registers start..start+3 (unsigned 16-bit)."""
        self._require()
        with self._io:
            for _ in range(retries):
                while not self._replies.empty():
                    self._replies.get_nowait()
                self.ser.write(command(0x27, start))
                self.ser.flush()
                try:
                    return self._replies.get(timeout=0.3)
                except queue.Empty:
                    continue
        raise ImuError(f'no answer reading register 0x{start:02X}')

    def read(self, addrs: Iterable[int]) -> Dict[int, Optional[int]]:
        """Unsigned values of these registers (None where the module didn't answer)."""
        want, out = sorted(set(addrs)), {}
        for a in want:
            if a in out:
                continue
            try:
                block = self.read_block(a)
            except ImuError:
                out[a] = None
                continue
            for i in range(4):
                if a + i in want:
                    out[a + i] = block[i]
        return out

    def _send(self, *packets: bytes, pause: float = 0.12):
        for p in packets:
            self.ser.write(p)
            self.ser.flush()
            time.sleep(pause)

    def write(self, reg: int, value: int):
        """Unlock, then write one register to RAM. BAUD goes through set_baud()."""
        self._require()
        if reg == REG_BAUD:
            raise ImuError('use set_baud() for BAUD: the port has to follow it')
        with self._io:
            self._send(UNLOCK, command(reg, value))

    def save(self):
        """Store the module's current settings (RAM) to flash."""
        self._require()
        with self._io:
            self._send(UNLOCK, command(REG_SAVE, 0x0000), pause=0.8)

    def set_baud(self, baud: int):
        """Switch the module and this port to baud (RAM; save() keeps it). Goes back if no packet
        arrives at the new rate."""
        self._require()
        code = {v: k for k, v in BAUD_CODES.items()}.get(baud)
        if code is None:
            raise ImuError(f'{baud}: not a rate the module has')
        old = self.baud
        with self._io:
            self._send(UNLOCK, command(REG_BAUD, code))
            self.ser.baudrate = baud
            self.baud = baud
        time.sleep(0.1)     # a chunk read at the old rate may still be in the parser: don't count it
        before = self.frames_total
        time.sleep(0.6)     # at the wrong rate the bytes fail the checksum, so nothing counts
        if self.frames_total - before < 3:
            with self._io:
                self.ser.baudrate = old
                self.baud = old
            raise ImuError(f'no packets at {baud} baud; the port is back at {old}')

    def calibrate(self, mode: int, seconds: float):
        """CALSW mode, wait, back to normal (RAM; save() keeps the result)."""
        self._require()
        with self._io:
            self._send(UNLOCK, command(REG_CALSW, mode))
        time.sleep(seconds)
        with self._io:
            self._send(UNLOCK, command(REG_CALSW, CAL_NORMAL))

    def factory_reset(self) -> int:
        """Every register back to the factory's (9600 baud, 10 Hz), then reconnect; the new baud."""
        self._require()
        with self._io:
            self._send(UNLOCK, command(REG_SAVE, 0x0001), pause=1.5)
        port = self.port
        self.close()
        return self.open(port)

    # ---------------- data ----------------
    def rates(self, window: float = 2.0) -> Dict[int, float]:
        now, out = time.time(), {}
        for kind, h in list(self.history.items()):
            ts = [t for t, _ in list(h) if t >= now - window]
            out[kind] = len(ts) / window if ts else 0.0
        return out

    def window(self, kind: int, seconds: float) -> List[Tuple[float, Tuple[float, ...]]]:
        h = list(self.history.get(kind, ()))
        if not h:
            return []
        t0 = h[-1][0] - seconds
        return [s for s in h if s[0] >= t0]

    def stats(self, kind: int, seconds: float, components: int = 3) -> Optional[Stats]:
        w = self.window(kind, seconds)
        if len(w) < 2:
            return None
        cols = list(zip(*[v[:components] for _, v in w]))
        return Stats(len(w), [statistics.fmean(c) for c in cols], [statistics.pstdev(c) for c in cols],
                     [min(c) for c in cols], [max(c) for c in cols],
                     sum(all(x == 0 for x in v[:components]) for _, v in w) / len(w))


def tilt_deg(acc: List[float]) -> float:
    """Angle between the measured specific force and the module's +z."""
    n = math.sqrt(sum(a * a for a in acc))
    return math.degrees(math.acos(max(-1.0, min(1.0, acc[2] / n)))) if n else float('nan')


def main():
    ap = argparse.ArgumentParser(description='Read-only look at a CMP10A: settings, rates, still statistics.')
    ap.add_argument('--port', default='', help='default: the first USB serial port')
    ap.add_argument('--baud', type=int, default=0, help='default: detect')
    args = ap.parse_args()
    port = args.port or (find_ports() or [''])[0]
    if not port:
        sys.exit('no USB serial port')
    imu = Cmp10a()
    try:
        baud = imu.open(port, args.baud or None)
        print(f'{port} ({os.path.realpath(port)}) at {baud} baud')
        values = imu.read(r.addr for r in REGISTERS)
        for r in REGISTERS:
            v = values.get(r.addr)
            if v is None:
                print(f'  0x{r.addr:02X} {r.name:12s} no answer')
                continue
            s = v - 65536 if r.signed and v & 0x8000 else v
            print(f'  0x{r.addr:02X} {r.name:12s} {s:6d}  {r.show(v):36s} {r.en}')
        time.sleep(2.0)
        print('rates: ' + ', '.join(f'0x{k:02X} {PACKETS.get(k, "?")} {v:.1f} Hz'
                                    for k, v in sorted(imu.rates().items())))
        acc, gyro = imu.stats(0x51, 2.0), imu.stats(0x52, 2.0)
        if acc:
            print(f'still 2 s: acceleration mean {[round(x, 3) for x in acc.mean]} m/s^2, std '
                  f'{[round(x, 4) for x in acc.std]}, tilt {tilt_deg(acc.mean):.2f} deg')
        if gyro:
            print(f'           angular velocity mean {[round(x, 3) for x in gyro.mean]} deg/s, std '
                  f'{[round(x, 3) for x in gyro.std]}, all-zero {gyro.zero:.0%}')
        print(f'checksum errors {imu.checksum_errors}')
    except ImuError as e:
        sys.exit(str(e))
    finally:
        imu.close()


if __name__ == '__main__':
    main()
