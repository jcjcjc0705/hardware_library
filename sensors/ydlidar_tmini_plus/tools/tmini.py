#!/usr/bin/env python3
"""YDLIDAR T-mini Plus over its USB adapter (CP2102, 230400 8N1): the library behind tmini_ui.py.

    python3 tmini.py [--port /dev/ttyUSB0] [--seconds 3]     read-only: info, health, frequency, scans

The protocol as YDLidar-SDK speaks it (src/YDlidarDriver.cpp). Commands are A5 <cmd>; answers A5 5A <size: 30 bits LE> <type> <payload>:
  0x90 device info  type 04, 20 bytes: model, firmware (minor, major), hardware, serial (16 digits)
  0x92 health       type 06, 3 bytes: status (0 good, 2 error), error code
  0x0D frequency    type 04, uint32 in 1/100 Hz; 0x0B, 0x0C (+-1 Hz) and 0x09, 0x0A (+-0.1 Hz)
                    answer the new one
  0x60 scan         type 81, then scan packets; 0x65 stops (no answer); 0x80 restarts the LiDAR
Scan packets: AA 55, CT (bit 0: the first packet of a turn; bits 1-7 the scan frequency in 0.1 Hz),
LSN (points), FSA, LSA (bit 0 set; angle = value >> 1, in 1/64 deg), CS (the XOR of the header's
16-bit words, then per point its intensity byte and its distance word), and per point: intensity
(8 bits), distance (16 bits LE: bits 2-15 in 1/4 mm; bits 0-1 a flag, 2 glass, 3 sunlight). Point i
is at FSA + i * (LSA - FSA) / (LSN - 1); the T-mini needs no angle correction.

Angles here are the LiDAR's own (raw, clockwise, 0 deg at its mark). The ROS driver publishes them
turned by 180 deg and mirrored (tmini_plus.yaml: reversion, inverted), counter-clockwise in its frame:
ros_angle(raw) = 180 - raw, in -180..180. ignore_array is in ROS angles.

The port is opened exclusively (flock): while a driver that locks it has it, this can't open it.
"""
from __future__ import annotations

import argparse
import collections
import glob
import math
import os
import queue
import re
import struct
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Iterable, List, Optional, Sequence, Tuple

import serial

BAUD = 230400
SYNC = 0xA5
CMD_SCAN, CMD_STOP, CMD_FORCE_STOP, CMD_RESTART = 0x60, 0x65, 0x00, 0x80
CMD_INFO, CMD_HEALTH = 0x90, 0x92
CMD_FREQ = 0x0D
FREQ_STEPS = {1.0: 0x0B, -1.0: 0x0C, 0.1: 0x09, -0.1: 0x0A}
ANS_INFO, ANS_HEALTH, ANS_SCAN = 0x04, 0x06, 0x81
MODELS = {140: 'T-mini', 150: 'T-mini Pro', 151: 'T-mini Plus', 152: 'T-mini Plus SH'}
FREQ_MIN, FREQ_MAX = 6.0, 12.0          # data sheet: 6-12 Hz
RANGE_MIN, RANGE_MAX = 0.05, 12.0       # m, data sheet
FLAG_GLASS, FLAG_SUN = 2, 3
HEALTH = {0: 'good', 1: 'warning', 2: 'error'}
PACKET_HEADER = 10
POINT_BYTES = 3                         # intensity_bit 8
MAX_POINTS = 80                         # per packet (the SDK's TRI_PACKMAXNODES)


class LidarError(Exception):
    pass


def command(cmd: int) -> bytes:
    return bytes([SYNC, cmd])


def ros_angle(raw_deg: float) -> float:
    """The LiDAR's own angle -> the angle the ROS driver publishes (reversion + inverted), -180..180."""
    a = (180.0 - raw_deg) % 360.0
    return a - 360.0 if a > 180.0 else a


def raw_angle(ros_deg: float) -> float:
    return (180.0 - ros_deg) % 360.0


# ---------------------------------------------------------------- answers
def answer(kind: int, payload: bytes) -> bytes:
    """An answer as the LiDAR sends it (for tests)."""
    return bytes([SYNC, 0x5A]) + struct.pack('<I', len(payload)) + bytes([kind]) + payload


class AnswerParser:
    """Finds A5 5A <size> <type> <payload> in a byte stream."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes) -> List[Tuple[int, bytes]]:
        self.buf += data
        out = []
        while True:
            i = self.buf.find(b'\xa5\x5a')
            if i < 0:
                del self.buf[:max(0, len(self.buf) - 1)]
                return out
            if len(self.buf) - i < 7:
                del self.buf[:i]
                return out
            size = struct.unpack_from('<I', self.buf, i + 2)[0] & 0x3FFFFFFF
            kind = self.buf[i + 6]
            if size > 64:                       # not an answer: scan data that happens to hold A5 5A
                del self.buf[:i + 1]
                continue
            if len(self.buf) - i < 7 + size:
                del self.buf[:i]
                return out
            out.append((kind, bytes(self.buf[i + 7:i + 7 + size])))
            del self.buf[:i + 7 + size]


@dataclass
class DeviceInfo:
    model: int
    firmware: str
    hardware: int
    serial: str

    @property
    def model_name(self) -> str:
        return MODELS.get(self.model, f'model {self.model}')


def parse_info(payload: bytes) -> DeviceInfo:
    if len(payload) < 20:
        raise LidarError(f'device info: {len(payload)} bytes, expected 20')
    fw = struct.unpack_from('<H', payload, 1)[0]
    return DeviceInfo(model=payload[0], firmware=f'{fw >> 8}.{fw & 0xFF}', hardware=payload[3],
                      serial=''.join(f'{b:X}' for b in payload[4:20]))


def parse_health(payload: bytes) -> Tuple[int, int]:
    if len(payload) < 3:
        raise LidarError(f'health: {len(payload)} bytes, expected 3')
    return payload[0], struct.unpack_from('<H', payload, 1)[0]


def parse_frequency(payload: bytes) -> float:
    if len(payload) < 4:
        raise LidarError(f'frequency: {len(payload)} bytes, expected 4')
    return struct.unpack_from('<I', payload)[0] / 100.0


# ---------------------------------------------------------------- scan packets
def checksum(buf: bytes, start: int, count: int) -> int:
    cs = 0
    for w in struct.unpack_from('<4H', buf, start):
        cs ^= w
    o = start + PACKET_HEADER
    for _ in range(count):
        cs ^= buf[o]
        cs ^= buf[o + 1] | (buf[o + 2] << 8)
        o += POINT_BYTES
    return cs


def packet(start: bool, freq_hz: float, first_deg: float, last_deg: float,
           points: Sequence[Tuple[float, int, int]]) -> bytes:
    """A scan packet as the LiDAR sends it (for tests): points are (distance m, intensity, flag)."""
    ct = (1 if start else 0) | (int(round(freq_hz * 10)) << 1)
    fsa = (int(round(first_deg * 64)) << 1) | 1
    lsa = (int(round(last_deg * 64)) << 1) | 1
    body = b''.join(bytes([q]) + struct.pack('<H', (int(round(d * 4000)) & 0xFFFC) | f) for d, q, f in points)
    head = struct.pack('<HBBHH', 0x55AA, ct & 0xFF, len(points), fsa & 0xFFFF, lsa & 0xFFFF)
    buf = head + b'\0\0' + body
    return head + struct.pack('<H', checksum(buf, 0, len(points))) + body


@dataclass
class Turn:
    """One revolution: the LiDAR's own angles (deg), distances (m, 0 = no echo), intensities, flags."""
    t: float                    # host time its first packet arrived
    freq: float                 # Hz, as the LiDAR reports it in that packet
    angles: List[float] = field(default_factory=list)
    dists: List[float] = field(default_factory=list)
    intens: List[int] = field(default_factory=list)
    flags: List[int] = field(default_factory=list)

    def __len__(self):
        return len(self.angles)

    @property
    def valid(self) -> int:
        return sum(1 for d in self.dists if d > 0)


class ScanParser:
    """Bytes in, whole turns out: a turn starts at a packet with CT bit 0 and ends at the next one."""

    def __init__(self):
        self.buf = bytearray()
        self.turn: Optional[Turn] = None
        self.packets = 0
        self.checksum_errors = 0
        self.skipped = 0            # bytes outside packets

    def feed(self, data: bytes, t: Optional[float] = None) -> List[Turn]:
        t = time.monotonic() if t is None else t
        buf = self.buf
        buf += data
        out = []
        i = 0
        n = len(buf)
        while True:
            j = buf.find(b'\xaa\x55', i)
            if j < 0:
                keep = n - 1 if n and buf[-1] == 0xAA else n
                self.skipped += keep - i
                i = keep
                break
            self.skipped += j - i
            i = j
            if n - i < PACKET_HEADER:
                break
            ct, count = buf[i + 2], buf[i + 3]
            fsa, lsa, cs = struct.unpack_from('<3H', buf, i + 4)
            if count == 0 or count > MAX_POINTS or not (fsa & 1 and lsa & 1):
                i += 1
                continue
            end = i + PACKET_HEADER + count * POINT_BYTES
            if end > n:
                break
            if checksum(buf, i, count) != cs:
                self.checksum_errors += 1
                i += 1
                continue
            self.packets += 1
            if ct & 1:
                if self.turn is not None and len(self.turn):
                    out.append(self.turn)
                self.turn = Turn(t=t, freq=(ct >> 1) / 10.0)
            if self.turn is not None:
                self._add(self.turn, buf, i, count, fsa, lsa)
            i = end
        del buf[:i]
        return out

    @staticmethod
    def _add(turn: Turn, buf, i, count, fsa, lsa):
        sa = (fsa >> 1) / 64.0
        ea = (lsa >> 1) / 64.0
        if ea < sa:
            ea += 360.0
        step = (ea - sa) / (count - 1) if count > 1 else 0.0
        o = i + PACKET_HEADER
        for k in range(count):
            q = buf[o]
            d = buf[o + 1] | (buf[o + 2] << 8)
            a = sa + step * k
            if a >= 360.0:
                a -= 360.0
            turn.angles.append(a)
            turn.dists.append((d & 0xFFFC) / 4000.0)
            turn.intens.append(q)
            turn.flags.append(d & 0x3)
            o += POINT_BYTES


# ---------------------------------------------------------------- analysis
def nearest(turn: Turn, min_range: float = RANGE_MIN) -> Optional[Tuple[float, float]]:
    """(raw angle deg, distance m) of the closest echo, or None."""
    best = None
    for a, d in zip(turn.angles, turn.dists):
        if d >= min_range and (best is None or d < best[1]):
            best = (a, d)
    return best


def blocked_ranges(turns: Sequence[Turn], near: float = 0.2, share: float = 0.8, bin_deg: float = 1.0,
                   margin: float = 1.0) -> List[Tuple[float, float]]:
    """ROS angle ranges (deg, ascending pairs in -180..180) where an echo closer than `near` m comes
    in at least `share` of the turns: what blocks the view next to the LiDAR (a guard's pillars),
    widened by `margin` on each side. A range across +-180 comes back as two."""
    if not turns:
        return []
    bins = int(round(360.0 / bin_deg))
    hits = [0] * bins
    for turn in turns:
        seen = set()
        for a, d in zip(turn.angles, turn.dists):
            if 0 < d < near:
                seen.add(int((ros_angle(a) + 180.0) / bin_deg) % bins)
        for b in seen:
            hits[b] += 1
    blocked = [h >= share * len(turns) for h in hits]
    if all(blocked):
        return [(-180.0, 180.0)]
    # runs of blocked bins, starting from an open one so a run never wraps
    start = blocked.index(False)
    runs, run = [], None
    for k in range(1, bins + 1):
        b = (start + k) % bins
        if blocked[b]:
            run = [b, b] if run is None else [run[0], b]
        elif run is not None:
            runs.append(run)
            run = None
    out = []
    for first, last in runs:
        lo = -180.0 + first * bin_deg - margin
        length = ((last - first) % bins + 1) * bin_deg + 2 * margin
        hi = lo + length
        if lo < -180.0:
            out += [(lo + 360.0, 180.0), (-180.0, hi)]
        elif hi > 180.0:
            out += [(lo, 180.0), (-180.0, hi - 360.0)]
        else:
            out.append((lo, hi))
    merged: List[Tuple[float, float]] = []
    for a, b in sorted(out):              # the margins can make neighbours overlap
        if merged and a <= merged[-1][1]:
            merged[-1] = (merged[-1][0], max(merged[-1][1], b))
        else:
            merged.append((a, b))
    return [(round(a, 1), round(b, 1)) for a, b in merged]


def wrap180(deg: float) -> float:
    a = (deg + 180.0) % 360.0 - 180.0
    return 180.0 if a == -180.0 and deg > 0 else a


def circular_mean(degs: Sequence[float]) -> Optional[float]:
    if not degs:
        return None
    s = sum(math.sin(math.radians(a)) for a in degs)
    c = sum(math.cos(math.radians(a)) for a in degs)
    return math.degrees(math.atan2(s, c))


def mount_rpy(flipped: bool, front_deg: float) -> str:
    """The URDF rpy of a LiDAR that sees the robot's front at ROS angle front_deg; flipped: mounted upside down
    (turned over about x).
    Upright (rpy 0 0 yaw) a scan angle a is base angle a + yaw; turned over about x (pi 0 yaw) it is
    yaw - a. Either way the front (base angle 0) must come out at front_deg."""
    if flipped:
        return f'3.14159265 0 {math.radians(wrap180(front_deg)):.4f}'
    return f'0 0 {math.radians(wrap180(-front_deg)):.4f}'


def turn_check(flipped: bool, front_deg: float, left_deg: float) -> Tuple[float, float, bool]:
    """(left - front, what it should be, whether it is close): an object moved from the robot's front to
    its left goes +90 deg in an upright LiDAR's scan, -90 in a turned-over one. Off by 180 means the
    scan is mirrored (reversion / inverted) or the LiDAR sits the other way up."""
    diff = wrap180(left_deg - front_deg)
    expected = -90.0 if flipped else 90.0
    return diff, expected, abs(wrap180(diff - expected)) < 30.0


def ignore_string(ranges: Iterable[Tuple[float, float]]) -> str:
    """ranges -> tmini_plus.yaml's ignore_array: "a1,a2,b1,b2" """
    return ','.join(f'{v:g}' for a, b in ranges for v in (a, b))


def parse_ignore(text: str) -> List[Tuple[float, float]]:
    values = [float(v) for v in text.replace(' ', '').split(',') if v]
    if len(values) % 2:
        raise ValueError(f'ignore_array {text!r}: needs pairs')
    return [(values[k], values[k + 1]) for k in range(0, len(values), 2)]


# ---------------------------------------------------------------- a settings file
# The driver's settings with frequency and ignore_array (a LiDAR's own file can hold just those two).
CONFIG = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'tmini_plus.yaml'))


def read_config(path: str) -> dict:
    """{'frequency': float, 'ignore_array': str} from a settings file (only the keys it has)."""
    out = {}
    try:
        with open(path) as f:
            for line in f:
                m = re.match(r'\s*(frequency|ignore_array):\s*(.*?)\s*(#.*)?$', line)
                if m:
                    value = m.group(2)
                    out[m.group(1)] = float(value) if m.group(1) == 'frequency' else value.strip('"\'')
    except OSError:
        pass
    return out


def write_config(path: str, frequency: Optional[float] = None, ignore: Optional[str] = None):
    """Change frequency and/or ignore_array in a settings file, keeping its comments."""
    with open(path) as f:
        lines = f.read().split('\n')
    for key, value in (('frequency', None if frequency is None else f'{frequency:.1f}'),
                       ('ignore_array', None if ignore is None else f'"{ignore}"')):
        if value is None:
            continue
        for k, line in enumerate(lines):
            m = re.match(rf'(\s*{key}:\s*)(.*?)(\s*#.*)?$', line)
            if m:
                lines[k] = m.group(1) + value + (m.group(3) or '')
                break
        else:
            raise LidarError(f'{path}: no {key} line')
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        f.write('\n'.join(lines))
    os.replace(tmp, path)


# ---------------------------------------------------------------- the device
def udev_names(port: str) -> List[str]:
    """The names udev rules give the port's device (links in a /dev folder, not /dev/serial or /dev/char)."""
    real = os.path.realpath(port)
    return [p for p in sorted(glob.glob('/dev/*/*')) if os.path.islink(p)
            and not p.startswith(('/dev/char/', '/dev/serial/')) and os.path.realpath(p) == real]


def port_name(port: str) -> str:
    """The port's udev name (its link's file name), '' when it has none."""
    names = [port] if port in udev_names(port) else udev_names(port)
    return os.path.basename(names[0]) if names else ''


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


def busy_hint(port: str, e: Exception) -> str:
    text = str(e)
    if 'lock' in text.lower() or 'busy' in text.lower():
        return f'{port} is in use (by a driver?): {text}'
    return f'{port}: {text}'


class Tmini:
    """One LiDAR. A reader thread takes everything it sends: answers while a command waits for one,
    turns while it scans. Commands other than scan and stop are sent with the scan stopped."""

    HISTORY = 300               # turns kept: 30 s at 10 Hz

    def __init__(self):
        self.ser: Optional[serial.Serial] = None
        self.port = ''
        self.scanning = False
        self.parser = ScanParser()
        self.turns: 'collections.deque[Turn]' = collections.deque(maxlen=self.HISTORY)
        self.bytes_in = 0
        self.reader_error: Optional[str] = None
        self._answers = AnswerParser()
        self._replies: 'queue.Queue[Tuple[int, bytes]]' = queue.Queue()
        self._waiting = False
        self._io = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._new = threading.Condition()

    # ---------------- connection
    @property
    def is_open(self) -> bool:
        return self.ser is not None and self.ser.is_open

    def open(self, port: str):
        self.close()
        try:
            self.ser = serial.Serial(port, BAUD, timeout=0.02, exclusive=True)
        except serial.SerialException as e:
            raise LidarError(busy_hint(port, e)) from e
        self.port = port
        self.reader_error = None
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        self.stop()                         # it may still scan from before

    def close(self):
        if self.is_open and self.reader_error is None:
            try:
                self.stop()
            except Exception:
                pass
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
        self.scanning = False

    def _reader(self):
        while not self._stop.is_set():
            try:
                chunk = self.ser.read(max(1, self.ser.in_waiting))
            except Exception as e:      # unplugged
                self.reader_error = str(e)
                self.scanning = False
                return
            if not chunk:
                continue
            t = time.monotonic()
            self.bytes_in += len(chunk)
            if self._waiting:
                for reply in self._answers.feed(chunk):
                    self._replies.put(reply)
            if self.scanning:
                turns = self.parser.feed(chunk, t)
                if turns:
                    with self._new:
                        self.turns.extend(turns)
                        self._new.notify_all()

    def _require(self):
        if not self.is_open:
            raise LidarError('not connected')
        if self.reader_error:
            raise LidarError(f'{self.port}: {self.reader_error}')

    # ---------------- commands
    def _send(self, cmd: int):
        self.ser.write(command(cmd))
        self.ser.flush()

    def _ask(self, cmd: int, kind: int, timeout: float = 0.5) -> bytes:
        while not self._replies.empty():
            self._replies.get_nowait()
        self._answers = AnswerParser()
        self._waiting = True
        try:
            self._send(cmd)
            end = time.monotonic() + timeout
            while True:
                left = end - time.monotonic()
                if left <= 0:
                    raise LidarError(f'no answer to A5 {cmd:02X} in {timeout:.1f} s')
                try:
                    got, payload = self._replies.get(timeout=left)
                except queue.Empty:
                    continue
                if got == kind:
                    return payload
        finally:
            self._waiting = False

    def _stopped(self):
        """Stop scanning for a command; -> whether it was scanning."""
        was = self.scanning
        if was:
            self._stop_scan()
        return was

    def _stop_scan(self):
        self._send(CMD_FORCE_STOP)
        time.sleep(0.005)
        self._send(CMD_STOP)
        self.scanning = False
        time.sleep(0.05)
        self.ser.reset_input_buffer()

    def stop(self):
        self._require()
        with self._io:
            self._stop_scan()

    def start(self):
        """Start scanning: the motor spins up, turns come in after about 0.3 s."""
        self._require()
        with self._io:
            self._start()

    def _start(self):
        self.parser = ScanParser()
        self.scanning = True            # the answer is followed right away by scan packets
        try:
            self._ask(CMD_SCAN, ANS_SCAN, timeout=1.0)
        except LidarError:
            self.scanning = False
            raise

    def _command(self, fn):
        self._require()
        with self._io:
            was = self._stopped()
            try:
                return fn()
            finally:
                if was:
                    self._start()

    def info(self) -> DeviceInfo:
        return self._command(lambda: parse_info(self._ask(CMD_INFO, ANS_INFO)))

    def health(self) -> Tuple[int, int]:
        return self._command(lambda: parse_health(self._ask(CMD_HEALTH, ANS_HEALTH)))

    def frequency(self) -> float:
        return self._command(lambda: parse_frequency(self._ask(CMD_FREQ, ANS_INFO)))

    def set_frequency(self, hz: float) -> float:
        """Step the scan frequency to hz (6-12) the way the SDK does: whole Hz, then tenths. The
        LiDAR's answer after each step is the new frequency. -> the frequency it ends at."""
        if not FREQ_MIN <= hz <= FREQ_MAX:
            raise LidarError(f'{hz} Hz: the T-mini Plus does {FREQ_MIN:g}-{FREQ_MAX:g} Hz')

        def task():
            now = parse_frequency(self._ask(CMD_FREQ, ANS_INFO))
            for _ in range(40):
                diff = round(hz - now, 2)
                if abs(diff) < 0.05:
                    break
                step = (1.0 if diff > 0 else -1.0) if abs(diff) > 0.95 else (0.1 if diff > 0 else -0.1)
                now = parse_frequency(self._ask(FREQ_STEPS[step], ANS_INFO))
            return now
        return self._command(task)

    def restart(self, wait: float = 2.0):
        """Restart the LiDAR (A5 80): it comes back stopped after about 1 s."""
        self._require()
        with self._io:
            self._stop_scan()
            self._send(CMD_RESTART)
            time.sleep(wait)
            self.ser.reset_input_buffer()

    # ---------------- data
    def wait_turns(self, n: int, timeout: float) -> List[Turn]:
        """The next n turns (or as many as came within timeout)."""
        end = time.monotonic() + timeout
        with self._new:
            first = len(self.turns) and self.turns[-1].t
            got: List[Turn] = []
            while len(got) < n:
                left = end - time.monotonic()
                if left <= 0:
                    break
                self._new.wait(left)
                got = [t for t in self.turns if t.t > first] if first else list(self.turns)
            return got[:n]

    def rate(self, window: float = 2.0) -> float:
        """Turns per second over the last `window` s (host time)."""
        turns = list(self.turns)
        if len(turns) < 2:
            return 0.0
        now = time.monotonic()
        recent = [t.t for t in turns if t.t > now - window]
        if len(recent) < 2:
            return 0.0
        return (len(recent) - 1) / (recent[-1] - recent[0]) if recent[-1] > recent[0] else 0.0


def main():
    ap = argparse.ArgumentParser(description='Read-only check of a T-mini Plus: info, health, frequency, scans.')
    ap.add_argument('--port', default=None, help='default: the first USB serial port')
    ap.add_argument('--seconds', type=float, default=3.0)
    args = ap.parse_args()
    port = args.port or next(iter(find_ports()), None)
    if not port:
        sys.exit('no serial port found')
    lidar = Tmini()
    try:
        lidar.open(port)
        info = lidar.info()
        status, error = lidar.health()
        print(f'{port}: {info.model_name} (model {info.model}), firmware {info.firmware}, hardware {info.hardware}, '
              f'serial {info.serial}')
        print(f'health {HEALTH.get(status, status)} (error code 0x{error:04X}), scan frequency {lidar.frequency():.2f} Hz')
        lidar.start()
        turns = lidar.wait_turns(10_000, args.seconds)
        lidar.stop()
        if len(turns) < 2:
            sys.exit(f'only {len(turns)} turns in {args.seconds:g} s')
        span = turns[-1].t - turns[0].t
        sizes = [len(t) for t in turns]
        valid = [t.valid for t in turns]
        print(f'{len(turns)} turns, {(len(turns) - 1) / span:.2f} Hz (host), {turns[-1].freq:.1f} Hz (reported); '
              f'{min(sizes)}-{max(sizes)} points a turn, {min(valid)}-{max(valid)} with an echo; '
              f'{lidar.parser.checksum_errors} checksum errors in {lidar.parser.packets} packets')
        near = nearest(turns[-1])
        if near:
            print(f'nearest echo: {near[1]:.3f} m at {near[0]:.1f} deg (LiDAR) = {ros_angle(near[0]):.1f} deg (ROS)')
    except LidarError as e:
        sys.exit(str(e))
    finally:
        lidar.close()


if __name__ == '__main__':
    main()
