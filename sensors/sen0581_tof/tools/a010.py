#!/usr/bin/env python3
"""DFRobot SEN0581 = Sipeed MaixSense-A010 3D ToF over USB: the library behind a010_ui.py and the driver.

    python3 a010.py --port /dev/ttyUSB0 [--seconds 3]     settings, then frames (USB output and ISP on only
                                                           while it runs)

USB: the module shows up as an FT2232 (0403:6010, "SIPEED Meta Sense Lite"), two serial ports; the
first (interface 00) talks, the second does nothing. The baud rate set on the port makes no
difference (the link is USB, about 150 kB/s whatever it is set to).

AT commands (the module's AT command manual), each ending in \\r: AT+X? answers
+X=<v>\\r\\nOK\\r\\n, AT+X=<v> answers OK. ISP (0 stop, 1 run), BINN (1: 100x100, 2: 50x50, 4: 25x25),
DISP (bits: 1 LCD, 2 USB, 4 UART), BAUD (the 4-pin UART), UNIT (0: auto, 1-10 mm), FPS (1-19),
ANTIMMI (-1 off, 0 auto, 1-41 manual: against other modules' IR; AT+ANTIMMI? answers the FPS value
whatever it was set to, so it isn't read: not in SETTINGS, and set() takes its OK). AT+COEFF? (not in
that list; Sipeed's ROS driver asks it)
answers +COEFF=1, OK, then JSON: the module's own lens, fx fy u0 v0 in 1/2^18 pixel of the 100x100
image whatever BINN is, and k1 k2 k3 k4_p1 k5_p2 skew (all 0 on ours).

Frames (with DISP's USB bit): 00 FF, length (u16 LE: the 16 info bytes and the pixels), 16 info bytes,
rows x cols pixels (1 byte each), checksum (the low byte of the sum of every byte before it), DD.
Info: command, output mode, sensor temperature, driver temperature, exposure (4 bytes), error code,
reserved, rows, cols, frame id (u16 LE, 12 bits), ISP version, reserved. A pixel p is a distance:
UNIT 0: (p / 5.1)^2 mm (finer up close); UNIT u: p * u mm. p = 0 and p = 255 carry no distance.

Measured (2026-11-30, 100x100): the module sends frames at its own pace, 15-22/s with only
DISP's USB bit (15/s is about 150 kB/s), about 6.9/s with the LCD bit on too (10/s on 2026-11-28). FPS sets
how many it takes: fewer than it sends, and it sends the latest again (the same frame id, sometimes
with the top 20-odd rows already the next frame's: new_frames drops these); more, and the rest are
lost (frame ids). So with the LCD output off: FPS 10 gives 10 new frames/s, FPS 15 15, none lost.
AT+COEFF?: fx = fy = 75.0 on both; u0, v0 49.65, 51.50 and 50.97, 53.50.
Measured (2026-12-16, four modules facing the same desk, README): ANTIMMI manual makes them disturb each
other (each pixel's depth spreads 77-293 mm frame to frame, 7.5-14 mm with one alone); auto (0) keeps
them apart only when it comes from a manual value and their ISPs started apart: not within 0.01 s of
each other (drivers started together), nor 1.5 s (15 frames at FPS 10). Hence isp_turn (ISP_GAP) and
A010.anti_mmi (AUTO_FROM).
"""
from __future__ import annotations

import argparse
import collections
import fcntl
import glob
import math
import os
import re
import struct
import sys
import tempfile
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import serial

BAUD = 115200                   # any: the link is USB
FOV_H, FOV_V = 70.0, 60.0       # deg, data sheet
RANGE_MIN, RANGE_MAX = 0.2, 2.5  # m, data sheet
SETTINGS = ('ISP', 'BINN', 'DISP', 'BAUD', 'UNIT', 'FPS')      # what AT+X? reads back
WRITE_ONLY = ('ANTIMMI',)       # AT+X? doesn't answer what was set: set() takes the OK
AUTO_FROM = 10                  # ANTIMMI 0 (auto) is set by way of this manual value (A010.anti_mmi)
ISP_GAP = 0.15                  # s between the ISP starts taken through one turn file (isp_turn)
TURN_FILE = os.path.join(tempfile.gettempdir(), 'a010_isp_turn')     # the last ISP start: one per /tmp
DISP_LCD, DISP_USB, DISP_UART = 1, 2, 4
BINNING = {1: 100, 2: 50, 4: 25}        # BINN -> rows = cols
UART_BAUDS = (9600, 57600, 115200, 230400, 460800, 921600, 1000000, 2000000, 3000000)   # BAUD 0-8
HEADER = 20                     # 00 FF, length, 16 info bytes
NOT_TEXT = bytes(b for b in range(256) if not (32 <= b < 127 or b in (10, 13)))   # AT answers are ASCII
FULL = 100                      # pixels a side without binning: AT+COEFF? is for these
COEFF_SCALE = 1 << 18           # AT+COEFF?'s fx fy u0 v0 are in 1/2^18 pixel
LINK = 150_000                  # bytes/s the USB link carries (measured, the LCD output off)
LCD_FPS = 7                     # about what the module sends at 100x100 with the LCD output on too
ANSWER_END = r'OK\r\n|ERROR'    # the end of an answer (AT.until): whole lines, which pixel bytes hardly make
# What the module prints by itself, not answers (2026-11-30): "Dragonfly ISP start tranfer", "Dragonfly
# start data monitor", ... when ISP or the USB output changes, and, from some modules while they send,
# "ERROR: Head[00 00] is missmatch" every 0.5 s or so (their frames are fine).
NOT_ANSWER = re.compile(r'(Dragonfly[^\r\n]*|ERROR: Head\[[^\]]*\] is missmatch)\r?\n?')
COEFF_END = r'\+COEFF=\d+\r\nOK\r\n\{[^}]*\}|ERROR'
CONFIG_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'config', 'a010.yaml')


class ToFError(Exception):
    pass


def to_mm(p: int, unit: int) -> Optional[float]:
    """A pixel value -> mm, or None when it carries no distance (0, 255)."""
    if p <= 0 or p >= 255:
        return None
    return (p / 5.1) ** 2 if unit == 0 else float(p * unit)


def lut(unit: int) -> List[Optional[float]]:
    """to_mm for all 256 pixel values, in metres."""
    return [None if (mm := to_mm(p, unit)) is None else mm / 1000.0 for p in range(256)]


def turbo(x: float) -> Tuple[float, float, float]:
    """Google's Turbo colour map (its polynomial fit), x in 0..1 -> r, g, b in 0..1."""
    x = min(max(x, 0.0), 1.0)
    r = 0.13572138 + x * (4.61539260 + x * (-42.66032258 + x * (132.13108234 + x * (-152.94239396 + x * 59.28637943))))
    g = 0.09140261 + x * (2.19418839 + x * (4.84296658 + x * (-14.18503333 + x * (4.27729857 + x * 2.82956604))))
    b = 0.10667330 + x * (12.64194608 + x * (-60.58204836 + x * (110.36276771 + x * (-89.90310912 + x * 27.34824973))))
    return tuple(min(max(c, 0.0), 1.0) for c in (r, g, b))


def colour_lut(lut_m: Sequence[Optional[float]], near: float, far: float) -> List[Tuple[int, int, int]]:
    """Pixel value -> (r, g, b) 0-255: near red, far blue, no distance black. Turbo from 0.1 to 0.95
    only: its ends are nearly black, which would look like no distance."""
    span = max(far - near, 1e-3)
    out = []
    for m in lut_m:
        if m is None:
            out.append((0, 0, 0))
        else:
            x = 0.95 - 0.85 * min(max((m - near) / span, 0.0), 1.0)
            out.append(tuple(int(c * 255) for c in turbo(x)))
    return out


def lost_frames(ids: Sequence[int]) -> int:
    """Frames missing between consecutive frame ids (12 bits; a repeated id loses none)."""
    return sum(max(0, ((b - a) % 4096) - 1) for a, b in zip(ids, ids[1:]))


def new_frames(frames: Sequence['Frame'], last_id: Optional[int] = None) -> List['Frame']:
    """The frames that aren't sent again: the module sends at its own pace and, with no new frame
    ready, the latest one again with the same frame id (its top rows sometimes already the next
    frame's). last_id: the frame id of the one before these."""
    out = []
    for f in frames:
        if f.frame_id != last_id:
            out.append(f)
        last_id = f.frame_id
    return out


def max_fps(binn: int) -> float:
    """Frames a second the USB link carries at this BINN."""
    n = BINNING[binn]
    return LINK / (n * n + HEADER + 2)


@dataclass
class Lens:
    """AT+COEFF?: the module's own lens, in pixels of the 100x100 image."""
    fx: float
    fy: float
    cx: float
    cy: float
    raw: Dict[str, int] = field(default_factory=dict)


def parse_coeff(text: str) -> Optional[Lens]:
    values = {k: int(v) for k, v in re.findall(r'"(\w+)":\s*(-?\d+)', text)}
    if not all(k in values for k in ('fx', 'fy', 'u0', 'v0')):
        return None
    s = COEFF_SCALE
    return Lens(values['fx'] / s, values['fy'] / s, values['u0'] / s, values['v0'] / s, values)


@dataclass
class Frame:
    t: float                    # host time it arrived
    frame_id: int
    rows: int
    cols: int
    sensor_temp: int            # raw, as the module reports it
    driver_temp: int
    exposure: int               # raw 4 bytes, little-endian
    error: int
    pixels: bytes               # rows * cols, row by row

    def at(self, row: int, col: int) -> int:
        return self.pixels[row * self.cols + col]

    def valid(self) -> int:
        return sum(1 for p in self.pixels if 0 < p < 255)


def frame_bytes(frame_id: int, rows: int, cols: int, pixels: bytes, sensor_temp=83, driver_temp=86,
                exposure=0x10932, error=0) -> bytes:
    """A frame as the module sends it (for tests)."""
    info = struct.pack('<BBBBIBBBBHBB', 0xFF, 0, sensor_temp, driver_temp, exposure, error, 0, rows, cols,
                       frame_id & 0x0FFF, 0x23, 0)
    body = b'\x00\xff' + struct.pack('<H', len(info) + len(pixels)) + info + pixels
    return body + bytes([sum(body) & 0xFF, 0xDD])


class FrameParser:
    """Bytes in, frames out; AT answers (text between frames) are kept apart in `text`, printable
    characters only (so a damaged frame's bytes don't bury an answer or fake an OK)."""

    def __init__(self):
        self.buf = bytearray()
        self.text = bytearray()
        self.frames = 0
        self.checksum_errors = 0

    def feed(self, data: bytes, t: Optional[float] = None) -> List[Frame]:
        t = time.monotonic() if t is None else t
        buf = self.buf
        buf += data
        out = []
        i = 0
        while True:
            j = buf.find(b'\x00\xff', i)
            if j < 0:
                keep = len(buf) - 1 if buf and buf[-1] == 0 else len(buf)
                self.text += bytes(buf[i:keep]).translate(None, NOT_TEXT)
                i = keep
                break
            self.text += bytes(buf[i:j]).translate(None, NOT_TEXT)
            i = j
            if len(buf) - i < 4:
                break
            n = struct.unpack_from('<H', buf, i + 2)[0]
            end = i + 4 + n + 2
            if n < 16 or n > 16 + 100 * 100:
                i += 1
                continue
            if end > len(buf):
                break
            if (sum(buf[i:end - 2]) & 0xFF) != buf[end - 2] or buf[end - 1] != 0xDD:
                self.checksum_errors += 1
                i += 1
                continue
            (_cmd, _mode, s_temp, d_temp, exposure, error, _r1, rows, cols, fid, _isp, _r2) = \
                struct.unpack_from('<BBBBIBBBBHBB', buf, i + 4)
            pixels = bytes(buf[i + HEADER:end - 2])
            if rows * cols == len(pixels):
                self.frames += 1
                out.append(Frame(t, fid & 0x0FFF, rows, cols, s_temp, d_temp, exposure, error, pixels))
            i = end
        del buf[:i]
        if len(self.text) > 4096:
            del self.text[:-4096]
        return out


def answer_value(text: str, key: str) -> Optional[int]:
    m = re.search(rf'\+{key}=\s*(-?\d+)', text)
    return int(m.group(1)) if m else None


def intrinsics(rows: int, cols: int, lens: Optional[Lens] = None):
    """(fx, fy, cx, cy) in pixels of a rows x cols image: from the module's own lens (AT+COEFF?, for
    100x100, scaled to a binned image) or, without one, from the data sheet's field of view."""
    if lens is None:
        fx = (cols / 2) / math.tan(math.radians(FOV_H / 2))
        fy = (rows / 2) / math.tan(math.radians(FOV_V / 2))
        return fx, fy, (cols - 1) / 2, (rows - 1) / 2
    sx, sy = cols / FULL, rows / FULL
    return lens.fx * sx, lens.fy * sy, (lens.cx + 0.5) * sx - 0.5, (lens.cy + 0.5) * sy - 0.5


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


def port_name(port: str) -> str:
    """The port's udev name (a link in a /dev folder, not /dev/serial or /dev/char), '' when it has none."""
    real = os.path.realpath(port)
    links = [p for p in sorted(glob.glob('/dev/*/*')) if os.path.islink(p)
             and not p.startswith(('/dev/char/', '/dev/serial/')) and os.path.realpath(p) == real]
    links = [port] if port in links else links
    return os.path.basename(links[0]) if links else ''


def usb_serial(port: str) -> str:
    """The USB serial number of the device behind a ttyUSB / ttyACM port ('' when unknown)."""
    d = os.path.realpath(f'/sys/class/tty/{os.path.basename(os.path.realpath(port))}/device')
    while d.startswith('/sys/devices/'):
        if os.path.isfile(os.path.join(d, 'idVendor')):
            try:
                with open(os.path.join(d, 'serial')) as f:
                    return f.read().strip()
            except OSError:
                return ''
        d = os.path.dirname(d)
    return ''


# ---------------------------------------------------------------- config/a010.yaml
CONFIG_KEYS = ('binn', 'fps', 'unit', 'anti_mmi', 'lcd', 'point_cloud', 'color_range')
BOOL_KEYS = ('lcd', 'point_cloud')


def read_config(path: str = CONFIG_PATH) -> dict:
    """{binn, fps, unit, anti_mmi: int; lcd, point_cloud: bool; color_range: [near, far]} from a010.yaml (the keys
    it has)."""
    out = {}
    try:
        with open(path) as f:
            for line in f:
                m = re.match(rf'\s*({"|".join(CONFIG_KEYS)}):\s*(.*?)\s*(#.*)?$', line)
                if not m:
                    continue
                key, value = m.group(1), m.group(2)
                try:
                    if key in BOOL_KEYS:
                        out[key] = value.lower() == 'true'
                    elif key == 'color_range':
                        out[key] = [float(v) for v in value.strip('[]').split(',')]
                    else:
                        out[key] = int(value)
                except ValueError:
                    pass
    except OSError:
        pass
    return out


def write_config(path: str = CONFIG_PATH, **values):
    """Change these keys in a010.yaml, keeping its comments."""
    with open(path) as f:
        lines = f.read().split('\n')
    for key, value in values.items():
        if key not in CONFIG_KEYS:
            raise ToFError(f'{path}: {key} is not one of {", ".join(CONFIG_KEYS)}')
        if key in BOOL_KEYS:
            text = 'true' if value else 'false'
        elif key == 'color_range':
            text = '[' + ', '.join(f'{float(v):g}' for v in value) + ']'
        else:
            text = str(int(value))
        for k, line in enumerate(lines):
            m = re.match(rf'(\s*{key}:\s*)(.*?)(\s*#.*)?$', line)
            if m:
                lines[k] = m.group(1) + text + (m.group(3) or '')
                break
        else:
            raise ToFError(f'{path}: no {key} line')
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        f.write('\n'.join(lines))
    os.replace(tmp, path)


# ---------------------------------------------------------------- a flat wall
@dataclass
class WallFit:
    along: str                  # how a pixel value was read: 'z' (depth along the optical axis) or 'ray'
    points: int                 # pixels in the plane (after dropping those off by more than 3 rms)
    rms_mm: float               # how far they are from it
    distance_m: float           # from the lens to the plane, square to it
    tilt_deg: float             # between the plane's normal and the optical axis
    on_axis_m: float            # where the optical axis meets it


def median_depth(frames: Sequence[Frame], unit: int):
    """rows x cols metres (numpy, nan: no distance in half the frames or more): each pixel's median
    over the frames the size of the last one. -> (array, frames used)."""
    import numpy as np
    last = frames[-1]
    same = [f for f in frames if (f.rows, f.cols) == (last.rows, last.cols)]
    table = np.array([np.nan if m is None else m for m in lut(unit)])
    stack = table[np.array([np.frombuffer(f.pixels, dtype=np.uint8) for f in same])]
    seen = np.isfinite(stack).sum(axis=0)
    out = np.full(stack.shape[1], np.nan)
    ok = seen * 2 > len(same)
    if ok.any():
        out[ok] = np.nanmedian(stack[:, ok], axis=0)
    return out.reshape(last.rows, last.cols), len(same)


def wall_fit(depth_m, lens: Optional[Lens] = None, along: str = 'z') -> Optional[WallFit]:
    """A plane through the pixels of a flat wall (depth_m: rows x cols, m, nan: none), reading each
    value as the depth along z or as the distance along the pixel's ray; fitted, the pixels off by
    more than 3 rms dropped, fitted again. The reading that gives the flatter wall is the module's."""
    import numpy as np
    d = np.asarray(depth_m, dtype=float)
    rows, cols = d.shape
    fx, fy, cx, cy = intrinsics(rows, cols, lens)
    v, u = np.mgrid[0:rows, 0:cols]
    rx, ry = (u - cx) / fx, (v - cy) / fy
    z = d / np.sqrt(1.0 + rx ** 2 + ry ** 2) if along == 'ray' else d
    ok = np.isfinite(z) & (z > 0)
    p = np.stack([rx[ok] * z[ok], ry[ok] * z[ok], z[ok]], axis=1)

    def plane(p):
        c = p.mean(axis=0)
        n = np.linalg.svd(p - c, full_matrices=False)[2][-1]
        n = n if n[2] > 0 else -n
        r = (p - c) @ n
        return c, n, r, float(np.sqrt(np.mean(r ** 2)))

    if len(p) < 10:
        return None
    c, n, r, rms = plane(p)
    keep = np.abs(r) <= 3 * rms
    if keep.sum() >= 10 and not keep.all():
        p = p[keep]
        c, n, r, rms = plane(p)
    dist = float(c @ n)
    return WallFit(along, len(p), rms * 1000.0, dist, math.degrees(math.acos(min(1.0, float(n[2])))),
                   dist / float(n[2]))


def busy_hint(port: str, e: Exception) -> str:
    text = str(e)
    if 'lock' in text.lower() or 'busy' in text.lower():
        return f'{port} is in use (by a driver?): {text}'
    return f'{port}: {text}'


def isp_turn(gap: float = ISP_GAP, path: str = TURN_FILE) -> bool:
    """Right before AT+ISP=1: wait until `gap` s after the last ISP start announced in `path` (by any
    process that sees the file: the same /tmp, e.g. one container), then announce this one. ISPs started
    together (drivers started at once) disturb each other whatever ANTIMMI does; ISP_GAP apart they don't
    (module docstring). -> False (no wait) when the file can't be used."""
    try:
        fd = os.open(path, os.O_RDWR | os.O_CREAT, 0o666)
    except OSError:
        return False
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)              # one at a time; closing the file lets go
        try:
            last = float(os.pread(fd, 32, 0).decode('ascii', 'replace'))
        except ValueError:
            last = -math.inf
        wait = last + gap - time.monotonic()
        if 0 < wait <= gap:                         # more: from before a reboot
            time.sleep(wait)
        os.ftruncate(fd, 0)
        os.pwrite(fd, f'{time.monotonic():.6f}'.encode(), 0)
        return True
    except OSError:
        return False
    finally:
        os.close(fd)


class A010:
    """One module. A reader thread splits what it sends into frames and AT answers."""

    HISTORY = 300

    def __init__(self):
        self.ser: Optional[serial.Serial] = None
        self.port = ''
        self.parser = FrameParser()
        self.frames: 'collections.deque[Frame]' = collections.deque(maxlen=self.HISTORY)
        self.bytes_in = 0
        self.reader_error: Optional[str] = None
        self._io = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._new = threading.Condition()

    @property
    def is_open(self) -> bool:
        return self.ser is not None and self.ser.is_open

    def open(self, port: str):
        self.close()
        try:
            self.ser = serial.Serial(port, BAUD, timeout=0.05, write_timeout=1.0, exclusive=True)
        except serial.SerialException as e:
            raise ToFError(busy_hint(port, e)) from e
        self.port = port
        time.sleep(0.2)                 # right after the port opens, the module drops what it gets
        self.ser.reset_input_buffer()
        self.parser = FrameParser()
        self.reader_error = None
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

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
        while not self._stop.is_set():
            try:
                chunk = self.ser.read(max(1, self.ser.in_waiting))
            except Exception as e:
                self.reader_error = str(e)
                return
            if not chunk:
                continue
            self.bytes_in += len(chunk)
            frames = self.parser.feed(chunk, time.monotonic())
            if frames:
                with self._new:
                    self.frames.extend(frames)
                    self._new.notify_all()

    def at(self, command: str, timeout: float = 1.0, tries: int = 2, until: str = ANSWER_END) -> str:
        """Send AT<command>, -> the text received by the time `until` (a regex) matches it; sent again
        once if it doesn't in time. The text can begin with the printable bytes of a frame the port
        opened in the middle of: hence whole lines (OK\\r\\n), not a bare OK."""
        if not self.is_open:
            raise ToFError('not connected')
        pattern = re.compile(until)
        with self._io:
            for _ in range(tries):
                self.parser.text.clear()
                self.ser.write(f'AT{command}\r'.encode())
                end = time.monotonic() + timeout / tries
                while time.monotonic() < end:
                    text = NOT_ANSWER.sub('', self.parser.text.decode('ascii', 'replace'))
                    if pattern.search(text):
                        return text.strip()
                    time.sleep(0.02)
            raise ToFError(f'AT{command}: no answer in {timeout:g} s')

    def get(self, key: str) -> int:
        text = self.at(f'+{key}?', until=rf'\+{key}=\s*-?\d+\r\nOK\r\n|ERROR')
        value = answer_value(text, key)
        if value is None:
            raise ToFError(f'AT+{key}?: {text[-60:]!r}')
        return value

    def settings(self) -> Dict[str, int]:
        return {k: self.get(k) for k in SETTINGS}

    def lens(self) -> Optional[Lens]:
        """AT+COEFF?: its JSON comes after the OK."""
        return parse_coeff(self.at('+COEFF?', timeout=2.0, until=COEFF_END))

    def set(self, key: str, value: int) -> int:
        """AT+<key>=<value>, checked by reading it back; a WRITE_ONLY key by its answer ending in OK."""
        text = self.at(f'+{key}={value}')
        if key in WRITE_ONLY:
            if not text.endswith('OK'):         # not ERROR, nor an "OK" among pixel bytes before it
                raise ToFError(f'AT+{key}={value}: {text[-60:]!r}')
            return value
        if 'OK' not in text:
            raise ToFError(f'AT+{key}={value}: {text}')
        got = self.get(key)
        if got != value:
            raise ToFError(f'AT+{key}={value}: it reads back {got}')
        return got

    def isp_on(self) -> bool:
        """ISP 1 in its turn (isp_turn): -> False if it went without one (the turn file can't be used)."""
        turn = isp_turn(ISP_GAP, TURN_FILE)
        self.set('ISP', 1)
        return turn

    def anti_mmi(self, value: int) -> int:
        """ANTIMMI; 0 (auto) by way of AUTO_FROM: auto keeps modules apart only coming from a manual value
        (module docstring)."""
        if value == 0:
            self.set('ANTIMMI', AUTO_FROM)
        return self.set('ANTIMMI', value)

    def usb_output(self, on: bool, lcd: Optional[bool] = None) -> int:
        """Turn the frames over USB on or off; the LCD's too when lcd is given (with it on, the module
        sends far fewer frames over USB), else it and the UART bit stay as they are."""
        disp = self.get('DISP')
        new = disp | DISP_USB if on else disp & ~DISP_USB
        if lcd is not None:
            new = new | DISP_LCD if lcd else new & ~DISP_LCD
        return disp if new == disp else self.set('DISP', new)

    def wait_frames(self, n: int, timeout: float) -> List[Frame]:
        end = time.monotonic() + timeout
        with self._new:
            first = self.frames[-1].t if self.frames else 0.0
            got: List[Frame] = []
            while len(got) < n:
                left = end - time.monotonic()
                if left <= 0:
                    break
                self._new.wait(left)
                got = [f for f in list(self.frames) if f.t > first]
            return got[:n]

    def frames_after(self, t: float, timeout: float) -> List[Frame]:
        """The frames that arrived after host time t, waiting up to timeout for one."""
        with self._new:
            new = [f for f in list(self.frames) if f.t > t]
            if not new:
                self._new.wait(timeout)
                new = [f for f in list(self.frames) if f.t > t]
            return new

    def rate(self, window: float = 2.0, new_only: bool = True) -> float:
        """Frames a second over the last `window` s: the new ones (new_frames), or all it sent."""
        now = time.monotonic()
        recent = [f for f in list(self.frames) if f.t > now - window]
        times = [f.t for f in (new_frames(recent) if new_only else recent)]
        if len(times) < 2 or times[-1] <= times[0]:
            return 0.0
        return (len(times) - 1) / (times[-1] - times[0])


def main():
    ap = argparse.ArgumentParser(description='Check a SEN0581 (MaixSense-A010): settings, then frames.')
    ap.add_argument('--port', default=None, help='default: the first USB serial port')
    ap.add_argument('--seconds', type=float, default=3.0)
    args = ap.parse_args()
    port = args.port or next(iter(find_ports()), None)
    if not port:
        sys.exit('no serial port found')
    tof = A010()
    try:
        tof.open(port)
        s = tof.settings()
        print(f'{port}: ' + ', '.join(f'{k} {v}' for k, v in s.items()))
        try:
            lens = tof.lens()
        except ToFError as e:
            lens = None
            print(f'lens: {e}')
        if lens:
            print(f'lens (AT+COEFF?, 100x100): fx {lens.fx:.2f}, fy {lens.fy:.2f}, centre {lens.cx:.2f}, '
                  f'{lens.cy:.2f}')
        disp = s['DISP']
        if s['ISP'] != 1:
            tof.isp_on()                     # off when no driver runs; frames in 1-2 s
            time.sleep(2.0)
        tof.usb_output(True)
        frames = tof.wait_frames(1000, args.seconds)
        if s['ISP'] != 1:
            tof.set('ISP', s['ISP'])         # as it was
        if disp is not None:
            tof.set('DISP', disp)            # as it was
        if len(frames) < 2:
            sys.exit(f'only {len(frames)} frames in {args.seconds:g} s')
        span = frames[-1].t - frames[0].t
        lost = lost_frames([f.frame_id for f in frames])
        new = len(new_frames(frames))
        f = frames[-1]
        lut_m = lut(s['UNIT'] or 0)
        centre = lut_m[f.at(f.rows // 2, f.cols // 2)]
        print(f'{len(frames)} frames sent, {(len(frames) - 1) / span:.1f}/s; {new} new, {(new - 1) / span:.1f}/s; '
              f'{lost} lost (frame ids), '
              f'{tof.parser.checksum_errors} checksum errors; {f.rows}x{f.cols}, {100 * f.valid() / len(f.pixels):.0f}% '
              f'with a distance, centre {"-" if centre is None else f"{centre:.3f} m"}; temperatures {f.sensor_temp}, '
              f'{f.driver_temp} (raw)')
    except ToFError as e:
        sys.exit(str(e))
    finally:
        tof.close()


if __name__ == '__main__':
    main()
