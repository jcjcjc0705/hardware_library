"""u-blox MAX-M10S over its UART (UBX and NMEA): its frames, NavSatFix's fields from NAV-PVT, its set-up, and the
two ways to reach a GPS, for gps_ui.py and hub_gps.py. No Qt, no ROS.

  DirectGps   its UART on any 3.3 V USB serial adapter (CP2102, CH340, FTDI, or a board that only passes the
              bytes through); the baud is found by listening (38400 from the factory).
  HubGps      its UART on a sensor hub board's UART (mega_hub's protocol, which the Arduino Mega's firmware
              speaks, or another board's): the board passes the bytes both ways. Needs mega_hub's hub.Link
              (hub_module()).
Both: is_open, error, send(UBX frame), pvt() -> (host time, nav_pvt()), latest((class, id)) -> (host time,
frame), pvt_rate(), nmea_rate(). It sends NMEA from the factory, so NAV-PVT is asked for (polled) while it
doesn't come by itself: nothing is set on it.
"""
import collections
import glob
import importlib.util
import math
import os
import re
import struct
import threading
import time
from typing import Optional

FIX_TYPES = ['no fix', 'dead reckoning', '2D', '3D', 'GNSS + dead reckoning', 'time only']
GNSS = {0: 'GPS', 1: 'SBAS', 2: 'Galileo', 3: 'BeiDou', 5: 'QZSS', 6: 'GLONASS'}
NAV_PVT, NAV_SAT, MON_VER = (0x01, 0x07), (0x01, 0x35), (0x0A, 0x04)
STARTS = {'hot': 0x0000, 'warm': 0x0001, 'cold': 0xFFFF}   # UBX-CFG-RST navBbrMask: what it forgets
BAUDS = [38400, 9600, 115200, 230400]                       # tried in this order
LISTEN = 1.5            # s at each baud
POLL_PVT = 0.5          # s between NAV-PVT polls while it doesn't send them by itself
UBX_MAX = 2048


def ubx(cls: int, msg_id: int, payload: bytes = b'') -> bytes:
    body = bytes([cls, msg_id]) + struct.pack('<H', len(payload)) + payload
    a = b = 0
    for x in body:
        a = (a + x) & 0xFF
        b = (b + a) & 0xFF
    return b'\xb5\x62' + body + bytes([a, b])


def gps_restart(kind: str) -> bytes:
    """UBX-CFG-RST: a hot, warm or cold start, GNSS only (its settings in RAM stay)."""
    return ubx(0x06, 0x04, struct.pack('<HBB', STARTS[kind], 0x02, 0))


def config_frame(period_ms: int = 200) -> bytes:
    """UBX-CFG-VALSET to its RAM only (the defaults come back when it loses power): UBX on and NMEA off on its
    UART, NAV-PVT every solution, a solution every period_ms."""
    def key(k, value, size):
        return struct.pack('<I', k) + value.to_bytes(size, 'little')
    payload = bytes([0x00, 0x01, 0, 0])             # version 0 (applied at once), layers: RAM
    payload += key(0x10740001, 1, 1)                # CFG-UART1OUTPROT-UBX: on
    payload += key(0x10740002, 0, 1)                # CFG-UART1OUTPROT-NMEA: off
    payload += key(0x20910007, 1, 1)                # CFG-MSGOUT-UBX_NAV_PVT_UART1: every solution
    payload += key(0x30210001, period_ms, 2)        # CFG-RATE-MEAS (ms)
    payload += key(0x30210002, 1, 2)                # CFG-RATE-NAV: a solution every measurement
    return ubx(0x06, 0x8A, payload)


def nav_pvt(frame: bytes) -> Optional[dict]:
    """A UBX frame -> NAV-PVT's main fields, or None for another message."""
    if len(frame) < 8 + 92 or tuple(frame[2:4]) != NAV_PVT:
        return None
    (itow, year, month, day, hour, minute, sec, valid, t_acc, nano, fix_type, flags, _flags2, num_sv,
     lon, lat, height, h_msl, h_acc, v_acc, vel_n, vel_e, vel_d, g_speed, head_mot, s_acc, _head_acc,
     p_dop) = struct.unpack_from('<IHBBBBBBIiBBBBiiiiIIiiiiiIIH', frame, 6)
    return dict(itow_ms=itow, utc=(year, month, day, hour, minute, sec), valid=valid, fix_type=fix_type,
                fix_ok=bool(flags & 1), num_sv=num_sv, lat=lat * 1e-7, lon=lon * 1e-7, height_m=height / 1e3,
                h_msl_m=h_msl / 1e3, h_acc_m=h_acc / 1e3, v_acc_m=v_acc / 1e3,
                vel_ned=(vel_n / 1e3, vel_e / 1e3, vel_d / 1e3), ground_speed=g_speed / 1e3,
                head_mot_deg=head_mot * 1e-5, speed_acc=s_acc / 1e3, p_dop=p_dop * 0.01)


def navsat(pvt: dict) -> dict:
    """NAV-PVT's fields -> sensor_msgs/NavSatFix's: status 0 (fix) with a 2D or 3D fix the receiver
    trusts, else -1 and NaN; altitude above the WGS84 ellipsoid (NaN on a 2D fix); the diagonal
    covariance from its horizontal and vertical accuracy (type 2, diagonal known)."""
    if not (pvt['fix_ok'] and pvt['fix_type'] in (2, 3, 4)):
        return dict(status=-1, latitude=math.nan, longitude=math.nan, altitude=math.nan,
                    position_covariance=[0.0] * 9, position_covariance_type=0)
    h2, v2 = pvt['h_acc_m'] ** 2, pvt['v_acc_m'] ** 2
    return dict(status=0, latitude=pvt['lat'], longitude=pvt['lon'],
                altitude=pvt['height_m'] if pvt['fix_type'] != 2 else math.nan,
                position_covariance=[h2, 0.0, 0.0, 0.0, h2, 0.0, 0.0, 0.0, v2], position_covariance_type=2)


def nav_sat(frame: bytes) -> Optional[list]:
    """A UBX frame -> NAV-SAT's satellites [dict(gnss, sv, cno dBHz, elev deg, azim deg, used, quality)], or None."""
    if len(frame) < 16 or tuple(frame[2:4]) != NAV_SAT:
        return None
    out = []
    for i in range(frame[6 + 5]):
        o = 6 + 8 + 12 * i
        if o + 12 > len(frame) - 2:
            break
        gnss, sv, cno, elev, azim, _residual, flags = struct.unpack_from('<BBBbhhI', frame, o)
        out.append(dict(gnss=GNSS.get(gnss, str(gnss)), sv=sv, cno=cno, elev=elev, azim=azim,
                        used=bool(flags & 0x08), quality=flags & 0x07))
    return out


def mon_ver(frame: bytes) -> Optional[str]:
    """A UBX frame -> MON-VER's software version, hardware version and extensions in one line, or None."""
    if len(frame) < 8 + 40 or tuple(frame[2:4]) != MON_VER:
        return None
    text = lambda b: b.split(bytes(1))[0].decode(errors='replace')
    parts = [text(frame[6:36]), 'hw ' + text(frame[36:46])]
    parts += [text(frame[46 + 30 * i:76 + 30 * i]) for i in range((len(frame) - 48) // 30)]
    return ', '.join(p for p in parts if p)


class Parser:
    """Bytes in -> ('ubx', frame, t) and ('nmea', sentence, t) out, each with a good checksum; bad ones are
    counted. t: the time of its first byte, when feed() got the time of the bytes' first one and of one byte
    (bytes given together came one right after the other); else None."""

    def __init__(self):
        self.buf = bytearray()
        self.segs = collections.deque()         # (offset in buf, time of that byte, one byte's time)
        self.ubx_bad = self.nmea_bad = 0

    def _time(self, i: int):
        t = None
        for off, t0, byte_t in self.segs:
            if off > i:
                break
            t = t0 + (i - off) * byte_t
        return t

    def _drop(self, k: int):
        del self.buf[:k]
        segs = self.segs
        while len(segs) > 1 and segs[1][0] <= k:
            segs.popleft()
        if segs and segs[0][0] < k:
            off, t0, byte_t = segs[0]
            segs[0] = (k, t0 + (k - off) * byte_t, byte_t)
        self.segs = collections.deque((off - k, t0, byte_t) for off, t0, byte_t in segs) if self.buf else \
            collections.deque()

    def feed(self, data: bytes, t=None, byte_t: float = 0.0) -> list:
        if t is not None:
            self.segs.append((len(self.buf), t, byte_t))
        self.buf += data
        out = []
        while True:
            starts = [i for i in (self.buf.find(b'\xb5\x62'), self.buf.find(b'$')) if i >= 0]
            if not starts:
                self._drop(max(0, len(self.buf) - 1))           # keep a last 0xB5
                return out
            self._drop(min(starts))
            if self.buf[0] == 0xB5:
                if len(self.buf) < 6:
                    return out
                n = self.buf[4] | self.buf[5] << 8
                if n > UBX_MAX:
                    self.ubx_bad += 1
                    self._drop(1)
                    continue
                if len(self.buf) < 8 + n:
                    return out
                frame = bytes(self.buf[:8 + n])
                if ubx(frame[2], frame[3], frame[6:6 + n]) == frame:
                    out.append(('ubx', frame, self._time(0)))
                    self._drop(8 + n)
                else:
                    self.ubx_bad += 1
                    self._drop(1)
            else:
                j = self.buf.find(b'\n')
                if j < 0:
                    if len(self.buf) > 200:                     # no line end: not a sentence
                        self._drop(1)
                        continue
                    return out
                line = bytes(self.buf[:j]).rstrip(b'\r').decode(errors='replace')
                t0 = self._time(0)
                self._drop(j + 1)
                if nmea_ok(line):
                    out.append(('nmea', line, t0))
                else:
                    self.nmea_bad += 1


def nmea_ok(line: str) -> bool:
    star = line.rfind('*')
    if not line.startswith('$') or star < 6 or len(line) < star + 3:
        return False
    x = 0
    for ch in line[1:star]:
        x ^= ord(ch)
    try:
        return x == int(line[star + 1:star + 3], 16)
    except ValueError:
        return False


class GpsStream:
    """A GPS's bytes, wherever they come from: its frames, the latest NAV-PVT, rates; NAV-PVT polled while it
    doesn't come by itself. The subclass gets the bytes in (on_bytes) and sends (send)."""

    def __init__(self):
        self.lock = threading.Lock()
        self.error = ''
        self._polled = 0.0
        self._reset()

    def _reset(self):
        self.parser = Parser()
        self.frames = {}                    # (class, id) -> (host time, frame): the latest of each
        self._pvt = None                    # (host time, nav_pvt())
        self.times = collections.defaultdict(lambda: collections.deque(maxlen=600))   # (class, id) / 'nmea'
        self.bytes_in = 0

    def send(self, frame: bytes):
        raise NotImplementedError

    def on_bytes(self, data: bytes, now: float):
        with self.lock:
            self.bytes_in += len(data)
            for kind, item, _ in self.parser.feed(data):
                if kind == 'nmea':
                    self.times['nmea'].append(now)
                    continue
                key = (item[2], item[3])
                self.times[key].append(now)
                self.frames[key] = (now, item)
                if key == NAV_PVT:
                    self._pvt = (now, nav_pvt(item))

    def poll(self, now: float):
        """Ask for NAV-PVT when it hasn't come for a while (call often)."""
        with self.lock:
            quiet = self._pvt is None or now - self._pvt[0] > POLL_PVT
        if quiet and now - self._polled > POLL_PVT:
            self.send(ubx(*NAV_PVT))
            self._polled = now

    def pvt(self):
        with self.lock:
            return self._pvt

    def latest(self, key):
        with self.lock:
            return self.frames.get(key)

    def pvt_rate(self, window: float = 2.0) -> float:
        return self._rate(NAV_PVT, window)

    def nmea_rate(self, window: float = 2.0) -> float:
        return self._rate('nmea', window)

    def _rate(self, key, window):
        now = time.monotonic()
        with self.lock:
            return sum(1 for t in self.times[key] if t > now - window) / window


class DirectGps(GpsStream):
    """A GPS on its own serial port."""

    name = 'direct'

    def __init__(self):
        super().__init__()
        self.port, self.baud = '', 0
        self._serial = None
        self._thread = None
        self._stop = threading.Event()

    @property
    def is_open(self) -> bool:
        return self._serial is not None

    def open(self, port: str, baud: int = 0) -> int:
        """Open it at `baud`, or at the first of BAUDS where a good UBX frame or NMEA sentence comes. -> the baud."""
        import serial
        self.close()
        for b in [baud] if baud else BAUDS:
            s = serial.Serial(port, b, timeout=0.1, exclusive=True)
            if baud or self._listens(s):
                break
            s.close()
        else:
            raise IOError(f'{port}: nothing from a GPS at {", ".join(str(b) for b in BAUDS)} baud')
        with self.lock:
            self._reset()
        self.port, self.baud, self.error, self._serial = port, b, '', s
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        return b

    @staticmethod
    def _listens(s) -> bool:
        p = Parser()
        s.reset_input_buffer()
        s.write(ubx(*MON_VER))                  # in case it sends nothing by itself
        end = time.monotonic() + LISTEN
        while time.monotonic() < end:
            if p.feed(s.read(256)):
                return True
        return False

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None

    def send(self, frame: bytes):
        if self._serial is not None:
            self._serial.write(frame)

    def _run(self):
        s = self._serial
        while not self._stop.is_set():
            try:
                data = s.read(s.in_waiting or 1)
                now = time.monotonic()
                self.poll(now)
            except Exception as e:      # unplugged
                self.error = str(e)
                return
            if data:
                self.on_bytes(data, now)


def hub_module():
    """mega_hub's hub.py: boards/mega_hub beside this package's sensors/ folder, or the installed mega_hub
    package; else None."""
    here = os.path.dirname(os.path.abspath(__file__))
    paths = [os.path.normpath(os.path.join(here, '..', '..', '..', 'boards', 'mega_hub', 'tools', 'hub.py'))]
    try:
        from ament_index_python.packages import get_package_prefix
        paths.append(os.path.join(get_package_prefix('mega_hub'), 'lib', 'mega_hub', 'hub.py'))
    except Exception:           # no ROS, or no mega_hub
        pass
    path = next((p for p in paths if os.path.exists(p)), None)
    if path is None:
        return None
    spec = importlib.util.spec_from_file_location('hub', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class HubGps(GpsStream):
    """A GPS on one of a sensor hub board's UARTs (1-3), through a hub.Link the caller opens; one Link serves
    every GPS on the board."""

    name = 'hub'

    def __init__(self, link, uart: int, baud: int = 38400):
        super().__init__()
        self.link, self.uart, self.baud = link, uart, baud
        self._fn = lambda data, t_us, now: self.on_bytes(data, now)
        link.on_uart(uart, self._fn)
        link.set_uart(uart, baud)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    @property
    def is_open(self) -> bool:
        return self.link.is_open

    @property
    def error(self) -> str:
        return self.link.error

    @error.setter
    def error(self, _value):
        pass

    def send(self, frame: bytes):
        self.link.write(self.uart, frame)

    def close(self):
        self._stop.set()
        self.link.remove(self._fn)

    def _run(self):
        while not self._stop.wait(0.1):
            if self.link.is_open and self.link.version:
                self.poll(time.monotonic())


def serial_ports():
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
