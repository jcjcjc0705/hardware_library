#!/usr/bin/env python3
"""The sensor hub protocol (version 3): the packets of the Arduino Mega's firmware (firmware/mega_hub/mega_hub.ino),
or of another board that speaks it. The board knows no sensor: the computer starts its UARTs (Serial1-3) at a
baud and picks the analog pins it reads; a UART's bytes come back as they came in, timed, the pins as volts.
The library behind mega_hub_node.py and the tools, and a check.

    python3 hub.py [--port PORT] [--uart 1:38400 ...] [--analog 0-5] [--seconds 10]

Packets from the board: AA 55 | type u8 | source u8 | seq u16 | t_us u64 | len u16 | payload | crc u16
(little-endian; crc: CRC-16/CCITT, poly 0x1021, init 0xFFFF, over type..payload). Commands to it:
AA 55 | cmd u8 | target u8 | len u16 | payload | crc u16 (crc over cmd..payload).
Opening the port restarts the Mega: its packets start about 2 s later, with a version packet (a board that
doesn't restart is asked for it), and nothing runs until it is set again. The port is opened exclusively: a
driver that has it open (mega_hub_node.py) has to let go of it first.
Also ClockOffset (the board's time on this machine's clock) and Link: the port read in a thread, which sets the
board up again whenever it restarts, for the board's window (mega_ui.py) and the sensors' tools that reach their
sensor through a board.
"""
import argparse
import collections
import glob
import os
import re
import struct
import sys
import threading
import time
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Sequence

PROTOCOL = 3            # 3: any UART, any analog pins (2: two GPS and six IR, fixed)
BAUD = 500000           # the Mega's USB serial port
SYNC = b'\xaa\x55'
VERSION, STATUS, UART, ANALOG = 1, 2, 16, 32               # packet types
ANALOG_SOURCE, BOARD = 0, 255                              # sources (a UART packet's is its number)
UARTS = (1, 2, 3)                                          # Serial1-3
PINS = 16                                                  # A0-A15
CMD_UART_WRITE, CMD_VERSION, CMD_UART_SET, CMD_ANALOG_SET = 0x80, 0x81, 0x82, 0x83
MAX_PAYLOAD = 512
ASK_VERSION = 3.0       # s: Link asks for the version this often until it comes
STATUS_FORMAT = '<BI' + 'IIII' * 3 + 'HHHI' + 'II'
BAUDS = (9600, 19200, 38400, 57600, 115200, 230400)       # the usual ones (any works)


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


@dataclass
class Packet:
    type: int
    source: int
    seq: int
    t_us: int           # the board's time of the data's first byte
    payload: bytes


class Reader:
    """Bytes in, packets out (CRC checked; a bad one is counted and skipped)."""

    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0
        self.packets = 0

    def feed(self, data: bytes) -> List[Packet]:
        self.buf += data
        out = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                del self.buf[:max(0, len(self.buf) - 1)]
                return out
            del self.buf[:i]
            if len(self.buf) < 16:
                return out
            length = struct.unpack_from('<H', self.buf, 14)[0]
            if length > MAX_PAYLOAD:
                del self.buf[:1]
                continue
            if len(self.buf) < 18 + length:
                return out
            frame = bytes(self.buf[:18 + length])
            if crc16(frame[2:16 + length]) != struct.unpack_from('<H', frame, 16 + length)[0]:
                self.crc_errors += 1
                del self.buf[:1]
                continue
            del self.buf[:18 + length]
            ptype, source, seq, t_us = struct.unpack_from('<BBHQ', frame, 2)
            self.packets += 1
            out.append(Packet(ptype, source, seq, t_us, frame[16:16 + length]))


def command(cmd: int, target: int, payload: bytes = b'') -> bytes:
    body = struct.pack('<BBH', cmd, target, len(payload)) + payload
    return SYNC + body + struct.pack('<H', crc16(body))


def uart_set(uart: int, baud: int) -> bytes:
    """Start a UART (1-3) at a baud; 0 stops it."""
    return command(CMD_UART_SET, uart, struct.pack('<I', baud))


def analog_set(pins: Sequence[int], sample_ms: int = 5, period_ms: int = 10) -> bytes:
    """Read these pins (0-15: A0-A15) every sample_ms, send each one's median of 3 every period_ms; [] stops."""
    return command(CMD_ANALOG_SET, BOARD, struct.pack('<HHH', pins_mask(pins), sample_ms, period_ms))


def pins_mask(pins: Sequence[int]) -> int:
    mask = 0
    for p in pins:
        if not 0 <= p < PINS:
            raise ValueError(f'analog pin {p}: 0-{PINS - 1} (A0-A{PINS - 1})')
        mask |= 1 << p
    return mask


def mask_pins(mask: int) -> List[int]:
    return [p for p in range(PINS) if mask >> p & 1]


def parse_pins(text: str) -> List[int]:
    """'0-5', '0,2,4', 'A0-A5' -> pin numbers."""
    pins = []
    for part in text.replace(' ', '').upper().replace('A', '').split(','):
        if not part:
            continue
        a, _, b = part.partition('-')
        pins += range(int(a), int(b or a) + 1)
    return sorted(set(pins))


def byte_us(baud: int) -> float:
    """One byte on a UART at this baud (10 bits), us."""
    return 1e7 / baud


def status(payload: bytes) -> dict:
    v = struct.unpack_from(STATUS_FORMAT, payload)
    uarts = {u: dict(zip(('baud', 'bytes', 'packets', 'full'), v[2 + 4 * k:6 + 4 * k])) for k, u in enumerate(UARTS)}
    pins, sample_ms, period_ms, packets = v[14:18]
    return dict(protocol=v[0], uptime_ms=v[1], uarts=uarts,
                analog=dict(pins=mask_pins(pins), sample_ms=sample_ms, period_ms=period_ms, packets=packets),
                cmds_ok=v[-2], cmds_bad=v[-1])


def analog(payload: bytes) -> dict:
    """An analog packet -> its sequence number and {pin: volts} (sent in mV)."""
    seq, mask = struct.unpack_from('<BH', payload)
    pins = mask_pins(mask)
    mv = struct.unpack_from(f'<{len(pins)}H', payload, 3)
    return dict(seq=seq, volts={p: v / 1000.0 for p, v in zip(pins, mv)})


class ClockOffset:
    """The board's time (us) on the host's clock (ns). Arrival - board time is the USB delay plus the two
    clocks' offset, which drifts: a Mega's ceramic resonator measured 0.65 % slow (6.5 ms a second).
    So: in each `bin` s of board time, the packet that came with the least delay (the least arrival - board
    time once the drift fitted so far is taken out: 3 ms of it in a bin, more than the delays differ), and
    a straight line through those of the last `window` s (least squares): the offset and its drift. A UART
    packet is stamped with its first byte, before the rest came in, so it is seldom a bin's least while
    status and analog packets come; its time going back by that much is no restart. The board's time going
    back by more than 1 s is: start over."""

    RESTART_US = 1_000_000

    def __init__(self, window: float = 30.0, bin: float = 0.5):
        self.window = int(window / bin)                 # bins
        self.bin_us = int(bin * 1e6)
        self.bins = collections.OrderedDict()           # bin number -> (board us, offset ns, less drift): its least
        self.latest = None                              # the latest board time seen
        self.fit = None                                 # (board us, offset ns there, slope ns/us)

    def add(self, arrival_ns: int, board_us: int) -> None:
        if self.latest is not None and board_us < self.latest - self.RESTART_US:
            self.bins.clear()
            self.latest = None
        self.latest = board_us if self.latest is None else max(self.latest, board_us)
        offset = arrival_ns - board_us * 1000
        flat = offset - (self.fit[2] * board_us if self.fit else 0.0)
        k = board_us // self.bin_us
        new_bin = k not in self.bins
        if new_bin or flat < self.bins[k][2]:
            self.bins[k] = (board_us, offset, flat)
            if new_bin and k != max(self.bins):         # a late packet's bin, before the newest: keep the order
                self.bins = collections.OrderedDict(sorted(self.bins.items()))
        while next(iter(self.bins)) < k - self.window:
            self.bins.popitem(last=False)
        if new_bin or len(self.bins) < 3:               # a bin done (or still starting): fit again
            self.refit()

    def refit(self):
        done = [(t, o) for t, o, _ in self.bins.values()]
        done = done[:-1] if len(done) >= 3 else done
        if len(done) < 2:
            t, o = min(done, key=lambda x: x[1])
            self.fit = (t, o, 0.0)
            return
        mt = sum(t for t, _ in done) / len(done)
        mo = sum(o for _, o in done) / len(done)
        slope = sum((t - mt) * (o - mo) for t, o in done) / sum((t - mt) ** 2 for t, _ in done)
        self.fit = (mt, mo, slope)

    def host_ns(self, board_us: int) -> int:
        t, o, slope = self.fit
        return int(board_us * 1000 + o + slope * (board_us - t))


class Link:
    """The board's port read in a thread. Say what should run (set_uart, set_analog): it is sent now and again
    whenever the board restarts (its version packet). Listeners get the data in the reader thread:
    on_uart(uart, fn(data, t_us, host time)) and on_analog(fn({pin: volts}, t_us, host time)). Also kept, read
    under `lock`: the version, the last status, the recent analog readings, each UART's last bytes, packet
    rates and the board's clock. Opened exclusively; opening it restarts the Mega, so packets come about 2 s
    later."""

    def __init__(self):
        self.port = ''
        self.error = ''                 # why the reader stopped
        self.lock = threading.Lock()
        self._serial = None
        self._thread = None
        self._stop = threading.Event()
        self.uarts = {}                 # uart -> baud: what should run
        self.analog_pins, self.sample_ms, self.period_ms = [], 5, 10
        self._uart_fns = collections.defaultdict(list)
        self._analog_fns = []
        self.reset()

    def reset(self):
        self.reader = Reader()
        self.version = None             # (protocol, text)
        self.status = None              # status() of the last status packet
        self.analog = collections.deque(maxlen=3000)    # (host time, {pin: volts})
        self.tail = {u: collections.deque(maxlen=64) for u in UARTS}     # each UART's last bytes
        self.uart_bytes = {u: 0 for u in UARTS}
        # (type, source) -> host times of packets; ('bytes', uart) -> (host time, n)
        self.times = collections.defaultdict(lambda: collections.deque(maxlen=1000))
        self.clock = ClockOffset()
        self.bytes_in = 0
        self.bad_packets = 0            # a good CRC but a layout this doesn't read
        self.wrong_protocol = None      # the board's protocol when it isn't PROTOCOL: the reader stopped
        self.opened_at = 0.0

    @property
    def is_open(self) -> bool:
        return self._serial is not None

    def open(self, port: str) -> None:
        import serial
        self.close()
        s = serial.Serial(port, BAUD, timeout=0.05, exclusive=True)
        with self.lock:
            self.reset()
        self.port, self._serial, self.error, self.opened_at = port, s, '', time.monotonic()
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def close(self) -> None:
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

    def _write(self, data: bytes) -> None:
        if self._serial is not None:
            try:
                self._serial.write(data)
            except Exception as e:      # unplugged: the reader notices too
                self.error = str(e)

    def send(self, cmd: int, target: int, payload: bytes = b'') -> None:
        self._write(command(cmd, target, payload))

    def ask_version(self) -> None:
        self.send(CMD_VERSION, BOARD)

    def set_uart(self, uart: int, baud: int) -> None:
        """Run this UART at this baud from now on (0: stopped)."""
        if baud:
            self.uarts[uart] = baud
        else:
            self.uarts.pop(uart, None)
        self._write(uart_set(uart, baud))

    def set_analog(self, pins: Sequence[int], sample_ms: int = 5, period_ms: int = 10) -> None:
        """Read these pins from now on ([]: none)."""
        self.analog_pins, self.sample_ms, self.period_ms = sorted(set(pins)), sample_ms, period_ms
        self._write(analog_set(self.analog_pins, sample_ms, period_ms))

    def write(self, uart: int, data: bytes) -> None:
        """Bytes out on a UART (at most 256 a command)."""
        for k in range(0, len(data), 256):
            self.send(CMD_UART_WRITE, uart, data[k:k + 256])

    def on_uart(self, uart: int, fn: Callable[[bytes, int, float], None]) -> None:
        self._uart_fns[uart].append(fn)

    def on_analog(self, fn: Callable[[Dict[int, float], int, float], None]) -> None:
        self._analog_fns.append(fn)

    def remove(self, fn) -> None:
        for fns in list(self._uart_fns.values()) + [self._analog_fns]:
            if fn in fns:
                fns.remove(fn)

    def _setup(self) -> None:
        """The board started: everything it should run, again."""
        for uart, baud in sorted(self.uarts.items()):
            self._write(uart_set(uart, baud))
        if self.analog_pins:
            self._write(analog_set(self.analog_pins, self.sample_ms, self.period_ms))

    def rate(self, ptype: int, source: int, window: float = 2.0) -> float:
        """Packets a second of this type and source, over the last `window` s."""
        now = time.monotonic()
        with self.lock:
            return sum(1 for t in self.times[(ptype, source)] if t > now - window) / window

    def byte_rate(self, uart: int, window: float = 2.0) -> float:
        """Bytes a second from a UART, over the last `window` s."""
        now = time.monotonic()
        with self.lock:
            return sum(n for t, n in self.times[('bytes', uart)] if t > now - window) / window

    def drift_ppm(self) -> Optional[float]:
        """How much slower the board's clock runs than this machine's (ppm; negative: faster)."""
        with self.lock:
            fit = self.clock.fit
            return fit[2] * 1000.0 if fit and len(self.clock.bins) >= 4 else None

    def _run(self):
        try:
            self._read()
        except Exception as e:          # noqa: BLE001: a reader that stops says why (a listener's error too)
            self.error = f'{type(e).__name__}: {e}'

    def _read(self):
        s = self._serial
        asked = time.monotonic()
        while not self._stop.is_set():
            if self.version is None and time.monotonic() - asked > ASK_VERSION:
                self.ask_version()      # its start-up version went missing (or it didn't restart)
                asked = time.monotonic()
            try:
                data = s.read(s.in_waiting or 1)
            except Exception as e:      # unplugged
                self.error = str(e)
                return
            if not data:
                continue
            now, now_ns = time.monotonic(), time.monotonic_ns()
            calls = []
            with self.lock:
                self.bytes_in += len(data)
                for p in self.reader.feed(data):
                    self.times[(p.type, p.source)].append(now)
                    if p.type == VERSION and p.payload:
                        self.version = (p.payload[0], p.payload[1:].decode(errors='replace'))
                        if self.version[0] != PROTOCOL:
                            self.wrong_protocol = self.version[0]
                            self.error = (f'the board speaks protocol {self.version[0]} ({self.version[1]}); this '
                                          f'speaks {PROTOCOL}: upload mega_hub firmware 0.3.0 to it')
                            return
                        calls.append((self._setup, ()))
                        continue
                    if self.version is None:        # not known to speak this protocol yet: its data can't be read
                        continue
                    try:
                        self._packet(p, now, now_ns, calls)
                    except (struct.error, ValueError, IndexError):
                        self.bad_packets += 1       # the right CRC, the wrong layout
            for fn, args in calls:      # outside the lock: a listener may ask for rates
                fn(*args)

    def _packet(self, p, now, now_ns, calls):
        """One data packet (under the lock); listeners to call afterwards go into calls."""
        if p.type == STATUS:
            self.status = status(p.payload)
        elif p.type == UART and p.source in UARTS:
            self.tail[p.source].extend(p.payload)
            self.uart_bytes[p.source] += len(p.payload)
            self.times[('bytes', p.source)].append((now, len(p.payload)))
            calls += [(fn, (p.payload, p.t_us, now)) for fn in self._uart_fns[p.source]]
        elif p.type == ANALOG:
            volts = analog(p.payload)['volts']
            self.analog.append((now, volts))
            calls += [(fn, (volts, p.t_us, now)) for fn in self._analog_fns]
        else:
            return
        self.clock.add(now_ns, p.t_us)


BOARD_IDS = ('usb-1a86_USB_Serial', 'usb-Arduino')      # /dev/serial/by-id: a CH340 clone's, an Arduino's own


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


def find_port() -> Optional[str]:
    """The first port that looks like an Arduino (its USB chip's /dev/serial/by-id name), else None."""
    found = [p for p in sorted(glob.glob('/dev/serial/by-id/*')) if os.path.basename(p).startswith(BOARD_IDS)]
    return found[0] if found else None


def printable(data: bytes) -> str:
    return ''.join(chr(b) if 32 <= b < 127 else '.' for b in data)


def main():
    ap = argparse.ArgumentParser(description='Check a sensor hub board: start some UARTs and analog pins, and '
                                             'print what comes for a while.')
    ap.add_argument('--port', default=None, help='default: the first Arduino in /dev/serial/by-id')
    ap.add_argument('--uart', action='append', default=[], metavar='N:BAUD',
                    help='start Serial N (1-3) at BAUD; again for more')
    ap.add_argument('--analog', default='', metavar='PINS', help='read these pins, e.g. 0-5 or 0,3,7')
    ap.add_argument('--seconds', type=float, default=10.0)
    args = ap.parse_args()
    port = args.port or find_port()
    if not port:
        sys.exit('no Arduino found: give its --port')
    link = Link()
    for spec in args.uart:
        uart, _, baud = spec.partition(':')
        link.uarts[int(uart)] = int(baud)
    if args.analog:
        link.analog_pins = parse_pins(args.analog)
    link.open(port)
    print(f'{port}: waiting for the board (opening the port restarts it) ...', flush=True)
    t0, shown = time.monotonic(), 0.0
    try:
        while time.monotonic() - t0 < args.seconds and not link.error:
            time.sleep(0.1)
            if time.monotonic() - shown < 1.0:
                continue
            shown = time.monotonic()
            with link.lock:
                version, st, last = link.version, link.status, link.analog[-1][1] if link.analog else None
            parts = [f'{shown - t0:4.1f} s', version[1] if version else 'no version yet']
            for uart in sorted(link.uarts):
                with link.lock:
                    tail = bytes(link.tail[uart])[-24:]
                parts.append(f'Serial{uart} {link.byte_rate(uart):.0f} B/s "{printable(tail)}"')
            if last:
                parts.append('  '.join(f'A{p} {v:.2f} V' for p, v in sorted(last.items())))
            if st:
                full = {u: s['full'] for u, s in st['uarts'].items() if s['full']}
                parts.append(f'commands {st["cmds_ok"]} ok, {st["cmds_bad"]} bad' +
                             (f'; buffer full {full}' if full else ''))
            print(' | '.join(parts), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        link.close()
    print(f'{link.reader.packets} packets, {link.reader.crc_errors} with a bad CRC' +
          (f'; stopped: {link.error}' if link.error else ''))


if __name__ == '__main__':
    main()
