"""Where ir_ui.py gets the IR voltages from (no Qt):

  HubIr    a sensor hub board's analog pins: mega_hub's protocol (version 3), which the Arduino Mega's firmware
           speaks, or another board's; it sends millivolts. Needs mega_hub's hub.py (hub_module()).
  TextIr   any board that prints a line of numbers for each reading on a serial port (an Arduino, ESP32, Pico, ...):
           up to 16, in A0, A1, ... order, separated by spaces or commas, as volts, millivolts, or ADC counts of a
           given full scale (1023 at 5 V for a 10-bit 5 V board, 4095 at 3.3 V for a 12-bit 3.3 V one).

Both: open(...), close(), is_open, error, port, readings(since) -> [(host time, [volts])], rate(), channels.
The GP2Y0A02 itself only gives a voltage (up to about 2.8 V): something has to read it.
"""
import collections
import glob
import importlib.util
import os
import re
import threading
import time
from typing import List, Optional

UNITS = ['V', 'mV', '1023@5V', '4095@3.3V']                # what a TextIr line's numbers are
FULL_SCALE = {'1023@5V': (1023, 5.0), '4095@3.3V': (4095, 3.3)}
NUMBER = re.compile(r'[-+]?\d+(?:\.\d+)?')
KEEP = 3000             # readings kept (30 s at 100 a second)
MAX_INPUTS = 16         # a sensor hub board's A0-A15


def to_volts(values: List[float], unit: str) -> List[float]:
    if unit == 'V':
        return list(values)
    if unit == 'mV':
        return [v / 1000.0 for v in values]
    full, ref = FULL_SCALE[unit]
    return [v * ref / full for v in values]


def parse_line(line: str, unit: str) -> Optional[List[float]]:
    """A printed line -> up to MAX_INPUTS voltages, or None when it has no number."""
    numbers = NUMBER.findall(line)
    return to_volts([float(n) for n in numbers[:MAX_INPUTS]], unit) if numbers else None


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


class HubIr:
    """Any analog pins of a sensor hub board (A0-A5 by default), through a hub.Link it opens; set_pins() changes
    them while it runs."""

    def __init__(self, hub, pins=(0, 1, 2, 3, 4, 5)):
        self.hub = hub
        self.pins = list(pins)
        self.link = hub.Link()
        self.lock = threading.Lock()
        self.ir = collections.deque(maxlen=KEEP)
        self.link.on_analog(self._on_analog)
        self.link.analog_pins = self.pins           # sent once the board has started

    channels = property(lambda self: len(self.pins))

    def set_pins(self, pins):
        self.pins = list(pins)
        with self.lock:
            self.ir.clear()
        if self.link.is_open and self.link.version:
            self.link.set_analog(self.pins)
        else:
            self.link.analog_pins = self.pins       # sent once the board has started

    def _on_analog(self, volts, t_us, now):
        with self.lock:
            self.ir.append((now, [volts.get(p, 0.0) for p in self.pins]))

    @property
    def is_open(self) -> bool:
        return self.link.is_open

    @property
    def error(self) -> str:
        return self.link.error

    @property
    def wrong_protocol(self):
        return self.link.wrong_protocol

    @property
    def port(self) -> str:
        return self.link.port

    @property
    def version(self):
        return self.link.version

    def open(self, port: str):
        with self.lock:
            self.ir.clear()
        self.link.open(port)

    def ask_version(self):
        self.link.ask_version()

    @property
    def opened_at(self) -> float:
        return self.link.opened_at

    def close(self):
        self.link.close()

    def readings(self, since: float):
        with self.lock:
            return [(t, v) for t, v in self.ir if t >= since]

    def rate(self, window: float = 2.0) -> float:
        now = time.monotonic()
        with self.lock:
            return sum(1 for t, _ in self.ir if t > now - window) / window


class TextIr:
    """A board printing a line of numbers for each reading."""

    def __init__(self):
        self.port, self.error, self.unit, self.channels = '', '', 'V', 0
        self.version = None
        self.lock = threading.Lock()
        self.ir = collections.deque(maxlen=KEEP)
        self._serial = None
        self._thread = None
        self._stop = threading.Event()

    @property
    def is_open(self) -> bool:
        return self._serial is not None

    def open(self, port: str, baud: int = 115200, unit: str = 'V'):
        import serial
        self.close()
        if unit not in UNITS:
            raise ValueError(f'unit {unit}: one of {", ".join(UNITS)}')
        self._serial = serial.Serial(port, baud, timeout=0.1, exclusive=True)
        self.port, self.unit, self.error, self.channels = port, unit, '', 0
        with self.lock:
            self.ir.clear()
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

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

    def readings(self, since: float):
        with self.lock:
            return [(t, v) for t, v in self.ir if t >= since]

    def rate(self, window: float = 2.0) -> float:
        now = time.monotonic()
        with self.lock:
            return sum(1 for t, _ in self.ir if t > now - window) / window

    def _run(self):
        s = self._serial
        while not self._stop.is_set():
            try:
                line = s.readline()
            except Exception as e:      # unplugged
                self.error = str(e)
                return
            volts = parse_line(line.decode(errors='replace'), self.unit) if line.endswith(b'\n') else None
            if volts:
                with self.lock:
                    self.ir.append((time.monotonic(), volts))
                    self.channels = max(self.channels, len(volts))
