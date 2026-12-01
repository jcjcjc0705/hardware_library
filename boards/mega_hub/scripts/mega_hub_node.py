#!/usr/bin/env python3
"""A sensor hub board (an Arduino Mega with firmware/mega_hub, or another board that speaks its protocol) as a
ROS 2 node. The node knows no sensor: each sensor on the board is a plugin, a Python file from that sensor's
own package, which gets its UART's bytes or its analog pins' volts and publishes what they mean.

    ros2 run mega_hub mega_hub_node.py --ros-args -p port:=/dev/ttyUSB0 --params-file my_board.yaml

Parameters:
  port                the board's serial port (required)
  devices             the sensors on it, by name; each one's parameters are under its name:
  <name>.plugin       <package>/<file>: the plugin, installed in that package's lib/ (or the path of the file)
  <name>.uart         1-3: its UART (Serial1-3); none: it uses no UART
  <name>.baud         that UART's baud
  <name>.analog       its analog pins (0-15: A0-A15); none: it uses no pin
  analog_sample_ms    the pins in use are read this often (5)
  analog_period_ms    each pin's median of its last 3 reads is sent this often (10)
  and each plugin's own <name>.* (its package's README). See config/mega_hub.yaml.

A plugin file defines Plugin(node, name, board). Its constructor declares its parameters (under its name) and
makes its publishers; it may define on_start() (the board started and the plugin's UART or pins run: set the
sensor up), on_uart(data, t_us) (its UART's bytes, as they came, and the first one's board time),
on_analog({pin: volts}, t_us) (its pins) and tick() (10 times a second). All of them are called from one
thread, the one reading the port. `board` gives it: name, uart, baud, byte_us (one byte on its UART),
pins, write(data) (out on its UART), stamp(t_us) (a board time as builtin_interfaces/Time on this machine's
clock) and logger.

Stamps: a board time on this machine's clock is a line through the packets that came with the least delay over
the last 30 s, since a Mega's clock drifts (one measured 0.65 % slow; hub.ClockOffset).

It opens the port exclusively; that restarts the Mega, and packets start about 2 s later with its version (a
board that doesn't restart is asked for it every 4 s until it answers). Then it starts the UARTs and pins in
use and calls each plugin's on_start. A protocol other than hub.PROTOCOL
is refused. When the port goes away or nothing comes for 3 s (a status packet comes every second) it closes
it and tries again every 2 s. The board's counters that grow are logged: a UART's input buffer found full
(bytes lost) and bad commands; and packets here with a bad CRC.
"""
import importlib.util
import os
import struct
import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import hub  # noqa: E402

RETRY = 2.0             # s between tries to open the port
SILENT = 3.0            # s without a packet (once the board has started) before it starts over
START = 4.0             # s for the Mega to restart and send its first packet
TICK = 0.1              # s between the plugins' tick()


def plugin_path(spec: str) -> str:
    """<package>/<file> -> the file in that package's lib/; a path to a file as it is."""
    if os.path.isfile(spec):
        return spec
    package, _, file = spec.partition('/')
    from ament_index_python.packages import get_package_prefix
    return os.path.join(get_package_prefix(package), 'lib', package, file)


def load_plugin(name: str, spec: str):
    path = plugin_path(spec)
    folder = os.path.dirname(os.path.realpath(path))
    if folder not in sys.path:
        sys.path.insert(0, folder)              # its own package's modules beside it
    module_spec = importlib.util.spec_from_file_location(f'mega_hub_plugin_{name}', path)
    module = importlib.util.module_from_spec(module_spec)
    module_spec.loader.exec_module(module)
    return module.Plugin


class Board:
    """What a plugin gets: its channels on the board, and the board's clock."""

    def __init__(self, node, name, uart, baud, pins):
        self.node, self.name, self.uart, self.baud, self.pins = node, name, uart, baud, pins
        self.byte_us = hub.byte_us(baud) if baud else 0.0
        self.logger = node.get_logger().get_child(name)

    def write(self, data: bytes) -> None:
        if not self.uart:
            raise RuntimeError(f'{self.name}: no UART')
        self.node.write(self.uart, data)

    def stamp(self, t_us: int):
        return self.node.stamp(t_us)


class MegaHubNode(Node):
    def __init__(self):
        super().__init__('mega_hub')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.port = p('port', '')
        self.sample_ms = int(p('analog_sample_ms', 5))
        self.period_ms = int(p('analog_period_ms', 10))
        names = p('devices', Parameter.Type.STRING_ARRAY) or []
        if not self.port:
            raise RuntimeError('port is required (the board\'s serial port, e.g. /dev/ttyUSB0)')
        self.devices = []           # (name, plugin, board)
        self.uarts = {}             # uart -> baud
        self.pins = set()
        for name in names:
            spec = p(f'{name}.plugin', '')
            uart = p(f'{name}.uart', Parameter.Type.INTEGER) or 0
            baud = p(f'{name}.baud', Parameter.Type.INTEGER) or 0
            pins = list(p(f'{name}.analog', Parameter.Type.INTEGER_ARRAY) or [])
            if not spec:
                raise RuntimeError(f'{name}: {name}.plugin is required')
            if uart:
                if uart not in hub.UARTS or baud <= 0:
                    raise RuntimeError(f'{name}: uart 1-3 and a baud')
                if uart in self.uarts:
                    raise RuntimeError(f'{name}: Serial{uart} is another device\'s')
                self.uarts[uart] = baud
            hub.pins_mask(pins)                 # 0-15
            if self.pins & set(pins):
                raise RuntimeError(f'{name}: analog pins {sorted(self.pins & set(pins))} are another device\'s')
            self.pins |= set(pins)
            board = Board(self, name, uart, baud, pins)
            plugin = load_plugin(name, spec)(self, name, board)
            self.devices.append((name, plugin, board))
            self.get_logger().info(f'{name}: {spec}' + (f', Serial{uart} at {baud} baud' if uart else '') +
                                   (f', A{pins}' if pins else ''))
        self.clock = hub.ClockOffset()
        self.started = False
        self.serial = None
        self.write_lock = threading.Lock()
        self.counters = None        # the board's last status counters, to log the ones that grow
        self.errors = set()         # (device, callback) that raised: logged once
        self.stop = threading.Event()
        self.context.on_shutdown(self.stop.set)     # before rclpy stops: no publishing after it
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    # ---------------- for the plugins
    def write(self, uart: int, data: bytes) -> None:
        with self.write_lock:
            if self.serial is None:
                return
            for k in range(0, len(data), 256):
                self.serial.write(hub.command(hub.CMD_UART_WRITE, uart, data[k:k + 256]))

    def stamp(self, t_us: int):
        return Time(nanoseconds=self.clock.host_ns(t_us)).to_msg()

    def call(self, name, plugin, what, *args):
        fn = getattr(plugin, what, None)
        if fn is None:
            return
        try:
            fn(*args)
        except Exception as e:      # noqa: BLE001: one plugin's error doesn't stop the board
            if (name, what) not in self.errors:
                self.errors.add((name, what))
                self.get_logger().error(f'{name}.{what}: {type(e).__name__}: {e} (logged once)')

    # ---------------- the port
    def run(self):
        import serial
        warned = False
        while not self.stop.is_set():
            try:
                s = serial.Serial(self.port, hub.BAUD, timeout=0.05, exclusive=True)
            except (OSError, serial.SerialException) as e:
                if not warned:
                    self.get_logger().warning(f'{self.port}: {e}; trying again every {RETRY:g} s')
                    warned = True
                self.stop.wait(RETRY)
                continue
            warned = False
            with self.write_lock:
                self.serial = s
            try:
                self.read(s)
            except (OSError, serial.SerialException) as e:
                self.get_logger().warning(f'{self.port}: {e}; starting over')
            finally:
                with self.write_lock:
                    self.serial = None
                s.close()
            self.stop.wait(RETRY if not self.stop.is_set() else 0)

    def read(self, s):
        """Packets until the port goes, nothing comes for SILENT s, or the protocol is wrong."""
        reader = hub.Reader()
        opened = time.monotonic()
        last = None                 # when the last packet came
        asked = opened              # when the version was last asked for
        self.started = False        # its version came: the UARTs and pins are set
        next_tick = opened
        self.clock = hub.ClockOffset()
        self.counters = None
        while not self.stop.is_set():
            data = s.read(s.in_waiting or 1)
            arrival = self.get_clock().now().nanoseconds
            now = time.monotonic()
            packets = reader.feed(data) if data else []
            for p in packets:
                if not self.on_packet(s, p, arrival):
                    return
            if packets:
                last = now
            if not self.started and now - asked > START:
                # its start-up version went missing (or it didn't restart): ask, until it answers
                s.write(hub.command(hub.CMD_VERSION, hub.BOARD))
                asked = now
            if (last or opened + START) < now - SILENT:
                self.get_logger().warning(f'{self.port}: no packet for {SILENT:g} s; starting over')
                return
            if reader.crc_errors:
                self.get_logger().warning(f'{self.port}: {reader.crc_errors} packets with a bad CRC')
                reader.crc_errors = 0
            if now >= next_tick:
                next_tick = now + TICK
                if self.started:
                    for name, plugin, _ in self.devices:
                        self.call(name, plugin, 'tick')

    def on_packet(self, s, p, arrival):
        """One packet. False: stop reading (a protocol this node doesn't speak)."""
        if p.type == hub.VERSION:
            protocol, text = p.payload[0], p.payload[1:].decode(errors='replace')
            if protocol != hub.PROTOCOL:
                self.get_logger().error(f'{self.port}: {text}, protocol {protocol}; this node speaks {hub.PROTOCOL}: '
                                        'upload mega_hub firmware 0.3.0 to it', throttle_duration_sec=60.0)
                return False
            self.get_logger().info(f'{self.port}: {text}')
            self.started = True
            with self.write_lock:
                for uart, baud in sorted(self.uarts.items()):
                    s.write(hub.uart_set(uart, baud))
                if self.pins:
                    s.write(hub.analog_set(sorted(self.pins), self.sample_ms, self.period_ms))
            self.clock = hub.ClockOffset()
            self.clock.add(arrival, p.t_us)
            for name, plugin, _ in self.devices:
                self.call(name, plugin, 'on_start')
            return True
        if not self.started:            # not known to speak this protocol yet: its data can't be read
            return True
        try:
            if p.type == hub.ANALOG:
                volts = hub.analog(p.payload)['volts']
            elif p.type == hub.STATUS:
                st = hub.status(p.payload)
        except (struct.error, ValueError, IndexError):
            self.get_logger().warning(f'{self.port}: a packet of type {p.type} with a layout this node doesn\'t read',
                                      throttle_duration_sec=10.0)
            return True
        self.clock.add(arrival, p.t_us)
        if p.type == hub.UART:
            for name, plugin, board in self.devices:
                if board.uart == p.source:
                    self.call(name, plugin, 'on_uart', p.payload, p.t_us)
        elif p.type == hub.ANALOG:
            for name, plugin, board in self.devices:
                if board.pins:
                    self.call(name, plugin, 'on_analog', {k: volts[k] for k in board.pins if k in volts}, p.t_us)
        elif p.type == hub.STATUS:
            self.check(st)
        return True

    def check(self, st):
        """Log the board's counters that grew since its last status."""
        counters = {f'Serial{u} buffer full': v['full'] for u, v in st['uarts'].items()}
        counters['bad commands'] = st['cmds_bad']
        if self.counters is not None:
            grown = [f'{k} +{v - self.counters[k]}' for k, v in counters.items() if v > self.counters.get(k, v)]
            if grown:
                self.get_logger().warning(f'{self.port}: ' + ', '.join(grown) +
                                          ' (buffer full: bytes from that UART were lost)')
        self.counters = counters

    def shutdown(self):
        self.stop.set()
        self.thread.join(timeout=3.0)


def main():
    rclpy.init()
    node = MegaHubNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
