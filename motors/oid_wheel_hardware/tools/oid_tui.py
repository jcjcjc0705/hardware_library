#!/usr/bin/env python3
"""Terminal console for OIDelec wheel drivers on one CAN bus, built on oid_wheel.py.

Works over ssh or `docker exec`, no display needed:

    ros2 run oid_wheel_hardware oid_tui.py --port /dev/ttyACM0 --ids 5
    ros2 run oid_wheel_hardware oid_tui.py --port /dev/ttyACM0          # scan IDs 1-16

The port must be free. In a running robot container, release it from ros2_control first
(every hardware component on that port), see the README. Scanning sends a fault query to
every ID, including other devices' IDs; give --ids when other devices share the bus.

Nothing moves until the heartbeat is on (b) and a velocity is set. Quitting and the space
bar stop every wheel (current 0, it coasts) and stop the heartbeat.
"""

from __future__ import annotations

import argparse
import curses
import time
from typing import Dict, List, Optional

from oid_wheel import (
    FAULT_TEXT, QUERY_INFO, GuardTripped, HeartbeatOff, OidBus, OidError, OidWheel, Query,
)

KEYS = [
    ("up/down", "select"), ("b", "heartbeat on/off"), ("left/right", "velocity -/+"),
    ("[ ]", "step"), ("0", "velocity 0"), ("space", "stop all"), ("z", "position := 0"),
    ("g", "clear guard"), ("r", "read everything"), ("s", "rescan"), ("q", "quit"),
]
LOOP_S = 0.02  # 50 Hz, one query per loop: several frames in a row upset the DAMIAO USB2CAN
OTHER_QUERIES = [Query.POSITION, Query.FAULT, Query.POSITION, Query.MOTOR_CURRENT,
                 Query.POSITION, Query.TEMPERATURE, Query.POSITION, Query.VOLTAGE]
RESEND_S = 0.5  # the driver keeps its target; resend it now and then in case a frame was lost


class Console:
    def __init__(self, bus: OidBus, args):
        self.bus, self.args = bus, args
        self.step = 0.5
        self.wheels: List[OidWheel] = []
        self.target: Dict[int, float] = {}
        self.sent_at: Dict[int, float] = {}
        self.sel = 0
        self.message = ""
        self.details: Optional[Dict[Query, object]] = None
        self.loop = 0

    def scan(self) -> None:
        self.bus.emergency_stop()
        for w in list(self.wheels):
            self.bus.remove_wheel(w)
        self.wheels, self.target, self.details = [], {}, None
        if self.args.ids:
            ids = [i for i in self.args.ids if self._answers(i)]
        else:
            ids = list(self.bus.scan(range(1, 17)).keys())
        for i in ids:
            w = self.bus.add_wheel(i, max_velocity=self.args.max_velocity)
            self.wheels.append(w)
            self.target[i] = 0.0
        self.sel = 0
        self.message = (f"found wheel(s) {ids}" if ids else
                        "no driver answered (power, wiring, termination, IDs?)")

    def _answers(self, node_id: int) -> bool:
        w = self.bus.add_wheel(node_id)
        try:
            return self.bus.query(w, Query.FAULT) is not None
        finally:
            self.bus.remove_wheel(w)

    def selected(self) -> Optional[OidWheel]:
        return self.wheels[self.sel] if self.wheels else None

    def tick(self) -> None:
        if not self.wheels:
            return
        w = self.wheels[(self.loop // 2) % len(self.wheels)]
        try:
            if self.loop % 2 == 0:
                self.bus.request(w, Query.SPEED)  # also feeds the library's speed guard
            else:
                self.bus.request(w, OTHER_QUERIES[(self.loop // 2) % len(OTHER_QUERIES)])
            now = time.time()
            for wheel in self.wheels:
                target = self.target[wheel.node_id]
                if (self.bus.heartbeat_running and target != 0.0 and not wheel.guard_tripped
                        and now - self.sent_at.get(wheel.node_id, 0.0) > RESEND_S):
                    self.bus.set_velocity(wheel, target)
                    self.sent_at[wheel.node_id] = now
        except OidError as e:
            self.message = str(e)
        self.loop += 1

    def set_target(self, w: OidWheel, value: float) -> None:
        value = max(-w.max_velocity, min(w.max_velocity, value))
        try:
            self.target[w.node_id] = self.bus.set_velocity(w, value)
            self.sent_at[w.node_id] = time.time()
        except (HeartbeatOff, GuardTripped) as e:
            self.message = str(e)

    def key(self, ch: int) -> bool:
        w = self.selected()
        if ch in (ord("q"), ord("Q")):
            return False
        if ch == ord(" "):
            self.bus.emergency_stop()
            for i in self.target:
                self.target[i] = 0.0
            self.message = "all wheels stopped, heartbeat off"
        elif ch == ord("s"):
            self.message = "scanning..."
            self.scan()
        elif ch == curses.KEY_UP and self.wheels:
            self.sel = (self.sel - 1) % len(self.wheels)
            self.details = None
        elif ch == curses.KEY_DOWN and self.wheels:
            self.sel = (self.sel + 1) % len(self.wheels)
            self.details = None
        elif ch == ord("["):
            self.step = max(0.05, self.step / 2)
        elif ch == ord("]"):
            self.step = min(5.0, self.step * 2)
        elif ch == ord("b"):
            if self.bus.heartbeat_running:
                self.bus.emergency_stop()
                for i in self.target:
                    self.target[i] = 0.0
                self.message = "heartbeat off, wheels stopped"
            else:
                self.bus.start_heartbeat(0.05)  # sends current 0 to every wheel first
                for wheel in self.wheels:
                    self.bus.set_speed_ramp(wheel, accel=self.args.accel, decel=self.args.decel)
                self.message = "heartbeat on"
        elif w is None:
            self.message = "no wheel; s to rescan"
        elif ch in (curses.KEY_LEFT, curses.KEY_RIGHT):
            delta = self.step if ch == curses.KEY_RIGHT else -self.step
            self.set_target(w, self.target[w.node_id] + delta)
        elif ch == ord("0"):
            self.set_target(w, 0.0)
        elif ch == ord("z"):
            self.bus.set_position(w, 0.0)
            self.message = f"wheel {w.node_id}: present position is now 0"
        elif ch == ord("g"):
            self.bus.clear_guard(w)
            self.message = f"wheel {w.node_id}: guard cleared"
        elif ch == ord("r"):
            self.message = f"reading wheel {w.node_id}..."
            self.details = self.bus.read_all(w)
            self.message = f"wheel {w.node_id} read"
        return True

    def draw(self, scr) -> None:
        scr.erase()
        h, width = scr.getmaxyx()

        def put(y: int, text: str, attr: int = 0) -> None:
            if 0 <= y < h:
                try:
                    scr.addnstr(y, 0, text, width - 1, attr)
                except curses.error:
                    pass

        hb = "ON" if self.bus.heartbeat_running else "off"
        put(0, f"OID wheel console  {self.bus.port}   heartbeat {hb}   step {self.step:g} rad/s   "
               f"rx {self.bus.rx_count} tx {self.bus.tx_count}", curses.A_BOLD)
        put(2, "    ID  fault                  target   speed      position   current  temp  volt  guard")
        for i, w in enumerate(self.wheels):
            fault = "-" if w.fault is None else (FAULT_TEXT.get(w.fault, f"fault {w.fault}"))
            speed = "   -   " if w.velocity is None else f"{w.velocity:+7.2f}"
            age = w.age(Query.SPEED)
            if age is not None and age > 0.5:
                speed += " (stale)"
            pos = "    -    " if w.position is None else f"{w.position:+9.3f}"
            cur, temp, volt = (w.get(Query.MOTOR_CURRENT), w.get(Query.TEMPERATURE),
                               w.get(Query.VOLTAGE))
            cur_s = "-" if cur is None else f"{cur:5.2f}"
            temp_s = "-" if temp is None else str(temp)
            volt_s = "-" if volt is None else str(volt)
            guard = ("TRIPPED: " + w.guard_reason) if w.guard_tripped else "ok"
            line = (f"{'>' if i == self.sel else ' '}  {w.node_id:3d}  {fault[:20]:20s}  "
                    f"{self.target[w.node_id]:+6.2f}  {speed:>7s}  {pos}  "
                    f"{cur_s:>6s}  {temp_s:>4s}  {volt_s:>4s}  {guard}")
            put(3 + i, line, curses.A_REVERSE if i == self.sel else 0)
        y = 4 + len(self.wheels)
        put(y, self.message, curses.A_BOLD)
        y += 2
        if self.details is not None:
            for k, (item, value) in enumerate(self.details.items()):
                name, _fmt, _scale, unit = QUERY_INFO[item]
                put(y + k, f"  {name:22s} {'-' if value is None else value} {unit}")
        keys = "  ".join(f"{k}: {v}" for k, v in KEYS)
        put(h - 2, keys[: width - 1])
        put(h - 1, keys[width - 1: 2 * (width - 1)])
        scr.refresh()


def run(scr, args) -> None:
    curses.curs_set(0)
    scr.nodelay(True)
    scr.keypad(True)
    bus = OidBus(args.port)
    bus.open()
    console = Console(bus, args)
    try:
        console.scan()
        next_t = time.perf_counter()
        while True:
            ch = scr.getch()
            while ch != -1:
                if not console.key(ch):
                    return
                ch = scr.getch()
            console.tick()
            if console.loop % 5 == 0:
                console.draw(scr)
            next_t += LOOP_S
            time.sleep(max(0.0, next_t - time.perf_counter()))
    finally:
        bus.close()  # stops every wheel and the heartbeat


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", help="USB2CAN serial port (default: the first ttyACM/ttyUSB)")
    ap.add_argument("--ids", help="driver CAN IDs instead of scanning 1-16, e.g. 5")
    ap.add_argument("--max-velocity", type=float, default=10.0, help="rad/s at the wheel (10)")
    ap.add_argument("--accel", type=float, default=20.0, help="rad/s^2, sent with the heartbeat (20)")
    ap.add_argument("--decel", type=float, default=20.0, help="rad/s^2, sent with the heartbeat (20)")
    args = ap.parse_args()
    args.ids = [int(x, 0) for x in args.ids.split(",")] if args.ids else None
    curses.wrapper(run, args)


if __name__ == "__main__":
    main()
