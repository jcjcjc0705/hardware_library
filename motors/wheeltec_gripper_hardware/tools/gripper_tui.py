#!/usr/bin/env python3
"""Terminal console for the WHEELTEC MS42DC gripper on a DAMIAO USB2CAN, built on gripper.py.

Works over ssh or `docker exec`, no display needed:

    ros2 run wheeltec_gripper_hardware gripper_tui.py --port /dev/can_arm_l            # CAN ID 5
    ros2 run wheeltec_gripper_hardware gripper_tui.py --port /dev/can_arm_l --id 3
    ros2 run wheeltec_gripper_hardware gripper_tui.py --port /dev/can_arm_l --scan     # find it

The port must be free. In a running robot container, release it from ros2_control first
(every hardware component on that port), see the README. --scan first finds the DM motors on
the bus (a register read on 0x7FF) and skips their IDs: the gripper's all-zero status query
would be an MIT command to a DM.

Position control, in degrees of the gripper motor (20 = fully open, 1764 = fully closed). The
firmware moves relative to its own target, which nobody can read: only o and c (full stroke) set
it, so the arrows refuse until one of them has run. The space bar stops the motion; the target is
unknown again after it. Quitting leaves the gripper where it is.
"""

from __future__ import annotations

import argparse
import curses
import time
from typing import Optional

import gripper as G

KEYS = [
    ("o", "open fully"), ("c", "close fully"), ("left/right", "open/close by the step"),
    ("[ ]", "step"), ("- +", "speed"), ("space", "stop"), ("s", "rescan"), ("q", "quit"),
]
LOOP_S = 0.1       # status poll, 10 Hz
STEPS = (1.0, 2.0, 5.0, 10.0, 20.0, 45.0, 90.0, 180.0, 360.0, 720.0)   # degrees
SPEEDS = (1.0, 2.0, 5.0, 10.0, 20.0, 30.0, 42.0)                       # rad/s


class Console:
    def __init__(self, g: G.DmCanGripper, scan: bool):
        self.g = g
        self.step_i, self.speed_i = STEPS.index(90.0), SPEEDS.index(20.0)
        self.status: Optional[dict] = None
        self.status_at = 0.0
        self.last_angle: Optional[float] = None
        self.message = ""
        self.found = True
        g.log = self.on_log
        if scan:
            self.scan()
        else:
            self.found = self.g.get_status(timeout=0.1) is not None
            self.message = (f"gripper {g.addr} answers" if self.found else
                            f"no reply from CAN ID {g.addr} (power, wiring, termination, ID?); s to scan")

    @property
    def step(self) -> float:
        return STEPS[self.step_i]

    @property
    def speed(self) -> float:
        return SPEEDS[self.speed_i]

    def on_log(self, text: str) -> None:
        if not text.startswith(("TX ", "RX ")):     # the library's own notes, e.g. a resync
            self.message = text

    def scan(self) -> None:
        self.message = "scanning..."
        found, dm = self.g.scan()
        skipped = f" (skipped DM IDs {dm})" if dm else ""
        if found:
            self.g.addr = found[0]
            self.found = True
            self.message = f"gripper(s) at {found}, using {found[0]}{skipped}"
        else:
            self.found = False
            self.message = f"no gripper answered{skipped} (power, wiring, termination?)"

    def tick(self) -> None:
        st = self.g.get_status(timeout=0.05)
        if st is not None:
            self.last_angle = self.status["angle"] if self.status else None
            self.status, self.status_at = st, time.monotonic()

    def move(self, fn, *args) -> None:
        try:
            fn(*args)
        except (RuntimeError, ValueError) as e:
            self.message = str(e)

    def key(self, ch: int) -> bool:
        g = self.g
        if ch in (ord("q"), ord("Q")):
            return False
        if ch == ord("s"):
            self.scan()
        elif ch == ord("["):
            self.step_i = max(0, self.step_i - 1)
        elif ch == ord("]"):
            self.step_i = min(len(STEPS) - 1, self.step_i + 1)
        elif ch == ord("-"):
            self.speed_i = max(0, self.speed_i - 1)
        elif ch in (ord("+"), ord("=")):
            self.speed_i = min(len(SPEEDS) - 1, self.speed_i + 1)
        elif not self.found:
            self.message = "no gripper; s to scan"
        elif ch == ord("o"):
            self.move(g.open, self.speed)
            self.message = "opening fully"
        elif ch == ord("c"):
            self.move(g.close, self.speed)
            self.message = "closing fully (stops on what it grips)"
        elif ch in (curses.KEY_LEFT, curses.KEY_RIGHT):
            if not g.target_synced:
                self.message = "target unknown: o or c first (full stroke)"
            else:
                delta = self.step if ch == curses.KEY_RIGHT else -self.step
                target = min(G.FULL_CLOSE_ANGLE, max(G.FULL_OPEN_ANGLE, g.target + delta))
                self.move(g.move_to, target, self.speed)
                self.message = f"to {target:.1f} deg"
        elif ch == ord(" "):
            self.move(g.stop)
            self.message = "stopped; target unknown: o or c before stepping"
        return True

    def state(self) -> str:
        st = self.status
        if st is None:
            return "no reply"
        if time.monotonic() - self.status_at > 0.5:
            return "no reply (stale)"
        if st["reached"] and self.g.target_synced:   # after a stop "reached" can stay 1
            return "at target"
        if self.last_angle is None or abs(st["angle"] - self.last_angle) >= 0.3:
            return "moving"
        return "stopped (gripping?)" if self.g.target_synced else "stopped, target unknown"

    def draw(self, scr) -> None:
        scr.erase()
        h, w = scr.getmaxyx()

        def put(y: int, text: str, attr: int = 0) -> None:
            if 0 <= y < h:
                try:
                    scr.addnstr(y, 0, text, w - 1, attr)
                except curses.error:
                    pass

        g, st = self.g, self.status
        put(0, f"WHEELTEC gripper console  {g.port}   CAN ID {g.addr}   speed {self.speed:g} rad/s   "
               f"step {self.step:g} deg", curses.A_BOLD)
        put(2, "   state                  angle    target   speed rad/s   reached")
        angle = "     -  " if st is None else f"{st['angle']:8.1f}"
        target = "unknown " if not g.target_synced else f"{g.target:8.1f}"
        speed = "   -  " if st is None else f"{st['speed']:6.1f}"
        reached = "-" if st is None else ("yes" if st["reached"] else "no")
        put(3, f">  {self.state():20s} {angle}  {target}      {speed}       {reached}", curses.A_REVERSE)
        put(4, f"   range {G.FULL_OPEN_ANGLE} (open) - {G.FULL_CLOSE_ANGLE} (closed) deg; "
               "the speed reads 0 while closing (firmware)")
        put(6, self.message, curses.A_BOLD)
        keys = "  ".join(f"{k}: {v}" for k, v in KEYS)
        put(h - 2, keys[: w - 1])
        put(h - 1, keys[w - 1: 2 * (w - 1)])
        scr.refresh()


def run(scr, args) -> None:
    curses.curs_set(0)
    scr.nodelay(True)
    scr.keypad(True)
    g = G.DmCanGripper(args.port, addr=args.id, log=lambda m: None)
    try:
        console = Console(g, args.scan)
        next_t = time.perf_counter()
        while True:
            ch = scr.getch()
            while ch != -1:
                if not console.key(ch):
                    return
                ch = scr.getch()
            if console.found:
                console.tick()
            console.draw(scr)
            next_t += LOOP_S
            time.sleep(max(0.0, next_t - time.perf_counter()))
    finally:
        g.disconnect()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", help="DAMIAO USB2CAN serial port (default: the first one found)")
    ap.add_argument("--id", type=lambda x: int(x, 0), default=G.DM_ADDRESS,
                    help=f"the gripper's address = CAN ID ({G.DM_ADDRESS})")
    ap.add_argument("--scan", action="store_true", help="find the gripper (addresses 1-18, DM IDs skipped)")
    args = ap.parse_args()
    curses.wrapper(run, args)


if __name__ == "__main__":
    main()
