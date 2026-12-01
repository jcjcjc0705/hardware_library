#!/usr/bin/env python3
"""Terminal console for DAMIAO motors on one CAN bus, built on dm_motor.py.

Works over ssh or `docker exec`, no display needed:

    ros2 run damiao_hardware dm_tui.py --port /dev/ttyACM0            # scan CAN IDs 1-15
    ros2 run damiao_hardware dm_tui.py --port /dev/ttyACM0 --ids 2,3   # only these

The port must be free. In a running robot container, release it from ros2_control first
(every hardware component on that port), see the README.

Every motor starts in "monitor": its status is polled at 10 Hz and nothing is commanded.
"free" streams a zero-torque MIT command (kp 0, kd 0) and "hold" streams kp/kd toward the
target. Quitting, the space bar and any error disable the motors.
"""

from __future__ import annotations

import argparse
import curses
import time
from typing import Dict, List, Optional

from dm_motor import ERROR_TEXT, REG_INFO, DamiaoBus, DamiaoError, DamiaoMotor

KEYS = [
    ("up/down", "select"), ("e", "enable (free)"), ("d", "disable"), ("space", "disable all"),
    ("h", "hold here"), ("left/right", "jog"), ("[ ]", "step"), ("k K", "kp"),
    ("f", "free (zero torque)"), ("c", "clear fault"), ("p", "registers"), ("z", "set zero"),
    ("s", "rescan"), ("q", "quit"),
]
LOOP_S = 0.02        # 50 Hz command stream
POLL_EVERY = 5       # monitor: status request every 5th loop (10 Hz)
KP_MAX = 100.0
MAX_JOG = 0.5        # rad: the target never leads the measured position by more than this


class Console:
    def __init__(self, bus: DamiaoBus, ids: Optional[List[int]], kp: float, kd: float):
        self.bus, self.ids = bus, ids
        self.kp, self.kd, self.step = kp, kd, 0.05
        self.motors: List[DamiaoMotor] = []
        self.mode: Dict[int, str] = {}
        self.target: Dict[int, float] = {}
        self.sel = 0
        self.message = ""
        self.registers: Optional[Dict[int, Optional[float]]] = None
        self.confirm_zero = False

    # ── bus ──────────────────────────────────────────────────────────────
    def scan(self) -> None:
        self.disable_all()
        for m in list(self.motors):
            self.bus.remove_motor(m)
        self.motors, self.mode, self.target, self.registers = [], {}, {}, None
        found = self.bus.scan(self.ids if self.ids else range(1, 0x10))
        for slave, master in found.items():
            m = self.bus.add_motor(slave, master)
            self.bus.sync_limits(m)  # PMAX/VMAX/TMAX and the internal-position check
            self.motors.append(m)
            self.mode[slave] = "monitor"
        self.sel = 0
        self.message = (f"found {len(found)} motor(s)" if found else
                        "no motor answered (power, wiring, termination, IDs?)")

    def disable_all(self) -> None:
        for m in self.motors:
            try:
                self.bus.disable(m)
            except Exception:
                pass
            self.mode[m.slave_id] = "monitor"

    def selected(self) -> Optional[DamiaoMotor]:
        return self.motors[self.sel] if self.motors else None

    def tick(self, loop: int) -> None:
        for m in self.motors:
            mode = self.mode[m.slave_id]
            try:
                if mode == "monitor":
                    if loop % POLL_EVERY == 0:
                        self.bus.request_status(m)
                elif mode == "free":
                    self.bus.control_mit(m, 0.0, 0.0, self.bus.feedback(m).position, 0.0, 0.0)
                else:  # hold
                    self.bus.control_mit(m, self.kp, self.kd, self.target[m.slave_id], 0.0, 0.0)
            except DamiaoError as e:  # the library disables the motor before raising
                self.mode[m.slave_id] = "monitor"
                self.message = f"0x{m.slave_id:02X}: {e}"

    # ── keys ─────────────────────────────────────────────────────────────
    def key(self, ch: int) -> bool:
        m = self.selected()
        if self.confirm_zero:
            self.confirm_zero = False
            if ch in (ord("y"), ord("Y")) and m:
                self.bus.set_zero(m)
                self.bus.check_position(m)
                self.message = f"0x{m.slave_id:02X}: zero set here (RAM only; save it with DMTool)"
            else:
                self.message = "set zero cancelled"
            return True
        if ch in (ord("q"), ord("Q")):
            return False
        if ch == ord(" "):
            self.disable_all()
            self.message = "all motors disabled"
        elif ch == ord("s"):
            self.message = "scanning..."
            self.scan()
        elif ch == curses.KEY_UP and self.motors:
            self.sel = (self.sel - 1) % len(self.motors)
            self.registers = None
        elif ch == curses.KEY_DOWN and self.motors:
            self.sel = (self.sel + 1) % len(self.motors)
            self.registers = None
        elif ch == ord("["):
            self.step = max(0.005, self.step / 2)
        elif ch == ord("]"):
            self.step = min(0.5, self.step * 2)
        elif ch == ord("k"):
            self.kp = round(max(0.0, self.kp / 1.5), 2)
        elif ch == ord("K"):
            self.kp = round(min(KP_MAX, max(1.0, self.kp * 1.5)), 2)
        elif m is None:
            self.message = "no motor; s to rescan"
        elif ch == ord("e"):
            self.bus.enable(m)
            self.mode[m.slave_id] = "free"
            self.message = f"0x{m.slave_id:02X}: enabled, zero torque"
        elif ch == ord("d"):
            self.bus.disable(m)
            self.mode[m.slave_id] = "monitor"
            self.message = f"0x{m.slave_id:02X}: disabled"
        elif ch == ord("f"):
            if self.mode[m.slave_id] != "monitor":
                self.mode[m.slave_id] = "free"
        elif ch in (ord("h"), curses.KEY_LEFT, curses.KEY_RIGHT):
            if self.mode[m.slave_id] == "monitor":
                self.message = "enable it first (e)"
            elif not m.position_ok:
                self.message = (f"0x{m.slave_id:02X}: internal position outside ±PMAX, kp > 0 refused; "
                                "turn it back in free mode or power-cycle it")
            else:
                pos = self.bus.feedback(m).position
                if self.mode[m.slave_id] != "hold" or ch == ord("h"):
                    self.target[m.slave_id] = pos
                    self.mode[m.slave_id] = "hold"
                if ch != ord("h"):
                    t = self.target[m.slave_id] + (self.step if ch == curses.KEY_RIGHT else -self.step)
                    self.target[m.slave_id] = min(pos + MAX_JOG, max(pos - MAX_JOG, t))
        elif ch == ord("c"):
            ok = self.bus.clear_faults(m)
            self.mode[m.slave_id] = "monitor"
            self.message = f"0x{m.slave_id:02X}: " + ("fault cleared" if ok else "fault still present")
        elif ch == ord("p"):
            self.message = f"reading registers of 0x{m.slave_id:02X}..."
            self.registers = self.bus.read_all_params(m)
            self.message = f"registers of 0x{m.slave_id:02X} read"
        elif ch == ord("z"):
            if self.mode[m.slave_id] != "monitor":
                self.message = "disable it first (d)"
            else:
                self.confirm_zero = True
                self.message = f"set the present position of 0x{m.slave_id:02X} as zero? y/n"
        return True

    # ── screen ───────────────────────────────────────────────────────────
    def draw(self, scr) -> None:
        scr.erase()
        h, w = scr.getmaxyx()

        def put(y: int, text: str, attr: int = 0) -> None:
            if 0 <= y < h:
                try:
                    scr.addnstr(y, 0, text, w - 1, attr)
                except curses.error:
                    pass

        put(0, f"DAMIAO console  {self.bus.port}   kp {self.kp:g}  kd {self.kd:g}  "
               f"jog step {self.step:g} rad   rx {self.bus.rx_count} tx {self.bus.tx_count}",
            curses.A_BOLD)
        put(2, "   CAN  MST   state                 mode      pos     target    vel     tau  T mos/coil")
        now = time.time()
        for i, m in enumerate(self.motors):
            fb = self.bus.feedback(m)
            mode = self.mode[m.slave_id]
            if not fb.valid:
                state = "no feedback"
            else:
                state = ERROR_TEXT.get(fb.error, f"fault 0x{fb.error:X}")
                if now - fb.timestamp > 0.5:
                    state += " (stale)"
            target = f"{self.target[m.slave_id]:+8.3f}" if mode == "hold" else "     -  "
            flag = "" if m.position_ok else "  internal pos outside ±PMAX"
            line = (f"{'>' if i == self.sel else ' '}  0x{m.slave_id:02X} 0x{m.master_id:02X}  "
                    f"{state[:20]:20s}  {mode:7s} {fb.position:+8.3f} {target} {fb.velocity:+7.2f} "
                    f"{fb.torque:+7.2f}   {fb.t_mos:3d}/{fb.t_rotor:<3d}{flag}")
            put(3 + i, line, curses.A_REVERSE if i == self.sel else 0)
        y = 4 + len(self.motors)
        put(y, self.message, curses.A_BOLD)
        y += 2
        if self.registers is not None:
            items = [(rid, REG_INFO[rid][0], v) for rid, v in sorted(self.registers.items())]
            cols = max(1, (w - 1) // 46)
            rows = (len(items) + cols - 1) // cols
            for k, (rid, name, value) in enumerate(items):
                text = "-" if value is None else (f"{value:g}" if isinstance(value, float) else str(value))
                r, c = k % rows, k // rows
                if y + r < h - 2:
                    try:
                        scr.addnstr(y + r, c * 46, f"0x{rid:02X} {name[:28]:28s} {text}", 45)
                    except curses.error:
                        pass
        keys = "  ".join(f"{k}: {v}" for k, v in KEYS)
        put(h - 2, keys[: w - 1])
        put(h - 1, keys[w - 1: 2 * (w - 1)])
        scr.refresh()


def run(scr, args) -> None:
    curses.curs_set(0)
    scr.nodelay(True)
    scr.keypad(True)
    bus = DamiaoBus(args.port)
    bus.open()
    console = Console(bus, args.ids, args.kp, args.kd)
    try:
        console.scan()
        loop, next_t = 0, time.perf_counter()
        while True:
            ch = scr.getch()
            while ch != -1:
                if not console.key(ch):
                    return
                ch = scr.getch()
            console.tick(loop)
            if loop % 5 == 0:
                console.draw(scr)
            loop += 1
            next_t += LOOP_S
            time.sleep(max(0.0, next_t - time.perf_counter()))
    finally:
        bus.close()  # disables every motor


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", help="USB2CAN serial port (default: the first ttyACM/ttyUSB)")
    ap.add_argument("--ids", help="CAN IDs to use instead of scanning 1-15, e.g. 2,3")
    ap.add_argument("--kp", type=float, default=10.0, help="hold stiffness, N*m/rad (10)")
    ap.add_argument("--kd", type=float, default=1.0, help="hold damping, N*m*s/rad (1)")
    args = ap.parse_args()
    args.ids = [int(x, 0) for x in args.ids.split(",")] if args.ids else None
    curses.wrapper(run, args)


if __name__ == "__main__":
    main()
