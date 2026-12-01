#!/usr/bin/env python3
"""Bench measurements of DAMIAO motors straight on the CAN adapter, faster than a control loop:
one frame to the motor every millisecond, so position, speed and fed-back torque come at 1 kHz.

    dm_bench.py --port P bus --ids 1,2,3,4 [--gripper 5] [--seconds 60]
    dm_bench.py --port P ringdown --id 2      # target steps, small kd: the stiffness the drive gives
    dm_bench.py --port P pulse --id 2         # feed-forward torque pulses: the inertia the commands see
    dm_bench.py --port P hold --id 2          # torque under the static friction: how the current gets there
    dm_bench.py analyze FILE.csv [--plot]     # again, from a recording

The port must be free (no ros2_control on it). The motor is found by --id (CAN ID); its Master
ID is read from the bus. The motor type comes from its pole pairs (21: DM-J10010, 14: DM-J4310),
which picks the gains, steps and torques below. The motor moves: a few tenths of a radian
around where it starts, up to 2 x the largest step in ringdown. A watchdog disables it on travel,
speed, a fault or a temperature over 60 C, and every exit disables it.

--current-loop-bandwidth B runs a test with I_BW (register 0x18) at B in RAM and puts the old
value back afterwards; nothing is saved to flash.

What the tests found on DM-J10010-2EC and DM-J4310-2EC (24 V, no load): the current loop does not
compensate the back EMF, so while the rotor accelerates the drive gives less torque than asked,
as if the rotor were heavier: 1.75 x the drive's identified inertia at the factory I_BW 1000,
1.35 x at 2000 (pulse), and the ringing stiffness is kp divided by the same factor (ringdown).
Standing still it gives what is asked (hold). The fed-back torque lags the torque acting by
about 10 ms (a first-order filter of ~8 ms and ~2 ms delay).

Every test writes <out>/<time>_<test>_id<N>.csv (every frame sent and every reply) and .json
(the plan, the registers, the result) and prints the analysis.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dm_motor import DamiaoBus, Reg, uint_to_float  # noqa: E402

TICK = 0.001
TEMP_LIMIT = 60
GRIPPER_REPLY_ID = 0x0A          # a WHEELTEC gripper answers its status query on 0x0A

# Per motor type. kp, kd: N*m/rad, N*m*s/rad; torques N*m; amplitudes rad; speeds rad/s.
PROFILES = {
    'DM-J10010': dict(
        # J ~0.05: kp 100 rings at ~33 rad/s; a step of 0.15 peaks at ~5 rad/s, under the 7.8 rad/s
        # no-load top speed at 24 V (15.6 at 48 V).
        ringdown=dict(kp=100.0, kd=0.05, amps=(0.05, 0.1, 0.15), rates=(100, 1000), repeats=2, settle=1.2),
        # Coulomb friction ~1 N*m, 2-2.6 to break away. 6 N*m for 60 ms: ~6 rad/s, ~0.2 rad.
        pulse=dict(torques=(4.0, 6.0), t_on=0.06, repeats=3, settle=1.2),
        hold=dict(torques=(0.8, 1.2), seconds=1.5),
        hold_gains=(30.0, 2.0), bus_gains=(40.0, 2.0), speed_limit=7.0),
    'DM-J4310': dict(
        # J ~0.0018; kp 1 and 2 don't ring through the friction, kp 4 does.
        ringdown=dict(kp=4.0, kd=0.005, amps=(0.1, 0.2, 0.3), rates=(100, 1000), repeats=2, settle=1.2),
        # Coulomb friction ~0.1 N*m. 0.6 N*m for 40 ms: ~11 rad/s, ~0.25 rad.
        pulse=dict(torques=(0.3, 0.6), t_on=0.04, repeats=3, settle=1.0),
        hold=dict(torques=(0.05, 0.08), seconds=1.5),
        hold_gains=(2.0, 0.1), bus_gains=(10.0, 0.5), speed_limit=19.0),
}
POLE_PAIRS = {21: 'DM-J10010', 14: 'DM-J4310'}


# ---------------------------------------------------------------------------------------------
# Running a plan
# ---------------------------------------------------------------------------------------------
class Recorder:
    """Every feedback frame of one motor, with the host's receive time."""

    def __init__(self, bus: DamiaoBus, master_id: int, can_id: int):
        self.bus, self.master_id, self.can_id = bus, master_id, can_id
        self.motor = None
        self.rows = []
        self.lock = threading.Lock()
        self.orig = bus._handle
        bus._handle = self.handle

    def handle(self, f):
        m = self.motor
        if f[1] == 0x11 and int.from_bytes(f[3:7], 'little') == self.master_id and m is not None:
            d = f[7:15]
            if d[2] not in (0x33, 0x55) or (d[0] | (d[1] << 8)) != self.can_id:   # not a register reply
                row = (time.perf_counter(),
                       uint_to_float((d[1] << 8) | d[2], -m.pmax, m.pmax, 16),
                       uint_to_float((d[3] << 4) | (d[4] >> 4), -m.vmax, m.vmax, 12),
                       uint_to_float(((d[4] & 0x0F) << 8) | d[5], -m.tmax, m.tmax, 12),
                       (d[0] >> 4) & 0x0F, d[6], d[7])
                with self.lock:
                    self.rows.append(row)
        self.orig(f)

    def last(self):
        with self.lock:
            return self.rows[-1] if self.rows else None


def wait_until(t):
    while True:
        left = t - time.perf_counter()
        if left <= 0:
            return
        if left > 0.0007:
            time.sleep(left - 0.0005)


def run_plan(bus, m, rec, q0, plan, travel, speed_limit):
    """plan: [(ticks, label, every, kp, kd, q_offset, dq, tau)]: an MIT frame every `every` ticks,
    a status query in between. Returns (sent, t0, late ticks, why it stopped early or '')."""
    sent = []
    t0 = time.perf_counter()
    k = late = 0
    for si, (n, label, every, kp, kd, off, dq, tau) in enumerate(plan):
        for i in range(n):
            target = t0 + k * TICK
            wait_until(target)
            now = time.perf_counter()
            if now - target > 0.0005:
                late += 1
            if i % every == 0:
                bus.control_mit(m, kp, kd, q0 + off, dq, tau)
                sent.append((now, si, 1))
            else:
                bus.request_status(m)
                sent.append((now, si, 0))
            k += 1
            last = rec.last()
            if last:
                _, q, v, _, err, tm, tr = last
                why = ''
                if err != 1:
                    why = f'error field {err}'
                elif abs(q - q0) > travel:
                    why = f'travel {q - q0:+.3f} rad'
                elif abs(v) > speed_limit:
                    why = f'speed {v:+.2f} rad/s'
                elif max(tm, tr) > TEMP_LIMIT:
                    why = f'temperature {tm}/{tr} C'
                if why:
                    return sent, t0, late, f'{label}: {why}'
    return sent, t0, late, ''


def plan_ringdown(p):
    r = p['ringdown']
    plan = []
    for rate in r['rates']:
        every = int(round(1.0 / (rate * TICK)))
        for amp in r['amps']:
            plan.append((500, f'hold {rate} Hz {amp}', every, r['kp'], r['kd'], 0.0, 0.0, 0.0))
            for _ in range(r['repeats']):
                n = int(r['settle'] / TICK)
                plan.append((n, f'step {rate} Hz {amp}', every, r['kp'], r['kd'], amp, 0.0, 0.0))
                plan.append((n, f'back {rate} Hz {amp}', every, r['kp'], r['kd'], 0.0, 0.0, 0.0))
    return plan, 2 * max(r['amps']) + 0.3          # a lightly damped step overshoots to ~2 x


def plan_pulse(p):
    r = p['pulse']
    kph, kdh = p['hold_gains']
    plan = [(500, 'hold', 1, kph, kdh, 0.0, 0.0, 0.0)]
    n = int(r['t_on'] / TICK)
    for torque in r['torques']:
        for i in range(r['repeats']):
            s = 1 if i % 2 == 0 else -1
            plan += [(n, f'pulse {s * torque:+g}', 1, 0.0, 0.0, 0.0, 0.0, s * torque),
                     (n, f'brake {-s * torque:+g}', 1, 0.0, 0.0, 0.0, 0.0, -s * torque),
                     (int(r['settle'] / TICK), 'hold', 1, kph, kdh, 0.0, 0.0, 0.0)]
    return plan, 0.8


def plan_hold(p):
    r = p['hold']
    kph, kdh = p['hold_gains']
    plan = [(500, 'hold', 1, kph, kdh, 0.0, 0.0, 0.0)]
    for torque in r['torques']:
        for s in (1, -1):
            plan += [(300, 'free', 1, 0.0, 0.0, 0.0, 0.0, 0.0),
                     (int(r['seconds'] / TICK), f'static {s * torque:+g}', 1, 0.0, 0.0, 0.0, 0.0, s * torque),
                     (600, 'free', 1, 0.0, 0.0, 0.0, 0.0, 0.0)]
    return plan, 0.3


PLANS = {'ringdown': plan_ringdown, 'pulse': plan_pulse, 'hold': plan_hold}


def read_retry(bus, m, rid, tries=3):
    for _ in range(tries):
        v = bus.read_param(m, rid)
        if v is not None:
            return v
        time.sleep(0.05)
    return None


def measure(args):
    bus = DamiaoBus(args.port)
    bus.open()
    time.sleep(0.3)
    masters = bus.scan(range(args.id, args.id + 1))
    if args.id not in masters:
        bus.close()
        raise SystemExit(f'no motor answers on CAN ID {args.id}')
    master = masters[args.id]
    rec = Recorder(bus, master, args.id)
    m = bus.add_motor(args.id, master)
    old_ibw = None
    result = {}
    try:
        bus.sync_limits(m)
        npp = read_retry(bus, m, Reg.NPP)
        kind = POLE_PAIRS.get(int(npp or 0))
        if kind is None:
            raise SystemExit(f'CAN ID {args.id}: {npp} pole pairs, no profile for it')
        p = dict(PROFILES[kind])
        if args.speed_limit:
            p['speed_limit'] = args.speed_limit
        mode = read_retry(bus, m, Reg.CTRL_MODE)
        if not m.limits_synced or mode is None or int(mode) != 1 or not m.position_ok:
            raise SystemExit(f'CAN ID {args.id}: limits read {m.limits_synced}, mode {mode}, internal position '
                             f'in range {m.position_ok}: not running (MIT mode and a position inside ±PMAX needed)')
        ibw = read_retry(bus, m, Reg.I_BW)
        if args.current_loop_bandwidth:
            bus.disable(m)
            old_ibw = ibw
            if not bus.write_param(m, Reg.I_BW, args.current_loop_bandwidth):
                raise SystemExit('could not write I_BW')
            ibw = read_retry(bus, m, Reg.I_BW)
            print(f'I_BW {old_ibw:g} -> {ibw:g} in RAM for this test')
        inertia = read_retry(bus, m, Reg.Inertia)
        gr = read_retry(bus, m, Reg.Gr)
        rec.motor = m
        q0 = bus.refresh_status(m).position
        plan, travel = PLANS[args.test](p)
        print(f'CAN ID {args.id} (Master 0x{master:X}, {kind}, I_BW {ibw:g}): {args.test}, '
              f'{sum(s[0] for s in plan) * TICK:.1f} s from {q0:+.3f} rad')
        bus.enable(m)
        time.sleep(0.05)
        if not bus.refresh_status(m).enabled:
            raise SystemExit(f'CAN ID {args.id} did not enable')
        sent, t0, late, aborted = run_plan(bus, m, rec, q0, plan, travel, p['speed_limit'])
        time.sleep(0.05)
        result = dict(test=args.test, can_id=args.id, master_id=master, motor=kind, q0=q0, tick=TICK,
                      plan=plan, profile=p, register_inertia=inertia, gear_ratio=gr, current_loop_bandwidth=ibw,
                      pmax=m.pmax, vmax=m.vmax, tmax=m.tmax, late_ticks=late, aborted=aborted,
                      sent=len(sent), received=len(rec.rows))
    finally:
        bus.disable(m)
        if old_ibw is not None:
            ok = bus.write_param(m, Reg.I_BW, old_ibw)
            print(f'I_BW back to {old_ibw:g}: {"ok" if ok else "FAILED, check it"}')
        bus.close()
    os.makedirs(args.out, exist_ok=True)
    base = os.path.join(args.out, time.strftime('%Y%m%d-%H%M%S') + f'_{args.test}_id{args.id}')
    with open(base + '.csv', 'w') as f:
        f.write('dir,t,seg,mit,q,dq,tau,err,t_mos,t_rotor\n')
        for t, si, mit in sent:
            f.write(f'tx,{t - t0:.6f},{si},{mit},,,,,,\n')
        for t, q, dq, tau, err, tm, tr in rec.rows:
            if t >= t0 - 0.01:
                f.write(f'rx,{t - t0:.6f},,,{q:.6f},{dq:.5f},{tau:.5f},{err},{tm},{tr}\n')
    with open(base + '.json', 'w') as f:
        json.dump(result, f, indent=1)
    print(f'sent {result["sent"]}, received {result["received"]}, late ticks {result["late_ticks"]}'
          + (f'; STOPPED EARLY at {result["aborted"]}' if result['aborted'] else ''))
    print('wrote', base + '.csv')
    analyze(base + '.csv', args.plot)


# ---------------------------------------------------------------------------------------------
# The bus test
# ---------------------------------------------------------------------------------------------
def bus_test(args):
    ids = [int(x) for x in args.ids.split(',')]
    if args.gripper and args.gripper in ids:
        raise SystemExit('the gripper address must not be a DM CAN ID: the query is all zeros, an MIT frame to a DM')
    bus = DamiaoBus(args.port)
    bus.open()
    time.sleep(0.3)
    lock = threading.Lock()
    state = dict(cycle=-1)
    replies, other = {}, {}
    masters = {}
    orig = bus._handle

    def handle(f):
        can_id = int.from_bytes(f[3:7], 'little')
        with lock:
            if f[1] != 0x11:
                other[f[1]] = other.get(f[1], 0) + 1
            elif can_id in masters:
                key = (masters[can_id], state['cycle'])
                replies[key] = replies.get(key, 0) + 1
            elif args.gripper and can_id == GRIPPER_REPLY_ID and f[7] == args.gripper:
                key = ('gripper', state['cycle'])
                replies[key] = replies.get(key, 0) + 1
        orig(f)

    found = bus.scan(range(min(ids), max(ids) + 1))
    missing = [i for i in ids if i not in found]
    if missing:
        bus.close()
        raise SystemExit(f'no answer from CAN IDs {missing}')
    motors, gains, q0 = {}, {}, {}
    try:
        for i in ids:
            m = bus.add_motor(i, found[i])
            bus.sync_limits(m)
            kind = POLE_PAIRS.get(int(read_retry(bus, m, Reg.NPP) or 0))
            mode = read_retry(bus, m, Reg.CTRL_MODE)
            if kind is None or mode is None or int(mode) != 1 or not m.position_ok:
                raise SystemExit(f'CAN ID {i}: type {kind}, mode {mode}, position in range {m.position_ok}: not running')
            motors[i], gains[i] = m, PROFILES[kind]['bus_gains']
        bus._handle = handle
        with lock:
            masters.update({found[i]: i for i in ids})
        for i, m in motors.items():
            q0[i] = bus.refresh_status(m).position
            bus.enable(m)
        time.sleep(0.1)
        for i, m in motors.items():
            if not bus.refresh_status(m).enabled:
                raise SystemExit(f'CAN ID {i} did not enable')
        n = int(args.seconds * 100)
        t0 = time.perf_counter()
        late, aborted, ran = 0, '', 0
        w = 2 * math.pi * 0.5
        for k in range(n):
            target = t0 + k * 0.01
            wait_until(target)
            if time.perf_counter() - target > 0.005:
                late += 1
            t = k * 0.01
            a = 0.2 * min(1.0, t / 2.0)                     # +-0.2 rad, 0.5 Hz, faded in over 2 s
            with lock:
                state['cycle'] = k
            for i, m in motors.items():
                kp, kd = gains[i]
                bus.control_mit(m, kp, kd, q0[i] + a * math.sin(w * t), a * w * math.cos(w * t), 0.0)
            if args.gripper:
                bus._send(args.gripper, bytes(8))           # status query, mode 0
            ran = k + 1
            if k % 10 == 0:
                for i, m in motors.items():
                    fb = bus.feedback(m)
                    if not fb.enabled or abs(fb.position - q0[i]) > 0.5 or max(fb.t_mos, fb.t_rotor) > TEMP_LIMIT:
                        aborted = f'CAN ID {i} at cycle {k}: {fb.error_text}, travel {fb.position - q0[i]:+.3f}'
                        break
                if aborted:
                    break
        time.sleep(0.05)
        with lock:
            state['cycle'] = -2
    finally:
        for m in motors.values():
            bus.disable(m)
        bus.close()
    print(f'{ran} cycles at 100 Hz ({ran / 100:.1f} s), {late} sent more than 5 ms late'
          + (f'; STOPPED EARLY: {aborted}' if aborted else ''))
    for dev in ids + (['gripper'] if args.gripper else []):
        counts = [replies.get((dev, k), 0) for k in range(ran)]
        run = worst = 0
        for c in counts:
            run = run + 1 if c == 0 else 0
            worst = max(worst, run)
        name = f'CAN ID {dev}' if dev != 'gripper' else f'gripper {args.gripper}'
        print(f'{name:12s} replies {sum(counts)}/{ran}, cycles without one {sum(c == 0 for c in counts)} '
              f'(late into the next: {sum(c > 1 for c in counts)}), longest gap {worst}')
    print('adapter frames other than received CAN:', {hex(k): v for k, v in other.items()} or 'none')


# ---------------------------------------------------------------------------------------------
# Analysis
# ---------------------------------------------------------------------------------------------
def load(path):
    meta = json.load(open(path[:-4] + '.json'))
    tx, rx = [], []
    for line in open(path).readlines()[1:]:
        r = line.rstrip('\n').split(',')
        if r[0] == 'tx':
            tx.append((float(r[1]), int(r[2]), int(r[3])))
        else:
            rx.append((float(r[1]), float(r[4]), float(r[5]), float(r[6])))
    tx, rx = np.array(tx), np.array(rx)
    rx = rx[rx[:, 0] >= tx[0, 0]]
    # A reply is the drive's state when the request arrived: its time is the request's plus half the trip.
    idx = np.searchsorted(tx[:, 0], rx[:, 0], side='right') - 1
    lat = rx[:, 0] - tx[idx, 0]
    ts = tx[idx, 0] + np.median(lat) / 2
    seg = tx[idx, 1].astype(int)
    plan = meta['plan']
    starts = np.r_[0, np.cumsum([s[0] for s in plan])] * meta['tick']
    return meta, tx, ts, seg, rx[:, 1], rx[:, 2], rx[:, 3], lat, plan, starts


def sent_gain(x, top):
    """A gain as the 12-bit MIT field carries it (truncated)."""
    return int(x / top * 4095) * top / 4095


def accel(t, x, half=0.004):
    """Second derivative by local quadratic fits over +-half s."""
    a = np.full(len(t), np.nan)
    for i in range(len(t)):
        lo, hi = np.searchsorted(t, t[i] - half), np.searchsorted(t, t[i] + half, 'right')
        if hi - lo >= 5:
            a[i] = 2 * np.polyfit(t[lo:hi] - t[i], x[lo:hi], 2)[0]
    return a


def analyze(path, plot=False):
    meta, tx, ts, seg, q, dq, tau, lat, plan, starts = load(path)
    J = meta['register_inertia'] * meta['gear_ratio'] ** 2
    print(f'{meta["motor"]} CAN ID {meta["can_id"]}, I_BW {meta["current_loop_bandwidth"]:g}: {meta["test"]}; '
          f'register inertia x Gr^2 = {J:.5f} kg*m^2; reply {np.median(lat) * 1e3:.2f} ms after the request')
    if meta['aborted']:
        print(f'  stopped early at {meta["aborted"]}')
    {'ringdown': analyze_ringdown, 'pulse': analyze_pulse, 'hold': analyze_hold}[meta['test']](
        meta, ts, seg, q, dq, tau, plan, starts, J, plot, path)


def analyze_ringdown(meta, ts, seg, q, dq, tau, plan, starts, J, plot, path):
    tg = np.arange(ts[0], ts[-1], TICK)
    qg, dqg, taug = np.interp(tg, ts, q), np.interp(tg, ts, dq), np.interp(tg, ts, tau)
    q0 = meta['q0']
    rows = {}
    for i, (n, label, every, kp, kd, off, _, _) in enumerate(plan):
        if not label.startswith(('step', 'back')) or i + 1 > len(starts) - 1:
            continue
        kp_s, kd_s = sent_gain(kp, 500), sent_gain(kd, 5)
        q_des = q0 + off
        t1, t2 = starts[i], starts[i + 1]
        sel = (tg >= t1 + 0.003) & (tg < t2)
        if sel.sum() < 50:
            continue
        e, tt = qg[sel] - q_des, tg[sel]
        v = np.convolve(dqg[sel], np.ones(5) / 5, mode='same')
        ext_t, ext_e = [], []
        for z in np.where(np.sign(v[1:]) != np.sign(v[:-1]))[0]:
            lo, hi = max(z - 6, 0), min(z + 7, len(e))
            j = lo + (np.argmax(e[lo:hi]) if e[z] > 0 else np.argmin(e[lo:hi]))
            if not ext_t or tt[j] - ext_t[-1] > 0.01:
                ext_t.append(tt[j])
                ext_e.append(e[j])
        amp = abs(plan[i][5] - (plan[i - 1][5] if i else 0)) or abs(off)
        big = [k for k, x in enumerate(ext_e) if abs(x) > 0.2 * amp]
        run = []
        for k in big:                                   # the first unbroken run of big swings
            if run and k != run[-1] + 1:
                break
            run.append(k)
        hp = np.diff([ext_t[k] for k in run])[:4]
        if len(hp) == 0:
            continue
        w = math.pi / float(np.mean(hp))
        # The fed-back torque against the MIT law: gain and lag over the first 0.5 s.
        win = sel & (tg < t1 + 0.5)
        best = None
        for d in np.arange(0, 0.0205, 0.0005):
            u = kp_s * (q_des - np.interp(tg[win] - d, tg, qg)) - kd_s * np.interp(tg[win] - d, tg, dqg)
            A = np.c_[u, np.ones_like(u)]
            coef = np.linalg.lstsq(A, taug[win], rcond=None)[0]
            r2 = 1 - np.var(taug[win] - A @ coef) / np.var(taug[win])
            if best is None or r2 > best[2]:
                best = (d, coef[0], r2)
        key = (label.split()[1], amp)
        rows.setdefault(key, []).append((w, J * w * w / kp_s, kp_s / (w * w), best))
    print(f'  {"MIT":>7} {"step":>5} | {"w rad/s":>8} {"stiffness/kp":>12} {"kp/w^2":>9} | {"fed-back/law":>12} {"lag ms":>6}')
    for (rate, amp), vals in sorted(rows.items(), key=lambda kv: (int(kv[0][0]), kv[0][1])):
        w = np.median([v[0] for v in vals])
        print(f'  {rate:>4} Hz {amp:5.2f} | {w:8.2f} {np.median([v[1] for v in vals]):12.3f} '
              f'{np.median([v[2] for v in vals]):9.5f} | {np.median([v[3][1] for v in vals]):12.2f} '
              f'{np.median([v[3][0] for v in vals]) * 1e3:6.1f}   ({len(vals)} steps)')
    print('  stiffness/kp uses the register inertia; kp/w^2 is the inertia the commands see. Small steps '
          'read high: friction stops them sooner.')
    if plot:
        _plot(path, 'ringdown', meta, ts, q, dq, tau, plan, starts, J)


def analyze_pulse(meta, ts, seg, q, dq, tau, plan, starts, J, plot, path):
    print(f'  {"pulse":>10} | {"a1":>7} {"a2":>7} | {"J = 2P/(a1-a2)":>14} {"x register":>10} {"friction":>8}')
    by = {}
    for i, (n, label, every, kp, kd, off, _, torque) in enumerate(plan):
        if not label.startswith('pulse') or i + 1 >= len(plan) or not plan[i + 1][1].startswith('brake'):
            continue
        s = np.sign(torque)
        fits = []
        for a, b in ((starts[i] + 0.004, starts[i + 1]), (starts[i + 1] + 0.004, starts[i + 2])):
            sel = (ts >= a) & (ts < b) & (np.sign(dq) == s)      # while still turning the first way
            fits.append(2 * np.polyfit(ts[sel] - a, q[sel], 2)[0] if sel.sum() >= 8 else np.nan)
        a1, a2 = fits
        Jp = 2 * abs(torque) / abs(a1 - a2)
        tc = abs(torque - Jp * a1) if torque > 0 else abs(-torque + Jp * a1)
        by.setdefault(abs(torque), []).append(Jp)
        print(f'  {label:>10} | {a1:7.1f} {a2:7.1f} | {Jp:14.5f} {Jp / J:10.2f} {tc:8.3f}')
    for p, v in by.items():
        print(f'  P = {p:g}: the commands see J = {np.median(v):.5f} = {np.median(v) / J:.2f} x the register')
    if plot:
        _plot(path, 'pulse', meta, ts, q, dq, tau, plan, starts, J)


def analyze_hold(meta, ts, seg, q, dq, tau, plan, starts, J, plot, path):
    marks = (5, 10, 20, 50, 100, 500, 1000, 1450)
    print('  fed-back / asked torque at ' + ', '.join(f'{m} ms' for m in marks))
    for i, (n, label, *_rest) in enumerate(plan):
        if not label.startswith('static'):
            continue
        torque = plan[i][7]
        sel = (ts >= starts[i]) & (ts < starts[i + 1])
        tt, rr = ts[sel] - starts[i], tau[sel] / torque
        vals = []
        for m in marks:
            w = np.abs(tt - m / 1e3) <= (0.001 if m < 50 else 0.01)
            vals.append(np.mean(rr[w]) if w.any() else np.nan)
        print(f'  {label:>12} (moved {np.ptp(q[sel]) * 1e3:4.1f} mrad): ' + ' '.join(f'{v:5.2f}' for v in vals))
    res = 2 * meta['tmax'] / 4095
    print(f'  torque resolution {res:.4f} N*m: a value of one count is in every ratio')
    if plot:
        _plot(path, 'hold', meta, ts, q, dq, tau, plan, starts, J)


def _plot(path, test, meta, ts, q, dq, tau, plan, starts, J):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('  (no matplotlib: no plot)')
        return
    q0 = meta['q0']
    if test == 'hold':
        fig, ax = plt.subplots(figsize=(9, 4))
        for i, (n, label, *_r) in enumerate(plan):
            if label.startswith('static'):
                sel = (ts >= starts[i]) & (ts < starts[i + 1])
                ax.plot((ts[sel] - starts[i]) * 1e3, np.convolve(tau[sel] / plan[i][7], np.ones(9) / 9, 'same'),
                        label=label, lw=1)
        ax.set_xscale('log')
        ax.set_xlim(1, 1500)
        ax.axhline(1, color='0.7', lw=0.6)
        ax.set_xlabel('ms after the torque was asked')
        ax.set_ylabel('fed-back / asked')
        ax.legend(fontsize=7)
    else:
        picks = [i for i, s in enumerate(plan) if s[1].startswith('step' if test == 'ringdown' else 'pulse')]
        if test == 'ringdown':                               # the first step of each condition
            seen, keep = set(), []
            for i in picks:
                if plan[i][1] not in seen:
                    seen.add(plan[i][1])
                    keep.append(i)
            picks = keep
        else:
            picks = picks[:1] + picks[-1:]
        fig, axs = plt.subplots(len(picks), 1, figsize=(10, 2.6 * len(picks)), squeeze=False)
        for ax, i in zip(axs[:, 0], picks):
            span = 0.45 if test == 'ringdown' else 2 * plan[i][0] * TICK + 0.06
            sel = (ts > starts[i] - 0.02) & (ts < starts[i] + span)
            x = (ts[sel] - starts[i]) * 1e3
            n, label, every, kp, kd, off, _, torque = plan[i]
            si = np.searchsorted(starts, ts[sel], side='right') - 1     # the plan segment of each sample
            if test == 'ringdown':
                target = q0 + np.array([plan[k][5] for k in si])
                law = sent_gain(kp, 500) * (target - q[sel]) - sent_gain(kd, 5) * dq[sel]
                ax.plot(x, law, label='MIT law')
            else:
                ax.plot(x, [plan[k][7] if plan[k][1].startswith(('pulse', 'brake')) else 0 for k in si], label='asked')
            ax.plot(x, tau[sel], label='fed-back torque')
            ax.plot(x, J * accel(ts[sel], q[sel]), label='register J x acceleration', lw=1)
            ax.set_title(label, fontsize=9)
            ax.set_ylabel('N*m')
            ax.legend(fontsize=7)
        axs[-1, 0].set_xlabel('ms')
    fig.suptitle(f'{meta["motor"]} CAN ID {meta["can_id"]}, I_BW {meta["current_loop_bandwidth"]:g}: {test}', fontsize=9)
    fig.tight_layout()
    out = path[:-4] + '.png'
    fig.savefig(out, dpi=105)
    print('  plot:', out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', help='the CAN adapter, e.g. /dev/serial/by-id/usb-HDSC_CDC_Device_...-if00')
    sub = ap.add_subparsers(dest='test', required=True)
    for name in PLANS:
        s = sub.add_parser(name)
        s.add_argument('--id', type=int, required=True, help='CAN ID')
        s.add_argument('--out', default='.', help='directory for the recording (.)')
        s.add_argument('--current-loop-bandwidth', type=float, help='I_BW in RAM for this test, then back')
        s.add_argument('--speed-limit', type=float, help='watchdog speed, rad/s (the profile\'s: 24 V top speeds)')
        s.add_argument('--plot', action='store_true')
    s = sub.add_parser('bus')
    s.add_argument('--ids', required=True, help='CAN IDs, e.g. 1,2,3,4')
    s.add_argument('--gripper', type=int, help='also query a WHEELTEC gripper at this address every cycle')
    s.add_argument('--seconds', type=float, default=60.0)
    s = sub.add_parser('analyze')
    s.add_argument('csv')
    s.add_argument('--plot', action='store_true')
    args = ap.parse_args()
    if args.test == 'analyze':
        analyze(args.csv, args.plot)
        return
    if not args.port:
        ap.error('--port is needed')
    if args.test == 'bus':
        bus_test(args)
    else:
        measure(args)


if __name__ == '__main__':
    main()
