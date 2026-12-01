#!/usr/bin/env python3
"""The motors of the Isaac Sim backend, for the step gate (docs/ARCHITECTURE.md 5.1, 5.2, 6.1).

isaac_sim_hardware sends the MIT commands (joint side) on <prefix>/joint_command (q*, dq*, tau_ff)
and <prefix>/joint_gains (kp, kd). In scene_gate.usda the step gate publishes the state before
every physics step on <prefix>/step_state and waits for this node's answer on
<prefix>/step_command: [k, effort per joint..., damping per joint...], joints in the order of
<prefix>/step_names. For every step, from the newest command (the targets are held between
commands, as the real drive holds its last CAN frame):

  DM joints  joint side -> motor side through the reduction r (q*r, dq*r, kp/r^2, kd/r^2, tau_ff/r),
             the joint's motor model package (its model.onnx, ideal or NSSM, with the package's
             delay), and back to the joint: torque * r. The damping channel (5.2) is 0 until a
             package has one.
  wheels     the response model in the config: the speed command arrives `delay` late, the target
             ramps to it at `accel`, and a velocity loop with gain `kd` follows the target, its
             torque kept to `torque_limit`. Nothing after this node limits a torque: PhysX's joint
             force limit caps the drive (the damping), not the actuation forces the gate writes.
  the rest   zero torque and `damping`: joints with no command (not wired), and every joint once
             no command has come for COMMAND_TIMEOUT.

A command source on the steps clock (six_leg_control's policy_runner with clock:=steps, steps.py)
sends its MIT command for step k on <prefix>/step_policy: [k, every, q*..., dq*..., kp..., kd...,
tau_ff...] in step_names order, NaN for joints it doesn't drive, a wheel's speed in dq*. From its
first message ([k, every] with NaN only arms it) this node then holds back its answer to every
step j with j - policy_delay_steps a multiple of `every` until the command of step
j - policy_delay_steps comes (at most policy_wait; then it keeps the previous one), and uses it from
step j on, in place of the controllers' commands for its joints. So the policy works on the physics steps like in Isaac Lab, whatever Isaac's frames do;
policy_delay_steps is where a measured delay of the robot's control loop goes (the motor packages
hold the motors' own delay). [k, 0], or MISSES due commands in a row not coming, ends it: back to
the controllers' commands.

It announces what it runs on <prefix>/models (std_msgs/String, JSON, latched): each motor model
package (name, kind, created, delay, the sha256 of its model.onnx and package.json, its joints), the
wheel model, the config and its sha256, policy_delay_steps. experiment_recorder puts that into every
recording's experiment.json, so a comparison knows which model versions the simulation ran.

The mechanism model (6.5) isn't trained yet; it will sit after the motor models. With the
real-time scene (no gate) no step_state comes and this node does nothing.

Parameters:
  config   actuators.yaml: which motor (package) and reduction each joint has, the wheel model
  models   directory of the motor model packages (actuator_model/models, mounted at /models)
  prefix   Isaac's topic prefix (/isaac)
  policy_wait          s to wait for a steps-clock source's command (0.03; the gate waits 0.05)
  policy_delay_steps   physics steps between the step a command is computed on and the step it
                       starts acting (default: the config's policy_delay_steps, else 0)
"""
import fnmatch
import hashlib
import json
import os
import socket
import time

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

COMMAND_TIMEOUT = 0.5    # s
MISSES = 3               # due steps-clock commands missing in a row before going back to the controllers'
PHYSICS_HZ = 200.0       # the gate's step (ARCHITECTURE 4.4)
META_KEY = 'six_leg.actuator'
ONNX_INPUTS = ['cmd_pos', 'cmd_vel', 'kp', 'kd', 'tau_ff', 'pos', 'vel', 'state']


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


class MotorGroup:
    """The joints that run one motor model package, stepped together."""

    def __init__(self, name, directory, joints, reductions):
        import onnxruntime as ort

        path = os.path.join(directory, 'model.onnx')
        self.directory = directory
        self.sha256 = sha256(path)
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(path, options, providers=['CPUExecutionProvider'])
        self.meta = json.loads(self.session.get_modelmeta().custom_metadata_map[META_KEY])
        if abs(float(self.meta['dt']) - 1.0 / PHYSICS_HZ) > 1e-9:
            raise ValueError(f'{path} was trained at dt {self.meta["dt"]} s, the gate steps {1 / PHYSICS_HZ} s')
        self.name = name
        self.joints = np.asarray(joints, int)
        self.r = np.asarray(reductions, np.float32)
        self.delay = int(self.meta.get('delay_steps', 0))
        self.package = {}
        package_json = os.path.join(directory, 'package.json')
        if os.path.exists(package_json):
            with open(package_json) as f:
                self.package = json.load(f)
            self.package_sha256 = sha256(package_json)
        else:
            self.package_sha256 = ''
        self.reset()

    def reset(self):
        n = len(self.joints)
        self.state = np.zeros((n, int(self.meta['state_size'])), np.float32)
        self.queue = []

    def step(self, cmd_q, cmd_dq, kp, kd, tau_ff, q, dq):
        """Joint-side arrays over this group's joints -> joint torque."""
        r = self.r
        command = [cmd_q * r, cmd_dq * r, kp / (r * r), kd / (r * r), tau_ff / r]
        if self.delay:
            self.queue.append(command)
            command = self.queue.pop(0) if len(self.queue) > self.delay else [np.zeros_like(c) for c in command]
        feed = dict(zip(ONNX_INPUTS, [c.astype(np.float32) for c in command]
                        + [(q * r).astype(np.float32), (dq * r).astype(np.float32), self.state]))
        tau_output, _, self.state = self.session.run(None, feed)
        return tau_output * r


class Wheels:
    def __init__(self, joints, delay, accel, kd, torque_limit):
        self.joints = np.asarray(joints, int)
        self.delay = int(round(delay * PHYSICS_HZ))
        self.accel = accel
        self.kd = kd
        self.torque_limit = torque_limit
        self.reset()

    def reset(self):
        self.queue = [np.zeros(len(self.joints))] * self.delay
        self.target = np.zeros(len(self.joints))

    def step(self, v_cmd, v):
        self.queue.append(v_cmd.copy())
        late = self.queue.pop(0)
        step = self.accel / PHYSICS_HZ
        self.target += np.clip(late - self.target, -step, step)
        return np.clip(self.kd * (self.target - v), -self.torque_limit, self.torque_limit)


class MotorModels(Node):
    def __init__(self):
        super().__init__('motor_models')
        config = self.declare_parameter('config', '').value
        self.models = self.declare_parameter('models', '/models').value
        prefix = self.declare_parameter('prefix', '/isaac').value
        self.policy_wait = float(self.declare_parameter('policy_wait', 0.03).value)
        with open(config) as f:
            self.config = yaml.safe_load(f)
        self.policy_delay = int(self.declare_parameter(
            'policy_delay_steps', int(self.config.get('policy_delay_steps', 0))).value)
        self.damping = float(self.config.get('damping', 1.0))
        self.names = None
        self.commands = {}          # 'command' / 'gains' -> (names tuple, arrays, receive time)
        self.k_last = -1
        self.times = []
        # a source on the steps clock (step_policy): its `every`, missed commands, commands by step,
        # the one in use ((q*, dq*, kp, kd, tau_ff), mask), and a step held back for it
        self.stepped = None
        self.misses = 0
        self.policy_cmds = {}
        self.override = None
        self.held = None             # (k, q, dq, perf_counter when held)
        self.waits = []

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.config_path = config
        self.prefix = prefix
        self.groups, self.wheels, self.rest = [], None, []
        self.models_pub = self.create_publisher(String, prefix + '/models', latched)
        self.announce()
        self.pub = self.create_publisher(Float64MultiArray, prefix + '/step_command', 1)
        self.create_subscription(String, prefix + '/step_names', self.on_names, latched)
        self.create_subscription(JointState, prefix + '/joint_command', lambda m: self.on_joint(m, 'command'), 1)
        self.create_subscription(JointState, prefix + '/joint_gains', lambda m: self.on_joint(m, 'gains'), 1)
        self.create_subscription(Float64MultiArray, prefix + '/step_policy', self.on_policy, 10)
        self.create_subscription(Float64MultiArray, prefix + '/step_state', self.on_state, 1)
        self.held_timer = self.create_timer(self.policy_wait, self.on_held_timeout)
        self.held_timer.cancel()
        self.get_logger().info(f'waiting for the step gate ({prefix}/step_names); packages from {self.models}')

    def on_names(self, msg):
        names = json.loads(msg.data)
        if names == self.names:
            return
        log = self.get_logger()
        groups, rest = {}, []
        wheel_rule = self.config['wheels']
        wheels = [i for i, n in enumerate(names) if fnmatch.fnmatch(n, wheel_rule['match'])]
        for i, name in enumerate(names):
            if i in wheels:
                continue
            rule = next((r for r in self.config['joints'] if fnmatch.fnmatch(name, r['match'])), None)
            if rule is None:
                rest.append(name)
                continue
            package = self.config['motors'][rule['motor']]
            groups.setdefault(package, ([], []))
            groups[package][0].append(i)
            groups[package][1].append(float(rule['reduction']))
        self.groups = []
        for package, (joints, reductions) in groups.items():
            try:
                group = MotorGroup(package, os.path.join(self.models, package), joints, reductions)
            except Exception as e:     # a missing or unreadable package: those joints get damping
                log.error(f'{package}: {e}; its {len(joints)} joints get damping only')
                continue
            self.groups.append(group)
            log.info(f'{package} ({group.meta["kind"]}, delay {group.delay} steps): '
                     + ', '.join(f'{names[j]} x{r:g}' for j, r in zip(joints, reductions)))
        self.wheels = Wheels(wheels, float(wheel_rule['delay']), float(wheel_rule['accel']), float(wheel_rule['kd']),
                             float(wheel_rule['torque_limit']))
        log.info(f'wheels: {", ".join(names[i] for i in wheels)} (delay {wheel_rule["delay"]} s, '
                 f'{wheel_rule["accel"]} rad/s^2, kd {wheel_rule["kd"]}, torque limit {wheel_rule["torque_limit"]} N*m)')
        if rest:
            log.warn(f'no motor in the config, damping only: {", ".join(rest)}')
        self.names = names
        self.index = {n: i for i, n in enumerate(names)}
        self.commands = {}
        self.rest = rest
        self.announce()

    def announce(self):
        """What this node runs, on <prefix>/models (latched): for the recordings."""
        names = self.names or []
        info = {
            'model': 'motors',
            'node': self.get_fully_qualified_name(),
            'host': socket.gethostname(),
            'state': 'running' if self.names is not None else 'waiting for the step gate',
            'config': {'path': self.config_path,
                       'sha256': sha256(self.config_path) if os.path.exists(self.config_path) else ''},
            'models_dir': self.models,
            'packages': [{
                'name': g.name, 'kind': g.meta.get('kind', ''), 'created': g.package.get('created', ''),
                'delay_steps': g.delay, 'rotor_inertia': g.package.get('rotor_inertia'),
                'model_sha256': g.sha256, 'package_sha256': g.package_sha256,
                'joints': [names[j] for j in g.joints], 'reductions': [float(r) for r in g.r],
            } for g in self.groups],
            'wheels': None if self.wheels is None else {
                'joints': [names[j] for j in self.wheels.joints],
                'delay_steps': self.wheels.delay, 'accel': self.wheels.accel, 'kd': self.wheels.kd,
                'torque_limit': self.wheels.torque_limit},
            'damping_only': self.rest,
            'damping': self.damping,
            'policy_delay_steps': self.policy_delay,
        }
        self.models_pub.publish(String(data=json.dumps(info)))

    def on_joint(self, msg, kind):
        if self.names is None:
            return
        n = len(self.names)
        index = [self.index.get(name, -1) for name in msg.name]
        known = [k for k, i in enumerate(index) if i >= 0]
        cols = [msg.position, msg.velocity, msg.effort]
        arrays = []
        for col in cols:
            a = np.zeros(n)
            if len(col) == len(msg.name):
                a[[index[k] for k in known]] = np.asarray(col, float)[known]
            arrays.append(a)
        mask = np.zeros(n, bool)
        mask[[index[k] for k in known]] = True
        self.commands[kind] = (arrays, mask, time.time())

    def on_policy(self, msg):
        if self.names is None:
            return
        d = np.asarray(msg.data, float)
        n = len(self.names)
        k, every = int(d[0]), int(d[1])
        log = self.get_logger()
        if every <= 0:
            if self.stepped:
                log.info('the steps-clock source ended: back to the controllers\' commands')
            self.stepped, self.override = None, None
            self.policy_cmds = {}
        elif len(d) == 2 + 5 * n:
            if not self.stepped:
                log.info(f'a source runs on the steps clock: its command every {every} steps, '
                         f'applied {self.policy_delay} steps later')
                self.policy_cmds = {}
            self.stepped, self.misses = every, 0
            arrays = d[2:].reshape(5, n)
            mask = np.isfinite(arrays[1])
            if mask.any():
                self.policy_cmds[k] = (np.nan_to_num(arrays), mask)
                for old in [j for j in self.policy_cmds if j < k - 50]:
                    del self.policy_cmds[old]
        held = self.held
        if held and (not self.stepped or held[0] - self.policy_delay in self.policy_cmds):
            self.release_held()

    def due(self, k):
        """The step whose steps-clock command starts acting at step k, or None."""
        if not self.stepped:
            return None
        due = k - self.policy_delay
        return due if due >= 0 and due % self.stepped == 0 else None

    def policy_command(self, k):
        """The steps-clock command to use at step k (its own when due and here, else the last)."""
        due = self.due(k)
        if due is None:
            return self.override if self.stepped else None
        entry = self.policy_cmds.pop(due, None)
        for old in [j for j in self.policy_cmds if j < due]:
            del self.policy_cmds[old]
        if entry is not None:
            self.override, self.misses = entry, 0
            return entry
        self.misses += 1
        if self.misses >= MISSES:
            self.get_logger().warn(f'no command from the steps-clock source for {MISSES} of its steps in a '
                                   'row: back to the controllers\' commands')
            self.stepped, self.override = None, None
            return None
        return self.override

    def release_held(self):
        k, q, dq, since = self.held
        self.held = None
        self.held_timer.cancel()
        self.waits.append(time.perf_counter() - since)
        self.answer(k, q, dq)

    def on_held_timeout(self):
        if self.held:
            self.release_held()
        else:
            self.held_timer.cancel()

    def on_state(self, msg):
        if self.names is None:
            return
        d = np.asarray(msg.data)
        n = len(self.names)
        k = int(d[0])
        if len(d) < 2 + 2 * n:
            return
        if k < self.k_last:                  # Stop and Play: a new run
            for group in self.groups:
                group.reset()
            self.wheels.reset()
            self.policy_cmds, self.override, self.held = {}, None, None
        self.k_last = k
        q, dq = d[2:2 + n], d[2 + n:2 + 2 * n]
        if self.held:                        # the gate moved on without an answer: answer it late
            self.release_held()
        due = self.due(k)
        if due is not None and due not in self.policy_cmds:
            self.held = (k, q, dq, time.perf_counter())       # answered when the command comes
            self.held_timer.reset()
            return
        self.answer(k, q, dq)

    def answer(self, k, q, dq):
        """Compute the torques and dampings of step k and send them to the gate."""
        t1 = time.perf_counter()
        n = len(self.names)
        stepped = self.policy_command(k)

        tau = np.zeros(n)
        damp = np.full(n, self.damping)
        command, gains = self.commands.get('command'), self.commands.get('gains')
        now = time.time()
        fresh = command and gains and now - command[2] < COMMAND_TIMEOUT
        if fresh or stepped is not None:
            if fresh:
                (cmd_q, cmd_dq, tau_ff), commanded, _ = command
                (kp, kd, _), _, _ = gains
            else:
                cmd_q, cmd_dq, tau_ff, kp, kd = (np.zeros(n) for _ in range(5))
                commanded = np.zeros(n, bool)
            if stepped is not None:          # the steps-clock source's joints take its command
                (sq, sdq, skp, skd, stau), mask = stepped
                cmd_q, cmd_dq, kp, kd, tau_ff = (np.where(mask, a, b) for a, b in
                                                 ((sq, cmd_q), (sdq, cmd_dq), (skp, kp), (skd, kd), (stau, tau_ff)))
                commanded = commanded | mask
            for group in self.groups:
                j = group.joints
                out = group.step(cmd_q[j], cmd_dq[j], kp[j], kd[j], tau_ff[j], q[j], dq[j])
                live = commanded[j]
                tau[j[live]] = out[live]
                damp[j[live]] = 0.0          # no damping channel in the packages yet
            w = self.wheels.joints
            if len(w):
                out = self.wheels.step(np.where(commanded[w], cmd_dq[w], 0.0), dq[w])
                tau[w] = out
                damp[w[commanded[w]]] = 0.0
        self.pub.publish(Float64MultiArray(data=[float(k)] + tau.tolist() + damp.tolist()))

        self.times.append(time.perf_counter() - t1)
        if len(self.times) == 2000:
            t = sorted(self.times)
            self.times = []
            text = f'step: median {1e3 * t[1000]:.2f} ms, p99 {1e3 * t[1980]:.2f} ms'
            waits, self.waits = sorted(self.waits), []
            if waits:
                text += (f'; waited for the steps-clock source {len(waits)} times, median '
                         f'{1e3 * waits[len(waits) // 2]:.2f} ms, max {1e3 * waits[-1]:.2f} ms')
            self.get_logger().info(text)


def main():
    rclpy.init()
    node = MotorModels()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
