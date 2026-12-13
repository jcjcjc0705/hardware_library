#!/usr/bin/env python3
"""The motors of the Isaac Sim backend (README).

Isaac publishes the joints after every physics step on <prefix>/joint_states, stamped with the
simulation time; before the next step, the scene's step gate waits for this node's answer on
<prefix>/step_command: [k, effort per joint..., damping per joint...], k = that state's stamp in
physics steps, joints in the order of joint_states (the articulation's). With every answer it
publishes the motors' state of that step on <prefix>/motor_states (sensor_msgs/JointState, stamped
with step k's simulation time), which isaac_sim_hardware reads as the real robot reads its drives:
each joint's angle and speed from Isaac, the torque its motor puts out over the step (Isaac's effort
in joint_states is not the applied torque: it agrees on average, not while the joint accelerates),
and the grippers' motors.

isaac_sim_hardware sends the controllers' MIT commands (joint side) on <prefix>/joint_command (q*,
dq*, tau_ff) and <prefix>/joint_gains (kp, kd), once per control cycle, stamped with the step that
cycle read (the first step of each 1/control_rate s of simulation time). A cycle's command starts
acting control_delay_steps after its step: from the first command on, this node holds back its
answer to that step until the command comes (at most control_wait; then it keeps the one before),
so the controllers run on the physics steps, one cycle per 1/control_rate s of simulation time
whatever Isaac's frames do, like the real robot's controller_manager on its own clock. MISSES due
commands in a row not coming (the stack stopped or is too slow): it answers with the newest one
without waiting, until that one is COMMAND_TIMEOUT s old, and waits again once commands come.
For every step, from the controllers' command in use (the targets are held between commands, as the
real drive holds its last CAN frame):

  DM joints  joint side -> motor side through the reduction r (q*r, dq*r, kp/r^2, kd/r^2, tau_ff/r),
             the joint's motor model package (its model.onnx, ideal or NSSM, with the package's
             delay), and back to the joint: torque * r. The damping channel is 0 until a
             package has one.
  wheels     the response model in the config: the speed command arrives `delay` late, the target
             ramps to it at `accel`, and a velocity loop with gain `kd` follows the target, its
             torque kept to `torque_limit`. Nothing after this node limits a torque: PhysX's joint
             force limit caps the drive (the damping), not the actuation forces the gate writes.
  grippers   the config's `grippers`: a stepper in position mode turning a lead screw whose nut moves
             the fingers through a linkage. The robot commands the motor's angle on a joint of its
             own (`command`), which the scene doesn't have; the scene has the fingers (`fingers`, the
             first one driven, the others following it by mimic). The target arrives `delay` s
             late, kept to [open, closed]; the motor turns toward it at `speed` as long as the
             fingers keep up: each finger is pulled to the linkage's angle for the motor's (the
             `linkage` table, motor rad -> finger rad) by a spring `kp`, `kd` (the damping channel)
             of at most `torque_limit`; where a finger would need more, the motor stalls (the real
             one stops on an object, its target kept, and goes on once it is free). The motor's
             angle and speed go out in motor_states under the command joint's name (effort 0).
             A scene without the fingers: the motor turns freely.
  the rest   zero torque and `damping`: joints with no command (not wired), and every joint once
             no command has come for COMMAND_TIMEOUT.

A command source on the steps clock (a policy runner that keeps time by the physics steps)
sends its MIT command for step k on <prefix>/step_policy: [k, every, q*..., dq*..., kp..., kd...,
tau_ff...] in joint_states order, NaN for joints it doesn't drive, a wheel's speed in dq*. From its
first message ([k, every] with NaN only arms it) this node then holds back its answer to every
step j with j - policy_delay_steps a multiple of `every` until the command of step
j - policy_delay_steps comes (at most policy_wait; then it keeps the previous one), and uses it from
step j on, in place of the controllers' commands for its joints. So the policy works on the physics
steps like in Isaac Lab, whatever Isaac's frames do; policy_delay_steps is where a measured delay of
the robot's control loop goes (the motor packages hold the motors' own delay). [k, 0], or MISSES due
commands in a row not coming, ends it: back to the controllers' commands.

It announces what it runs on <prefix>/models (std_msgs/String, JSON, latched): each motor model
package (name, kind, created, delay, the sha256 of its model.onnx and package.json, its joints), the
wheel model, the config and its sha256, policy_delay_steps, control_rate and control_delay_steps.
experiment_recorder puts that into every recording's experiment.json, so a comparison knows which
model versions the simulation ran.

Parameters:
  config   a YAML file: which motor (package) and reduction each joint has, the wheel model
  models   directory of the motor model packages (each a model.onnx and its package.json)
  prefix   Isaac's topic prefix (/isaac)
  control_rate         Hz of the controllers' cycles: controller_manager's update_rate (100)
  control_delay_steps  physics steps between the step a control cycle reads and the step its
                       command starts acting, 1 or more (default: the config's
                       control_delay_steps, else one control cycle)
  control_wait         s to wait for the controllers' command (0.03; the gate waits 0.05)
  policy_wait          s to wait for a steps-clock source's command (0.03)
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
from builtin_interfaces.msg import Time
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

COMMAND_TIMEOUT = 0.5    # s
MISSES = 3               # due commands missing in a row before not waiting for that source
PHYSICS_HZ = 200         # the scene's physics step
META_KEY = 'actuator_model'          # the model's metadata (JSON): kind, state_size, dt, ...
ONNX_INPUTS = ['cmd_pos', 'cmd_vel', 'kp', 'kd', 'tau_ff', 'pos', 'vel', 'state']


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def steps(stamp):
    """A stamp (simulation time) in physics steps."""
    return int(round((stamp.sec + stamp.nanosec * 1e-9) * PHYSICS_HZ))


def stamp_of(k):
    """Step k's simulation time, exactly."""
    ns = k * 1000000000 // PHYSICS_HZ
    return Time(sec=ns // 1000000000, nanosec=ns % 1000000000)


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


class Grippers:
    """Steppers driving fingers through a lead screw and a linkage (the config's `grippers`)."""

    def __init__(self, config, names):
        index = {n: i for i, n in enumerate(names)}
        self.commands = [g['command'] for g in config['joints']]
        self.fingers = [np.asarray([index[f] for f in g['fingers'] if f in index], int) for g in config['joints']]
        self.missing = [[f for f in g['fingers'] if f not in index] for g in config['joints']]
        self.open, self.closed = float(config['open']), float(config['closed'])
        self.speed = float(config['speed'])
        self.delay = int(round(float(config['delay']) * PHYSICS_HZ))
        self.kp, self.kd = float(config['kp']), float(config['kd'])
        self.torque_limit = float(config['torque_limit'])
        table = np.asarray(config['linkage'], float)
        self.motor_table, self.finger_table = table[:, 0], table[:, 1]
        if np.any(np.diff(self.motor_table) <= 0) or np.any(np.diff(self.finger_table) <= 0):
            raise ValueError('grippers.linkage must rise in both columns')
        self.target = {}                  # command joint -> its newest target (rad of the motor)
        self.reset()

    def reset(self):
        n = len(self.commands)
        self.angle = np.full(n, self.open)
        self.velocity = np.zeros(n)
        self.queue = [[None] * n for _ in range(self.delay)]

    def finger_angle(self, motor):
        return np.interp(motor, self.motor_table, self.finger_table)

    def motor_angle(self, finger):
        return np.interp(finger, self.finger_table, self.motor_table)

    def step(self, q, dq, tau, damp):
        """One physics step: the fingers' torques and dampings into tau, damp; the motors move."""
        self.queue.append([self.target.get(c) for c in self.commands])
        late = self.queue.pop(0)
        dt = 1.0 / PHYSICS_HZ
        reach = self.torque_limit / self.kp     # finger rad a spring at the limit stretches
        for g, fingers in enumerate(self.fingers):
            m = self.angle[g]
            goal = m if late[g] is None else min(max(late[g], self.open), self.closed)
            move = float(np.clip(goal - m, -self.speed * dt, self.speed * dt))
            if len(fingers) and move:
                theta = float(q[fingers[0]])
                if move > 0:                    # closing: no further than the fingers can be pulled
                    new = max(m, min(m + move, float(self.motor_angle(theta + reach))))
                else:
                    new = min(m, max(m + move, float(self.motor_angle(theta - reach))))
            else:
                new = m + move
            self.velocity[g] = (new - m) / dt
            self.angle[g] = new
            if len(fingers):
                link = self.finger_angle(new)
                slope = (self.finger_angle(new + 1e-4) - self.finger_angle(new - 1e-4)) / 2e-4
                # the spring to the linkage's angle, moving with it (the damping channel brakes the rest)
                pull = self.kp * (link - q[fingers]) + self.kd * slope * self.velocity[g]
                tau[fingers] = np.clip(pull, -self.torque_limit, self.torque_limit)
                damp[fingers] = self.kd


class MotorModels(Node):
    def __init__(self):
        super().__init__('motor_models')
        config = self.declare_parameter('config', '').value
        self.models = self.declare_parameter('models', '/models').value
        prefix = self.declare_parameter('prefix', '/isaac').value
        self.policy_wait = float(self.declare_parameter('policy_wait', 0.03).value)
        self.control_wait = float(self.declare_parameter('control_wait', 0.03).value)
        self.control_rate = int(self.declare_parameter('control_rate', 100).value)
        if self.control_rate <= 0:
            raise ValueError('control_rate must be positive')
        with open(config) as f:
            self.config = yaml.safe_load(f)
        self.policy_delay = int(self.declare_parameter(
            'policy_delay_steps', int(self.config.get('policy_delay_steps', 0))).value)
        self.control_delay = int(self.declare_parameter('control_delay_steps', int(self.config.get(
            'control_delay_steps', max(1, round(PHYSICS_HZ / self.control_rate))))).value)
        if self.control_delay < 1:
            raise ValueError('control_delay_steps must be 1 or more: a cycle reads a step after it was answered')
        self.damping = float(self.config.get('damping', 1.0))
        self.names = None
        self.k_last = -1
        self.k_answered = -1
        self.times = []
        # the controllers' commands by the step their cycle read: tag -> {'command': (arrays, mask,
        # gripper targets), 'gains': arrays, 'time': receive time}; the newest complete one, the one
        # the next due step waits for, whether to wait, missed in a row
        self.ctrl = {}
        self.ctrl_last = None
        self.ctrl_expect = None
        self.ctrl_wait = False
        self.ctrl_misses = 0
        # a source on the steps clock (step_policy): its `every`, missed commands, commands by step,
        # the one in use ((q*, dq*, kp, kd, tau_ff), mask), and a step held back for it
        self.stepped = None
        self.misses = 0
        self.policy_cmds = {}
        self.override = None
        self.held = None             # (k, q, dq, perf_counter when held, what it waits for)
        self.waits = {'policy': [], 'controllers': []}
        self.missed = 0              # the controllers' commands that came too late

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.config_path = config
        self.prefix = prefix
        self.groups, self.wheels, self.rest, self.grippers = [], None, [], None
        self.models_pub = self.create_publisher(String, prefix + '/models', latched)
        self.announce()
        self.pub = self.create_publisher(Float64MultiArray, prefix + '/step_command', 1)
        self.state_pub = self.create_publisher(JointState, prefix + '/motor_states', 10)
        self.create_subscription(JointState, prefix + '/joint_states', self.on_state, 10)
        self.create_subscription(JointState, prefix + '/joint_command', lambda m: self.on_joint(m, 'command'), 10)
        self.create_subscription(JointState, prefix + '/joint_gains', lambda m: self.on_joint(m, 'gains'), 10)
        self.create_subscription(Float64MultiArray, prefix + '/step_policy', self.on_policy, 10)
        self.held_timer = self.create_timer(min(self.policy_wait, self.control_wait), self.on_held_timeout)
        self.held_timer.cancel()
        self.get_logger().info(f"waiting for Isaac's joint states ({prefix}/joint_states); "
                               f'packages from {self.models}')

    def on_names(self, names):
        log = self.get_logger()
        groups, rest = {}, []
        wheel_rule = self.config['wheels']
        wheels = [i for i, n in enumerate(names) if fnmatch.fnmatch(n, wheel_rule['match'])]
        self.grippers = None
        fingers = set()
        if self.config.get('grippers'):
            self.grippers = Grippers(self.config['grippers'], names)
            fingers = {i for f in self.grippers.fingers for i in f.tolist()}
            for command, f, missing in zip(self.grippers.commands, self.grippers.fingers, self.grippers.missing):
                log.info(f'gripper {command}: ' + (f'fingers {", ".join(names[i] for i in f)}' if len(f) else
                                                   'no fingers in the scene, the motor turns freely')
                         + (f' (not in the scene: {", ".join(missing)})' if len(f) and missing else ''))
        for i, name in enumerate(names):
            if i in wheels or i in fingers:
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
        self.reset_controllers()
        self.rest = rest
        self.announce()

    def announce(self):
        """What this node runs, on <prefix>/models (latched): for the recordings."""
        names = self.names or []
        info = {
            'model': 'motors',
            'node': self.get_fully_qualified_name(),
            'host': socket.gethostname(),
            'state': 'running' if self.names is not None else "waiting for Isaac's joint states",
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
            'grippers': None if self.grippers is None else {
                'commands': self.grippers.commands,
                'fingers': [[names[i] for i in f] for f in self.grippers.fingers],
                'delay_steps': self.grippers.delay, 'speed': self.grippers.speed, 'kp': self.grippers.kp,
                'kd': self.grippers.kd, 'torque_limit': self.grippers.torque_limit},
            'damping_only': self.rest,
            'damping': self.damping,
            'policy_delay_steps': self.policy_delay,
            'control_rate': self.control_rate,
            'control_delay_steps': self.control_delay,
        }
        self.models_pub.publish(String(data=json.dumps(info)))

    # ── the controllers' commands, one per control cycle, by the step that cycle read ──

    def window(self, k):
        """The control cycle (1/control_rate s of simulation time) step k falls in."""
        return k * self.control_rate // PHYSICS_HZ

    def next_tag(self, tag):
        """The step the control cycle after the one that read step `tag` reads."""
        k = tag + 1
        while self.window(k) <= self.window(tag):
            k += 1
        return k

    def reset_controllers(self):
        self.ctrl, self.ctrl_last, self.ctrl_expect, self.ctrl_wait, self.ctrl_misses = {}, None, None, False, 0

    def on_joint(self, msg, kind):
        if self.names is None:
            return
        tag = steps(msg.header.stamp)
        if not 0 <= tag <= self.k_answered:     # a cycle of the run before Stop and Play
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
        entry = self.ctrl.setdefault(tag, {})
        if kind == 'command':
            mask = np.zeros(n, bool)
            mask[[index[k] for k in known]] = True
            targets = {}
            if self.grippers is not None and len(msg.position) == len(msg.name):
                targets = {name: float(p) for name, p in zip(msg.name, msg.position)
                           if name in self.grippers.commands and np.isfinite(p)}
            entry['command'] = (arrays, mask, targets)
        else:
            entry['gains'] = arrays
        entry['time'] = time.time()
        if 'command' in entry and 'gains' in entry and (self.ctrl_last is None or tag > self.ctrl_last):
            self.ctrl_last, self.ctrl_expect, self.ctrl_misses = tag, self.next_tag(tag), 0
            if not self.ctrl_wait:
                self.ctrl_wait = True
                self.get_logger().info(
                    f"the controllers' commands follow the physics steps: a cycle every "
                    f'{PHYSICS_HZ / self.control_rate:g} steps, each command acting {self.control_delay} steps '
                    'after the step its cycle read')
            self.recheck_held()

    def ctrl_due(self, k):
        """Whether step k waits for the controllers' command of a step not here yet."""
        return self.ctrl_wait and k - self.control_delay >= self.ctrl_expect

    def ctrl_command(self, k):
        """The controllers' command to use at step k: the newest of a step at least control_delay_steps
        before k (a due one that didn't come counts as missed), or None."""
        if self.ctrl_due(k):
            self.missed += 1
            self.ctrl_misses += 1
            while self.ctrl_expect <= k - self.control_delay:
                self.ctrl_expect = self.next_tag(self.ctrl_expect)
            if self.ctrl_misses >= MISSES:
                self.ctrl_wait = False
                self.get_logger().warn(
                    f"no command from the controllers for {MISSES} of their cycles in a row: using their newest "
                    'without waiting (the stack stopped or is too slow)')
        limit = k - self.control_delay
        tags = [t for t, e in self.ctrl.items() if t <= limit and 'command' in e and 'gains' in e]
        if not tags:
            return None
        use = max(tags)
        for t in [t for t in self.ctrl if t < use]:
            del self.ctrl[t]
        return self.ctrl[use]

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
        self.recheck_held()

    def waiting_for(self, k):
        """What the answer to step k still waits for: 'policy', 'controllers' or None."""
        due = self.due(k)
        if due is not None and due not in self.policy_cmds:
            return 'policy'
        return 'controllers' if self.ctrl_due(k) else None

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

    def recheck_held(self):
        """A command came: answer the step held back if it waits for nothing more."""
        if self.held:
            what = self.waiting_for(self.held[0])
            if what:
                self.held = self.held[:4] + (what,)
            else:
                self.release_held()

    def release_held(self):
        k, q, dq, since, what = self.held
        self.held = None
        self.held_timer.cancel()
        self.waits[what].append(time.perf_counter() - since)
        self.answer(k, q, dq)

    def on_held_timeout(self):
        if self.held:
            self.release_held()
        else:
            self.held_timer.cancel()

    def on_state(self, msg):
        names = list(msg.name)
        n = len(names)
        if not n or len(msg.position) != n or len(msg.velocity) != n:
            return
        if names != self.names:
            self.on_names(names)
        k = steps(msg.header.stamp)
        if k < self.k_last:                  # Stop and Play: a new run (the simulation time starts at 0)
            for group in self.groups:
                group.reset()
            self.wheels.reset()
            if self.grippers is not None:
                self.grippers.reset()
            self.policy_cmds, self.override, self.held = {}, None, None
            self.held_timer.cancel()
            self.reset_controllers()
            self.k_answered = -1
        self.k_last = k
        q, dq = np.asarray(msg.position, float), np.asarray(msg.velocity, float)
        if self.held:                        # the gate moved on without an answer: answer it late
            self.release_held()
        what = self.waiting_for(k)
        if what:
            self.held = (k, q, dq, time.perf_counter(), what)    # answered when the command comes
            self.held_timer.reset()
            return
        self.answer(k, q, dq)

    def answer(self, k, q, dq):
        """Compute the torques and dampings of step k and send them to the gate."""
        t1 = time.perf_counter()
        n = len(self.names)
        stepped = self.policy_command(k)
        entry = self.ctrl_command(k)
        if entry is not None and self.grippers is not None:
            self.grippers.target.update(entry['command'][2])

        tau = np.zeros(n)
        damp = np.full(n, self.damping)
        fresh = entry is not None and time.time() - entry['time'] < COMMAND_TIMEOUT
        if fresh or stepped is not None:
            if fresh:
                (cmd_q, cmd_dq, tau_ff), commanded, _ = entry['command']
                kp, kd, _ = entry['gains']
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
        if self.grippers is not None:
            self.grippers.step(q, dq, tau, damp)
        self.pub.publish(Float64MultiArray(data=[float(k)] + tau.tolist() + damp.tolist()))
        self.k_answered = k
        names, position, velocity = list(self.names), q.tolist(), dq.tolist()
        effort = (tau - damp * dq).tolist()       # the damping as a torque at this step's speed
        if self.grippers is not None:
            names += self.grippers.commands
            position += self.grippers.angle.tolist()
            velocity += self.grippers.velocity.tolist()
            effort += [0.0] * len(self.grippers.commands)
        state = JointState(name=names, position=position, velocity=velocity, effort=effort)
        state.header.stamp = stamp_of(k)
        self.state_pub.publish(state)

        self.times.append(time.perf_counter() - t1)
        if len(self.times) == 2000:
            t = sorted(self.times)
            self.times = []
            text = f'step: median {1e3 * t[1000]:.2f} ms, p99 {1e3 * t[1980]:.2f} ms'
            for what, source in (('controllers', "the controllers' commands"), ('policy', 'the steps-clock source')):
                waits = sorted(self.waits[what])
                if waits:
                    text += (f'; waited for {source} {len(waits)} times, median '
                             f'{1e3 * waits[len(waits) // 2]:.2f} ms, max {1e3 * waits[-1]:.2f} ms')
            if self.missed:
                text += f"; {self.missed} of the controllers' commands came too late"
            self.waits = {'policy': [], 'controllers': []}
            self.missed = 0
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
