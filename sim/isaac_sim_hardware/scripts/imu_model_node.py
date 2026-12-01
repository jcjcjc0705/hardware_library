#!/usr/bin/env python3
"""The IMU of the Isaac Sim backend, for the step gate (docs/ARCHITECTURE.md 6.1, 10).

In scene_gate.usda the step gate publishes the state before every physics step on
<prefix>/step_state: [k, t, q..., dq..., body position xyz, orientation xyzw, linear velocity xyz,
angular velocity xyz], velocities in the world frame. Every `every` steps (2: 100 Hz with 200 Hz
physics) this node publishes what an IMU at the body's origin (base_link), axes along the body's,
reads, as sensor_msgs/Imu on <prefix>/imu, stamped with the simulation time:

  orientation          the body's (the CMP10A fuses its own; only its gravity direction is used)
  angular_velocity     the body's, in the body frame
  linear_acceleration  the specific force in the body frame, R^T (dv/dt - g) with g = (0, 0, -gravity)
                       and dv/dt over the last step: (0, 0, +9.81) lying still, upright

It announces its settings on <prefix>/models (latched), like motor_model_node, for the recordings.

isaac_sim_hardware's IsaacSimImu puts it into the IMU's state interfaces, and the stack's
imu_sensor_broadcaster publishes it as it will the real robot's (<namespace>/imu). So the IMU
follows the physics steps, not Isaac's frames, and its topic and format are the real robot's.

The CMP10A's noise, bias and delay go here once it is measured, outside Isaac like the motor
models (design principle 1). With the real-time scene.usda no step_state comes and this node
publishes nothing.

Parameters:
  prefix    Isaac's topic prefix (/isaac)
  every     publish every this many physics steps (2)
  frame_id  base_link
  gravity   m/s^2 (9.81, as in the scene)
"""
import json
import socket

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray, String

ROOT = 13          # the body at the end of step_state: position 3, orientation 4, velocities 3 + 3


def rotate_inverse(q, v):
    """v (world) in the frame of orientation q = (x, y, z, w), body <- world."""
    x, y, z, w = q
    u = np.array([x, y, z])
    return v * (2 * w * w - 1) - np.cross(u, v) * 2 * w + u * (2 * np.dot(u, v))


class ImuModel(Node):
    def __init__(self):
        super().__init__('imu_model')
        p = lambda name, default: self.declare_parameter(name, default).value
        prefix = p('prefix', '/isaac')
        self.every = max(1, int(p('every', 2)))
        self.frame_id = p('frame_id', 'base_link')
        self.g = np.array([0.0, 0.0, -float(p('gravity', 9.81))])
        self.pub = self.create_publisher(Imu, prefix + '/imu', 10)
        self.create_subscription(Float64MultiArray, prefix + '/step_state', self.on_state, 10)
        self.last = None             # (k, t, linear velocity) of the previous step
        self.accel = None            # world, over the last step
        self.warned = self.started = False
        # What this IMU model is, on <prefix>/models (latched), for the recordings (as motor_model_node).
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.models_pub = self.create_publisher(String, prefix + '/models', latched)
        self.models_pub.publish(String(data=json.dumps({
            'model': 'imu', 'node': self.get_fully_qualified_name(), 'host': socket.gethostname(),
            'every_steps': self.every, 'frame_id': self.frame_id, 'gravity': float(-self.g[2]),
            'position': 'body origin', 'noise': None})))
        self.get_logger().info(f'{prefix}/step_state -> {prefix}/imu every {self.every} steps')

    def on_state(self, msg):
        d = np.asarray(msg.data, float)
        if len(d) < 2 + ROOT or (len(d) - 2 - ROOT) % 2:
            if not self.warned:
                self.get_logger().warn(f'step_state has {len(d)} values: not [k, t, q, dq, body (13)]')
                self.warned = True
            return
        k, t = int(d[0]), float(d[1])
        quat, v, w = d[-10:-6], d[-6:-3], d[-3:]
        norm = np.linalg.norm(quat)
        if norm < 1e-6:
            return
        quat = quat / norm
        if self.last is None or k <= self.last[0]:
            self.accel = None        # first step, or the scene was stopped and played again
        elif t > self.last[1]:
            self.accel = (v - self.last[2]) / (t - self.last[1])
        self.last = (k, t, v)
        if k % self.every or self.accel is None:
            return

        m = Imu()
        m.header.stamp.sec = int(t)
        m.header.stamp.nanosec = int(round((t % 1) * 1e9)) % 1000000000
        m.header.frame_id = self.frame_id
        m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = quat.tolist()
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = rotate_inverse(quat, w).tolist()
        f = rotate_inverse(quat, self.accel - self.g)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = f.tolist()
        self.pub.publish(m)
        if not self.started:
            self.get_logger().info('the step gate is running: publishing the IMU')
            self.started = True


def main():
    rclpy.init()
    node = ImuModel()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
