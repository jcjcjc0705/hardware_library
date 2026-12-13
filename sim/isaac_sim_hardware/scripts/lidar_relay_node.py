#!/usr/bin/env python3
"""The LiDARs of the Isaac Sim backend: Isaac's scans as the real drivers publish them (README).

Isaac publishes each LiDAR's scan on <prefix>/<name>/scan (sensor_msgs/LaserScan). This node
republishes it on <name>/scan in its own namespace with frame <name>, as ydlidar_ros2_driver does
on the robot, with the driver's value for a beam that returned nothing: 0.0. Isaac gives -1.0 there; every range that is not finite or outside
[range_min, range_max] becomes 0.0, its intensity 0.0 too. The rest of the message is Isaac's.

A turn in which no beam returned anything Isaac doesn't publish at all (its flat scan needs returns
to see a turn end); the driver publishes it with every range 0.0. So once a LiDAR's next scan is
half a turn overdue by the simulation time (the stamps of <prefix>/imu, every physics step), this
node publishes that turn itself: the LiDAR's newest scan with every range and intensity 0.0,
stamped one turn after the turn before. A turn is the shortest time between the LiDAR's scans so
far; until Isaac has sent two in a row, nothing is filled in.

Parameters:
  prefix   Isaac's topic prefix (/isaac)
  lidars   the LiDARs' names, for the topics and frames (none by default)
"""
import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan

OVERDUE = 0.5            # turns late before a turn counts as one without returns
# Isaac's publishers are reliable: none of its scans is lost on the way in. Out it goes best effort,
# as the driver's (SensorDataQoS).
FROM_ISAAC = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)


def seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


def stamp_of(t):
    ns = int(round(t * 1e9))
    return Time(sec=ns // 1000000000, nanosec=ns % 1000000000)


class Lidar:
    def __init__(self, name, pub):
        self.name, self.pub = name, pub
        self.reset()

    def reset(self):
        self.last = None         # stamp of the newest turn published (s)
        self.turn = None         # s from one turn to the next
        self.empty = None        # the newest scan with every range 0.0
        self.filled = 0


class LidarRelay(Node):
    def __init__(self):
        super().__init__('lidar_relay')
        prefix = self.declare_parameter('prefix', '/isaac').value
        names = [n for n in self.declare_parameter('lidars', ['']).value if n]
        self.lidars = []
        self.now = None
        for name in names:
            lidar = Lidar(name, self.create_publisher(LaserScan, f'{name}/scan', qos_profile_sensor_data))
            self.lidars.append(lidar)
            self.create_subscription(LaserScan, f'{prefix}/{name}/scan', lambda msg, l=lidar: self.relay(msg, l),
                                     FROM_ISAAC)
        self.create_subscription(Imu, f'{prefix}/imu', self.on_clock, FROM_ISAAC)
        self.get_logger().info(f'{", ".join(f"{prefix}/{n}/scan" for n in names)} -> '
                               f'{", ".join(f"{n}/scan" for n in names)}, no return = 0.0; a turn without '
                               f'returns is published with every range 0.0 (clock: {prefix}/imu)')

    def relay(self, msg, lidar):
        t = seconds(msg.header.stamp)
        if lidar.last is not None and t < lidar.last - 1e-6:       # Stop and Play: the time starts over
            lidar.reset()
        ranges = np.asarray(msg.ranges, np.float32)
        invalid = ~np.isfinite(ranges) | (ranges < msg.range_min) | (ranges > msg.range_max)
        ranges[invalid] = 0.0
        msg.ranges = ranges.tolist()
        if len(msg.intensities) == len(ranges):
            intensities = np.asarray(msg.intensities, np.float32)
            intensities[invalid] = 0.0
            msg.intensities = intensities.tolist()
        msg.header.frame_id = lidar.name
        lidar.pub.publish(msg)
        if lidar.last is not None and t > lidar.last + 1e-6:
            lidar.turn = t - lidar.last if lidar.turn is None else min(lidar.turn, t - lidar.last)
        lidar.last = t if lidar.last is None else max(lidar.last, t)
        empty = LaserScan()
        empty.header.frame_id = lidar.name
        empty.angle_min, empty.angle_max, empty.angle_increment = msg.angle_min, msg.angle_max, msg.angle_increment
        empty.time_increment, empty.scan_time = msg.time_increment, msg.scan_time
        empty.range_min, empty.range_max = msg.range_min, msg.range_max
        empty.ranges = [0.0] * len(msg.ranges)
        empty.intensities = [0.0] * len(msg.intensities)
        lidar.empty = empty

    def on_clock(self, msg):
        t = seconds(msg.header.stamp)
        if self.now is not None and t < self.now - 1e-6:            # Stop and Play
            for lidar in self.lidars:
                lidar.reset()
        self.now = t
        for lidar in self.lidars:
            if lidar.empty is None or lidar.turn is None:
                continue
            while t - lidar.last >= (1.0 + OVERDUE) * lidar.turn:
                lidar.last += lidar.turn
                lidar.empty.header.stamp = stamp_of(lidar.last)
                lidar.pub.publish(lidar.empty)
                if not lidar.filled:
                    self.get_logger().info(f'{lidar.name}: a turn without returns (Isaac sends none): '
                                           'published with every range 0.0')
                lidar.filled += 1


def main():
    rclpy.init()
    node = LidarRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
