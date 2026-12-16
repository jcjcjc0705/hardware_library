#!/usr/bin/env python3
"""One SEN0581 (Sipeed MaixSense-A010) 3D ToF as ROS 2 topics; one node per ToF, best named after it.

    ros2 run sen0581_tof a010_node.py --ros-args -r __node:=tof_front -p port:=/dev/ttyUSB0 \\
        -p frame_id:=tof_front_optical_frame --params-file .../a010.yaml

Topics (private, so /<name>/...):
  ~/depth/image_raw    sensor_msgs/Image 16UC1, mm (0: no distance)
  ~/depth/camera_info  sensor_msgs/CameraInfo: the module's own lens (AT+COEFF?, scaled to a binned
                       image), no distortion (the module's is all 0); without an answer, the data
                       sheet's field of view (70 x 60 deg)
  ~/points             sensor_msgs/PointCloud2 x y z (float32, m), only the pixels with a distance, along
                       the same lens's rays
  ~/depth/colored      sensor_msgs/Image rgb8: the depth in colours to look at (turbo: near red, far blue,
                       over color_range; black: no distance). A 16-bit image in mm looks black in a
                       viewer that spreads 0-65535 over black to white.
~/points and ~/depth/colored are only computed while someone subscribes.
All in frame_id, an optical frame (z forward, x right, y down). The pixel value is taken as the depth
along z (not the range along the ray); stamp: when the frame arrived.

It opens the port exclusively (a010.py), reads the lens, turns ISP off if it is on, sets BINN, UNIT and
FPS from its parameters, starts ISP in its turn (a010.isp_turn: the drivers sharing a /tmp, e.g. one
container, start their modules 0.15 s apart, as ToFs started together disturb each other, README), then
sets ANTIMMI (anti_mmi, at every start as it can't be read back; 0, auto, by way of manual 10: keeps
ToFs facing the same place from disturbing each other, README), and turns the USB output on and the LCD
output off (lcd: true leaves it on; with it on the module sends far fewer frames, README); the module
keeps these until it loses power. The module sends at its own pace (about 15/s) and sends the latest
frame again when FPS gives it no new one: only the first of each frame id is published, FPS frames a
second. When the port goes away or no new frame comes for 3 s it closes it and tries again every 2 s. On
exit it turns the USB output and ISP off: the IR stops (less power and heat while no driver runs); the
next start turns it on.
"""
import os
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import a010  # noqa: E402

RETRY = 2.0         # s between tries to open and set up the module
SILENT = 3.0        # s without a frame before it starts over


class A010Node(Node):
    def __init__(self):
        super().__init__('a010')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.port = p('port', '')
        self.frame_id = p('frame_id', 'tof_optical_frame')
        self.binn = int(p('binn', 1))
        self.fps = int(p('fps', 10))
        self.unit = int(p('unit', 0))
        self.anti_mmi = int(p('anti_mmi', 0))
        self.lcd = bool(p('lcd', False))
        self.cloud = bool(p('point_cloud', True))
        near, far = (float(v) for v in p('color_range', [a010.RANGE_MIN, a010.RANGE_MAX]))
        if not self.port:
            raise RuntimeError('a010_node: the port parameter is required')
        if (self.binn not in a010.BINNING or not 1 <= self.fps <= 19 or not 0 <= self.unit <= 10
                or not -1 <= self.anti_mmi <= 41):
            raise RuntimeError(f'a010_node: binn {self.binn}, fps {self.fps}, unit {self.unit}, anti_mmi '
                               f'{self.anti_mmi}: binn 1, 2 or 4; fps 1-19; unit 0-10; anti_mmi -1 to 41')
        self.pub_image = self.create_publisher(Image, '~/depth/image_raw', qos_profile_sensor_data)
        self.pub_info = self.create_publisher(CameraInfo, '~/depth/camera_info', qos_profile_sensor_data)
        self.pub_cloud = self.create_publisher(PointCloud2, '~/points', qos_profile_sensor_data)
        self.pub_colour = self.create_publisher(Image, '~/depth/colored', qos_profile_sensor_data)
        mm = [0 if v is None else int(round(v * 1000)) for v in a010.lut(self.unit)]
        self.lut_mm = np.array(mm, dtype=np.uint16)
        self.lut_rgb = np.array(a010.colour_lut(a010.lut(self.unit), near, far), dtype=np.uint8)
        self.rays = {}              # (rows, cols) -> (x/z, y/z) per pixel, for self.lens
        self.lens = None            # a010.Lens; None: the data sheet's field of view
        self.tof = a010.A010()
        self.stop = threading.Event()
        self.context.on_shutdown(self.stop.set)     # before rclpy stops: no publishing after it
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    # ---------------- the module
    def setup(self):
        tof = self.tof
        tof.open(self.port)
        before = tof.settings()
        try:
            lens = tof.lens()
        except a010.ToFError:
            lens = None
        if lens is None:
            self.get_logger().warning(f'{self.port}: no lens from AT+COEFF?; using the data sheet\'s field of view')
        elif any(lens.raw.get(k) for k in ('k1', 'k2', 'k3', 'k4_p1', 'k5_p2', 'skew')):
            self.get_logger().warning(f'{self.port}: the module has a distortion, not used: {lens.raw}')
        if lens != self.lens:
            self.lens, self.rays = lens, {}
        if before.get('ISP') == 1:
            tof.set('ISP', 0)                   # started again below, in its turn
        for key, value in (('BINN', self.binn), ('UNIT', self.unit), ('FPS', self.fps)):
            if before.get(key) != value:
                tof.set(key, value)             # taken while ISP is off, kept when it starts
        if not tof.isp_on():
            self.get_logger().warning(f'{a010.TURN_FILE} can\'t be used: ISP started without waiting its turn')
        tof.anti_mmi(self.anti_mmi)             # every time (it can't be read back), after FPS and ISP
        tof.usb_output(True, lcd=self.lcd)
        n = a010.BINNING[self.binn]
        self.get_logger().info(
            f'{self.port}: {n}x{n}, FPS {self.fps}, UNIT {self.unit}, ANTIMMI {self.anti_mmi}, '
            f'LCD {"on" if self.lcd else "off"}; lens ' +
            (f'fx {lens.fx:.2f} fy {lens.fy:.2f} centre {lens.cx:.2f} {lens.cy:.2f}' if lens else 'from the data sheet') +
            '; was ' + ', '.join(f'{k} {v}' for k, v in before.items()))

    def run(self):
        warned = False
        while not self.stop.is_set():
            try:
                self.setup()
            except a010.ToFError as e:
                if not warned:
                    self.get_logger().warning(f'{e}; trying again every {RETRY:g} s')
                    warned = True
                self.tof.close()
                self.stop.wait(RETRY)
                continue
            warned = False
            last = fresh = time.monotonic()     # host time of the last frame read, of the last new one
            last_id = None
            while not self.stop.is_set():
                frames = self.tof.frames_after(last, 0.5)
                if frames:
                    for f in a010.new_frames(frames, last_id):     # not the ones sent again
                        if self.stop.is_set():
                            break
                        self.publish(f)
                        fresh = f.t
                    last, last_id = frames[-1].t, frames[-1].frame_id
                if self.tof.reader_error or time.monotonic() - fresh > SILENT:
                    self.get_logger().warning(f'{self.port}: ' + (self.tof.reader_error or
                                              f'no new frame for {SILENT:g} s') + '; starting over')
                    break
            self.tof.close()
            self.stop.wait(RETRY if not self.stop.is_set() else 0)

    def shutdown(self):
        self.stop.set()
        self.thread.join(timeout=3.0)
        try:
            self.tof.open(self.port)
            self.tof.usb_output(False)
            self.tof.set('ISP', 0)
        except a010.ToFError:
            pass
        self.tof.close()

    # ---------------- messages
    def stamp(self, f):
        """The frame's arrival as ROS time: now, less how long ago it arrived."""
        ns = self.get_clock().now().nanoseconds - int((time.monotonic() - f.t) * 1e9)
        return Time(nanoseconds=ns).to_msg()

    def publish(self, f):
        depth = self.lut_mm[np.frombuffer(f.pixels, dtype=np.uint8)].reshape(f.rows, f.cols)
        stamp = self.stamp(f)
        image = Image(height=f.rows, width=f.cols, encoding='16UC1', is_bigendian=0, step=2 * f.cols,
                      data=depth.tobytes())
        image.header.stamp, image.header.frame_id = stamp, self.frame_id
        self.pub_image.publish(image)
        fx, fy, cx, cy = a010.intrinsics(f.rows, f.cols, self.lens)
        info = CameraInfo(height=f.rows, width=f.cols, distortion_model='plumb_bob', d=[0.0] * 5,
                          k=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
                          r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                          p=[fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0])
        info.header = image.header
        self.pub_info.publish(info)
        if self.cloud and self.pub_cloud.get_subscription_count():
            self.publish_cloud(f, depth, image.header)
        if self.pub_colour.get_subscription_count():
            rgb = self.lut_rgb[np.frombuffer(f.pixels, dtype=np.uint8)]
            colour = Image(height=f.rows, width=f.cols, encoding='rgb8', is_bigendian=0, step=3 * f.cols,
                           data=rgb.tobytes())
            colour.header = image.header
            self.pub_colour.publish(colour)

    def publish_cloud(self, f, depth, header):
        key = (f.rows, f.cols)
        if key not in self.rays:
            fx, fy, cx, cy = a010.intrinsics(f.rows, f.cols, self.lens)
            v, u = np.mgrid[0:f.rows, 0:f.cols]
            self.rays[key] = ((u - cx) / fx, (v - cy) / fy)
        rx, ry = self.rays[key]
        z = depth.astype(np.float32) / 1000.0
        ok = z > 0
        xyz = np.stack([rx[ok] * z[ok], ry[ok] * z[ok], z[ok]], axis=-1).astype(np.float32)
        cloud = PointCloud2(height=1, width=len(xyz), is_bigendian=False, point_step=12, row_step=12 * len(xyz),
                            is_dense=True, data=xyz.tobytes(),
                            fields=[PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                                    for i, n in enumerate('xyz')])
        cloud.header = header
        self.pub_cloud.publish(cloud)


def main():
    rclpy.init()
    node = A010Node()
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
