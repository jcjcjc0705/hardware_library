"""mega_hub plugin: a u-blox GPS on one of a sensor hub board's UARTs -> sensor_msgs/NavSatFix.

In the board's parameters (boards/mega_hub's mega_hub_node.py), under the device's name:

    gps:
      plugin: ublox_max_m10s/hub_gps.py
      uart: 2                 # its UART on the board (Serial2)
      baud: 38400             # the GPS's (38400 from the factory)
      topic: gps/fix          # default <name>/fix
      frame_id: gps           # default <name>
      period_ms: 200          # a solution this often (5 Hz)

Publishes NavSatFix at every NAV-PVT: latitude, longitude, height above the WGS84 ellipsoid, the diagonal
covariance from the receiver's horizontal and vertical accuracy; status -1 and NaN without a 2D or 3D fix.
Stamped with the frame's first byte on the board, on this machine's clock.

Sets the GPS up in its RAM (ublox.config_frame: UBX only, NAV-PVT every solution, a solution every period_ms)
1 s after the board starts, and again every 3 s while no NAV-PVT comes: unplugged, restarted, or its RX still
off. While a Mega restarts its TX pins float; with a divider to the GPS's RX that holds it low, and after 100
framing errors the GPS turns its RX off for a moment.
"""
import time

from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus

import ublox

SERVICES = NavSatStatus.SERVICE_GPS | NavSatStatus.SERVICE_GLONASS | NavSatStatus.SERVICE_COMPASS | \
    NavSatStatus.SERVICE_GALILEO
FIRST_CONFIG = 1.0      # s after the board starts
SILENT = 3.0            # s without NAV-PVT before it is set up again


class Plugin:
    def __init__(self, node, name, board):
        if not board.uart:
            raise RuntimeError(f'{name}: a GPS needs {name}.uart and {name}.baud')
        p = lambda key, default: node.declare_parameter(f'{name}.{key}', default).value
        self.frame_id = p('frame_id', name)
        self.period_ms = int(p('period_ms', 200))
        self.pub = node.create_publisher(NavSatFix, p('topic', f'{name}/fix'), qos_profile_sensor_data)
        self.board = board
        self.parser = ublox.Parser()
        self.last_pvt = None            # when the last NAV-PVT came (monotonic)
        self.next_config = float('inf')

    def on_start(self):
        self.parser = ublox.Parser()
        self.next_config = time.monotonic() + FIRST_CONFIG

    def on_uart(self, data, t_us):
        for kind, frame, t in self.parser.feed(data, t_us, self.board.byte_us):
            pvt = ublox.nav_pvt(frame) if kind == 'ubx' else None
            if pvt:
                self.last_pvt = time.monotonic()
                self.publish(pvt, int(t))

    def tick(self):
        now = time.monotonic()
        if now >= self.next_config and (self.last_pvt is None or now - self.last_pvt > SILENT):
            self.board.write(ublox.config_frame(self.period_ms))
            self.next_config = now + SILENT

    def publish(self, pvt, t_us):
        f = ublox.navsat(pvt)
        msg = NavSatFix(latitude=f['latitude'], longitude=f['longitude'], altitude=f['altitude'],
                        position_covariance=f['position_covariance'],
                        position_covariance_type=f['position_covariance_type'])
        msg.status.status, msg.status.service = f['status'], SERVICES
        msg.header.stamp, msg.header.frame_id = self.board.stamp(t_us), self.frame_id
        self.pub.publish(msg)
