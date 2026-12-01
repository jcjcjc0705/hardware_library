"""mega_hub plugin: GP2Y0A02YK0F IR on a sensor hub board's analog pins -> sensor_msgs/Range, one per IR.

In the board's parameters (boards/mega_hub's mega_hub_node.py), under the device's name:

    ir:
      plugin: gp2y0a02_ir/hub_ir.py
      analog: [0, 1, 2]           # its pins (A0-A2)
      names: [ir_front, ir_left, ir_right]   # each one's topic <name>/range and frame (default <device><pin>)
      scale: [0.6037, 0.6037, 0.6037]        # d = scale * V^-exponent (m), each one's (ir_ui.py fits them)
      exponent: [1.16, 1.16, 1.16]
      min_range: 0.2              # m: the data sheet's 20-150 cm
      max_range: 1.5
      field_of_view: 0.1          # rad: a narrow beam (the data sheet gives no angle)

Publishes, at every analog packet (period: the board's analog_period_ms): <name>/range (sensor_msgs/Range,
INFRARED, in frame <name>): +inf past max_range (nothing there), -inf under min_range (REP 117); under about
15 cm the sensor folds back and reads farther, so something that close can't be told. And ~/<device>/voltages
(std_msgs/Float32MultiArray, V, the pins in order) for calibrating. Stamped with the newest read on the board,
on this machine's clock. Without scale and exponent: the data sheet's typical curve for each.
"""
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range
from std_msgs.msg import Float32MultiArray

import ir_cal


class Plugin:
    def __init__(self, node, name, board):
        pins = board.pins
        if not pins:
            raise RuntimeError(f'{name}: IR need {name}.analog, their pins')
        p = lambda key, default: node.declare_parameter(f'{name}.{key}', default).value
        self.names = list(p('names', [f'{name}{pin}' for pin in pins]))
        self.scale = [float(v) for v in p('scale', [ir_cal.DEFAULT[0]] * len(pins))]
        self.exponent = [float(v) for v in p('exponent', [ir_cal.DEFAULT[1]] * len(pins))]
        self.min_range = float(p('min_range', 0.2))
        self.max_range = float(p('max_range', 1.5))
        self.fov = float(p('field_of_view', 0.1))
        if not len(self.names) == len(self.scale) == len(self.exponent) == len(pins):
            raise RuntimeError(f'{name}: names, scale and exponent need one value per pin ({len(pins)})')
        self.pins, self.board = pins, board
        self.pubs = [node.create_publisher(Range, f'{n}/range', qos_profile_sensor_data) for n in self.names]
        self.pub_volts = node.create_publisher(Float32MultiArray, f'~/{name}/voltages', qos_profile_sensor_data)

    def on_analog(self, volts, t_us):
        stamp = self.board.stamp(t_us)
        values = [volts.get(pin, 0.0) for pin in self.pins]
        for k, v in enumerate(values):
            msg = Range(radiation_type=Range.INFRARED, field_of_view=self.fov, min_range=self.min_range,
                        max_range=self.max_range,
                        range=ir_cal.range_reading(v, self.scale[k], self.exponent[k], self.min_range,
                                                   self.max_range))
            msg.header.stamp, msg.header.frame_id = stamp, self.names[k]
            self.pubs[k].publish(msg)
        self.pub_volts.publish(Float32MultiArray(data=values))
