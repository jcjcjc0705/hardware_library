"""An IR's calibration, d = scale * V^-exponent (m), its distance the way sensor_msgs/Range wants it, and the file
the calibration goes into: the lines `scale: [...]` and `exponent: [...]`, one value per input in order (the
parameters hub_ir.py reads). By default config/ir_calibration.yaml here; ir_ui.py --config gives another (a
robot's own board parameters). No Qt, no ROS.
"""
import math
import os
import re

MAX_INPUTS = 16                                             # a sensor hub board's A0-A15
DISTANCES = [0.20, 0.30, 0.50, 0.80, 1.20]                  # m: the calibration's default steps
HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.normpath(os.path.join(HERE, '..', 'config', 'ir_calibration.yaml'))
DEFAULT = (0.6037, 1.16)            # the data sheet's typical curve (20 cm at 2.5 V, 150 cm at about 0.45 V)
KEYS = ('scale', 'exponent')
TEMPLATE = "# GP2Y0A02 calibration (ir_ui.py): d = scale * V^-exponent (m), one per input in order\nscale: []\nexponent: []\n"


def fit(points):
    """[(distance m, volts)] -> (scale, exponent): the least-squares line ln d = ln scale - exponent * ln V.
    Needs two distances with different voltages."""
    pts = [(math.log(v), math.log(d)) for d, v in points if d > 0 and v > 0]
    if len(pts) < 2:
        raise ValueError('needs at least two distances')
    mx = sum(x for x, _ in pts) / len(pts)
    my = sum(y for _, y in pts) / len(pts)
    sxx = sum((x - mx) ** 2 for x, _ in pts)
    if sxx == 0:
        raise ValueError('every distance gave the same voltage')
    slope = sum((x - mx) * (y - my) for x, y in pts) / sxx
    return math.exp(my - slope * mx), -slope


def distance(volts, scale, exponent):
    return scale * volts ** -exponent if volts > 0 else math.inf


def range_reading(volts, scale, exponent, min_range=0.2, max_range=1.5):
    """The distance (m) as sensor_msgs/Range wants it (REP 117): +inf past max_range (nothing there), -inf
    under min_range."""
    d = distance(volts, scale, exponent)
    if d > max_range:
        return math.inf
    if d < min_range:
        return -math.inf
    return d


def _find(text, key):
    m = re.search(rf'^(\s*{key}:\s*\[)([^\]]*)(\].*)$', text, re.M)
    if not m:
        raise ValueError(f'{key} not found')
    return m


def read_config(path=CONFIG):
    """-> (scales, exponents), one per input in the file ([] when it isn't there yet; as_many() fills in)."""
    if not os.path.exists(path):
        return [], []
    with open(path) as f:
        text = f.read()
    out = [[float(v) for v in _find(text, key).group(2).split(',') if v.strip()] for key in KEYS]
    if len(out[0]) != len(out[1]):
        raise ValueError(f'{path}: {len(out[0])} scale values but {len(out[1])} exponent values')
    return out[0], out[1]


def as_many(calibration, n):
    """(scales, exponents) for n inputs: the data sheet's curve for those the file doesn't have."""
    scales, exponents = calibration
    return (list(scales[:n]) + [DEFAULT[0]] * (n - len(scales)),
            list(exponents[:n]) + [DEFAULT[1]] * (n - len(exponents)))


def write_config(path, index, scale, exponent):
    """Set input `index`'s scale and exponent in the file, leaving the rest of it as it is (made first when
    it isn't there; inputs before it that it doesn't have yet get the data sheet's curve)."""
    if not os.path.exists(path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w') as f:
            f.write(TEMPLATE)
    with open(path) as f:
        text = f.read()
    for key, value in (('scale', f'{scale:.4f}'), ('exponent', f'{exponent:.3f}')):
        m = _find(text, key)
        values = [v.strip() for v in m.group(2).split(',') if v.strip()]
        values += [str(DEFAULT[0] if key == 'scale' else DEFAULT[1])] * (index + 1 - len(values))
        values[index] = value
        text = text[:m.start()] + m.group(1) + ', '.join(values) + m.group(3) + text[m.end():]
    with open(path, 'w') as f:
        f.write(text)
