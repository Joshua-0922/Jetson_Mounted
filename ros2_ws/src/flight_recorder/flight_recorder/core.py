"""ROS-free helpers for flight_recorder (unit-tested in test/test_core.py)."""
import csv
import datetime
import os
import re
import shutil

import numpy as np

FRAME_FIELDS = [
    'idx', 'file', 'stamp_ns', 'recv_ns',
    'odom_age_ms', 'x', 'y', 'z', 'qw', 'qx', 'qy', 'qz', 'vx', 'vy', 'vz',
    'arming_state', 'nav_state',
]
ODOM_FIELDS = [
    'recv_ns', 'timestamp_us', 'timestamp_sample_us', 'pose_frame',
    'x', 'y', 'z', 'qw', 'qx', 'qy', 'qz', 'vx', 'vy', 'vz', 'wx', 'wy', 'wz',
]
STATUS_FIELDS = ['recv_ns', 'timestamp_us', 'arming_state', 'nav_state']


class RateGate:
    """Keeps frames at most `fps` per second, judged on the frame timestamps.

    fps <= 0 keeps every frame. A 10 % tolerance stops jitter in a 30 fps stream
    from turning a 15 fps request into 10 fps.
    """

    def __init__(self, fps):
        self.period_ns = int(1e9 / fps) if fps > 0 else 0
        self.last_ns = None

    def reset(self):
        self.last_ns = None

    def keep(self, t_ns):
        if self.period_ns == 0:
            return True
        if self.last_ns is None or t_ns - self.last_ns >= 0.9 * self.period_ns:
            self.last_ns = t_ns
            return True
        return False


def sanitize_tag(tag):
    """Session tag safe for a directory name ('' if nothing usable)."""
    return re.sub(r'[^A-Za-z0-9_.-]+', '_', tag.strip()).strip('_.')[:40]


def session_dir_name(now=None, tag=''):
    now = now or datetime.datetime.now()
    name = now.strftime('%Y%m%d_%H%M%S')
    tag = sanitize_tag(tag)
    return f'{name}_{tag}' if tag else name


def make_session_dir(root, tag='', now=None):
    """Create <root>/<YYYYmmdd_HHMMSS[_tag]>/images and return the session path."""
    root = os.path.expanduser(root)
    base = os.path.join(root, session_dir_name(now, tag))
    path, n = base, 1
    while os.path.exists(path):  # two starts in the same second
        path = f'{base}_{n}'
        n += 1
    os.makedirs(os.path.join(path, 'images'))
    return path


def free_gb(path):
    path = os.path.expanduser(path)
    while not os.path.exists(path):
        path = os.path.dirname(path) or '/'
    return shutil.disk_usage(path).free / 1e9


def image_to_bgr(encoding, height, width, step, data):
    """sensor_msgs/Image fields -> HxWx3 uint8 BGR view (no cv_bridge needed)."""
    buf = np.frombuffer(data, np.uint8)
    if encoding in ('bgr8', 'rgb8'):
        img = buf.reshape(height, step)[:, :width * 3].reshape(height, width, 3)
        return img[:, :, ::-1] if encoding == 'rgb8' else img
    if encoding == 'mono8':
        img = buf.reshape(height, step)[:, :width]
        return np.repeat(img[:, :, None], 3, axis=2)
    raise ValueError(f'unsupported image encoding {encoding!r}')


def frame_filename(idx, ext):
    return f'{idx:06d}.{ext}'


class CsvLog:
    """CSV writer that flushes every `flush_every` rows (crash keeps most data)."""

    def __init__(self, path, fields, flush_every=50):
        self.f = open(path, 'w', newline='')
        self.w = csv.DictWriter(self.f, fieldnames=fields, extrasaction='ignore')
        self.w.writeheader()
        self.flush_every = flush_every
        self.n = 0

    def write(self, row):
        self.w.writerow(row)
        self.n += 1
        if self.n % self.flush_every == 0:
            self.f.flush()

    def close(self):
        if not self.f.closed:
            self.f.close()


def fmt(v, nd=5):
    """Float for CSV: fixed precision, empty for NaN/None."""
    if v is None:
        return ''
    v = float(v)
    return '' if v != v else f'{v:.{nd}f}'
