import datetime
import os

import numpy as np
import pytest

from flight_recorder.core import (CsvLog, RateGate, fmt, frame_filename,
                                  image_to_bgr, make_session_dir, sanitize_tag,
                                  session_dir_name)


def test_rate_gate_all():
    g = RateGate(0)
    assert all(g.keep(t) for t in range(0, 10**9, 10**6))


def test_rate_gate_halves_30fps_jittered():
    g = RateGate(15)
    rng = np.random.default_rng(0)
    t = np.cumsum(33_333_333 + rng.integers(-2_000_000, 2_000_000, 300))
    kept = sum(g.keep(int(x)) for x in t)
    assert 145 <= kept <= 155   # ~150 of 300 frames over 10 s


def test_rate_gate_reset():
    g = RateGate(1)
    assert g.keep(0) and not g.keep(10)
    g.reset()
    assert g.keep(10)


def test_session_names(tmp_path):
    now = datetime.datetime(2026, 12, 6, 14, 3, 9)
    assert session_dir_name(now) == '20261206_140309'
    assert session_dir_name(now, ' indoor rc/1 ') == '20261206_140309_indoor_rc_1'
    assert sanitize_tag('../..') == ''
    a = make_session_dir(str(tmp_path), 'x', now)
    b = make_session_dir(str(tmp_path), 'x', now)
    assert a != b and os.path.isdir(os.path.join(b, 'images'))


def test_image_to_bgr_with_padding():
    h, w, step = 2, 3, 12   # 9 bytes of pixels + 3 padding per row
    data = bytes(range(h * step))
    img = image_to_bgr('bgr8', h, w, step, data)
    assert img.shape == (2, 3, 3)
    assert img[1, 0].tolist() == [12, 13, 14]
    rgb = image_to_bgr('rgb8', h, w, step, data)
    assert rgb[1, 0].tolist() == [14, 13, 12]
    with pytest.raises(ValueError):
        image_to_bgr('yuv422', h, w, step, data)


def test_csv_and_fmt(tmp_path):
    p = tmp_path / 'a.csv'
    c = CsvLog(str(p), ['a', 'b'])
    c.write({'a': fmt(1.23456789), 'b': fmt(float('nan')), 'extra': 1})
    c.close()
    assert p.read_text().splitlines() == ['a,b', '1.23457,']
    assert frame_filename(7, 'jpg') == '000007.jpg'
