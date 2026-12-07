"""Conversions between ROS message contents and numpy, without importing ROS.

The functions take plain values (or duck-typed messages), so they can be
unit-tested anywhere and behave the same on Foxy, Humble and Jazzy.
"""
from __future__ import annotations

import numpy as np

_ENCODINGS = {"mono16": 2, "16UC1": 2, "mono8": 1, "8UC1": 1}


def image_to_array(msg):
    """sensor_msgs/Image (mono8 / mono16) -> (height, width) numpy array."""
    size = _ENCODINGS.get(msg.encoding)
    if size is None:
        raise ValueError("unsupported image encoding %r" % msg.encoding)
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.step < msg.width * size or raw.size < msg.height * msg.step:
        raise ValueError("image buffer smaller than its header says")
    rows = raw[:msg.height * msg.step].reshape(msg.height, msg.step)[:, :msg.width * size]
    if size == 1:
        return np.ascontiguousarray(rows)
    dtype = np.dtype(">u2" if msg.is_bigendian else "<u2")
    return np.ascontiguousarray(rows).view(dtype).reshape(msg.height, msg.width).astype(np.uint16)


def to_uint8(img, shift=8):
    """Reduce a 16-bit image to 8 bits by dropping `shift` low bits (saturating)."""
    if img.dtype == np.uint8:
        return img
    return np.minimum(img >> shift, 255).astype(np.uint8)


def stamp_to_ns(stamp):
    return int(stamp.sec) * 1000000000 + int(stamp.nanosec)


def ns_to_sec_nanosec(ns):
    return int(ns // 1000000000), int(ns % 1000000000)
