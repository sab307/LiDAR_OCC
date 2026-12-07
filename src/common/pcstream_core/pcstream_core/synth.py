"""Synthetic OS1-32-like sensor: geometry and a simple moving scene.

Used by the tests, the loopback demo and the fake_ouster ROS node, so the
whole pipeline can run without a sensor. The scene is a room with a floor,
two pillars and a moving ball, plus range noise and random dropouts. It is a
stand-in, not a model of real data: measure compression on your own bags.
"""
from __future__ import annotations

import json

import numpy as np

from . import geometry


def default_meta(rows=32, width=1024):
    """Compact metadata resembling an OS1 with uniform beams (not a real unit)."""
    alt = np.linspace(21.5, -21.5, rows)
    az = np.tile([4.2, 1.4, -1.4, -4.2], rows // 4 + 1)[:rows]
    shift = np.rint(az / 360.0 * width).astype(int)
    b2l = list(geometry.IDENTITY16)
    b2l[3] = 15.806
    l2s = [-1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 38.195, 0.0, 0.0, 0.0, 1.0]
    return geometry.make_compact(rows, width, alt, az, shift, b2l, l2s)


def ouster_json(meta):
    """An Ouster-style (nested layout) metadata JSON string for `meta`."""
    return json.dumps({
        "beam_intrinsics": {
            "beam_altitude_angles": meta["alt"],
            "beam_azimuth_angles": meta["az"],
            "beam_to_lidar_transform": meta["b2l"],
            "lidar_origin_to_beam_origin_mm": meta["b2l"][3],
        },
        "lidar_data_format": {
            "columns_per_frame": meta["width"],
            "pixels_per_column": meta["rows"],
            "pixel_shift_by_row": meta["shift"],
            "columns_per_packet": 16,
        },
        "lidar_intrinsics": {"lidar_to_sensor_transform": meta["l2s"]},
        "sensor_info": {"prod_line": "SYNTH-%d" % meta["rows"]},
    })


class SyntheticScene(object):
    def __init__(self, meta=None, seed=0, noise_mm=8.0, dropout=0.015):
        self.meta = meta or default_meta()
        self._d, _ = geometry.build_lut(self.meta, destaggered=True)
        self._d = self._d.astype(np.float64)
        self._rng = np.random.RandomState(seed)
        self.noise_mm = noise_mm
        self.dropout = dropout

    @staticmethod
    def _plane(d, bound):
        with np.errstate(divide="ignore", invalid="ignore"):
            t = bound / d
        return np.where(t > 0, t, np.inf)

    @staticmethod
    def _pillar(dx, dy, cx, cy, r):
        a = dx * dx + dy * dy
        b = dx * cx + dy * cy
        disc = b * b - a * (cx * cx + cy * cy - r * r)
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (b - np.sqrt(np.maximum(disc, 0.0))) / a
        return np.where((disc > 0) & (t > 0), t, np.inf)

    def frame(self, t):
        """Return (range uint16 in 4 mm units, intensity uint8) at time t seconds."""
        dx, dy, dz = self._d[..., 0], self._d[..., 1], self._d[..., 2]
        dist = np.full(dx.shape, np.inf)
        for d, bounds in ((dx, (6.0, -6.0)), (dy, (4.0, -4.0)), (dz, (2.4, -0.6))):
            for bnd in bounds:
                dist = np.minimum(dist, self._plane(d, bnd))
        dist = np.minimum(dist, self._pillar(dx, dy, 3.0, 2.0, 0.25))
        dist = np.minimum(dist, self._pillar(dx, dy, -2.5, -1.5, 0.4))
        c = np.array([2.5 + np.sin(0.7 * t), 1.5 * np.cos(0.5 * t), -0.1])
        b = dx * c[0] + dy * c[1] + dz * c[2]
        disc = b * b - (c.dot(c) - 0.25)
        ts = b - np.sqrt(np.maximum(disc, 0.0))
        dist = np.minimum(dist, np.where((disc > 0) & (ts > 0), ts, np.inf))

        mm = dist * 1000.0 + self._rng.normal(0.0, self.noise_mm, dist.shape)
        mm[~np.isfinite(mm)] = 0.0
        mm[self._rng.random_sample(dist.shape) < self.dropout] = 0.0
        rng = np.clip(np.rint(mm / 4.0), 0, 65535).astype(np.uint16)
        inten = 255.0 * (0.25 + 0.75 / (1.0 + 0.05 * dist * dist))
        inten = inten + self._rng.normal(0.0, 4.0, dist.shape)
        inten = np.clip(np.where(rng > 0, inten, 0), 0, 255).astype(np.uint8)
        return rng, inten
