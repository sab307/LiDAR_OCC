"""Pure-numpy Ouster geometry: range image -> XYZ.

No ROS imports here, so this module can be unit-tested on its own.

Math (Ouster firmware user manual, "Lidar Range to XYZ"):

    theta_e = 2*pi * (1 - m / W)                  encoder angle of column m
    theta_a = -2*pi * beam_azimuth_deg[u] / 360   per-beam azimuth offset
    phi     =  2*pi * beam_altitude_deg[u] / 360  per-beam elevation

    x = (r - n) cos(theta_e + theta_a) cos(phi) + n cos(theta_e)
    y = (r - n) sin(theta_e + theta_a) cos(phi) + n sin(theta_e)
    z = (r - n) sin(phi)

which rearranges into a per-pixel lookup table:

    p = r * D + O
    D = [cos(theta_e+theta_a) cos(phi), sin(theta_e+theta_a) cos(phi), sin(phi)]
    O = n * [cos(theta_e), sin(theta_e), 0] - n * D
"""

import json
import numpy as np


# --------------------------------------------------------------------------
# metadata parsing
# --------------------------------------------------------------------------
def _find(d, key):
    """Depth-first search for `key` in nested dicts/lists (metadata layout
    differs between firmware/SDK versions, so we don't hard-code the path)."""
    if isinstance(d, dict):
        if key in d:
            return d[key]
        for v in d.values():
            r = _find(v, key)
            if r is not None:
                return r
    elif isinstance(d, list):
        for v in d:
            r = _find(v, key)
            if r is not None:
                return r
    return None


class OusterIntrinsics:
    """The subset of sensor metadata needed to turn a range image into XYZ."""

    def __init__(self, metadata_json: str):
        md = json.loads(metadata_json)

        self.altitude_deg = np.asarray(_find(md, "beam_altitude_angles"), dtype=np.float64)
        self.azimuth_deg = np.asarray(_find(md, "beam_azimuth_angles"), dtype=np.float64)
        if self.altitude_deg.size == 0 or self.altitude_deg.size != self.azimuth_deg.size:
            raise ValueError("metadata missing or inconsistent beam angle arrays")

        self.H = int(_find(md, "pixels_per_column") or self.altitude_deg.size)
        self.W = int(_find(md, "columns_per_frame"))
        shift = _find(md, "pixel_shift_by_row")
        self.pixel_shift = np.asarray(shift if shift is not None else np.zeros(self.H), dtype=np.int64)

        # Beam origin offset. Newer firmware gives a full 4x4 beam_to_lidar_transform;
        # older firmware only gives lidar_origin_to_beam_origin_mm (= its x-translation).
        b2l = _find(md, "beam_to_lidar_transform")
        if b2l is not None:
            b2l = np.asarray(b2l, dtype=np.float64).reshape(4, 4)
        else:
            n_mm = float(_find(md, "lidar_origin_to_beam_origin_mm") or 0.0)
            b2l = np.eye(4)
            b2l[0, 3] = n_mm
        self.beam_to_lidar = b2l

        l2s = _find(md, "lidar_to_sensor_transform")
        self.lidar_to_sensor = (np.asarray(l2s, dtype=np.float64).reshape(4, 4)
                                if l2s is not None else np.eye(4))


# --------------------------------------------------------------------------
# lookup table
# --------------------------------------------------------------------------
def make_xyz_lut(intr: OusterIntrinsics, destaggered: bool = True,
                 to_sensor_frame: bool = False):
    """Return (D, O), each (H, W, 3) float64, so that xyz_m = r_mm * D + O.

    destaggered: True if the range image columns have been destaggered
                 (that's what ouster-ros publishes on /ouster/range_image).
    to_sensor_frame: apply lidar_to_sensor_transform (os_lidar -> os_sensor).
    """
    H, W = intr.H, intr.W

    # 1. Which measurement column m produced image pixel (u, v)?
    #    ouster-ros destaggers with image[u, v] = raw[u, (v - shift[u]) mod W]
    v = np.arange(W)[None, :]                       # (1, W)
    if destaggered:
        m = (v - intr.pixel_shift[:, None]) % W     # (H, W)
    else:
        m = np.broadcast_to(v, (H, W))

    # 2. Angles
    theta_e = 2.0 * np.pi * (1.0 - m / W)                        # (H, W)
    theta_a = -np.deg2rad(intr.azimuth_deg)[:, None]             # (H, 1)
    phi = np.deg2rad(intr.altitude_deg)[:, None]                 # (H, 1)

    # 3. Unit direction of each beam
    D = np.empty((H, W, 3))
    D[..., 0] = np.cos(theta_e + theta_a) * np.cos(phi)
    D[..., 1] = np.sin(theta_e + theta_a) * np.cos(phi)
    D[..., 2] = np.broadcast_to(np.sin(phi), (H, W))

    # 4. Offset because the beam origin is n mm off the rotation axis
    bx, bz = intr.beam_to_lidar[0, 3], intr.beam_to_lidar[2, 3]
    n = bx if bz == 0.0 else np.hypot(bx, bz)
    O = np.empty((H, W, 3))
    O[..., 0] = bx * np.cos(theta_e) - n * D[..., 0]
    O[..., 1] = bx * np.sin(theta_e) - n * D[..., 1]
    O[..., 2] = bz - n * D[..., 2]

    # 5. Optional rigid transform into the sensor (housing) frame: p' = R p + t
    if to_sensor_frame:
        R = intr.lidar_to_sensor[:3, :3]
        t = intr.lidar_to_sensor[:3, 3]           # millimetres
        D = D @ R.T
        O = O @ R.T + t

    # 6. mm -> m (range will be given in mm)
    return D * 1e-3, O * 1e-3


def range_image_to_xyz(range_mm: np.ndarray, D: np.ndarray, O: np.ndarray):
    """range_mm: (H, W) range in millimetres, 0 = no return.
    Returns (H, W, 3) float32 XYZ in metres, NaN where there was no return."""
    xyz = range_mm[..., None] * D + O
    xyz[range_mm == 0] = np.nan
    return xyz.astype(np.float32)
