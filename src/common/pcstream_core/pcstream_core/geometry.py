"""Sensor geometry: Ouster metadata -> lookup table -> xyz points.

Only a small summary of the metadata crosses the link ("compact metadata"):
beam angles, the two transforms, the per-row pixel shift and the image size.
The lookup table follows Ouster's published formula (the same one
ouster-sdk's make_xyz_lut implements); test_geometry.py checks it against
the SDK when the SDK is installed.
"""
from __future__ import annotations

import json
import zlib

import numpy as np

IDENTITY16 = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
              0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]

#: PointCloud2 layout produced by cloud_from_frame (name, offset, datatype code, count)
#: datatype codes are sensor_msgs/PointField constants: FLOAT32=7, UINT16=4, UINT8=2
POINT_FIELDS = (
    ("x", 0, 7, 1),
    ("y", 4, 7, 1),
    ("z", 8, 7, 1),
    ("intensity", 12, 7, 1),
    ("ring", 16, 4, 1),
    ("stale", 18, 2, 1),
)
POINT_DTYPE = np.dtype({
    "names": ["x", "y", "z", "intensity", "ring", "stale"],
    "formats": ["<f4", "<f4", "<f4", "<f4", "<u2", "u1"],
    "offsets": [0, 4, 8, 12, 16, 18],
    "itemsize": 20,
})


def _flat16(m):
    a = np.asarray(m, dtype=np.float64).reshape(-1)
    if a.size != 16:
        raise ValueError("transform must have 16 elements")
    return [float(x) for x in a]


def compact_from_ouster_json(text):
    """Extract the compact metadata from an Ouster metadata JSON string.

    Accepts both the nested layout (beam_intrinsics / lidar_data_format /
    lidar_intrinsics) and the older flat layout.
    """
    j = json.loads(text)
    beam = j.get("beam_intrinsics", j)
    fmt = j.get("lidar_data_format", j.get("data_format"))
    lidar = j.get("lidar_intrinsics", j)
    if fmt is None or "beam_altitude_angles" not in beam:
        raise ValueError("metadata has no beam angles / data format")
    b2l = beam.get("beam_to_lidar_transform")
    if b2l is None:
        b2l = list(IDENTITY16)
        b2l[3] = float(beam.get("lidar_origin_to_beam_origin_mm", 0.0))
    return make_compact(
        rows=int(fmt["pixels_per_column"]),
        width=int(fmt["columns_per_frame"]),
        altitude_deg=beam["beam_altitude_angles"],
        azimuth_deg=beam["beam_azimuth_angles"],
        pixel_shift_by_row=fmt.get("pixel_shift_by_row"),
        beam_to_lidar=b2l,
        lidar_to_sensor=lidar.get("lidar_to_sensor_transform", IDENTITY16),
    )


def make_compact(rows, width, altitude_deg, azimuth_deg, pixel_shift_by_row=None,
                 beam_to_lidar=None, lidar_to_sensor=None):
    alt = [float(x) for x in altitude_deg]
    az = [float(x) for x in azimuth_deg]
    if pixel_shift_by_row is None:
        pixel_shift_by_row = [0] * rows
    shift = [int(x) for x in pixel_shift_by_row]
    if not (len(alt) == len(az) == len(shift) == rows):
        raise ValueError("beam arrays do not match the row count")
    return {
        "rows": int(rows), "width": int(width), "alt": alt, "az": az, "shift": shift,
        "b2l": _flat16(beam_to_lidar if beam_to_lidar is not None else IDENTITY16),
        "l2s": _flat16(lidar_to_sensor if lidar_to_sensor is not None else IDENTITY16),
    }


def compact_to_bytes(meta):
    return zlib.compress(json.dumps(meta, sort_keys=True, separators=(",", ":")).encode(), 9)


def compact_from_bytes(blob):
    meta = json.loads(zlib.decompress(blob).decode())
    return make_compact(meta["rows"], meta["width"], meta["alt"], meta["az"],
                        meta["shift"], meta["b2l"], meta["l2s"])


def build_lut(meta, destaggered=True, apply_lidar_to_sensor=False):
    """Return (direction, offset), both (rows, width, 3) float32.

    xyz[m] = range[m] * direction + offset. With destaggered=True the table
    is indexed like the destaggered image ouster-ros publishes; otherwise by
    measurement column. Points are in the lidar frame (os_lidar) unless
    apply_lidar_to_sensor is set, which gives the sensor frame (os_sensor).
    """
    rows, width = meta["rows"], meta["width"]
    alt = np.radians(np.asarray(meta["alt"], dtype=np.float64))[:, None]
    az = -np.radians(np.asarray(meta["az"], dtype=np.float64))[:, None]
    enc = (2.0 * np.pi - np.arange(width) * (2.0 * np.pi / width))[None, :]
    b2l = np.asarray(meta["b2l"], dtype=np.float64).reshape(4, 4)
    n = float(np.hypot(b2l[0, 3], b2l[2, 3]))

    direction = np.empty((rows, width, 3), dtype=np.float64)
    direction[..., 0] = np.cos(enc + az) * np.cos(alt)
    direction[..., 1] = np.sin(enc + az) * np.cos(alt)
    direction[..., 2] = np.sin(alt) * np.ones_like(enc)

    offset = np.empty_like(direction)
    offset[..., 0] = np.cos(enc) * b2l[0, 3] - direction[..., 0] * n
    offset[..., 1] = np.sin(enc) * b2l[0, 3] - direction[..., 1] * n
    offset[..., 2] = b2l[2, 3] - direction[..., 2] * n

    if apply_lidar_to_sensor:
        t = np.asarray(meta["l2s"], dtype=np.float64).reshape(4, 4)
        direction = direction @ t[:3, :3].T
        offset = offset @ t[:3, :3].T + t[:3, 3]
    offset = offset * 1e-3  # mm -> m

    if destaggered:
        for v, s in enumerate(meta["shift"]):
            direction[v] = np.roll(direction[v], s, axis=0)
            offset[v] = np.roll(offset[v], s, axis=0)
    return direction.astype(np.float32), offset.astype(np.float32)


def cloud_from_frame(range_mm, intensity, col_mask, col_age, lut):
    """Build the point array (POINT_DTYPE) for the columns selected by col_mask.

    Pixels with range 0 are skipped. `stale` is the column's age in frames
    (0 = measured in this frame), saturated at 255.
    """
    direction, offset = lut
    cols = np.flatnonzero(col_mask)
    r = range_mm[:, cols]
    valid = r > 0
    vi, ci = np.nonzero(valid)
    out = np.zeros(vi.size, dtype=POINT_DTYPE)
    if vi.size == 0:
        return out
    cc = cols[ci]
    rm = r[vi, ci].astype(np.float32) * np.float32(1e-3)
    d = direction[vi, cc]
    o = offset[vi, cc]
    out["x"] = rm * d[:, 0] + o[:, 0]
    out["y"] = rm * d[:, 1] + o[:, 1]
    out["z"] = rm * d[:, 2] + o[:, 2]
    out["intensity"] = intensity[vi, cc]
    out["ring"] = vi
    out["stale"] = np.minimum(col_age[cc], 255)
    return out
