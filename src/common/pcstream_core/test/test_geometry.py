import json

import numpy as np
import pytest

from pcstream_core import geometry, synth


def test_compact_bytes_roundtrip_and_fits_one_datagram():
    meta = synth.default_meta()
    blob = geometry.compact_to_bytes(meta)
    assert geometry.compact_from_bytes(blob) == meta
    assert len(blob) < 1100


def test_parses_nested_and_flat_ouster_layouts():
    meta = synth.default_meta()
    nested = synth.ouster_json(meta)
    assert geometry.compact_from_ouster_json(nested) == meta
    j = json.loads(nested)
    flat = dict(j["beam_intrinsics"])
    flat["data_format"] = j["lidar_data_format"]
    flat.update(j["lidar_intrinsics"])
    assert geometry.compact_from_ouster_json(json.dumps(flat)) == meta


def test_origin_offset_only_layout():
    meta = synth.default_meta()
    j = json.loads(synth.ouster_json(meta))
    del j["beam_intrinsics"]["beam_to_lidar_transform"]
    got = geometry.compact_from_ouster_json(json.dumps(j))
    assert got["b2l"] == meta["b2l"]


def test_lut_matches_closed_form_for_one_pixel():
    meta = synth.default_meta()
    d, o = geometry.build_lut(meta, destaggered=False)
    v, m, r = 5, 100, 12.345
    enc = 2 * np.pi * (1 - m / 1024.0)
    az = -np.radians(meta["az"][v])
    alt = np.radians(meta["alt"][v])
    n = meta["b2l"][3] * 1e-3
    want = [(r - n) * np.cos(enc + az) * np.cos(alt) + n * np.cos(enc),
            (r - n) * np.sin(enc + az) * np.cos(alt) + n * np.sin(enc),
            (r - n) * np.sin(alt)]
    assert np.allclose(r * d[v, m] + o[v, m], want, atol=1e-4)


def test_destaggered_lut_is_row_shifted():
    meta = synth.default_meta()
    ds, _ = geometry.build_lut(meta, destaggered=False)
    dd, _ = geometry.build_lut(meta, destaggered=True)
    for v in (0, 1, 2, 3):
        s = meta["shift"][v]
        assert np.array_equal(dd[v, (np.arange(1024) + s) % 1024], ds[v])


def test_cloud_skips_zero_range_and_reports_ring_and_stale():
    meta = synth.default_meta()
    lut = geometry.build_lut(meta)
    rng = np.zeros((32, 1024), dtype=np.uint32)
    rng[3, 10] = 5000
    rng[7, 20] = 2000
    inten = np.full((32, 1024), 9, dtype=np.uint8)
    age = np.zeros(1024, dtype=np.uint16)
    age[20] = 300
    mask = np.zeros(1024, dtype=bool)
    mask[[10, 20, 30]] = True
    pts = geometry.cloud_from_frame(rng, inten, mask, age, lut)
    assert len(pts) == 2 and pts.dtype.itemsize == 20
    assert sorted(pts["ring"].tolist()) == [3, 7]
    assert sorted(pts["stale"].tolist()) == [0, 255]
    p = pts[pts["ring"] == 3][0]
    assert abs(np.sqrt(p["x"] ** 2 + p["y"] ** 2 + p["z"] ** 2) - 5.0) < 0.05


def test_lut_matches_ouster_sdk():
    """Cross-check against the vendor implementation when it is installed."""
    core = pytest.importorskip("ouster.sdk.core")
    meta = synth.default_meta()
    j = json.loads(synth.ouster_json(meta))
    # fields the SDK insists on; they do not influence the lookup table
    j["calibration_status"] = {}
    j["config_params"] = {"lidar_mode": "1024x10", "udp_profile_lidar": "RNG19_RFL8_SIG16_NIR16"}
    j["imu_intrinsics"] = {"imu_to_sensor_transform": geometry.IDENTITY16}
    j["sensor_info"] = {"prod_line": "OS-1-32", "prod_sn": "1", "build_rev": "v3.1.0",
                        "status": "RUNNING", "prod_pn": "x", "image_rev": "x",
                        "build_date": "x", "initialization_id": 1}
    j["lidar_data_format"].update({"column_window": [0, 1023], "fps": 10,
                                   "udp_profile_lidar": "RNG19_RFL8_SIG16_NIR16",
                                   "udp_profile_imu": "LEGACY"})
    try:
        info = core.SensorInfo(json.dumps(j))
        ref = core.XYZLut(info)
    except Exception as exc:  # SDK API differs between versions
        pytest.skip("ouster-sdk API not usable here: %s" % exc)
    rs = np.random.RandomState(0)
    rng_mm = rs.randint(500, 60000, (32, 1024)).astype(np.uint32)
    want = ref(rng_mm).reshape(32, 1024, 3)
    d, o = geometry.build_lut(meta, destaggered=False, apply_lidar_to_sensor=True)
    got = rng_mm[..., None] * 1e-3 * d + o
    assert np.abs(got - want).max() < 1e-4


class _Img(object):
    def __init__(self, arr, encoding, step=None, bigendian=False):
        self.height, self.width = arr.shape
        self.encoding = encoding
        self.is_bigendian = bigendian
        size = arr.dtype.itemsize
        self.step = step or self.width * size
        pad = self.step - self.width * size
        data = arr.astype(arr.dtype.newbyteorder(">" if bigendian else "<"))
        self.data = b"".join(row.tobytes() + b"\x00" * pad for row in data)


def test_image_conversion_handles_padding_endianness_and_8bit():
    from pcstream_core import rosconv
    a = np.arange(12, dtype=np.uint16).reshape(3, 4) * 1000
    assert np.array_equal(rosconv.image_to_array(_Img(a, "mono16")), a)
    assert np.array_equal(rosconv.image_to_array(_Img(a, "mono16", step=12)), a)
    assert np.array_equal(rosconv.image_to_array(_Img(a, "16UC1", bigendian=True)), a)
    b = np.arange(12, dtype=np.uint8).reshape(3, 4)
    assert np.array_equal(rosconv.image_to_array(_Img(b, "mono8")), b)
    assert rosconv.to_uint8(a).max() == 11000 >> 8 and rosconv.to_uint8(b) is b
    with pytest.raises(ValueError):
        rosconv.image_to_array(_Img(b, "rgb8"))
    assert rosconv.ns_to_sec_nanosec(5000000007) == (5, 7)
