"""Compare our LUT against the official ouster-sdk XYZLut (pip install ouster-sdk).

Builds a synthetic OS-1-64 metadata file, a random raw (staggered) range field,
destaggers + quantises it exactly like ouster-ros does for /ouster/range_image,
reconstructs XYZ from the image, and checks it against the SDK result.
"""
import json
import numpy as np
from ouster.sdk import core

from ouster_img2pcl.geometry import OusterIntrinsics, make_xyz_lut, range_image_to_xyz

H, W = 64, 1024
alt = np.linspace(16.6, -16.6, H).round(3).tolist()
az = ([4.23, 1.41, -1.41, -4.23] * 16)
shift = ([12, 4, -4, -12] * 16)

md = {
    "sensor_info": {"prod_line": "OS-1-64-G", "prod_sn": "122048000155",
                    "build_rev": "v2.5.3", "image_rev": "x", "prod_pn": "x",
                    "build_date": "2024-01-11T06:02:47Z", "status": "RUNNING",
                    "initialization_id": 7109744},
    "beam_intrinsics": {"beam_altitude_angles": alt, "beam_azimuth_angles": az,
                        "lidar_origin_to_beam_origin_mm": 15.806,
                        "beam_to_lidar_transform": [1, 0, 0, 15.806, 0, 1, 0, 0,
                                                    0, 0, 1, 0, 0, 0, 0, 1]},
    "lidar_intrinsics": {"lidar_to_sensor_transform": [-1, 0, 0, 0, 0, -1, 0, 0,
                                                       0, 0, 1, 36.18, 0, 0, 0, 1]},
    "imu_intrinsics": {"imu_to_sensor_transform": [1, 0, 0, 6.253, 0, 1, 0, -11.775,
                                                   0, 0, 1, 7.645, 0, 0, 0, 1]},
    "lidar_data_format": {"pixels_per_column": H, "columns_per_frame": W,
                          "column_window": [0, W - 1], "pixel_shift_by_row": shift,
                          "columns_per_packet": 16, "udp_profile_lidar": "LEGACY",
                          "udp_profile_imu": "LEGACY"},
    "calibration_status": {"reflectivity": {"valid": False, "timestamp": ""}},
    "config_params": {"lidar_mode": "1024x10", "udp_profile_lidar": "LEGACY",
                      "udp_profile_imu": "LEGACY", "azimuth_window": [0, 360000]},
}
md_json = json.dumps(md)

rng = np.random.default_rng(0)
raw = rng.integers(500, 120000, size=(H, W)).astype(np.uint32)   # mm, staggered
raw[rng.random((H, W)) < 0.1] = 0                                 # some no-returns


def test_against_sdk():
    info = core.SensorInfo.from_json_string(md_json)
    assert (info.h, info.w) == (H, W)

    # --- reference: SDK on raw staggered range, sensor frame, metres
    lut_sdk = core.XYZLut(info)
    ref = lut_sdk(raw)                 # (H, W, 3) staggered
    ref = core.destagger(info, ref)                       # -> image layout

    # --- what ouster-ros publishes: destaggered, 4 mm units, mono16
    img = core.destagger(info, ((raw + 2) >> 2).astype(np.uint32))
    img[img > 65535] = 0
    img = img.astype(np.uint16)

    intr = OusterIntrinsics(md_json)
    D, O = make_xyz_lut(intr, destaggered=True, to_sensor_frame=True)
    ours = range_image_to_xyz(img.astype(np.float64) * 4.0, D, O)

    valid = img > 0
    err = np.linalg.norm(ours[valid] - ref[valid], axis=1)
    print(f"max error {err.max()*1000:.3f} mm, mean {err.mean()*1000:.3f} mm")
    assert err.max() < 0.0025        # 4 mm quantisation -> <= 2 mm + float32
    assert np.all(np.isnan(ours[~valid]))

    # exact (no quantisation) check of the geometry itself
    exact = range_image_to_xyz(core.destagger(info, raw).astype(np.float64), D, O)
    v2 = core.destagger(info, raw) > 0
    e2 = np.linalg.norm(exact[v2] - ref[v2], axis=1).max()
    print(f"geometry-only max error {e2*1e6:.2f} um")
    assert e2 < 1e-4


def test_lidar_frame():
    info = core.SensorInfo.from_json_string(md_json)
    intr = OusterIntrinsics(md_json)
    D, O = make_xyz_lut(intr, destaggered=False, to_sensor_frame=False)
    ours = range_image_to_xyz(raw.astype(np.float64), D, O)
    # SDK sensor-frame result, transformed back to lidar frame
    ref_s = core.XYZLut(info)(raw)
    T = np.asarray(md["lidar_intrinsics"]["lidar_to_sensor_transform"], float).reshape(4, 4)
    R, t = T[:3, :3], T[:3, 3] / 1000
    ref_l = (ref_s - t) @ R          # inverse of p_s = R p_l + t
    v = raw > 0
    e = np.linalg.norm(ours[v] - ref_l[v], axis=1).max()
    print(f"lidar-frame max error {e*1e6:.2f} um")
    assert e < 1e-4


if __name__ == "__main__":
    test_against_sdk()
    test_lidar_frame()
    print("OK")
