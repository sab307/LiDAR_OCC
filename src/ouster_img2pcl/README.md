# ouster_img2pcl

Rebuilds a `sensor_msgs/PointCloud2` from the Ouster driver's
`/ouster/range_image` + `/ouster/signal_image`, using the beam intrinsics in
`/ouster/metadata`.

## Build & run

```bash
cd ~/Documents/ouster_ws/src
tar xzf ~/Downloads/ouster_img2pcl.tar.gz
cd .. && colcon build --packages-select ouster_img2pcl --symlink-install
source install/setup.bash

# terminal 1 – driver (images are on by default via proc_mask)
ros2 launch ouster_ros sensor.launch.xml sensor_hostname:=192.168.190.2 \
    timestamp_mode:=TIME_FROM_ROS_TIME

# terminal 2
ros2 launch ouster_img2pcl img2pcl.launch.py          # cloud in os_lidar
# or: ros2 launch ouster_img2pcl img2pcl.launch.py output_in_sensor_frame:=true
```

In RViz add `/ouster/points_from_images` (Reliability: Best Effort) next to
`/ouster/points`; with Fixed Frame `os_sensor` the two clouds should coincide
to within ~2 mm (the range image's 4 mm quantisation).

## Parameters

| name | default | meaning |
|---|---|---|
| `range_topic` | `/ouster/range_image` | mono16, 1 count = `range_unit_mm` |
| `signal_topic` | `/ouster/signal_image` | mono16, written to `intensity` |
| `metadata_topic` | `/ouster/metadata` | latched JSON from the driver |
| `output_topic` | `/ouster/points_from_images` | |
| `range_unit_mm` | `4.0` | ouster-ros stores range in 4 mm units |
| `destaggered` | `true` | ouster-ros images are destaggered |
| `output_in_sensor_frame` | `false` | apply `lidar_to_sensor_transform` |
| `organized` | `true` | H×W cloud with NaNs vs. dense list |
| `min_range_m` / `max_range_m` | `0` / `0` | range gate (0 = off) |

## Test

`test/test_geometry_vs_sdk.py` checks the LUT against `ouster-sdk`'s `XYZLut`
(`pip install ouster-sdk`, then `PYTHONPATH=. python3 test/test_geometry_vs_sdk.py`).
