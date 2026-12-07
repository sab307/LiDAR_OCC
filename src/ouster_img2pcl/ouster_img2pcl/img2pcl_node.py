#!/usr/bin/env python3
"""Rebuild an Ouster point cloud from /ouster/range_image + /ouster/signal_image.

Subscribes
  /ouster/metadata      std_msgs/String  (latched JSON: beam angles, pixel shifts, ...)
  /ouster/range_image   sensor_msgs/Image mono16, destaggered, 1 count = 4 mm
  /ouster/signal_image  sensor_msgs/Image mono16, destaggered, auto-exposed signal

Publishes
  /ouster/points_from_images  sensor_msgs/PointCloud2  fields x y z intensity ring
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                       HistoryPolicy, qos_profile_sensor_data)
from message_filters import Subscriber, ApproximateTimeSynchronizer
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import String

from ouster_img2pcl.geometry import OusterIntrinsics, make_xyz_lut, range_image_to_xyz

# Packed point layout: 5 fields, padded to 20 bytes so floats stay 4-byte aligned.
POINT_DTYPE = np.dtype({
    "names":   ["x", "y", "z", "intensity", "ring"],
    "formats": ["<f4", "<f4", "<f4", "<f4", "<u2"],
    "offsets": [0, 4, 8, 12, 16],
    "itemsize": 20,
})
POINT_FIELDS = [
    PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
    PointField(name="ring", offset=16, datatype=PointField.UINT16, count=1),
]


def image_to_u16(msg: Image) -> np.ndarray:
    """sensor_msgs/Image (mono16) -> (H, W) uint16 array, honouring step/endianness."""
    if msg.encoding not in ("mono16", "16UC1"):
        raise ValueError(f"expected mono16, got {msg.encoding}")
    dt = np.dtype(">u2" if msg.is_bigendian else "<u2")
    rows = np.frombuffer(msg.data, dtype=dt).reshape(msg.height, msg.step // 2)
    return rows[:, :msg.width].astype(np.uint16, copy=False)


class Img2Pcl(Node):
    def __init__(self):
        super().__init__("ouster_img2pcl")

        self.declare_parameter("range_topic", "/ouster/range_image")
        self.declare_parameter("signal_topic", "/ouster/signal_image")
        self.declare_parameter("metadata_topic", "/ouster/metadata")
        self.declare_parameter("output_topic", "/ouster/points_from_images")
        self.declare_parameter("range_unit_mm", 4.0)        # ouster-ros: 1 count = 4 mm
        self.declare_parameter("destaggered", True)         # ouster-ros images are destaggered
        self.declare_parameter("output_in_sensor_frame", False)
        self.declare_parameter("lidar_frame", "os_lidar")
        self.declare_parameter("sensor_frame", "os_sensor")
        self.declare_parameter("organized", True)           # keep H x W with NaNs
        self.declare_parameter("min_range_m", 0.0)
        self.declare_parameter("max_range_m", 0.0)          # 0 = no limit

        gp = lambda n: self.get_parameter(n).value
        self.range_unit_mm = float(gp("range_unit_mm"))
        self.destaggered = bool(gp("destaggered"))
        self.to_sensor = bool(gp("output_in_sensor_frame"))
        self.frame_id = gp("sensor_frame") if self.to_sensor else gp("lidar_frame")
        self.organized = bool(gp("organized"))
        self.min_r_mm = float(gp("min_range_m")) * 1000.0
        self.max_r_mm = float(gp("max_range_m")) * 1000.0

        self.D = self.O = None
        self.ring = None
        self.H = self.W = None

        # The driver publishes metadata once with TRANSIENT_LOCAL ("latched").
        latched = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, gp("metadata_topic"), self.on_metadata, latched)

        # BEST_EFFORT subscriber matches both best-effort and reliable publishers.
        self.sub_r = Subscriber(self, Image, gp("range_topic"), qos_profile=qos_profile_sensor_data)
        self.sub_s = Subscriber(self, Image, gp("signal_topic"), qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer([self.sub_r, self.sub_s], queue_size=10, slop=0.005)
        self.sync.registerCallback(self.on_images)

        self.pub = self.create_publisher(PointCloud2, gp("output_topic"), qos_profile_sensor_data)
        self.get_logger().info("waiting for metadata on %s ..." % gp("metadata_topic"))

    # ------------------------------------------------------------------
    def on_metadata(self, msg: String):
        intr = OusterIntrinsics(msg.data)
        self.H, self.W = intr.H, intr.W
        self.D, self.O = make_xyz_lut(intr, destaggered=self.destaggered,
                                      to_sensor_frame=self.to_sensor)
        self.ring = np.broadcast_to(np.arange(self.H, dtype=np.uint16)[:, None],
                                    (self.H, self.W))
        self.get_logger().info(
            f"LUT ready: {self.H}x{self.W}, beam offset "
            f"{intr.beam_to_lidar[0, 3]:.3f} mm, frame '{self.frame_id}'")

    # ------------------------------------------------------------------
    def on_images(self, rmsg: Image, smsg: Image):
        if self.D is None:
            self.get_logger().warn("no metadata yet, dropping scan", throttle_duration_sec=5.0)
            return
        if (rmsg.height, rmsg.width) != (self.H, self.W):
            self.get_logger().error(
                f"range image {rmsg.height}x{rmsg.width} != metadata {self.H}x{self.W}",
                throttle_duration_sec=5.0)
            return

        # 1. decode: counts -> millimetres
        r_mm = image_to_u16(rmsg).astype(np.float64) * self.range_unit_mm
        sig = image_to_u16(smsg).astype(np.float32)

        # 2. optional range gating (0 already means "no return")
        if self.min_r_mm > 0:
            r_mm[r_mm < self.min_r_mm] = 0
        if self.max_r_mm > 0:
            r_mm[r_mm > self.max_r_mm] = 0

        # 3. geometry: p = r * D + O  (vectorised over all H*W pixels)
        xyz = range_image_to_xyz(r_mm, self.D, self.O)

        # 4. pack into PointCloud2 buffer
        pts = np.empty((self.H, self.W), dtype=POINT_DTYPE)
        pts["x"], pts["y"], pts["z"] = xyz[..., 0], xyz[..., 1], xyz[..., 2]
        pts["intensity"] = sig
        pts["ring"] = self.ring

        cloud = PointCloud2()
        cloud.header.stamp = rmsg.header.stamp
        cloud.header.frame_id = self.frame_id
        cloud.fields = POINT_FIELDS
        cloud.is_bigendian = False
        cloud.point_step = POINT_DTYPE.itemsize

        if self.organized:
            cloud.height, cloud.width = self.H, self.W
            cloud.is_dense = False
        else:
            pts = pts[r_mm > 0]
            cloud.height, cloud.width = 1, pts.shape[0]
            cloud.is_dense = True
        cloud.row_step = cloud.point_step * cloud.width
        cloud.data = pts.tobytes()
        self.pub.publish(cloud)


def main():
    rclpy.init()
    node = Img2Pcl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
