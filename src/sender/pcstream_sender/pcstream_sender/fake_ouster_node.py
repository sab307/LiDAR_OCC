"""Publishes a synthetic Ouster-like sensor so the link can be tested without hardware.

Topics and message layout mimic ouster-ros: 16-bit destaggered range image in
4 mm units, 16-bit signal image, and the metadata JSON as a latched String.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy, qos_profile_sensor_data)
from sensor_msgs.msg import Image
from std_msgs.msg import String

from pcstream_core import synth


class FakeOuster(Node):
    def __init__(self):
        super().__init__("fake_ouster")
        rows = self.declare_parameter("rows", 32).value
        width = self.declare_parameter("width", 1024).value
        rate = self.declare_parameter("rate", 10.0).value
        self.frame_id = self.declare_parameter("frame_id", "os_lidar").value
        self.scene = synth.SyntheticScene(synth.default_meta(rows, width))
        latched = QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                             reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self._meta_pub = self.create_publisher(String, "/ouster/metadata", latched)
        self._range_pub = self.create_publisher(Image, "/ouster/range_image", qos_profile_sensor_data)
        self._signal_pub = self.create_publisher(Image, "/ouster/signal_image", qos_profile_sensor_data)
        meta = String()
        meta.data = synth.ouster_json(self.scene.meta)
        self._meta_pub.publish(meta)
        self._t = 0.0
        self._dt = 1.0 / rate
        self.create_timer(self._dt, self._tick)

    def _image(self, arr, stamp):
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.height, msg.width = arr.shape
        msg.encoding = "mono16"
        msg.is_bigendian = 0
        msg.step = arr.shape[1] * 2
        msg.data = arr.astype("<u2").tobytes()
        return msg

    def _tick(self):
        rng, inten = self.scene.frame(self._t)
        self._t += self._dt
        stamp = self.get_clock().now().to_msg()
        self._range_pub.publish(self._image(rng, stamp))
        self._signal_pub.publish(self._image(inten.astype("<u2") << 8, stamp))


def main(args=None):
    rclpy.init(args=args)
    node = FakeOuster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
