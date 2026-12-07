"""ROS 2 receiver node (operator side). Works on Humble and Jazzy.

Receives chunks through pcstream_core.ReceiverEndpoint, rebuilds xyz with the
lookup table and publishes sensor_msgs/PointCloud2.
"""
import json
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String

from pcstream_core import geometry, rosconv
from pcstream_core.endpoints import ReceiverEndpoint


class ReceiverNode(Node):
    def __init__(self):
        super().__init__("pcstream_receiver")
        p = self._param
        self.frame_id = p("frame_id", "os_lidar")
        self.apply_l2s = p("apply_lidar_to_sensor", False)
        self.stamp_source = p("stamp_source", "receive")
        if self.stamp_source not in ("receive", "sensor"):
            raise ValueError("stamp_source must be 'receive' or 'sensor'")
        self._meta = None
        self._luts = {}
        self._meta_lock = threading.Lock()
        self._warned = {}
        self._fields = [PointField(name=n, offset=o, datatype=d, count=c)
                        for n, o, d, c in geometry.POINT_FIELDS]
        self._points_last = 0

        self._file_meta = False
        meta_file = p("metadata_file", "")
        if meta_file:
            with open(meta_file) as fh:
                self._on_meta(geometry.compact_from_ouster_json(fh.read()))
            self._file_meta = True

        self._pub = self.create_publisher(PointCloud2, p("cloud_topic", "pcstream/points"), 5)
        self._stats_pub = self.create_publisher(String, "pcstream/receiver_stats", 5)
        self.endpoint = ReceiverEndpoint(
            bind=(p("bind_host", "0.0.0.0"), p("port", 47000)),
            on_frame=self._on_frame,
            on_meta=None if self._file_meta else self._on_meta,
            allowed_sender=p("allowed_sender", "") or None,
            deadline_s=p("deadline_ms", 120.0) / 1e3,
            hole_fill=p("hole_fill", True),
            max_stale_frames=p("max_stale_frames", 2),
            feedback_interval_s=p("feedback_interval_ms", 100.0) / 1e3)
        self._ticks = 0
        self._last = None
        self.create_timer(1.0, self._on_stats_timer)
        self.endpoint.start()
        self.get_logger().info("%s: listening on UDP port %d, cloud in frame '%s'" % (
            self.get_namespace(), self.endpoint.port, self.frame_id))

    def _param(self, name, default):
        return self.declare_parameter(name, default).value

    def _warn(self, key, text, period=5.0):
        now = time.monotonic()
        if now - self._warned.get(key, -1e9) >= period:
            self._warned[key] = now
            self.get_logger().warn(text)

    def _on_meta(self, meta):
        with self._meta_lock:
            self._meta = meta
            self._luts = {}
        self.get_logger().info("sensor metadata: %d beams x %d columns" % (
            meta["rows"], meta["width"]))

    def _lut(self, frame):
        with self._meta_lock:
            meta = self._meta
            if meta is None:
                return None
            if (meta["rows"], meta["width"]) != (frame.rows, frame.width):
                return False
            lut = self._luts.get(frame.destaggered)
            if lut is None:
                lut = geometry.build_lut(meta, frame.destaggered, self.apply_l2s)
                self._luts[frame.destaggered] = lut
            return lut

    def _on_frame(self, frame):
        lut = self._lut(frame)
        if lut is None:
            self._warn("meta", "frames arrive but no sensor metadata yet")
            return
        if lut is False:
            self._warn("shape", "frame size does not match the sensor metadata")
            return
        pts = geometry.cloud_from_frame(
            frame.range_mm, frame.intensity, frame.col_mask, frame.col_age, lut)
        msg = PointCloud2()
        if self.stamp_source == "sensor":
            sec, nanosec = rosconv.ns_to_sec_nanosec(frame.sensor_ts_ns)
            msg.header.stamp.sec = sec
            msg.header.stamp.nanosec = nanosec
        else:
            msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.height = 1
        msg.width = len(pts)
        msg.fields = self._fields
        msg.is_bigendian = False
        msg.point_step = geometry.POINT_DTYPE.itemsize
        msg.row_step = msg.point_step * len(pts)
        msg.data = pts.tobytes()
        msg.is_dense = True
        self._points_last = len(pts)
        self._pub.publish(msg)

    def _on_stats_timer(self):
        s = self.endpoint.stats()
        s["points_last"] = self._points_last
        msg = String()
        msg.data = json.dumps(s)
        self._stats_pub.publish(msg)
        self._ticks += 1
        if self._ticks % 5 == 0:
            prev = self._last or dict.fromkeys(s, 0)
            frames = s["frames"] - prev["frames"]
            exp = max(1, s["chunks_expected"] - prev["chunks_expected"])
            got = (s["chunks_received"] + s["chunks_recovered"]
                   - prev["chunks_received"] - prev["chunks_recovered"])
            self.get_logger().info(
                "%.1f frames/s, %d complete of %d, %.1f%% of chunks, %d repaired by FEC, "
                "%d points in last cloud" % (
                    frames / 5.0, s["frames_complete"] - prev["frames_complete"], frames,
                    100.0 * got / exp,
                    s["chunks_recovered"] - prev["chunks_recovered"], self._points_last))
            self._last = s

    def destroy_node(self):
        self.endpoint.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ReceiverNode()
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
