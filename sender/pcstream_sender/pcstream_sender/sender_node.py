"""ROS 2 sender node (robot side). Works on Foxy, Humble and Jazzy.

Subscribes to the driver's range and intensity images, hands them to
pcstream_core.SenderEndpoint, and forwards the sensor metadata.
All protocol logic lives in pcstream_core; this file only adapts ROS to it.
"""
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy, qos_profile_sensor_data)
from sensor_msgs.msg import Image
from std_msgs.msg import String

from pcstream_core import geometry, rosconv, wire
from pcstream_core.endpoints import SenderEndpoint
from pcstream_core.packetizer import DEFAULT_LADDER, parse_ladder
from pcstream_core.ratecontrol import DelayController

CODECS = {"zlib": wire.CODEC_ZLIB, "lz4": wire.CODEC_LZ4, "raw": wire.CODEC_RAW}


class SenderNode(Node):
    def __init__(self):
        super().__init__("pcstream_sender")
        p = self._param
        self.use_intensity = p("use_intensity", True)
        self.range_unit_in_mm = p("range_unit_in_mm", 4)
        self.intensity_shift = p("intensity_shift", 8)
        self.sync_slop_ns = int(p("sync_slop_ms", 1.0) * 1e6)
        self.crop_center_deg = p("crop_center_deg", 0.0)
        ladder_text = p("ladder", "")
        ladder = parse_ladder(ladder_text) if ladder_text else DEFAULT_LADDER
        codec_name = p("codec", "zlib")
        if codec_name not in CODECS:
            raise ValueError("codec must be one of %s" % sorted(CODECS))

        controller = DelayController(
            min_bps=p("min_bitrate", 300000.0), max_bps=p("max_bitrate", 8000000.0),
            start_bps=p("start_bitrate", 2000000.0),
            qdelay_low_s=p("qdelay_low_ms", 20.0) / 1e3,
            qdelay_high_s=p("qdelay_high_ms", 60.0) / 1e3)
        self.endpoint = SenderEndpoint(
            dest=(p("dest_host", "10.8.0.2"), p("dest_port", 47000)),
            bind=(p("bind_host", "0.0.0.0"), p("bind_port", 0)),
            ladder=ladder, max_datagram=p("max_datagram", 1150),
            chunk_cols=p("chunk_cols", 16), codec_id=CODECS[codec_name],
            fec_percent=p("fec_percent", 0), fec_auto=p("fec_auto", True),
            frame_period_s=1.0 / p("frame_rate", 10.0),
            pace_fraction=p("pace_fraction", 0.6),
            wire_overhead=p("wire_overhead", 88), controller=controller,
            fixed_level=p("fixed_level", -1), start_level=p("start_level", 3),
            in_unit_mm=self.range_unit_in_mm, destaggered=p("destaggered", True),
            adaptive_chunks=p("adaptive_chunks", True),
            encode_thread=p("encode_thread", True))
        self._encode_errors_seen = 0

        self._range = None      # (stamp_ns, array)
        self._inten = None
        self._shape = None
        self._warned = {}
        self._meta_shape = None

        meta_file = p("metadata_file", "")
        if meta_file:
            with open(meta_file) as fh:
                self._set_meta(fh.read(), "file %s" % meta_file)
        else:
            latched = QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                                 reliability=QoSReliabilityPolicy.RELIABLE,
                                 durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String, p("metadata_topic", "/ouster/metadata"),
                                     self._on_metadata, latched)

        self.create_subscription(Image, p("range_topic", "/ouster/range_image"),
                                 self._on_range, qos_profile_sensor_data)
        if self.use_intensity:
            self.create_subscription(Image, p("intensity_topic", "/ouster/signal_image"),
                                     self._on_intensity, qos_profile_sensor_data)
        self._stats_pub = self.create_publisher(String, "pcstream/sender_stats", 5)
        self._ticks = 0
        self.create_timer(1.0, self._on_stats_timer)
        self.endpoint.start()
        self.get_logger().info("sending to %s:%d, ladder of %d levels" % (
            self.endpoint.dest[0], self.endpoint.dest[1], len(ladder)))

    def _param(self, name, default):
        return self.declare_parameter(name, default).value

    def _warn(self, key, text, period=5.0):
        now = time.monotonic()
        if now - self._warned.get(key, -1e9) >= period:
            self._warned[key] = now
            self.get_logger().warn(text)

    def _set_meta(self, text, source):
        try:
            meta = geometry.compact_from_ouster_json(text)
        except Exception as exc:
            self.get_logger().error("cannot parse sensor metadata from %s: %s" % (source, exc))
            return
        self._meta_shape = (meta["rows"], meta["width"])
        self.endpoint.set_metadata(meta)
        self.get_logger().info("metadata from %s: %d beams x %d columns" % (
            source, meta["rows"], meta["width"]))

    def _on_metadata(self, msg):
        self._set_meta(msg.data, "topic")

    def _on_range(self, msg):
        try:
            self._range = (rosconv.stamp_to_ns(msg.header.stamp), rosconv.image_to_array(msg))
        except ValueError as exc:
            self._warn("range", "range image rejected: %s" % exc)
            return
        self._try_send()

    def _on_intensity(self, msg):
        try:
            img = rosconv.to_uint8(rosconv.image_to_array(msg), self.intensity_shift)
        except ValueError as exc:
            self._warn("inten", "intensity image rejected: %s" % exc)
            return
        self._inten = (rosconv.stamp_to_ns(msg.header.stamp), img)
        self._try_send()

    def _try_send(self):
        if self._range is None:
            return
        stamp, rng = self._range
        inten = None
        if self.use_intensity:
            if self._inten is None:
                return
            if abs(self._inten[0] - stamp) > self.sync_slop_ns:
                if self._inten[0] < stamp - int(2e8) or stamp < self._inten[0] - int(2e8):
                    self._warn("sync", "range and intensity stamps differ by more than 200 ms; "
                                       "check the topics or set use_intensity:=false")
                return
            inten = self._inten[1]
            if inten.shape != rng.shape:
                self._warn("shape", "range and intensity images differ in size")
                return
        if self._meta_shape is None:
            self._warn("meta", "no sensor metadata yet: the receiver cannot build points")
        elif self._meta_shape != rng.shape:
            self._warn("meta_shape", "image is %dx%d but metadata says %dx%d" % (
                rng.shape + self._meta_shape))
        if self._shape != rng.shape:
            self._shape = rng.shape
            width = rng.shape[1]
            self.endpoint.crop_center_col = int(
                round(width / 2.0 + self.crop_center_deg / 360.0 * width)) % width
        self._range = None
        self._inten = None
        try:
            self.endpoint.submit(rng, inten, stamp)
        except ValueError as exc:
            self._warn("encode", "frame not sent: %s" % exc)

    def _on_stats_timer(self):
        s = self.endpoint.stats()
        msg = String()
        msg.data = json.dumps(s)
        self._stats_pub.publish(msg)
        self._ticks += 1
        if self._ticks % 5 == 0:
            self.get_logger().info(
                "level %d (cols/%d, %d mm, fps/%d, %d deg)  %.2f of %.2f Mbit/s  "
                "queue %.0f ms  loss %.1f%%  fec %d%%  encode %.0f ms  chunk %d cols%s" % (
                    s["level_index"], s["col_step"], s["range_unit_mm"], s["fps_div"],
                    s["crop_deg"], s["measured_bps"] / 1e6, s["target_bps"] / 1e6,
                    s["qdelay_ms"], 100.0 * s["loss"], s["fec_percent"],
                    s["encode_ms"], s["chunk_cols"],
                    "  superseded %d" % s["frames_superseded"] if s["frames_superseded"] else ""))
        if s["encode_errors"] > self._encode_errors_seen:
            self._encode_errors_seen = s["encode_errors"]
            self._warn("encode", "frame not sent: %s" % self.endpoint.last_encode_error)
        if s["oversize_errors"]:
            self._warn("mtu", "%d datagrams exceeded the path MTU: lower max_datagram"
                       % s["oversize_errors"], period=10.0)

    def destroy_node(self):
        self.endpoint.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SenderNode()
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
