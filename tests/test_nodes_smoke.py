"""Drives the three ROS nodes against a stand-in rclpy (tests/fake_ros).

This catches logic errors in the node code on a machine without ROS:
fake sensor -> sender node -> UDP loopback -> receiver node -> PointCloud2.
It does not prove the nodes work against the real rclpy of each distro;
the README's "Test on real ROS" section covers that.
"""
import json
import os
import re
import sys
import time

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)


@pytest.fixture()
def nodes(monkeypatch):
    for path in (os.path.join(HERE, "fake_ros"),
                 os.path.join(ROOT, "sender", "pcstream_sender"),
                 os.path.join(ROOT, "receiver", "pcstream_receiver")):
        monkeypatch.syspath_prepend(path)
    for name in [m for m in sys.modules if m.split(".")[0] in (
            "rclpy", "sensor_msgs", "std_msgs", "pcstream_sender", "pcstream_receiver")]:
        monkeypatch.delitem(sys.modules, name)
    import rclpy
    from pcstream_receiver.receiver_node import ReceiverNode
    from pcstream_sender.fake_ouster_node import FakeOuster
    from pcstream_sender.sender_node import SenderNode
    rclpy.init()
    rclpy.PARAM_OVERRIDES.clear()
    rclpy.PARAM_OVERRIDES["pcstream_receiver"] = {"port": 0, "bind_host": "127.0.0.1"}
    rx = ReceiverNode()
    rclpy.PARAM_OVERRIDES["pcstream_sender"] = {
        "dest_host": "127.0.0.1", "dest_port": rx.endpoint.port, "fixed_level": 0}
    tx = SenderNode()
    sensor = FakeOuster()
    yield rclpy, sensor, tx, rx
    tx.destroy_node()
    rx.destroy_node()
    for name in [m for m in sys.modules if m.split(".")[0] in (
            "rclpy", "sensor_msgs", "std_msgs", "pcstream_sender", "pcstream_receiver")]:
        del sys.modules[name]


def test_sensor_to_pointcloud_through_the_nodes(nodes):
    rclpy, sensor, tx, rx = nodes
    clouds = []
    rclpy._BUS.setdefault("pcstream/points", []).append(clouds.append)
    # the metadata was latched before the sender subscribed: publish it again
    from pcstream_core import synth
    from std_msgs.msg import String
    meta = String()
    meta.data = synth.ouster_json(sensor.scene.meta)
    sensor._meta_pub.publish(meta)
    for _ in range(15):
        sensor.timers[0]()
        time.sleep(0.1)
    time.sleep(0.3)
    assert len(clouds) >= 10
    msg = clouds[-1]
    assert msg.header.frame_id == "os_lidar" and msg.point_step == 20
    assert [f.name for f in msg.fields] == ["x", "y", "z", "intensity", "ring", "stale"]
    assert msg.width > 30000 and len(msg.data) == msg.width * 20
    from pcstream_core import geometry
    pts = np.frombuffer(msg.data, dtype=geometry.POINT_DTYPE)
    assert pts["stale"].max() == 0 and pts["ring"].max() == 31
    # the synthetic room is 12 m x 8 m with the floor 0.6 m below the sensor
    assert abs(pts["x"]).max() < 6.2 and abs(pts["y"]).max() < 4.2
    assert -0.75 < pts["z"].min() < -0.5

    tx.timers[0]()
    rx.timers[0]()
    stats = []
    rclpy._BUS.setdefault("pcstream/sender_stats", []).append(stats.append)
    tx.timers[0]()
    s = json.loads(stats[0].data)
    assert s["frames_sent"] >= 14 and s["feedback_rx"] > 5 and s["oversize_errors"] == 0
    assert not [l for l in tx.get_logger().lines + rx.get_logger().lines if l[0] == "error"]


@pytest.mark.parametrize("pkg,node,config", [
    ("sender/pcstream_sender/pcstream_sender", "sender_node.py", "sender/pcstream_sender/config/sender.yaml"),
    ("receiver/pcstream_receiver/pcstream_receiver", "receiver_node.py",
     "receiver/pcstream_receiver/config/receiver.yaml"),
])
def test_config_files_list_exactly_the_declared_parameters(pkg, node, config):
    yaml = pytest.importorskip("yaml")
    src = open(os.path.join(ROOT, pkg, node)).read()
    declared = set(re.findall(r'\bp\("([a-z_]+)"', src))
    listed = yaml.safe_load(open(os.path.join(ROOT, config)))["/**"]["ros__parameters"]
    assert declared == set(listed)
    # Jazzy rejects a YAML value whose type differs from the declared default
    import ast
    for name, default in re.findall(r'\bp\("([a-z_]+)",\s*([^)]+)\)', src):
        assert type(listed[name]) is type(ast.literal_eval(default)), name
