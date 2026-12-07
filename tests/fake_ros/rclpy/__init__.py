"""A tiny in-process stand-in for rclpy, only for tests/test_nodes_smoke.py.

It lets the node classes be constructed and driven on a machine without ROS.
It checks the nodes' own logic, not their use of the real rclpy API.
"""
import time

PARAM_OVERRIDES = {}
_BUS = {}


def init(args=None):
    _BUS.clear()


def shutdown():
    pass


def spin(node):
    raise RuntimeError("fake rclpy cannot spin")


class _Stamp(object):
    def __init__(self, sec=0, nanosec=0):
        self.sec = sec
        self.nanosec = nanosec


class _Now(object):
    def to_msg(self):
        ns = time.time_ns()
        return _Stamp(ns // 1000000000, ns % 1000000000)


class _Clock(object):
    def now(self):
        return _Now()
