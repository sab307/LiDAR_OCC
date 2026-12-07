"""Lets pytest find pcstream_core without building a ROS workspace."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "common", "pcstream_core"))
