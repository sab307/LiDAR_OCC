#!/usr/bin/env bash
# Runs every test that needs neither ROS nor root. Takes about 40 s.
#   ./run_tests.sh            all tests
#   ./run_tests.sh -k codec   pass any pytest option
set -euo pipefail
cd "$(dirname "$0")"
python3 -m pytest "$@"
