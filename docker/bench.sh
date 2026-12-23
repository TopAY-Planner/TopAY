#!/bin/bash
# Set up ROS and run run_bench.py with the given arguments.
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /home/topay/devel/setup.bash
exec python3 "$(cd "$(dirname "$0")" && pwd)/run_bench.py" "$@"
