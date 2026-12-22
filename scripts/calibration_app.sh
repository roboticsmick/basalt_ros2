#!/bin/bash
# Start the ORCA calibration app from a desktop icon: source ROS 2 and this
# workspace, then run basalt_calibrate with no arguments, which opens the app
# on "Open recording", or shows the one already running.
# Usage: calibration_app.sh [WORKSPACE]   (default: the workspace this script is in)
set -u
here=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
ws=${1:-$(cd "$here/../../.." && pwd)}
source /opt/ros/jazzy/setup.bash
source "$ws/install/setup.bash"
exec "$ws/install/basalt_ros2/lib/basalt_ros2/basalt_calibrate"
