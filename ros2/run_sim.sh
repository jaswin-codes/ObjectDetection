#!/bin/bash
# Builds in ~/pan_tilt_ws (WSL disk: keeps build output out of the repo) and starts the simulation.
# Extra arguments go to ros2 launch, e.g. headless:=true
set -e
source /opt/ros/jazzy/setup.bash
mkdir -p ~/pan_tilt_ws && cd ~/pan_tilt_ws
colcon build --symlink-install --base-paths "$(dirname "$(realpath "$0")")" --event-handlers console_direct- > /dev/null
source install/setup.bash
if [ -f ~/pan_tilt_venv/bin/activate ]; then source ~/pan_tilt_venv/bin/activate; fi  # the detector's ultralytics; built after colcon so the build uses system Python
exec ros2 launch "${LAUNCH_PACKAGE:-pan_tilt_sim}" "${LAUNCH_FILE:-sim.launch.py}" "$@"
