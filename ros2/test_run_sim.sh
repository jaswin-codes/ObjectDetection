#!/bin/bash
# Self-check: run_sim.sh launches without ~/pan_tilt_venv (the arm sim needs none). In WSL: bash ros2/test_run_sim.sh
export HOME="$(mktemp -d)"
LAUNCH_PACKAGE=arm_sim LAUNCH_FILE=arm.launch.py bash "$(dirname "$0")/run_sim.sh" --show-args > /dev/null && echo "run_sim OK"
