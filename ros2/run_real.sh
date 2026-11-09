#!/bin/bash
# Follows on the real mount. Arguments: port:=COM5 source:=http://PHONE_IP:4747/video, plus any in real.launch.py
here="$(dirname "$(realpath "$0")")"
LAUNCH_FILE=real.launch.py exec bash "$here/run_sim.sh" \
  python:="$here/../.venv/Scripts/python.exe" bridge:="$(wslpath -w "$here/serial_bridge.py")" "$@"
