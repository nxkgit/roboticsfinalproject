#!/bin/bash
# One command for the demo: make sure the robot driver is up, then start the shape-picker web page.
#   bash ~/run_ui.sh          then open http://127.0.0.1:8000 (it tries to open a browser by itself)
source ~/ros_logs/env.sh        # copy scripts/ros_env.sh there; see docs/DOT_DRAWING_HANDOFF.md
bash ~/run_setup.sh start || exit 1
cd ~/finalroboticsproject_clone/roboticsfinalproject || exit 1
(sleep 2; xdg-open http://127.0.0.1:8000 >/dev/null 2>&1) &
exec python3 ui/server.py --port 8000
