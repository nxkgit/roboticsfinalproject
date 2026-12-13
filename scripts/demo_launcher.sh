#!/bin/bash
# Double-click entry point for the demo (used by the "Robot Drawing" desktop icon).
# If the page is already being served, just open the browser; otherwise start everything.
if curl -s -o /dev/null --max-time 2 http://127.0.0.1:8000; then
  xdg-open http://127.0.0.1:8000 >/dev/null 2>&1
  exit 0
fi
echo "Starting robot drawing page... (close this window to stop it)"
# Fresh start: free the arm's serial port from Yahboom's own app (it makes every arm read fail), then restart the
# driver so it begins clean. The driver no longer resets the arm, so a gripped marker stays gripped.
for pid in $(pgrep -f rosmaster_main.py); do echo "stopping Yahboom app (pid $pid)"; kill "$pid"; done
bash ~/run_setup.sh stop
bash ~/run_ui.sh
echo; echo "Stopped. Press Enter to close."; read -r
