#!/usr/bin/env python3
# Reads the arm (no motion) and prints one JSON line: {"ok": bool, "problems": [...]}.
# ok means the marker was gripped and probed recently and the gripper still holds it, i.e. the same
# check dot_shape.py makes before it moves. Used by the web UI (ui/server.py); needs a running driver.
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def main():
    try:
        import marker_dot as md
        arm = md.Arm(20.0, 0.01)
        problems = md.preflight(arm)
    except Exception as e:  # noqa: BLE001  (no driver, no ROS, service timeout ...)
        problems = ['cannot read the arm: %s' % e]
    print(json.dumps({'ok': not problems, 'problems': problems}))
    return 0


if __name__ == '__main__':
    sys.exit(main())
