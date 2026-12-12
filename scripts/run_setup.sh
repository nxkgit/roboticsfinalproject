#!/bin/bash
# Marker setup and dot shapes, from one terminal.
#   bash ~/run_setup.sh              marker setup only (grip + probe)
#   bash ~/run_setup.sh line         run a shape (any name in shapes/); sets up first if needed
#   bash ~/run_setup.sh start        make sure the robot driver is running, then exit
#   bash ~/run_setup.sh stop         stop the robot driver (roscore + bringup) that this script left running
#
# The driver no longer resets the arm at start-up (patched; original saved next to Mcnamu_X3plus.py), so
# starting it does not drop a gripped marker. The script leaves the driver running between runs.
# The shape script checks by itself that the marker is gripped and probed (within 24 h) and still held;
# only if that check fails does this script offer to run the marker setup.
source ~/ros_logs/env.sh        # copy scripts/ros_env.sh there; see docs/DOT_DRAWING_HANDOFF.md
REPO=~/finalroboticsproject_clone/roboticsfinalproject
LOGS=~/ros_logs
RUNLOG=$LOGS/setup_last.log
SHAPE_LOG=$LOGS/shape_last.log

ask_yn() { local a; read -r -p "$1 [y/n]: " a; [[ "$a" == [yY]* ]]; }
driver_up() { rosservice list 2>/dev/null | grep -q CurrentAngle; }

if [ "$1" = "stop" ]; then
  echo "stopping the robot driver (the marker is no longer held once the driver restarts)."
  pkill -f 'roslaunch yahboomcar_bringup' ; sleep 3; pkill -f 'bin/roscore' ; sleep 1
  echo "stopped."; exit 0
fi

run_setup() {   # grip + probe, interactive
  echo "(output is also saved to $RUNLOG)"
  python3 -u arm/marker_dot.py all --pen-offset 0.09 --hover 0.03 2>&1 | tee "$RUNLOG"
  return ${PIPESTATUS[0]}
}
run_shape() {
  echo "(output is also saved to $SHAPE_LOG)"
  python3 -u src/dot_shape.py "$@" 2>&1 | tee "$SHAPE_LOG"
  return ${PIPESTATUS[0]}
}

STARTED=0
if ! driver_up; then
  echo "starting the robot driver (the arm stays where it is)..."
  if ! rostopic list >/dev/null 2>&1; then
    echo "starting roscore..."
    setsid nohup roscore >"$LOGS/roscore.log" 2>&1 &
    for i in $(seq 1 20); do rostopic list >/dev/null 2>&1 && break; sleep 1; done
  fi
  echo "starting robot bringup (log: $LOGS/bringup.log)..."
  setsid nohup roslaunch yahboomcar_bringup bringup.launch >"$LOGS/bringup.log" 2>&1 &
  for i in $(seq 1 40); do driver_up && break; sleep 1; done
  if ! driver_up; then
    echo "ERROR: the arm service CurrentAngle did not appear. See $LOGS/bringup.log"; exit 1
  fi
  STARTED=1
fi
echo "robot driver is up (it keeps running after this script; stop it with: bash ~/run_setup.sh stop)."
cd "$REPO" || exit 1

if [ "$1" = "start" ]; then exit 0; fi   # just make sure the driver is up

if [ -z "$1" ]; then            # no shape given: just the marker setup
  run_setup; echo "exit code: $?"; exit
fi

run_shape "$@"; code=$?
if [ $code -ne 0 ] && grep -q "marker setup check failed" "$SHAPE_LOG"; then
  echo
  if ask_yn "The setup check failed. Run the marker setup now and then retry the shape?"; then
    run_setup || { echo "setup did not finish; not running the shape."; exit 1; }
    run_shape "$@"; code=$?
  fi
fi
echo "exit code: $code"
