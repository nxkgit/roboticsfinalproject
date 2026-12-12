# Handoff for Claude Code

**Start with `docs/DOT_DRAWING_HANDOFF.md`** (state, measurements, setup outside the repo, pitfalls) and then
`NEXT_STEPS.md`. The project now runs **on the robot's Jetson** (ROS 1 Noetic, local master `http://localhost:11311`);
the older VM/MoveIt notes below are kept for the arm-on-paper work.

## Current work: drawing shapes as marker dots on the floor
`arm/marker_dot.py` (grip + probe + dot), `src/dot_shape.py` + `src/dot_plan.py` (shapes as dots), `ui/` (web page that
picks a shape and runs the marker setup wizard). Run everything with `bash scripts/run_ui.sh`. Verified on the real
robot: setup, line, square, triangle, star, smiley (user-tested 2026-12-12). See the handoff for the open items.

ROS 1 Noetic (Ubuntu 20.04 VM) project for the Yahboom ROSMASTER X3 Plus (CSIS-370 Robotics).
Read README.md first: it documents the shape-drawing package (base drives shapes, simulated with
`fake_odom_sim.py`; build/run steps, parameters and safety caps are there). Do not duplicate it here.

## Two separate things in this repo
1. **Base shape drawing** (existing, `src/`, `shapes/`, `launch/`): mecanum base follows shape YAMLs. Works in sim
   via `launch/draw_shape_sim.launch` (use `source sim_env.sh` for a local ROS master).
2. **Arm drawing** (`arm/`, see the README "Arm drawing" section): own closed-form IK for the 5-DOF arm,
   draws `shapes/*.yaml` on a wall (default) or table sheet via MoveIt, group `arm_group`, frame `base_footprint`,
   tip link `arm_link5`. MoveIt `compute_cartesian_path` was dropped: 0 % reachable for y moves (5 DOF).
   Verified in the MoveIt sim only (2026-11-13, re-run 2026-12-09 with a size sweep, default size now 0.03 m on both planes); this
   paper-drawing path (`arm/arm_draw.py`) was never run on the real arm. The floor-dot drawing above is separate and does run on it.
   Gotcha: this VM's `moveit_msgs/_RobotTrajectory.py` is modified/broken (dpkg -V); Python `execute()`
   crashes, so arm_draw.py uses the `execute_trajectory` action.

## Worksheet context (course assignment)
- Map the lab with gmapping and save as `roboticsLabMap` (.yaml + .pgm) into ~/yahboomcar_ws/src/yahboomcar_nav/maps/.
  Robot side: `roslaunch yahboomcar_nav laser_bringup.launch`, then
  `roslaunch yahboomcar_nav yahboomcar_map.launch use_rviz:=false map_type:=gmapping`
  (Raspberry Pi 5 robots: run ~/run_docker.sh first, same container in every terminal).
  VM side: `roslaunch yahboomcar_nav view_map.launch`; teleop with `rosrun beginner_tutorials yahboomcar_keyboard.py`
  (move 0.14, turn 0.4). Save: `roscd yahboomcar_nav/maps/ && rosrun map_server map_saver -f roboticsLabMap`.
- Virtual arm: install `ros-noetic-trac-ik*`, then the MoveIt demo above.
- Yahboom docs: https://www.yahboom.net/study/ROSMASTER-X3-PLUS/8176 (mapping), /6029 (arm MoveIt).

## Rules
- Never run anything that moves the real robot or arm without asking the user first; sim only by default.
  (A permission the user gives in a session covers what they named, e.g. arm tests, not later base moves.)
- Gripper changes: only when asked, in steps of about 3 degrees; then redo the probe. Never `pkill -f`; find pids with `fuser`/`ps`.
- The user types passwords. Robot IP/username are not recorded here.
- Repo is public: never commit passwords, IPs, keys or personal data.
- The mapping has not been run yet. Paper drawing with the arm (`arm_draw.py`): sim only so far. Unit tests (base, arm, dot plan,
  dot CLI, ui; 127 pass locally) run in GitHub Actions on push.
