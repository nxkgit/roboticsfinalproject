# Handoff for Claude Code (started in a Claude desktop session)

**Start with `NEXT_STEPS.md`** for the ordered to-do list for the VM session.

ROS 1 Noetic (Ubuntu 20.04 VM) project for the Yahboom ROSMASTER X3 Plus (CSIS-370 Robotics).
Read README.md first: it documents the shape-drawing package (base drives shapes, simulated with
`fake_odom_sim.py`; build/run steps, parameters and safety caps are there). Do not duplicate it here.

## Two separate things in this repo
1. **Base shape drawing** (existing, `src/`, `shapes/`, `launch/`): mecanum base follows shape YAMLs. Works in sim
   via `launch/draw_shape_sim.launch` (use `source sim_env.sh` for a local ROS master).
2. **Arm drawing** (`arm/`, see the README "Arm drawing" section): own closed-form IK for the 5-DOF arm,
   draws `shapes/*.yaml` on a wall (default) or table sheet via MoveIt, group `arm_group`, frame `base_footprint`,
   tip link `arm_link5`. MoveIt `compute_cartesian_path` was dropped: 0 % reachable for y moves (5 DOF).
   Verified in the MoveIt sim only (2026-11-13, re-run 2026-12-09 with a size sweep, default size now 0.03 m on both planes); never run on the real arm. Pen offset and sheet position
   are unmeasured.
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
- The user types passwords. Robot IP/username are not recorded here.
- Repo is public: never commit passwords, IPs, keys or personal data.
- The mapping has not been run yet. Arm drawing: sim only so far (unit tests run in GitHub Actions on push).
