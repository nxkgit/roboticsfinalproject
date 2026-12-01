# Next steps for the VM session (written 2026-12-01)

You are Claude Code running on the Ubuntu 20.04 VM with ROS 1 Noetic, which can reach the robot over the new
Wi-Fi adapter. Read `CLAUDE.md` and `README.md` first. This file is the ordered to-do list. Do not repeat their content.

## State of the repo
- `main` has the base shape-drawing package (sim-tested only) and the handoff notes.
- PR #3 (`arm-drawing`) adds `arm/arm_shapes.py`, `arm/test_arm_shapes.py` and a reworked `arm/arm_draw.py`.
  The shape math is unit tested on a Mac. **The MoveIt calls have never run.** Nothing in the repo has touched the real robot.
- Merge PR #3 only after step 3 passes. Branch rules: feature branch -> PR -> merge into `main`, one feature per branch.
  Delete merged branches. The user must approve each merge unless they say otherwise.

## Hard rules (the Wi-Fi link makes the real robot reachable, so these matter more now)
- **Never move the real base or arm without asking the user first, every time.** Simulation is the default.
- Confirm which ROS master you are talking to (`echo $ROS_MASTER_URI`) before any publish. `source sim_env.sh` forces
  a local master for simulation. A stale `ROS_MASTER_URI` pointing at the robot is how sim commands reach hardware.
- The user types passwords. Do not record robot IPs, usernames, SSH keys or Wi-Fi details anywhere. The repo is public.
- Keep arm speed/accel scaling at 0.2 and `--size` at or below 0.03 m for first real runs.

## Steps
1. **Environment check** (read-only): `rosversion -d`, `rospack find arm_moveit_demo`, `rospack find beginner_tutorials`.
   If `ros-noetic-trac-ik*` is missing, tell the user and ask before installing (needs sudo).
   Pull the repo into `~/catkin_ws/src/beginner_tutorials` or wherever it is checked out, then `git checkout arm-drawing`.
2. **Unit tests**: `cd arm && python3 -m unittest test_arm_shapes` and `python3 src/test_shape_geometry.py`. Both should pass.
3. **Arm in simulation** (the main task):
   1. `source sim_env.sh`, then `roslaunch arm_moveit_demo x3plus_moveit_demo.launch sim:=true`.
   2. `python3 arm/arm_draw.py --dry-run` should print 7 shapes.
   3. `python3 arm/arm_draw.py line`, then `square`, then the rest. Type YES at each prompt.
   4. Verify `rosrun moveit_commander moveit_commander_cmdline.py` or `rostopic echo /move_group/...` agrees that the group
      is really `arm_group`. Fix `GROUP` in `arm/arm_draw.py` if it differs.
   5. Check that the Cartesian reachable fraction is above 95% for each shape. If not, adjust the start pose or `--size`, and note it.
      The y-z plane assumption may be wrong for this arm: confirm the tip really traces a vertical shape in RViz.
   6. Fix whatever breaks (API changes, python3 vs python2 `moveit_commander`, pose frame issues), commit to `arm-drawing`, push,
      and report to the user.
4. **Ask the user before step 5.** Report sim results and get explicit permission.
5. **Real arm, only with permission and the user present at the robot**: bring up the robot's arm stack per the Yahboom MoveIt
   page, run `python3 arm/arm_draw.py --real --size 0.02 line` first. The user keeps a hand near the power switch. Only then try
   square. Stop on any odd motion.
6. **Lab mapping worksheet** (separate from drawing, also needs the real robot): gmapping steps are in `CLAUDE.md`. Save the map as
   `roboticsLabMap`. Ask the user before teleoperating the base.
7. **Housekeeping**: update `CLAUDE.md` "Nothing ... has been run yet" with what was actually run, and add a GitHub Actions workflow
   running the two unit-test commands from step 2 on push (no ROS needed).

## Report back
End each stage with a short summary: what ran, what failed, what you changed, and what you need from the user.
