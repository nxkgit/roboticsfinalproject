# Next steps (updated 2026-12-09)

Read `CLAUDE.md` and `README.md` first. This file is the ordered to-do list. Do not repeat their content.

## State of the repo
- `main` has the base shape drawing (sim-tested) and the arm drawing with its own closed-form IK
  (`arm/arm_geometry.py`, `arm/arm_draw.py`). PR #3's `compute_cartesian_path` version was replaced:
  in the sim every shape was 5-38 % reachable, at any size, because the arm has only 5 joints.
- Done in the VM on 2026-12-09: environment check, unit tests (base 20, arm 12), sim dry-run and
  execution of all 9 shapes on both planes, size sweep (results and the 0.03 m default are in the README).
  GitHub Actions runs both unit-test suites on push.
- **Nothing has touched the real robot yet.** On 2026-12-09 the VM could not reach it: only `enp0s3`
  (wired/NAT) exists in the VM, no Wi-Fi adapter shows up, and the robot master did not answer ping.
  Pass the USB Wi-Fi adapter through to the VM (VirtualBox: Devices -> USB) and check with `ip -br link`.

## Hard rules
- **Never move the real base or arm without asking the user first, every time.** Simulation is the default.
- Confirm `echo $ROS_MASTER_URI` before any publish. `source sim_env.sh` forces a local master.
  The user's shell defaults to the robot's master, so forgetting `sim_env.sh` sends commands to hardware.
- The user types passwords. Do not record robot IPs, usernames, SSH keys or Wi-Fi details anywhere. The repo is public.
- First real runs: `--size` at or below 0.03 m (the default), `--speed 0.01`, sheet removed.

## Steps
1. **Get the robot link working** (read-only): adapter visible in the VM, robot master answers `rostopic list`.
2. **Ask the user** before anything moves. They must be at the robot with a hand near the power switch.
3. **Real arm**: follow the README "Real arm checklist". Start with
   `python3 arm/arm_draw.py --dry-run line`, then `python3 arm/arm_draw.py --speed 0.01 --size 0.02 line`
   with the sheet removed. Only then square. Stop on any odd motion.
4. **Lab mapping worksheet** (needs the real robot): gmapping steps are in `CLAUDE.md`. Save the map as
   `roboticsLabMap`. Ask the user before teleoperating the base.
5. Optional VM fix: `sudo apt install --reinstall ros-noetic-moveit-msgs` (see README "Known VM issue").

## Report back
End each stage with a short summary: what ran, what failed, what you changed, and what you need from the user.
