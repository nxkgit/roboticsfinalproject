# Dot drawing: handoff for the next session (state as of 2026-12-12)

Read `CLAUDE.md` first (rules), then this file. The README sections "Dot drawing" and "Shape picker web UI" describe
the files; this document records what the code cannot tell you: the state, the measurements, the setup outside the repo,
and the mistakes already made.

## What works (verified on the real robot, run on the Jetson in the robot, local ROS master)
- Marker setup (grip + probe), the line shape, square, triangle, **star and smiley face** drawn from the web page, dots reach
  the floor. The user tested star and smiley on the real robot after the press depth was set to 7 mm and reported that
  they work (2026-12-12; no per-dot count was recorded).
- `--press` is 7 mm (between 6 mm, which still missed some dots, and 9 mm, which marks but is too deep for the marker).
  If dots go missing after a marker, floor or arm change, re-run `arm/press_ladder.py`.
- One earlier star run (while the press depth was still being changed and the user was aborting) stopped at dot 10/10 with
  `servo read-back failed 20 times in a row`. Later runs worked; the cause was never found.
- Unit tests: `cd arm && python3 -m unittest discover -p 'test_*.py'`, same in `src` and `ui` (127 tests, no ROS needed).

## Run it (one terminal)
```
bash scripts/run_ui.sh           # starts roscore + driver if needed, the page server, opens http://127.0.0.1:8000
```
`scripts/run_setup.sh [start|stop|<shape>]` is the terminal version (driver start/stop, marker setup, shape run).
These scripts expect to sit in `~` and the repo at `~/finalroboticsproject_clone/roboticsfinalproject`; they `source
~/ros_logs/env.sh`, which is `scripts/ros_env.sh` (copy it there). Logs go to `~/ros_logs/`: `ui_last.log` (last UI job),
`bringup.log`, `roscore.log`, `setup_last.log`, `shape_last.log`.

Page flow: **Re-run marker setup** (wizard) -> pick a shape, tick "floor is clear" -> **Draw**. STOP sends Ctrl-C.

## The setup (grip, probe) and why it is built this way
`arm/marker_dot.py all` = grip -> lift -> probe -> dot. Calibration is saved to `~/.marker_dot_calib.json`
(`grip`, `grip_read`, `grip_time`, `pen_offset`, `probe_time`, `x`, `elevation`).
- **Grip**: after "marker in place" the gripper closes straight to 125 (`--grip-start`), then you choose Close 10 deg
  (`--grip-step`), Close 5 deg, "held firmly" or reopen. The usual final value is 140-150.
- **Probe**: lowers the marker 4 mm (or 2 mm) per press until the user says it touches, then backs off 2 mm at a time
  asking "still touching?" so pushing past the touch cannot bias the measurement. Result = `pen_offset` (true marker
  length). The probe measures the floor at one spot (x about 0.244 m, marker 85 deg); shapes draw at that same spot
  (`calibrated_spot`), because the arm model is 1-2 mm off elsewhere.
- **Preflight** (`setup_problems` in `arm/marker_geometry.py`, `md.preflight`): grip and probe exist, are under 24 h old,
  and the live gripper reading is within 8 deg of `grip_read`. Every shape run and the page check it before anything moves.

## Measurements that explain past bugs (do not re-derive)
- **Dots missed the floor although the probe was perfect.** The probe finds the touch point; a dot pressed only 1 mm
  past it leaves no mark. Floor-mark ladder (`arm/press_ladder.py`, 2026-12-12): 1 mm and 3 mm past missed at the first
  spot, 6 mm still missed some, 9 mm marked but squashed the marker. Setup "worked" because the user pushes one more
  step after "touches". Default `--press` is now 7 mm in `arm/marker_dot.py` and `src/dot_shape.py`.
- The arm **cannot sense contact**: servo read-back shows no stall or jump when the marker meets the floor. Only the
  user's eyes (marks on the floor) say where the floor is. `CurrentAngle` returns whole degrees (about 4 mm of tip
  height); `CurrentAngleFine` (driver patch below) returns unrounded angles.
- **Servo sag**: after a move the arm rests about 2 deg low on joints 2 and 3, about 7 mm of tip height at hover. So the
  hover is 22 mm (15 mm failed the clearance check), and `check_clearance` allows moves out of a low parked pose.
- When pressed, the arm reads back 1-2 mm lower than commanded (commanded -3 mm below the probed floor reads about -4 mm in the model), so the model's floor is not a hard stop.
- First tests of a new press depth must use `--only 1` or a ladder, never a full shape.

## Outside the repo (set up on this Jetson; reinstall after a fresh image)
1. `scripts/yahboom_driver_patch.diff` patches `~/yahboomcar_ws/src/yahboomcar_bringup/scripts/Mcnamu_X3plus.py`:
   - the driver no longer resets the arm at start-up (the reset folds the arm and **opens the gripper**, dropping the
     marker); set `ARM_RESET_ON_START=1` for the old behaviour;
   - new service `/CurrentAngleFine` (used by `arm/press_ladder.py`, not by the drawing code).
   Apply: `cd ~/yahboomcar_ws/src/yahboomcar_bringup/scripts && cp Mcnamu_X3plus.py Mcnamu_X3plus.py.orig && patch -p1 < <repo>/scripts/yahboom_driver_patch.diff`,
   then restart the driver (`bash scripts/run_setup.sh stop; bash scripts/run_setup.sh start`).
2. Yahboom's stock app `rosmaster_main.py` holds `/dev/myserial`; with it running, the driver dies with `SerialException`.
   It was stopped by hand during testing and probably comes back after a reboot: stop it before starting the driver.
3. Driver start: `roscore` + `roslaunch yahboomcar_bringup bringup.launch`. Restarting the driver no longer moves the arm,
   so a gripped marker stays held.

## Rules the user gave in this project (keep following them)
- Moving the real base or arm needs the user's go-ahead. In the 2026-12-12 session the user explicitly allowed arm moves
  for the press tests; base moves (shapes) were run when they said so. When in doubt, ask.
- **Gripper: change it in small steps (about 3 deg) and only when asked.** Commanding 160 when 150 was holding the
  marker squeezed it and the marker came loose ("you nearly broke it"). Observed: with the marker held, command 150 read
  141-144 (the marker stops the fingers); after the over-squeeze, command 150 read 150, i.e. nothing was stopping the fingers. After touching the grip,
  invalidate the probe (delete `pen_offset`/`probe_time` from the calibration) and re-run the setup.
- Stop only processes you started. **Never `pkill -f <pattern>`** (it matched and killed the agent's own shell twice);
  find the pid with `fuser 8000/tcp` or `ps`.
- Never restart `ui/server.py` while a job is running (it kills the user's setup wizard). Check `/api/job` first.
- Repo is public: no passwords, IPs, keys or personal data.

## Pitfalls when changing code
- The page server recognises the setup's prompts by regex (`SETUP_PROMPTS` in `ui/server.py`). If you reword an `input()`
  prompt in `arm/marker_dot.py`, update the regex **and restart the server** (the script is re-read at every spawn, the
  server only at start). `ui/test_server.py::TestPromptsMatchTheScript` fails when they drift.
- The checked-out branch is what the UI and scripts run.
- Shapes: `move` and `dot` segments (multi-stroke) and `dot_size`, `dot_spacing`, `rotate_deg` keys are for the dot
  drawer only; see the README "Shape format".

## Suggested next steps
1. After any new marker setup, draw one shape and count missing dots; adjust `--press` by 1 mm if needed (square, triangle,
   star and smiley all worked at 7 mm on 2026-12-12).
2. Make the "still holding" check stronger: a held marker stalls the fingers 6-9 deg below the command (141-144 for 150) while fingers with nothing between them read
   the command; today the 8 deg tolerance around `grip_read` cannot tell them apart if `grip_read` was saved without the marker.
3. If `servo read-back failed 20 times in a row` comes back (seen once, star dot 10/10): wrist servo answering -1 under load?
4. Speed (user's target 30-60 s per shape): square about 90 s, smiley about 110 s, star about 90 s. Ideas not done:
   overlap arm and base moves, continuous-line drawing, fewer dots.
5. A press-depth control on the page, and an automatic one-dot test drop before a shape.
