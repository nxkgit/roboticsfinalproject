# Shape drawing for the Yahboom ROSMASTER X3 Plus (ROS 1 Noetic)

Drives the mecanum base along a predefined shape (square, rectangle, triangle,
circle, star, figure-8). The shape is scaled and centered so the whole path fits
inside a W × H m area after subtracting a safety margin and the robot footprint;
shapes that do not fit are **refused** with the numbers. The robot translates in
x/y and holds its start heading — corners are changes of direction, never turns
in place. The "drawing" is the recorded odometry path, shown in RViz and saved as
a PNG of planned vs. actual path plus a CSV.

## Files

| File | Purpose |
|---|---|
| `src/shape_geometry.py` | Pure Python (stdlib + yaml): load, densify, fit-check, plan, frames, controller math, metrics |
| `src/test_shape_geometry.py` | `unittest` tests for the above |
| `src/turtle_square_openloop.py` | Timed open-loop square (`_mode:=turn` for turtlesim, `_mode:=strafe` for mecanum) |
| `src/fake_odom_sim.py` | Simulator: integrates `/cmd_vel` into `nav_msgs/Odometry` on `/odom` |
| `src/shape_drawer.py` | Executor: plans the shape and follows it on odometry |
| `src/path_recorder.py` | Records `~actual_path`, writes CSV + PNG + metrics to `~/shape_runs` |
| `shapes/*.yaml` | Shape specs (normalized coordinates; only proportions matter) |
| `launch/draw_shape_sim.launch` | Simulation: fake_odom_sim + shape_drawer + path_recorder (+ RViz) |
| `launch/draw_shape.launch` | Real robot: shape_drawer + path_recorder (bringup runs on the robot) |
| `rviz/shapes.rviz` | Fixed frame `odom`; planned (blue) and actual (orange) paths |
| `sim_env.sh` | Points ROS at a **local** master for simulation |

Build: `cd ~/catkin_ws && catkin_make && chmod +x src/beginner_tutorials/src/*.py`
(added dependency: `nav_msgs`).

## Frames and fitting

Area frame A: origin at the area's lower-left corner, +x along W, +y along H.
The robot starts at (`start_x`, `start_y`) in A — default the area center —
facing +x. The robot center may use the **usable box**
`(m+r, m+r, W−m−r, H−m−r)`; with the defaults (W = H = 1.5, m = r = 0.15) that is
0.30–1.20 m on both axes (0.9 × 0.9 m).

The shape's bounding box (arc extremes included) is scaled uniformly and centered
in the usable box. `size:=0` uses the largest scale that fits; `size:=S` makes the
longest side S m. The plan is **refused** (exit code 1, no `/cmd_vel` publisher)
if the usable box is empty, `size` is larger than the box, the fitted shape is
smaller than 0.20 m, or the start is outside the usable box. A shape is never
shrunk silently.

## Shape format

```yaml
name: square
start: [0.0, 0.0]                  # first point; robot transits here from its start pose
segments:
  - {type: line, to: [1.0, 0.0]}
  - {type: arc, center: [0.5, 0.5], sweep_deg: -90}   # radius = |current point - center|; + = CCW
```
+x is the robot's forward direction at the start and +y its left. Every segment end
is a stop point; arcs are split into chords ≤ `max_chord` m (pass points).

For the **dot drawer** (`src/dot_shape.py`) a shape may have several strokes, and a few optional keys:

```yaml
dot_size: 0.36        # default --size for this shape (m); else 0.30
dot_spacing: 0.12     # default --spacing (m); else 0.10
rotate_deg: -90       # turn the shape about its start point; -90 puts the shape's "up" (+y) ahead of the robot
segments:
  - {type: move, to: [0.35, 0.30]}   # travel to a point without drawing; the next segments start a new stroke there
  - {type: dot}                      # drop one dot at the current point (an eye)
```
`shapes/smiley.yaml` uses all of these (face ring, two eyes, smile). The older continuous-line drawer treats `move`
as a plain line and ignores `dot`, so only use them in shapes meant for the dot drawer.

## shape_drawer parameters

| Param | Default | Meaning |
|---|---|---|
| `~shape` | `square` | name in `shapes/` or a path to a YAML file |
| `~shapes_dir` | package `shapes/` | |
| `~area_w`, `~area_h` | 1.5, 1.5 | area size (m) |
| `~margin` | 0.15 | safety margin inside the area (m) |
| `~footprint_r` | 0.15 | robot radius: half the chassis diagonal (m) — **measure it** |
| `~size` | 0.0 | 0 = largest fit, else longest side in m |
| `~start_x`, `~start_y` | area center | robot start in the area frame (m) |
| `~max_chord` | 0.05 | max arc chord (m) |
| `~speed` | 0.2 | m/s; hard-capped at **0.30** in code |
| `~turn` | 1.0 | rad/s; hard-capped at **1.0** in code |
| `~min_speed` | 0.03 | deadband floor while outside tolerance (m/s) |
| `~kp`, `~kyaw` | 1.5, 2.0 | position / heading P gains |
| `~stop_tol`, `~pass_tol` | 0.02, 0.04 | waypoint tolerances (m) for stop / pass points |
| `~rate` | 20 | control rate (Hz) |
| `~odom_timeout` | 0.5 | abort if odometry is older than this (s) |
| `~odom_topic` | `/odom` | **verify on the robot** |
| `~cmd_vel_topic` | `/cmd_vel` | |
| `~dry_run` | false | print the plan, exit 0, never create a `/cmd_vel` publisher |
| `~require_confirm` | true | on a non-local master, type `YES` before moving |
| `~wait_for_recorder` | 3.0 | wait up to this long (s) for path_recorder before moving |

Topics: `~planned_path` (`nav_msgs/Path`, latched, odom frame), `~status`
(`std_msgs/String`: `running k/N`, `done`, `aborted: <reason>`).

Aborts (zero Twist, status, exit code 2): stale odometry, pose outside the area
minus `footprint_r` (geofence), a waypoint taking longer than `3·dist/speed + 5` s,
rospy shutdown / Ctrl-C. A zero Twist is also published 3× in `finally`.

`fake_odom_sim` params: `~rate` 50, `~linear_scale` 1.0, `~angular_scale` 1.0,
`~noise_std` 0.0 (m per step while moving), `~cmd_timeout` 0.5, `~x0 ~y0 ~yaw0` 0.
`path_recorder` params: `~odom_topic` `/odom`, `~out_dir` `~/shape_runs`, `~max_poses` 5000.

## Simulation (local master only)

Every command starts with `source ~/catkin_ws/src/beginner_tutorials/sim_env.sh &&`
— your normal shell points at the robot. Check it echoes
`ROS_MASTER_URI=http://localhost:11311`.

```bash
# unit tests
cd ~/catkin_ws/src/beginner_tutorials/src && python3 -m unittest -v test_shape_geometry
# plan only
source ~/catkin_ws/src/beginner_tutorials/sim_env.sh && roslaunch beginner_tutorials draw_shape_sim.launch shape:=star dry_run:=true
# run (add rviz:=true to watch)
source ~/catkin_ws/src/beginner_tutorials/sim_env.sh && roslaunch beginner_tutorials draw_shape_sim.launch shape:=figure8
# wheel-calibration error + noise: feedback still closes the shape
source ~/catkin_ws/src/beginner_tutorials/sim_env.sh && roslaunch beginner_tutorials draw_shape_sim.launch shape:=square linear_scale:=1.05 noise_std:=0.002
# turtlesim open-loop square (three terminals, each starting with the sim_env.sh source)
source ~/catkin_ws/src/beginner_tutorials/sim_env.sh && roscore
source ~/catkin_ws/src/beginner_tutorials/sim_env.sh && rosrun turtlesim turtlesim_node
source ~/catkin_ws/src/beginner_tutorials/sim_env.sh && rosrun beginner_tutorials turtle_square_openloop.py _mode:=turn
```
Results land in `~/shape_runs/<YYYYmmdd_HHMMSS>_<shape>.{csv,png}`.

Note: closure and corner error are bounded by `stop_tol` (2 cm default): the robot
counts a corner as reached within 2 cm and heads for the next one. Use
`_stop_tol:=0.01` for tighter corners (slower settling).

## Verified simulation results (fake_odom_sim, defaults, 2026-11-04)

| Shape | Status | Time (s) | Closure (cm) | Cross-track max / mean (cm) |
|---|---|---|---|---|
| square | done | 25.6 | 1.85 | 1.89 / 0.74 |
| rectangle | done | 20.5 | 1.97 | 1.81 / 0.60 |
| triangle | done | 20.0 | 1.88 | 1.58 / 0.60 |
| circle | done | 33.5 | 1.96 | 2.48 / 0.42 |
| star | done | 29.0 | 1.93 | 1.77 / 0.51 |
| figure8 | done | 30.7 | 1.83 | 0.82 / 0.65 |
| square, `linear_scale:=1.05 noise_std:=0.002` | done | 24.5 | 1.92 | 3.41 / 0.85 |

Also verified: dry run and `size:=1.0` refusal create no `/cmd_vel` publisher
(polled the master every 20 ms); refusal exits 1; Ctrl-C, odometry loss and a
geofence breach abort with exit 2 and a zero Twist; the `YES` gate works through
`roslaunch` stdin. These are **odometry-frame** numbers from a simulator whose
odometry is perfect; they say nothing about accuracy on the real floor.

## Real-robot checklist (do these in order; stop at any failure)

The drawer never moves the real robot without you typing `YES` in its terminal.
Keep one person on **Ctrl-C** and one on the robot's **power switch** for every
moving step.

1. **Link check.** Robot powered, `roslaunch yahboomcar_bringup bringup.launch`
   running on it. Open a **normal terminal (do NOT source `sim_env.sh`)** and repeat
   the `~/robot_teleop.sh` checks by hand:
   ```bash
   echo $ROS_MASTER_URI $ROS_IP          # http://192.168.2.113:11311 and a 192.168.2.x address
                                          # 10.0.2.x = VirtualBox NAT -> switch Adapter 1 to Bridged, reboot
   ping -c 1 -W 2 192.168.2.113
   timeout 3 bash -c "</dev/tcp/192.168.2.113/11311" && echo master up
   rostopic info /cmd_vel                 # Subscribers: must list the robot's base driver
   ```
2. **Resolve the unknowns** (read-only commands):
   - Odometry topic/type:
     `rostopic list | grep -i odom`, then `rostopic info <topic>`, then
     `rostopic echo -n 1 <topic>`. Expect `/odom` or `/odom_raw`, type
     `nav_msgs/Odometry`. Pass it as `odom_topic:=<topic>`. If the type is not
     `nav_msgs/Odometry`, stop — the drawer needs that type.
   - Heading: `rostopic list | grep -i imu`. With `rostopic echo <odom topic>/pose/pose/orientation`
     running, rotate the robot ~90° by hand; yaw = `atan2(2(w·z + x·y), 1 − 2(y² + z²))`
     should change by ~1.57 rad and come back. If it does not, heading hold
     cannot work — stop.
   - Velocity limits and dead-reckoning accuracy on your floor: unknown until
     steps 5–7; keep `speed:=0.1`.
3. **Footprint.** Tape-measure the chassis including wheels and any arm overhang
   (park the arm). `footprint_r` = half the diagonal of that rectangle. Cross-check
   against the URDF (read only, do not edit):
   `find ~/yahboomcar_ws -iname "*x3*urdf*"`. Pass `footprint_r:=<value>`.
4. **Dry run** (no `/cmd_vel` publisher is created):
   `roslaunch beginner_tutorials draw_shape.launch shape:=square dry_run:=true odom_topic:=<topic> footprint_r:=<r>`
   Check the usable box, scale and waypoint table make sense for your area.
5. **Wheels off the ground.** Put the robot on a stand so no wheel touches.
   `roslaunch beginner_tutorials draw_shape.launch shape:=square speed:=0.1 odom_topic:=<topic> footprint_r:=<r>`
   Read the plan, type `YES`. Wheels should spin in the expected pattern (forward /
   strafe) and stop at the end; Ctrl-C must stop them immediately. Note: odometry
   still integrates while lifted, so a geofence/timeout abort here is acceptable.
6. **On the floor.** Tape out the W × H area and mark the start pose (center,
   facing +x = along W). Clear the area.
   `roslaunch beginner_tutorials draw_shape.launch shape:=square size:=0.5 speed:=0.1 odom_topic:=<topic> footprint_r:=<r> area_w:=<W> area_h:=<H>`
   Type `YES` only when the Ctrl-C and power-switch people are ready.
7. **Measure.** Tape-measure the closure error (start mark to final position)
   and compare it with the closure error in the log / the PNG in `~/shape_runs`.
   The PNG shows *odometry*, so a gap between PNG and tape is dead-reckoning error.

---

# Arm drawing (MoveIt, `arm/`)

The X3 Plus arm holds a pen and draws the same `shapes/*.yaml` on a small sheet.

| File | Purpose |
|---|---|
| `arm/arm_geometry.py` | Pure Python (numpy, no ROS): arm FK, closed-form IK, shape → pen-tip path with pen up/down, timing, workspace scan |
| `arm/test_arm_geometry.py` | `unittest` tests (`cd arm && python3 -m unittest -v test_arm_geometry`) |
| `arm/arm_draw.py` | Node: checks the model against MoveIt, collision-checks every state, moves to the start, draws |

**Why not `compute_cartesian_path`.** The arm has 5 joints. A Cartesian path holds the full
6-D pen pose, and in the sim every sideways (y) move came back 0 % reachable, from every
start pose tried. The old script also started from the default "up" pose, which is singular,
so every shape would have been skipped. `arm_geometry` solves its own IK instead. Joint 1
yaws the arm plane. Joints 2–4 place the tip, and their sum fixes the pen angle. Joint 5
only rolls the pen about its own axis, so it stays fixed. At start-up `arm_draw.py` checks
this model against MoveIt's FK (refuses if they differ by more than 1 mm). It also runs every
planned state through `/check_state_validity`. Moving to the start uses a normal MoveIt plan.
The drawing is one timed joint trajectory sent to MoveIt's `execute_trajectory` action.

**Surfaces** (`base_footprint` frame: +x forward, +y left, +z up, origin on the floor
under the robot centre; u/v are "right/up" as seen standing behind the robot):

| `--plane` | Sheet | Pen | Default | Largest square (pen offset 0) |
|---|---|---|---|---|
| `wall` (default) | vertical, at x = `--surface` (0.42 m) | horizontal, lifts toward the robot | centre y 0, z 0.23; size 3 cm | ~10 cm |
| `table` | horizontal, at z = `--surface` (0.04 m) | straight down, lifts up | centre x 0.24, y −0.02; size 3 cm | ~4 cm |

In wall mode the pen yaws with joint 1; a 5-DOF arm cannot keep it square to the wall.
The tilt is printed (≤ 3° at the defaults, about 0.9° per cm of size). Pen-down table drawing is limited by the
8 cm upper-arm links.

**Pen offset.** The pen tip is assumed to be at the `arm_link5` origin (about at the
fingertips). Measure how far your pen sticks out past that and pass `--pen-offset`.
Then re-run `--scan`, because the reachable area moves.

## Simulation (local master only)

```bash
source ~/catkin_ws/src/beginner_tutorials/sim_env.sh   # must echo ROS_MASTER_URI=http://localhost:11311
roslaunch arm_moveit_demo x3plus_moveit_demo.launch sim:=true      # needs ~/yahboomcar_ws sourced
# second terminal, same source:
python3 arm/arm_draw.py --scan                       # reachable area for these settings
python3 arm/arm_draw.py --dry-run                    # plan + collision-check all shapes, PNG/CSV of the plan
python3 arm/arm_draw.py square heart                 # draw in the sim (RViz shows it)
python3 arm/arm_draw.py star --plane table --size 0.03
```
Options: `--size --center A B --surface --pen-offset --elevation DEG --lift --speed`
(pen m/s, default 0.02, capped at 0.05), `--joint-speed` (default 0.3 rad/s, capped at 0.5),
`--out-dir` (default `~/shape_runs`), `--no-plot`. A shape that does not fit is
**refused** with the first failing point and its reason, never shrunk.
After each draw, the joints recorded from `/joint_states` are pushed through FK and compared with the plan.
The result is printed as cross-track max/mean and end gap, and saved as
`~/shape_runs/<time>_arm_<plane>_<shape>.png` + `_plan.csv`.

### Verified in sim (2026-11-13, fake controllers, defaults)
- FK equals MoveIt's to 0.000 mm on random poses; IK round-trips 5000/5000 random poses.
- `--dry-run`: all 9 shapes plan and pass the collision check in both planes.
- Drew square, circle, star and heart (wall) and star and zigzag (table). Traced vs planned
  was ≤ 0.05 cm. That only shows the trajectory is followed: the fake controller is perfect.
- `--size 0.2` is refused (`out of reach`).

### Size sweep (2026-12-09, sim, `--dry-run` with collision checks, all 9 shapes)
`--scan` (IK + joint limits only): largest square ~0.105 m on the wall, ~0.040 m on the table.

| `--size` (m) | 0.01 | 0.02 | 0.03 | 0.04 | 0.05 | 0.06 | 0.08 | 0.10 |
|---|---|---|---|---|---|---|---|---|
| wall: shapes ok | 9/9 | 9/9 | 9/9 | 9/9 | 9/9 | 9/9 | 9/9 | 9/9 |
| wall: max pen tilt | 0.9° | 1.9° | 2.8° | 3.8° | 4.7° | 5.7° | 7.6° | 9.4° |
| wall: square time | 5.4 s | 7.4 s | 9.4 s | 11.4 s | 13.5 s | 15.5 s | 19.7 s | 24.0 s |
| table: shapes ok | 9/9 | 9/9 | 9/9 | 9/9 | 3/9 | 3/9 | 2/9 | 2/9 |
| table: square time | 5.0 s | 7.6 s | 10.4 s | 13.7 s | refused | refused | refused | refused |

Table refusals at ≥ 0.05 m are joint limits / out of reach (only line, zigzag and rectangle
survive). Wall 0.10 m, wall 0.03 m, table 0.04 m and table 0.03 m were also executed in the sim:
every shape drew with traced-vs-planned ≤ 0.06 cm (fake controller, so this only checks execution).
**Choice:** default 0.03 m on both planes. It matches the ≤ 0.03 m rule for first real runs, keeps
pen tilt under 3° on the wall and leaves 25 % margin below the 0.04 m table limit (the real
pen offset and sheet position are unmeasured, so the real reachable area will shift).
Once the real wall run works, 0.05–0.06 m is safe to try (tilt < 6°); go above 0.08 m only after a `--scan`
with the measured pen offset.

### Known VM issue
`/opt/ros/noetic/lib/python3/dist-packages/moveit_msgs/msg/_RobotTrajectory.py` on this
VM has been modified (`dpkg -V ros-noetic-moveit-msgs` flags it), so any Python
`MoveGroupCommander.execute(plan)` crashes with `'RobotTrajectory' object is not subscriptable`.
That includes Yahboom's `04_cartesian.py`. `arm_draw.py` avoids it, but to fix it for everything:
`sudo apt install --reinstall ros-noetic-moveit-msgs`.

## Real arm checklist (not done yet)
1. Sim results above first. Normal terminal (no `sim_env.sh`), robot bringup running, then
   `roslaunch arm_moveit_demo x3plus_moveit_demo.launch sim:=false` (runs `SimulationToMachine.py`,
   which forwards the planned joints to the arm).
2. Mount the pen and measure `--pen-offset`. Fix the sheet at the planned `--surface` distance,
   then `--scan` and `--dry-run` with those numbers.
3. First draw with the sheet **removed** (pen in the air) and `--speed 0.01`. `arm_draw.py` asks
   for `YES` on a non-local master. Keep one hand on the power switch.
4. Then with the sheet, starting with `--surface` 2–3 mm short of the paper (wall: smaller x)
   and stepping in until the pen marks. A servo arm has no force control, so pressing past
   the paper strains the servos.

## Dot drawing: marker dots on the floor (arm + base)

The 5-DOF arm only reaches a thin band of floor (about 0.26-0.30 m ahead of the base with the marker
pointing down), so a shape is drawn by **stopping the base and dropping one dot at that fixed spot, then
moving on**. Corners are in-place turns (a square turns 90 degrees three times).

| File | Purpose |
|---|---|
| `arm/marker_dot.py` | Arm stages: `grip`, `lift`, `probe`, `dot`, `all`. Talks to the driver (`TargetAngle`, `CurrentAngle`), 2 degree steps, servo read-back after every move |
| `arm/marker_geometry.py` | Pure planning: floor reach band, vertical lowering, clearance check |
| `src/dot_plan.py` | Pure planning: dots along a `shapes/*.yaml` shape and the robot pose for each |
| `src/dot_shape.py` | Runs it: drive, stop, drop a dot, repeat (`--dry-run`, `--no-arm`, `--only N`) |
| `arm/press_ladder.py` | Arm-only test: a row of dots pressed deeper and deeper, to find how far past the touch point `--press` must go |
| `scripts/` | `run_ui.sh`, `run_setup.sh`, `ros_env.sh` (copy to `~`, see the handoff) and `yahboom_driver_patch.diff` (driver changes made outside the repo) |
| `docs/DOT_DRAWING_HANDOFF.md` | State, measurements, setup outside the repo, pitfalls and next steps for the dot drawing work |

Order of a real run (the real master is local on the robot; type `YES` at each prompt):

1. `python3 arm/marker_dot.py all --pen-offset 0.09 --hover 0.04` : grip the marker, measure its real offset
   (you say when it touches the floor), leave one dot. Saves `~/.marker_dot_calib.json` (grip + offset).
   Redo this when the marker changes or is re-seated; otherwise skip it.
2. `python3 src/dot_shape.py square --dry-run` : prints the dots, the robot poses and the floor area needed. Nothing moves.
3. `python3 src/dot_shape.py square --no-arm --only 5` : drives the base along the first side only, no marker.
4. `python3 src/dot_shape.py square` : the full square (default 0.40 m side, a dot every 0.10 m, 16 dots).

Simulate the base on a separate master so nothing reaches the real base:
`roscore -p 11312 & export ROS_MASTER_URI=http://localhost:11312; python3 src/fake_odom_sim.py &`
then `python3 src/dot_shape.py square --no-arm --yes`.

Safety: base capped at 0.15 m/s and 0.6 rad/s, odometry watchdog, per-move timeout, zero Twist on every exit,
`YES` prompt. Never run the base without checking the floor area printed by the dry run. The base pose comes
from odometry, so dot positions drift with it; closure error of the square is the measure of that.

## Shape picker web UI (square, triangle, smiley face, star)

`bash ~/run_ui.sh` makes sure the robot driver is up, starts `ui/server.py` and opens `http://127.0.0.1:8000`.
Pick a shape, tick "floor is clear / hand near the power switch", press Draw; progress shows as dot n of N and
a big STOP sends Ctrl-C to the script (the base stops). The page needs the marker setup done first (it shows
the reasons if not): `bash ~/run_setup.sh` once, valid for 24 h while the gripper still holds the marker.

| File | Purpose |
|---|---|
| `ui/server.py` | Standard-library HTTP server; runs `src/dot_shape.py <shape> --yes` as one subprocess at a time |
| `ui/index.html` | The page (no outside resources, works offline) |
| `arm/setup_status.py` | Read-only arm check (same as the preflight) printed as JSON for the page |

The tick box replaces the `YES` prompt (the UI passes `--yes`); all other `dot_shape.py` safety checks still run.
The server listens on 127.0.0.1 only, accepts JSON POSTs from its own origin only, and draws only the shapes listed
in `SHAPES` in `ui/server.py` (add a shape there and an icon in `index.html`). All four shapes were drawn on the real robot (2026-12-12). Sizes: square and triangle 0.30 m,
smiley and star 0.36 m; the floor each needs is shown on its card (about 0.9 x 0.9 m for smiley and star).

The page also has a **Re-run marker setup** button: a step-by-step panel (move to hand-over pose, put the marker in,
close the gripper 10 degrees per press, lower the marker 4 mm per press and say when it touches). After a touch the
probe backs off 2 mm and asks once more, so the measured length is as exact as with 2 mm steps. The buttons answer the
same prompts as `arm/marker_dot.py all`; the page may only send the answers listed in `SETUP_KEYS` in `ui/server.py`.
Use `--grip-step` / `--probe-step 2` on `marker_dot.py` for finer steps.
