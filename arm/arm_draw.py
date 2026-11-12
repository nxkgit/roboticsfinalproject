#!/usr/bin/env python3
# ---------------------------------------------------------
# Name:   Michael Leonhard
# Course: CSIS-370 Robotics, Dr. Liu
# Final Project - Arm Drawing
#
# arm_draw.py
# Draws the shapes in ../shapes/*.yaml with a pen held by the X3 Plus arm.
# Kinematics / planning live in arm_geometry.py (pure Python, unit tested);
# this node checks that model against MoveIt, checks every planned state for
# collisions, moves to the start with a normal MoveIt plan, then streams the
# drawing as one timed joint trajectory through MoveIt's execute().
#
# Simulation first (local master):
#   source sim_env.sh   # or any setup that gives ROS_MASTER_URI=http://localhost:11311
#   roslaunch arm_moveit_demo x3plus_moveit_demo.launch sim:=true
#   python3 arm/arm_draw.py --dry-run            # plan + check every shape, no motion
#   python3 arm/arm_draw.py square heart         # draw (sim)
#   python3 arm/arm_draw.py --scan               # reachable area for the current settings
# On a non-local master (the real arm) it asks you to type YES before moving.
# ---------------------------------------------------------
import argparse
import csv
import math
import os
import sys
import time

import actionlib
import rospy
import moveit_commander
from moveit_msgs.msg import ExecuteTrajectoryAction, ExecuteTrajectoryGoal, MoveItErrorCodes, RobotTrajectory
from moveit_msgs.srv import GetStateValidity, GetStateValidityRequest
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_geometry as ag  # noqa: E402

SHAPES_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'shapes')
MAX_SPEED = 0.05        # m/s pen-tip speed, hard cap
MAX_JOINT_SPEED = 0.5   # rad/s, hard cap
FK_TOL = 0.001          # m: our FK vs MoveIt's before we trust anything


def parse_args():
    p = argparse.ArgumentParser(description='Draw shapes with the X3 Plus arm (MoveIt).')
    p.add_argument('shapes', nargs='*', help='shape names in shapes/ or YAML paths (default: all)')
    p.add_argument('--plane', choices=ag.PLANES, default='wall',
                   help='wall: vertical sheet in front, pen horizontal (default); '
                        'table: horizontal sheet, pen pointing down')
    p.add_argument('--size', type=float, help='longest side of the drawing (m)')
    p.add_argument('--center', type=float, nargs=2, metavar=('A', 'B'),
                   help='drawing centre: wall = (y, z), table = (x, y), in base_footprint (m)')
    p.add_argument('--surface', type=float, help='wall: sheet x (m); table: sheet height z (m)')
    p.add_argument('--pen-offset', type=float, default=0.0,
                   help='how far the pen tip sticks out past arm_link5 along the gripper axis (m)')
    p.add_argument('--elevation', type=float,
                   help='pen angle above horizontal in degrees (default: wall 0, table -90)')
    p.add_argument('--lift', type=float, default=0.02, help='pen-up distance off the sheet (m)')
    p.add_argument('--speed', type=float, default=0.02, help='pen speed (m/s), capped at %.2f' % MAX_SPEED)
    p.add_argument('--joint-speed', type=float, default=0.3,
                   help='joint speed limit (rad/s), capped at %.1f' % MAX_JOINT_SPEED)
    p.add_argument('--step', type=float, default=0.002, help='path resolution (m)')
    p.add_argument('--group', default='arm_group')
    p.add_argument('--dry-run', action='store_true', help='plan and check only; never move')
    p.add_argument('--scan', action='store_true', help='print the reachable area and exit')
    p.add_argument('--out-dir', default=os.path.expanduser('~/shape_runs'),
                   help='where plots/CSVs go (dry run: plan only)')
    p.add_argument('--no-plot', action='store_true')
    a = p.parse_args(rospy.myargv(argv=sys.argv)[1:])
    d = ag.DEFAULTS[a.plane]
    a.size = d['size'] if a.size is None else a.size
    a.center = tuple(d['center']) if a.center is None else tuple(a.center)
    a.surface = d['surface'] if a.surface is None else a.surface
    a.elevation = ag.default_elevation(a.plane) if a.elevation is None else math.radians(a.elevation)
    a.speed = min(a.speed, MAX_SPEED)
    a.joint_speed = min(a.joint_speed, MAX_JOINT_SPEED)
    return a


def resolve_shapes(names):
    if not names:
        names = sorted(f[:-5] for f in os.listdir(SHAPES_DIR) if f.endswith('.yaml'))
    return [ag.sg.load_shape(n, SHAPES_DIR) for n in names]


def is_local_master():
    uri = os.environ.get('ROS_MASTER_URI', '')
    return any(h in uri for h in ('localhost', '127.0.0.1'))


def check_model(arm):
    """Refuse to run if arm_geometry's chain does not match the robot MoveIt has loaded."""
    names = arm.get_active_joints()
    if list(names) != ag.JOINT_NAMES:
        sys.exit('group joints %s != expected %s' % (names, ag.JOINT_NAMES))
    if arm.get_planning_frame().lstrip('/') != 'base_footprint':
        sys.exit('planning frame is %s, expected base_footprint' % arm.get_planning_frame())
    arm.set_end_effector_link('arm_link5')
    q = arm.get_current_joint_values()
    p = arm.get_current_pose().pose.position
    err = math.dist(ag.fk(q)[:3, 3], (p.x, p.y, p.z))
    if err > FK_TOL:
        sys.exit('arm_geometry FK disagrees with MoveIt by %.1f mm; URDF changed? Not drawing.' % (err * 1000))
    rospy.loginfo('kinematic model matches MoveIt (%.3f mm)', err * 1000)
    return q


class Validity(object):
    """MoveIt collision / bounds check of single joint states."""

    def __init__(self, group):
        rospy.wait_for_service('/check_state_validity', timeout=10)
        self.srv = rospy.ServiceProxy('/check_state_validity', GetStateValidity)
        self.group = group

    def check(self, joints):
        """None if all states are valid, else a reason string."""
        for i, q in enumerate(joints):
            rq = GetStateValidityRequest()
            rq.group_name = self.group
            rq.robot_state.joint_state.name = ag.JOINT_NAMES
            rq.robot_state.joint_state.position = list(q)
            r = self.srv(rq)
            if not r.valid:
                hit = ', '.join('%s-%s' % (c.contact_body_1, c.contact_body_2) for c in r.contacts[:2])
                return 'state %d/%d in collision or out of bounds (%s)' % (i + 1, len(joints), hit or 'no contact info')
        return None


class JointRecorder(object):
    """Records arm joint states while a trajectory runs, for the drawn-vs-planned check."""

    def __init__(self):
        self.samples, self.on = [], False
        rospy.Subscriber('/joint_states', JointState, self.cb, queue_size=200)

    def cb(self, msg):
        if not self.on:
            return
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in ag.JOINT_NAMES):
            self.samples.append((msg.header.stamp.to_sec() or time.time(), [pos[n] for n in ag.JOINT_NAMES]))


def build_trajectory(plan):
    traj = RobotTrajectory()
    traj.joint_trajectory.joint_names = ag.JOINT_NAMES
    for q, qd, t in zip(plan.joints, ag.velocities(plan.joints, plan.times), plan.times):
        pt = JointTrajectoryPoint()
        pt.positions, pt.velocities = list(q), qd
        pt.time_from_start = rospy.Duration.from_sec(t)
        traj.joint_trajectory.points.append(pt)
    return traj


class Executor(object):
    """Runs a RobotTrajectory on MoveIt's execute_trajectory action.

    Used instead of MoveGroupCommander.execute(): same server-side path, but we
    can cancel the goal on Ctrl-C / timeout, and it does not depend on
    moveit_msgs' standalone RobotTrajectory serializer (that file is damaged on
    this VM: `dpkg -V ros-noetic-moveit-msgs` flags it).
    """

    def __init__(self):
        self.client = actionlib.SimpleActionClient('execute_trajectory', ExecuteTrajectoryAction)
        if not self.client.wait_for_server(rospy.Duration(10)):
            sys.exit('execute_trajectory action server not found: is move_group running?')

    def run(self, traj, duration):
        self.client.send_goal(ExecuteTrajectoryGoal(trajectory=traj))
        try:
            if not self.client.wait_for_result(rospy.Duration(duration + 10.0)):
                self.client.cancel_goal()
                return 'timed out'
        except BaseException:
            self.client.cancel_goal()
            raise
        res = self.client.get_result()
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS:
            return 'MoveIt error code %s' % (res.error_code.val if res else 'none')
        return None


def drawn_metrics(plan, tips, a):
    """Compare traced pen-down points with the planned polyline in surface coords (cm)."""
    planned = [ag.base_to_surface(p, a.plane, a.center, a.surface)[:2]
               for p, down in zip(plan.points, plan.pen_down) if down]
    on_sheet = [ag.base_to_surface(p, a.plane, a.center, a.surface) for p in tips]
    traced = [(u, v) for u, v, h in on_sheet if abs(h) < 0.001]
    if len(traced) < 2:
        return None, planned, traced
    errs = ag.sg.cross_track_errors(traced, planned)
    gap = math.dist(traced[-1], planned[-1])
    return (max(errs) * 100, sum(errs) / len(errs) * 100, gap * 100), planned, traced


def save_outputs(name, plan, a, traced, tag):
    if a.no_plot:
        return
    os.makedirs(a.out_dir, exist_ok=True)
    base = os.path.join(a.out_dir, '%s_arm_%s_%s' % (time.strftime('%Y%m%d_%H%M%S'), a.plane, name))
    with open(base + '_plan.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'x', 'y', 'z', 'pen_down'] + ag.JOINT_NAMES)
        for t, p, d, q in zip(plan.times, plan.points, plan.pen_down, plan.joints):
            w.writerow(['%.3f' % t] + ['%.5f' % v for v in p] + [int(d)] + ['%.5f' % v for v in q])
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, ax = plt.subplots(figsize=(5, 5))
    seg, segs = [], []
    for p, d in zip(plan.points, plan.pen_down):
        if d:
            seg.append(ag.base_to_surface(p, a.plane, a.center, a.surface)[:2])
        elif seg:
            segs.append(seg)
            seg = []
    if seg:
        segs.append(seg)
    for s in segs:
        ax.plot([u * 100 for u, _ in s], [v * 100 for _, v in s], '-', color='tab:blue', lw=2, label='planned')
    if traced:
        ax.plot([u * 100 for u, _ in traced], [v * 100 for _, v in traced], '.', color='tab:orange',
                ms=3, label=tag)
    ax.set_aspect('equal')
    ax.set_xlabel('u, drawing right (cm)')
    ax.set_ylabel('v, drawing up (cm)')
    ax.set_title('%s on %s (%.1f cm)' % (name, a.plane, a.size * 100))
    h, l = ax.get_legend_handles_labels()
    ax.legend(dict(zip(l, h)).values(), dict(zip(l, h)).keys(), loc='best')
    fig.tight_layout()
    fig.savefig(base + '.png', dpi=120)
    plt.close(fig)
    rospy.loginfo('saved %s.png and _plan.csv', base)


def main():
    a = parse_args()
    if a.scan:
        side, c, n = ag.scan_workspace(a.plane, a.surface, a.pen_offset, a.elevation)
        what = 'x=%.3f m wall' % a.surface if a.plane == 'wall' else 'z=%.3f m table' % a.surface
        print('%s, pen elevation %.0f deg, pen offset %.3f m: %d reachable grid points'
              % (what, math.degrees(a.elevation), a.pen_offset, n))
        if c:
            print('largest square: %.3f m, centre %s (%s)' % (side, tuple(round(v, 3) for v in c),
                                                            '(y, z)' if a.plane == 'wall' else '(x, y)'))
        print('(IK + joint limits only; a draw or --dry-run also checks collisions)')
        return 0

    shapes = resolve_shapes(a.shapes)
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node('arm_draw', anonymous=True)
    arm = moveit_commander.MoveGroupCommander(a.group)
    arm.set_max_velocity_scaling_factor(0.2)
    arm.set_max_acceleration_scaling_factor(0.2)
    q_home = check_model(arm)
    validity = Validity(a.group)
    recorder = JointRecorder()
    executor = Executor()

    print('plane %s, surface %.3f m, centre %s, size %.3f m, pen offset %.3f m, elevation %.0f deg, '
          'speed %.3f m/s' % (a.plane, a.surface, a.center, a.size, a.pen_offset,
                              math.degrees(a.elevation), a.speed))
    plans = []
    for spec in shapes:
        pl = ag.plan_drawing(spec, a.plane, a.size, a.center, a.surface, a.lift, a.pen_offset,
                             a.elevation, a.step, a.speed, a.joint_speed, seed=ag.nominal_seed(a.plane))
        reason = pl.reason if not pl.ok else validity.check(pl.joints)
        name = spec['name']
        if reason:
            print('%-10s REFUSED: %s' % (name, reason))
            print('           try a smaller --size, another --center, or see --scan')
            continue
        extra = ', pen tilt up to %.1f deg' % math.degrees(pl.max_tilt) if a.plane == 'wall' else ''
        print('%-10s ok: %d points, %.1f s%s' % (name, len(pl.points), pl.times[-1], extra))
        plans.append((name, pl))
    if not plans:
        print('nothing to draw')
        return 1
    if a.dry_run:
        for name, pl in plans:
            save_outputs(name, pl, a, [], 'planned')
        print('dry run: no motion')
        return 0

    if not is_local_master():
        print('\nROS_MASTER_URI=%s is NOT local: this will move the REAL arm.' % os.environ.get('ROS_MASTER_URI'))
        print('Pen and sheet placed, area clear, someone on the power switch?')
        if input('Type YES to draw: ').strip() != 'YES':
            print('not confirmed, exiting')
            return 1

    status = 0
    try:
        for name, pl in plans:
            if rospy.is_shutdown():
                break
            # 1. normal MoveIt (collision-aware) move to the hover point above the start
            arm.set_joint_value_target(list(pl.joints[0]))
            if not arm.go(wait=True):
                print('%-10s could not reach the start hover pose, stopping' % name)
                status = 2
                break
            arm.stop()
            # 2. the drawing itself, as one timed joint trajectory
            traj = build_trajectory(pl)
            recorder.samples, recorder.on = [], True
            err = executor.run(traj, pl.times[-1])
            rospy.sleep(0.3)
            recorder.on = False
            arm.stop()
            if err:
                print('%-10s execution failed (%s), stopping' % (name, err))
                status = 2
                break
            tips = [ag.tip(q, a.pen_offset)[0] for _, q in recorder.samples]
            m, _, traced = drawn_metrics(pl, tips, a)
            if m:
                print('%-10s drawn: cross-track max %.2f / mean %.2f cm, end gap %.2f cm (%d samples)'
                      % (name, m[0], m[1], m[2], len(traced)))
            else:
                print('%-10s drawn (too few joint_state samples on the sheet to measure)' % name)
            save_outputs(name, pl, a, traced, 'traced (joint_states + FK)')
            rospy.sleep(0.5)
    except (KeyboardInterrupt, rospy.ROSInterruptException):
        status = 2
    finally:
        arm.stop()
    if status == 0 and not rospy.is_shutdown():
        arm.set_joint_value_target(q_home)          # back where we started
        arm.go(wait=True)
        arm.stop()
    print('done' if status == 0 else 'stopped')
    moveit_commander.roscpp_shutdown()
    return status


if __name__ == '__main__':
    sys.exit(main())
