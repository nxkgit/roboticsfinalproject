#!/usr/bin/env python3
# Draws preset shapes with the X3 Plus arm tip in a vertical (y-z) plane using MoveIt.
# Run AFTER: roslaunch arm_moveit_demo x3plus_moveit_demo.launch sim:=true
#
# Usage:
#   python3 arm_draw.py --dry-run [shape ...]   # no ROS needed: print waypoint counts and extents
#   python3 arm_draw.py [--size 0.03] [shape ...]  # plan, then ask for YES before each execution
#   add --real to allow a run when the sim demo is not what is running (asks for an extra YES)
# Shapes: circle square triangle star heart line zigzag
import argparse
import copy
import sys

import arm_shapes as sh

GROUP = "arm_group"  # group name from the Yahboom MoveIt page
MAX_SIZE = 0.06      # hard cap on --size (metres)


def parse_args(argv):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("shapes", nargs="*", help="shapes to draw (default: all)")
    p.add_argument("--size", type=float, default=sh.S, help="shape size in metres (default %(default)s)")
    p.add_argument("--dry-run", action="store_true", help="only print shape info; do not import ROS")
    p.add_argument("--real", action="store_true", help="allow driving the real arm (extra confirmation)")
    args = p.parse_args(argv)
    bad = [s for s in args.shapes if s not in sh.SHAPES]
    if bad:
        p.error("unknown shape(s): %s (choose from %s)" % (", ".join(bad), " ".join(sh.SHAPES)))
    if not 0 < args.size <= MAX_SIZE:
        p.error("--size must be in (0, %.2f] m" % MAX_SIZE)
    args.shapes = args.shapes or list(sh.SHAPES)
    return args


def dry_run(args):
    for name in args.shapes:
        pts = sh.SHAPES[name](args.size)
        lo_y, hi_y, lo_z, hi_z = sh.extent(pts)
        print("%-9s %3d waypoints  y[%+.3f, %+.3f] z[%+.3f, %+.3f] m" % (name, len(pts), lo_y, hi_y, lo_z, hi_z))


def confirm(prompt):
    return input(prompt + " Type YES to continue: ").strip() == "YES"


def draw(arm, rospy, name, start, size):
    waypoints = []
    for dy, dz in sh.SHAPES[name](size):
        p = copy.deepcopy(start)
        p.position.y = start.position.y + dy
        p.position.z = start.position.z + dz
        waypoints.append(p)
    plan, fraction = arm.compute_cartesian_path(waypoints, 0.005, 0.0)
    print("%-9s reachable: %3.0f%%" % (name, fraction * 100))
    if fraction <= 0.95:
        print("  skipped: not enough of it is reachable. Try a smaller --size or a different start pose.")
        return
    if not confirm("  Execute %s?" % name):
        print("  skipped by user")
        return
    arm.execute(plan, wait=True)
    rospy.sleep(1.0)


def main(argv):
    args = parse_args(argv)
    if args.dry_run:
        dry_run(args)
        return 0

    import rospy, moveit_commander  # imported late so --dry-run and the tests work without ROS
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("arm_draw")
    robot = moveit_commander.RobotCommander()
    if GROUP not in robot.get_group_names():
        print("MoveIt group %r not found. Available: %s" % (GROUP, ", ".join(robot.get_group_names())))
        return 1
    if args.real and not confirm("This will move the REAL arm."):
        return 1
    arm = moveit_commander.MoveGroupCommander(GROUP)
    arm.set_max_velocity_scaling_factor(0.2)       # slow and safe
    arm.set_max_acceleration_scaling_factor(0.2)

    start = arm.get_current_pose().pose            # every shape starts/ends here
    for n in args.shapes:
        draw(arm, rospy, n, start, args.size)
    print("done")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
