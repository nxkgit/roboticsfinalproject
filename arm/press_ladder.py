#!/usr/bin/env python3
# Press-depth ladder (ARM ONLY, the base never moves; needs the driver patch in scripts/yahboom_driver_patch.diff
# for the CurrentAngleFine service). Drops a row of dots at the probe spot, each pressed deeper than the last, 5 degrees
# apart (a negative YAW_STEP row goes to the robot's right). Look at the floor afterwards: the shallowest dot that
# marks tells you how far past the probed touch point `--press` has to go.
#   python3 arm/press_ladder.py -1,-2,-3,-4,-5,-6        depths in mm below the probed floor
# Measured 2026-12-12: 1 and 3 mm missed at the spot straight ahead, 6 mm still missed some dots, 9 mm marks but is
# too deep for the marker, so the default press is 7 mm. Re-run this if the marker, floor or arm changes.
# Ask the user first: it moves the real arm.
# Experiment (arm only, base does not move): a ladder of dots at increasing commanded depth. Each dot is dropped at the
# same spot but with the arm's base joint turned 5 degrees further left, so the dots do not overlap on the paper.
# Dot 1 = commanded -1 mm, dot 2 = -2 mm, ... The person looking at the paper reports which dots left a mark.
import math, os, sys, time
REPO = os.path.expanduser('~/finalroboticsproject_clone/roboticsfinalproject')
sys.path.insert(0, os.path.join(REPO, 'arm'))
import rospy
from yahboomcar_msgs.srv import RobotArmArray
import arm_geometry as ag
import marker_geometry as mg
import marker_dot as md

HOVER = 0.022
DEPTHS = [float(v) / 1000.0 for v in sys.argv[1].split(',')] if len(sys.argv) > 1 else [-0.001, -0.002, -0.003, -0.004, -0.005, -0.006]
DWELL = 1.5
YAW_STEP = 5.0
calib = md.load_calib()
po, x, el = calib['pen_offset'], calib['x'], calib['elevation']
a = md.parse_args(['dot', '--pen-offset', '%.5f' % po, '--hover', str(HOVER), '--descent-speed', '0.02', '--yes'])
arm = md.Arm(20.0, 0.02)
fine = rospy.ServiceProxy('CurrentAngleFine', RobotArmArray)
rospy.wait_for_service('CurrentAngleFine', timeout=5)


def read_fine():
    for _ in range(8):
        try:
            v = list(fine('').angles)
            if len(v) >= 6 and all(0 <= t <= 270 for t in v[:6]):
                return v
        except rospy.ServiceException:
            pass
        time.sleep(0.06)
    return None


def height(servo):
    t = ag.tip(mg.servo_to_q(servo[:5]), po)
    return t[0][2] if t else None


q_hover = md.go_hover(a, arm, po, (x, el), slack=0.006)
time.sleep(1.0)
grip = arm.cmd[5]


def pose(q, yaw):
    s = mg.q_to_servo(q)
    s[0] += yaw
    return s + [grip]


print('depth(mm)  yaw(deg)  settled tip height(mm)   gap vs commanded(mm)')
for k, z_end in enumerate(DEPTHS):
    yaw = k * YAW_STEP
    arm.send(pose(q_hover, yaw), 0.8)             # swing sideways in the air at hover
    time.sleep(1.4)
    qd = mg.vertical_path(x, 0.0, HOVER, z_end, po, q_hover, step=0.002, elevation=el)
    dt = 0.002 / 0.02
    for q in qd:                                   # same timing as drop_dot's fast descent
        arm.send(pose(q, yaw), dt * 1.5)
        time.sleep(dt)
    time.sleep(0.3)
    time.sleep(DWELL)
    r = read_fine()
    h = height(r) if r else None
    print('  %5.1f     %5.1f      %s' % (z_end * 1000, yaw, ('%7.2f                  %+5.2f' % (h * 1000, (h - z_end) * 1000)) if h is not None else 'read failed'))
    sys.stdout.flush()
    qu = mg.vertical_path(x, 0.0, z_end, HOVER, po, qd[-1], step=0.002, elevation=el)
    for q in qu:
        arm.send(pose(q, yaw), dt * 1.5)
        time.sleep(dt)
    time.sleep(0.6)
arm.send(pose(q_hover, 0.0), 1.0)
time.sleep(1.5)
print('done: %d dots, from straight ahead towards the robot\'s LEFT, 5 degrees (about 2 cm) apart, depth increasing' % len(DEPTHS))
