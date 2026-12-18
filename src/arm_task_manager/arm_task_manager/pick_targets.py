# Geometry for a top-down pick and place with the sorting arm.
# Frame 'world' is the arm base frame, with the table top at z = 0.
import math

BALL_RADIUS = 0.02
# The TCP sits 1 cm inside the fingertips, so a TCP at the ball center leaves
# the fingertips 1 cm above the table.
FINGERTIP_BELOW_TCP = 0.01
GRASP_Z = BALL_RADIUS
# Height of the pre-grasp and lift points above the grasp point.
APPROACH_HEIGHT = 0.10
BOX_WALL_HEIGHT = 0.08
# Gap between the bottom of the held ball and the top of the box walls.
RELEASE_CLEARANCE = 0.05
# Horizontal reach of the TCP from the arm axis for a top-down grasp.
MIN_REACH = 0.20
MAX_REACH = 0.45


def down_orientation(x, y):
    # Gripper pointing straight down, turned to face the target like the arm does.
    # This is a rotation of 180 degrees about y, then a turn about z by the target's
    # azimuth atan2(y, x), as (x, y, z, w). joint1 then does the turning alone and
    # the wrist rolls (joint4, joint6) stay near 0. A fixed orientation would force
    # the wrist to spin by up to 180 degrees.
    half = math.atan2(y, x) / 2.0
    return (-math.sin(half), math.cos(half), 0.0, 0.0)


def in_reach(x, y):
    return MIN_REACH <= math.hypot(x, y) <= MAX_REACH


def pick_waypoints(ball_x, ball_y):
    above = (ball_x, ball_y, GRASP_Z + APPROACH_HEIGHT)
    grasp = (ball_x, ball_y, GRASP_Z)
    return above, grasp


def place_waypoint(box_x, box_y):
    return (box_x, box_y, BOX_WALL_HEIGHT + RELEASE_CLEARANCE + BALL_RADIUS)


# Arm geometry from sorting_arm.urdf.xacro (m). Every offset is along the
# previous link's z axis; joint2, joint3 and joint5 turn about y, the others about z.
SHOULDER_HEIGHT = 0.11 + 0.10   # base -> joint1 -> joint2
UPPER_ARM = 0.15                # joint2 -> joint3
FOREARM = 0.17 + 0.16           # joint3 -> joint4 -> joint5
WRIST_TO_TCP = 0.07 + 0.02 + 0.09   # joint5 -> joint6 -> gripper_base -> tcp
JOINT_LIMITS = [(-math.pi, math.pi), (-1.9, 1.9), (-2.4, 2.4),
                (-math.pi, math.pi), (-2.0, 2.0), (-math.pi, math.pi)]


def arm_joints(x, y, z):
    # Joint angles that put the TCP at (x, y, z) with the gripper pointing down,
    # facing the target: joint1 turns toward it, the elbow stays up, and the wrist
    # rolls (joint4, joint6) stay at 0. Returns None if out of reach or limits.
    # Going to these angles avoids the other solutions an IK solver may pick from
    # the current pose (arm bent backward, wrist turned half a turn).
    reach = math.hypot(x, y)
    dz = z + WRIST_TO_TCP - SHOULDER_HEIGHT
    distance = math.hypot(reach, dz)
    cos_elbow = (distance ** 2 - UPPER_ARM ** 2 - FOREARM ** 2) / (2 * UPPER_ARM * FOREARM)
    if abs(cos_elbow) > 1.0:
        return None
    j3 = math.acos(cos_elbow)
    j2 = math.atan2(reach, dz) - math.atan2(
        FOREARM * math.sin(j3), UPPER_ARM + FOREARM * math.cos(j3))
    j5 = math.pi - j2 - j3
    joints = [math.atan2(y, x), j2, j3, 0.0, j5, 0.0]
    for value, (low, high) in zip(joints, JOINT_LIMITS):
        if not low <= value <= high:
            return None
    return joints
