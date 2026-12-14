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
