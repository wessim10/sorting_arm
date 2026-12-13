"""Small geometry helpers for the task manager (no ROS dependencies)."""

import math


def top_down_quaternion(yaw):
    """
    Return (x, y, z, w) for a tool pointing straight down, turned by yaw.

    The tool z axis points down (rotation of pi about x), then the result is
    rotated by yaw about the world z axis: q = Rz(yaw) * Rx(pi).
    """
    half = yaw / 2.0
    return (math.cos(half), math.sin(half), 0.0, 0.0)


def approach_yaw(x, y):
    """Yaw that lines the gripper up with the line from the arm base to (x, y)."""
    if abs(x) < 1e-9 and abs(y) < 1e-9:
        return 0.0
    return math.atan2(y, x)


def planar_distance(a, b):
    """Distance between two points in the table plane (x, y only)."""
    return math.hypot(a[0] - b[0], a[1] - b[1])


def inside_box(point, box_center, half_size, margin=0.0):
    """Return True when point (x, y) lies over a box footprint plus margin."""
    limit = half_size + margin
    return (abs(point[0] - box_center[0]) <= limit
            and abs(point[1] - box_center[1]) <= limit)
