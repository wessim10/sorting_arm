import math

from arm_task_manager.scene_objects import FRAME_ID, SCENE_OBJECTS
import pytest

# Ball positions in arm_gazebo/worlds/sorting_world.sdf (arm base frame).
BALLS = [(0.30, 0.12), (0.36, 0.04), (0.30, -0.04), (0.37, -0.10)]
BALL_RADIUS = 0.02
ARM_BASE_HALF_WIDTH = 0.11


def objects():
    return {name: (size, center) for name, size, center in SCENE_OBJECTS}


def footprint(size, center):
    return (center[0] - size[0] / 2, center[0] + size[0] / 2,
            center[1] - size[1] / 2, center[1] + size[1] / 2)


def test_frame_and_names():
    assert FRAME_ID == 'world'
    assert set(objects()) == {'table', 'red_box', 'green_box', 'camera'}


def test_table_top_is_just_below_the_arm_base():
    size, center = objects()['table']
    top = center[2] + size[2] / 2
    assert -0.02 < top < 0.0


def test_boxes_match_the_gazebo_world():
    expected = {'red_box': (-0.12, -0.30), 'green_box': (0.12, -0.30)}
    for name, (x, y) in expected.items():
        size, center = objects()[name]
        assert center[0] == pytest.approx(x)
        assert center[1] == pytest.approx(y)
        assert size == pytest.approx((0.20, 0.20, 0.08))
        assert center[2] - size[2] / 2 == pytest.approx(0.0)


def test_boxes_do_not_touch_the_arm_base():
    for name in ('red_box', 'green_box'):
        size, center = objects()[name]
        x_min, x_max, y_min, y_max = footprint(size, center)
        inside_x = x_min < ARM_BASE_HALF_WIDTH and x_max > -ARM_BASE_HALF_WIDTH
        inside_y = y_min < ARM_BASE_HALF_WIDTH and y_max > -ARM_BASE_HALF_WIDTH
        assert not (inside_x and inside_y)


def test_balls_are_outside_every_box():
    for name in ('red_box', 'green_box'):
        size, center = objects()[name]
        x_min, x_max, y_min, y_max = footprint(size, center)
        for bx, by in BALLS:
            dx = max(x_min - bx, 0.0, bx - x_max)
            dy = max(y_min - by, 0.0, by - y_max)
            assert math.hypot(dx, dy) > BALL_RADIUS
