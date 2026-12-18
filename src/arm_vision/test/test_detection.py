import math

from arm_vision.detection import CameraModel, detect_balls
import cv2
import numpy as np
import pytest

# True ball positions in worlds/sorting_world.sdf (arm base frame).
RED_BALLS = [(0.30, 0.12), (0.30, -0.04)]
GREEN_BALLS = [(0.36, 0.04), (0.37, -0.10)]

TABLE = (170, 140, 110)
RED = (200, 60, 60)
GREEN = (60, 180, 60)


def blank():
    img = np.zeros((480, 640, 3), np.uint8)
    img[:] = TABLE
    return img


def draw_ball(img, camera, x, y, color, radius=12):
    u, v = camera.world_to_pixel(x, y)
    cv2.circle(img, (int(round(u)), int(round(v))), radius, color, -1)


def test_known_pixel_of_first_red_ball():
    camera = CameraModel(640, 480)
    u, v = camera.world_to_pixel(0.30, 0.12)
    assert u == pytest.approx(168.8, abs=0.5)
    assert v == pytest.approx(114.0, abs=0.5)


def test_pixel_world_round_trip():
    camera = CameraModel(640, 480)
    for x, y in RED_BALLS + GREEN_BALLS:
        u, v = camera.world_to_pixel(x, y)
        rx, ry, rz = camera.pixel_to_world(u, v)
        assert rx == pytest.approx(x, abs=1e-6)
        assert ry == pytest.approx(y, abs=1e-6)
        assert rz == pytest.approx(0.02)


def test_image_orientation():
    camera = CameraModel(640, 480)
    # Larger x is higher in the image, larger y is further left.
    assert camera.world_to_pixel(0.4, 0.0)[1] < camera.world_to_pixel(0.2, 0.0)[1]
    assert camera.world_to_pixel(0.3, 0.1)[0] < camera.world_to_pixel(0.3, -0.1)[0]


def test_detects_all_balls_with_correct_color_and_position():
    camera = CameraModel(640, 480)
    img = blank()
    for x, y in RED_BALLS:
        draw_ball(img, camera, x, y, RED)
    for x, y in GREEN_BALLS:
        draw_ball(img, camera, x, y, GREEN)
    balls = detect_balls(img)
    assert sorted(b['color'] for b in balls) == ['green', 'green', 'red', 'red']
    for ball in balls:
        x, y, _ = camera.pixel_to_world(ball['u'], ball['v'])
        truth = RED_BALLS if ball['color'] == 'red' else GREEN_BALLS
        error = min(math.hypot(x - tx, y - ty) for tx, ty in truth)
        assert error < 0.01


def test_red_hue_wrap_around():
    # RGB (200, 40, 60) has OpenCV hue 176, at the high end of the hue axis.
    camera = CameraModel(640, 480)
    img = blank()
    draw_ball(img, camera, 0.30, 0.0, (200, 40, 60))
    balls = detect_balls(img)
    assert [b['color'] for b in balls] == ['red']


def test_dark_shaded_balls_are_still_detected():
    camera = CameraModel(640, 480)
    img = blank()
    draw_ball(img, camera, 0.30, 0.05, (110, 30, 30))
    draw_ball(img, camera, 0.36, -0.05, (30, 100, 30))
    colors = sorted(b['color'] for b in detect_balls(img))
    assert colors == ['green', 'red']


def test_large_boxes_are_rejected_by_size():
    img = blank()
    cv2.rectangle(img, (400, 200), (520, 320), RED, -1)
    cv2.rectangle(img, (400, 340), (520, 460), GREEN, -1)
    assert detect_balls(img) == []


def test_thin_strips_are_rejected_by_shape():
    img = blank()
    cv2.rectangle(img, (100, 100), (220, 110), RED, -1)
    assert detect_balls(img) == []


def test_olive_and_grey_arm_parts_are_ignored():
    camera = CameraModel(640, 480)
    img = blank()
    draw_ball(img, camera, 0.30, 0.0, (158, 153, 64))
    draw_ball(img, camera, 0.36, 0.05, (90, 90, 95))
    assert detect_balls(img) == []


def test_empty_table_gives_no_detections():
    assert detect_balls(blank()) == []


def test_whole_random_test_area_is_seen_and_accurate():
    # The 20-run test puts balls anywhere in this area (tests/random_positions.py).
    # Every spot must be inside the image and detected within 1 cm.
    camera = CameraModel(640, 480)
    for x in np.linspace(0.24, 0.40, 5):
        for y in np.linspace(-0.14, 0.16, 7):
            u, v = camera.world_to_pixel(x, y)
            assert 15 <= u <= 640 - 15 and 15 <= v <= 480 - 15
            for color, rgb in (('red', RED), ('green', GREEN)):
                img = blank()
                draw_ball(img, camera, x, y, rgb)
                balls = detect_balls(img)
                assert [b['color'] for b in balls] == [color]
                bx, by, _ = camera.pixel_to_world(balls[0]['u'], balls[0]['v'])
                assert math.hypot(bx - x, by - y) < 0.01
