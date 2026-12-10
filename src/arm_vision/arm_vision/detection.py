import math

import cv2
import numpy as np

# HSV ranges (OpenCV scale: H 0-179, S and V 0-255).
# Red wraps around the hue axis, so it needs two ranges.
RED_RANGES = (
    ((0, 100, 50), (10, 255, 255)),
    ((170, 100, 50), (179, 255, 255)),
)
GREEN_RANGES = (
    ((40, 80, 40), (80, 255, 255)),
)

# A ball is about 25 px wide in the overhead image (about 490 px^2).
# The open boxes are about 120 px wide (more than 10000 px^2).
MIN_AREA = 150.0
MAX_AREA = 1500.0
# Contour area divided by the area of its enclosing circle (1.0 = perfect disc).
MIN_FILL = 0.6


class CameraModel:
    # Overhead pinhole camera looking straight down.
    # Frame: the arm base frame (x forward, y left, z up, table top at z = 0).
    # Image axes: image top = +x, image left = +y (see worlds/sorting_world.sdf).

    def __init__(self, width, height, cam_x=0.10, cam_y=-0.12, cam_z=0.90,
                 hfov=1.047, ball_z=0.02):
        self.width = width
        self.height = height
        self.cam_x = cam_x
        self.cam_y = cam_y
        self.ball_z = ball_z
        # Distance from the camera to the plane of the ball centers.
        self.depth = cam_z - ball_z
        self.focal = (width / 2.0) / math.tan(hfov / 2.0)

    def pixel_to_world(self, u, v):
        x = self.cam_x + (self.height / 2.0 - v) * self.depth / self.focal
        y = self.cam_y + (self.width / 2.0 - u) * self.depth / self.focal
        return x, y, self.ball_z

    def world_to_pixel(self, x, y):
        u = self.width / 2.0 - (y - self.cam_y) * self.focal / self.depth
        v = self.height / 2.0 - (x - self.cam_x) * self.focal / self.depth
        return u, v


def color_masks(rgb):
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    kernel = np.ones((3, 3), np.uint8)
    masks = {}
    for name, ranges in (('red', RED_RANGES), ('green', GREEN_RANGES)):
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for low, high in ranges:
            mask |= cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))
        masks[name] = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    return masks


def detect_balls(rgb):
    # Return a list of dicts: color, u, v (pixel centroid), area and contour.
    balls = []
    for name, mask in color_masks(rgb).items():
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < MIN_AREA or area > MAX_AREA:
                continue
            _, radius = cv2.minEnclosingCircle(contour)
            if radius <= 0 or area / (math.pi * radius * radius) < MIN_FILL:
                continue
            m = cv2.moments(contour)
            if m['m00'] == 0:
                continue
            balls.append({
                'color': name,
                'u': m['m10'] / m['m00'],
                'v': m['m01'] / m['m00'],
                'area': area,
                'contour': contour,
            })
    return balls
