#!/usr/bin/env python3
"""
R1 test with the simulated camera: is every ball seen, with the right color,
within 1 cm of where Gazebo says it really is?
Only Gazebo and the vision run (the arm never moves), so nothing can push a ball
and the measured error is the camera error alone.
Run it through camera_test.sh, which starts Gazebo and the vision first.
"""
import argparse
import math
import random
import re
import subprocess
import sys
import time

from arm_task_manager.sorting_logic import BALLS
from geometry_msgs.msg import PoseArray
from random_positions import random_layout
import rclpy

LIMIT = 0.01           # R1 / Phase 4: within about 1 cm
CONTROLLER_WAIT_S = 20  # let the arm controllers start, so the arm stands still
POSE_RE = re.compile(r'Pose.*?\[([-\d.e+]+)\s+([-\d.e+]+)\s+([-\d.e+]+)\]', re.S)


def gazebo_xy(name):
    out = subprocess.run(['gz', 'model', '-m', name, '-p'],
                         capture_output=True, text=True, timeout=10).stdout
    match = POSE_RE.search(out)
    return (float(match.group(1)), float(match.group(2))) if match else None


class VisionListener:
    # Keeps the latest detections published by ball_detector, per color.

    def __init__(self):
        self.node = rclpy.create_node('camera_accuracy_test')
        self.latest = {'red': [], 'green': []}
        self.stamp = {'red': 0.0, 'green': 0.0}
        for color in self.latest:
            self.node.create_subscription(
                PoseArray, f'/vision/{color}_balls',
                lambda msg, c=color: self.on_msg(c, msg), 10)

    def on_msg(self, color, msg):
        self.latest[color] = [(p.position.x, p.position.y) for p in msg.poses]
        self.stamp[color] = time.monotonic()

    def fresh(self, since, timeout):
        # Detections of both colors received after the time 'since', or None.
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if all(self.stamp[c] > since for c in self.stamp):
                return {c: list(d) for c, d in self.latest.items()}
        return None


def check_layout(number, seen, rows, problems):
    for color in ('red', 'green'):
        expected = sum(1 for c, _, _ in BALLS.values() if c == color)
        if len(seen[color]) != expected:
            problems.append(f'layout {number}: saw {len(seen[color])} {color} '
                            f'ball(s), expected {expected}')
    for name, (color, _, _) in BALLS.items():
        truth = gazebo_xy(name)
        if truth is None or not seen[color]:
            problems.append(f'layout {number}: {name} not measured')
            continue
        error = min(math.dist(truth, d) for d in seen[color])
        rows.append((error, number, name, truth))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--layouts', type=int, default=10)
    ap.add_argument('--seed', type=int, default=None)
    args = ap.parse_args()

    rclpy.init()
    vision = VisionListener()
    print('[camera] waiting for the vision to publish...', flush=True)
    if vision.fresh(0.0, timeout=120) is None:
        print('[camera] SETUP ERROR: no messages on /vision/red_balls and /vision/green_balls')
        return 2
    print(f'[camera] vision is running, waiting {CONTROLLER_WAIT_S} s for the arm to settle',
          flush=True)
    time.sleep(CONTROLLER_WAIT_S)

    rng = random.Random(args.seed)
    rows, problems = [], []
    for number in range(1, args.layouts + 1):
        layout = random_layout(rng)
        text = ','.join(f'{n}:{x:.4f}:{y:.4f}' for n, (x, y) in layout.items())
        placed = subprocess.run(['ros2', 'run', 'arm_bringup', 'place_balls.py', text],
                                capture_output=True, text=True, timeout=180)
        if 'PLACEMENT OK' not in placed.stdout:
            problems.append(f'layout {number}: balls could not be placed (test setup)')
            continue
        time.sleep(1.0)
        seen = vision.fresh(time.monotonic(), timeout=10)
        if seen is None:
            problems.append(f'layout {number}: no fresh vision data')
            continue
        check_layout(number, seen, rows, problems)
        worst = max((r[0] for r in rows if r[1] == number), default=0.0)
        print(f'[camera] layout {number}/{args.layouts}: worst error {worst * 1000:.1f} mm',
              flush=True)

    print()
    if rows:
        errors = [r[0] for r in rows]
        print(f'Balls measured: {len(errors)} in {args.layouts} layouts')
        print(f'Camera error: average {sum(errors) / len(errors) * 1000:.1f} mm, '
              f'worst {max(errors) * 1000:.1f} mm (limit {LIMIT * 1000:.0f} mm)')
        print('Worst 5:')
        for error, number, name, (x, y) in sorted(rows, reverse=True)[:5]:
            print(f'  layout {number:<3} {name:<14} at ({x:.3f}, {y:.3f})  '
                  f'{error * 1000:.1f} mm')
    for problem in problems:
        print(f'  - {problem}')
    passed = bool(rows) and not problems and max(r[0] for r in rows) <= LIMIT
    print(f'\nR1 (camera finds the balls within 1 cm): {"PASS" if passed else "FAIL"}')
    vision.node.destroy_node()
    rclpy.shutdown()
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())