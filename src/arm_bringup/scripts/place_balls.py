#!/usr/bin/env python3
"""
Place the balls at the given spots in Gazebo and check that they stay there.

Each ball is freed, moved, and checked: it must be at its spot AND lying still
(not rolling). A ball that is not is placed again.
Usage:  place_balls.py ball_red_1:0.30:0.10,ball_red_2:0.25:-0.08,...
Prints PLACEMENT OK or PLACEMENT FAILED (the test looks for these words).
"""
import math
import re
import subprocess
import sys
import time

from arm_task_manager.sorting_logic import parse_positions

WORLD = 'sorting_world'
BALL_REST_Z = 0.420   # Gazebo height of a ball's center lying on the table (0.40 + radius)
TOLERANCE = 0.01      # a ball within 1 cm of its spot counts as placed
STILL_TOL = 0.002     # a ball that moves more than 2 mm in STILL_CHECK_S is still rolling
TRIES = 8
SETTLE_S = 1.5        # wait after placing, before checking
STILL_CHECK_S = 1.0   # time between the two position checks
POSE_RE = re.compile(r'Pose.*?\[([-\d.e+]+)\s+([-\d.e+]+)\s+([-\d.e+]+)\]', re.S)


def run(cmd):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=10).stdout
    except subprocess.TimeoutExpired:
        return ''


def free_ball(name):
    # At start-up each ball is held by its attach joint until it is freed.
    # A ball that is still held snaps back to its old spot, so free it first.
    run(['gz', 'topic', '-t', f'/sorting_arm/{name}/detach',
         '-m', 'gz.msgs.Empty', '-p', 'unused: true'])


def set_pose(name, x, y):
    run(['gz', 'service', '-s', f'/world/{WORLD}/set_pose',
         '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
         '--req', f'name: "{name}", position: {{x: {x}, y: {y}, z: {BALL_REST_Z}}}'])


def get_xy(name):
    match = POSE_RE.search(run(['gz', 'model', '-m', name, '-p']))
    return (float(match.group(1)), float(match.group(2))) if match else None


def placed_and_still(before, after, target):
    if before is None or after is None:
        return False
    at_spot = math.dist(after, target) <= TOLERANCE
    still = math.dist(before, after) <= STILL_TOL
    return at_spot and still


def main():
    positions = parse_positions(sys.argv[1])
    todo = dict(positions)
    for attempt in range(1, TRIES + 1):
        for name, (x, y) in todo.items():
            free_ball(name)
            time.sleep(0.3)
            set_pose(name, x, y)
        time.sleep(SETTLE_S)
        # Measure every ball twice: it must be at its spot and not rolling.
        before = {n: get_xy(n) for n in positions}
        time.sleep(STILL_CHECK_S)
        todo = {n: p for n, p in positions.items()
                if not placed_and_still(before[n], get_xy(n), p)}
        if not todo:
            break
        print(f'not at their spots or still rolling (try {attempt}/{TRIES}): '
              f'{sorted(todo)}', flush=True)
    for name, (x, y) in positions.items():
        if name not in todo:
            print(f'placed {name} at ({x:.3f}, {y:.3f})', flush=True)
    if todo:
        print('PLACEMENT FAILED: ' + ', '.join(todo), flush=True)
        return 1
    print('PLACEMENT OK', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
