#!/usr/bin/env python3
"""
Prints random start positions for the 4 balls, on one line:
  ball_green_1:0.312:0.087,ball_green_2:0.281:-0.064,...
Every spot is one the arm can really reach (same checks as the task manager),
and the balls are at least MIN_SPACING apart.
Usage:  python3 random_positions.py [--seed N]
"""
import argparse
import math
import random
import sys

from arm_task_manager.pick_targets import APPROACH_HEIGHT, GRASP_Z, arm_joints, in_reach
from arm_task_manager.sorting_logic import BALLS, in_a_box

# ============ CHANGE THESE IF NEEDED ============
X_RANGE = (0.24, 0.40)   # area on the table where balls may be placed (m, arm frame)
Y_RANGE = (-0.14, 0.16)  # keep it inside the camera view
MIN_SPACING = 0.09       # minimum distance between two ball centers (m)
# ================================================


def reachable(x, y):
    return (in_reach(x, y) and not in_a_box(x, y)
            and arm_joints(x, y, GRASP_Z) is not None
            and arm_joints(x, y, GRASP_Z + APPROACH_HEIGHT) is not None)


def random_layout(rng):
    for _ in range(100):  # start again if the last balls find no free spot
        placed = {}
        for name in sorted(BALLS):
            for _ in range(500):
                x, y = rng.uniform(*X_RANGE), rng.uniform(*Y_RANGE)
                far_enough = all(math.hypot(x - px, y - py) >= MIN_SPACING
                                 for px, py in placed.values())
                if reachable(x, y) and far_enough:
                    placed[name] = (x, y)
                    break
            else:
                break
        if len(placed) == len(BALLS):
            return placed
    raise RuntimeError("no layout found: make the area bigger or MIN_SPACING smaller")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=None)
    args = ap.parse_args()
    layout = random_layout(random.Random(args.seed))
    print(",".join(f"{n}:{x:.3f}:{y:.3f}" for n, (x, y) in layout.items()))
    return 0


if __name__ == "__main__":
    sys.exit(main())