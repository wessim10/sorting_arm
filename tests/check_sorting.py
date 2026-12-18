#!/usr/bin/env python3
"""
Watches one sorting run and checks the result.

1. Reads every model position straight from Gazebo.
2. Waits until the task manager logs DONE (or the time runs out).
3. Checks that each ball is inside the box of its own color (R2),
   that no ball fell on the floor and no box was pushed (R3).
4. Prints PASS or FAIL and saves the details to a JSON file.

Exit code: 0 = PASS, 1 = FAIL, 2 = test setup problem.
"""
import argparse
import json
import re
import subprocess
import sys
import time



# ===================== CHANGE THESE TO MATCH YOUR WORLD FILE =====================
WORLD_NAME = "sorting_world"  # the <world name="..."> in your .sdf file

BALLS = {  # ball model name -> its color
    "ball_red_1": "red",
    "ball_red_2": "red",
    "ball_green_1": "green",
    "ball_green_2": "green",
}

BOXES = {  # color -> box model name and the INSIDE size of the box
    "red": {"model": "red_box", "half_x": 0.09, "half_y": 0.09, "top_z": 0.48},
    "green": {"model": "green_box", "half_x": 0.09, "half_y": 0.09, "top_z": 0.48},
}

TABLE_TOP_Z = 0.38    # a ball lower than this has fallen off the table
BOX_MAX_SHIFT = 0.02  # a box that moved more than 2 cm was hit by the arm
SETTLE_S = 3.0        # seconds to wait after DONE so the balls stop rolling
# ================================================================================


class PoseWatcher:
    """Asks Gazebo where a model is, using the 'gz model -m NAME -p' command."""

    # Finds the first [x y z] line after "Pose" in the command's output
    _pose_re = re.compile(r"Pose.*?\[([-\d.e+]+)\s+([-\d.e+]+)\s+([-\d.e+]+)\]", re.S)

    def __init__(self, world):
        self.world = world

    def get(self, name):
        try:
            out = subprocess.run(["gz", "model", "-m", name, "-p"],
                                 capture_output=True, text=True, timeout=10).stdout
        except (subprocess.TimeoutExpired, FileNotFoundError):
            return None
        m = self._pose_re.search(out)
        return tuple(float(v) for v in m.groups()) if m else None


def wait_for(condition, timeout_s, step_s=0.5):
    end = time.time() + timeout_s
    while time.time() < end:
        if condition():
            return True
        time.sleep(step_s)
    return False


def log_contains(path, text):
    try:
        with open(path, errors="replace") as f:
            return text in f.read()
    except FileNotFoundError:
        return False


def count_errors(path):
    try:
        with open(path, errors="replace") as f:
            return sum(1 for line in f if "[ERROR]" in line)
    except FileNotFoundError:
        return 0


def which_box(pos):
    """Returns the color of the box the position is inside, or None."""
    x, y, z = pos
    for color, box in BOXES.items():
        bx, by, _ = box["start"]
        if (abs(x - bx) <= box["half_x"] and abs(y - by) <= box["half_y"]
                and z <= box["top_z"]):
            return color
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--log", required=True, help="launch log to watch for DONE")
    ap.add_argument("--timeout", type=float, default=300)
    ap.add_argument("--done-pattern", default="DONE")
    ap.add_argument("--out", required=True, help="where to save result.json")
    args = ap.parse_args()

    start = time.time()
    watcher = PoseWatcher(WORLD_NAME)
    names = list(BALLS) + [b["model"] for b in BOXES.values()]

    # 1. Wait until Gazebo is up and reports every ball and box.
    if not wait_for(lambda: all(watcher.get(n) for n in names), 90):
        missing = [n for n in names if not watcher.get(n)]
        print(f"[test] SETUP ERROR: Gazebo never reported: {missing}")
        print(f"[test] Check WORLD_NAME ('{WORLD_NAME}') and the model names.")
        return 2

    for box in BOXES.values():
        box["start"] = watcher.get(box["model"])
    print("[test] Gazebo is running, all balls and boxes found. Waiting for DONE...")

    # 2. Wait for the task manager to finish.
    finished = wait_for(lambda: log_contains(args.log, args.done_pattern),
                        args.timeout - (time.time() - start))
    if finished:
        time.sleep(SETTLE_S)
    duration = round(time.time() - start, 1)

    # 3. Check every ball.
    failures = []
    balls = {}
    for name, color in BALLS.items():
        pos = watcher.get(name)
        box = which_box(pos)
        if box == color:
            status = "OK"
        elif box is not None:
            status = f"WRONG BOX ({box})"
        elif pos[2] < TABLE_TOP_Z:
            status = "FELL ON FLOOR"
        else:
            status = "NOT IN A BOX"
        if status != "OK":
            failures.append(f"{name}: {status}")
        balls[name] = {"color": color, "final_xyz": [round(v, 3) for v in pos],
                       "status": status}

    for color, box in BOXES.items():
        now = watcher.get(box["model"])
        shift = sum((a - b) ** 2 for a, b in zip(now, box["start"])) ** 0.5
        if shift > BOX_MAX_SHIFT:
            failures.append(f"{box['model']} was pushed {shift * 100:.1f} cm")

    if not finished:
        failures.append(f"task manager did not log '{args.done_pattern}' "
                        f"within {args.timeout:.0f} s")
    if log_contains(args.log, "PLACEMENT FAILED"):
        failures.append("test setup: some balls were not moved to their random spots")

    passed = not failures
    result = {
        "passed": passed,
        "duration_s": duration,
        "finished": finished,
        "error_lines_in_log": count_errors(args.log),
        "failures": failures,
        "balls": balls,
    }
    with open(args.out, "w") as f:
        json.dump(result, f, indent=2)

    # 4. Print a short report.
    print()
    print(f"{'Ball':<16}{'Color':<8}{'Result'}")
    for name, b in balls.items():
        print(f"{name:<16}{b['color']:<8}{b['status']}")
    print()
    print(f"Time: {duration} s   ERROR lines in log: {result['error_lines_in_log']}")
    if passed:
        print("PASS")
    else:
        print("FAIL")
        for f_ in failures:
            print(f"  - {f_}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())