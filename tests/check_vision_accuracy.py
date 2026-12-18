#!/usr/bin/env python3
"""
R1 check with the real (simulated) camera: compares where each ball was placed
with where the vision saw it the first time the task manager targeted it.
The first ball of each run is seen before the arm has touched anything, so it
shows the pure camera error. Later balls may have been nudged by the arm.
Usage:  python3 tests/check_vision_accuracy.py test_logs/batch_YYYYMMDD_HHMMSS
"""
import math
import re
import sys
from pathlib import Path

LIMIT = 0.01  # R1 / Phase 4: detected position within about 1 cm
PLACED = re.compile(r'placed (\w+) at \(([-\d.]+), ([-\d.]+)\)')
TARGET = re.compile(r'target (\w+) \(\w+\) at \(([-\d.]+), ([-\d.]+)\), attempt 1/')


def summary(title, rows):
    errors = [r[0] for r in rows]
    print(f'{title}: {len(errors)} balls, average {sum(errors) / len(errors) * 1000:.1f} mm, '
          f'worst {max(errors) * 1000:.1f} mm')


def main():
    rows = []  # (error, run, ball, order, placed, seen)
    for log in sorted(Path(sys.argv[1]).glob('run_*/launch.log')):
        text = log.read_text(errors='replace')
        placed = {m[0]: (float(m[1]), float(m[2])) for m in PLACED.findall(text)}
        for order, (name, x, y) in enumerate(TARGET.findall(text), start=1):
            if name in placed:
                seen = (float(x), float(y))
                rows.append((math.dist(placed[name], seen), log.parent.name, name,
                             order, placed[name], seen))
    if not rows:
        print('No placed/target pairs found in the logs.')
        return 1

    first = [r for r in rows if r[3] == 1]
    later = [r for r in rows if r[3] > 1]
    summary('First ball of each run (arm has not moved yet)', first)
    if later:
        summary('Later balls (the arm may have nudged them)', later)

    print('\nWorst 8 balls:')
    print(f'{"run":<8}{"ball":<14}{"order":<7}{"placed (x, y)":<18}'
          f'{"seen (x, y)":<18}error')
    for err, run, name, order, p, s in sorted(rows, reverse=True)[:8]:
        print(f'{run:<8}{name:<14}{order:<7}({p[0]:.3f}, {p[1]:.3f})  '
              f'({s[0]:.3f}, {s[1]:.3f})  {err * 1000:.1f} mm')

    worst_first = max(r[0] for r in first)
    ok = worst_first <= LIMIT
    print(f'\nR1 camera accuracy (first balls): {"PASS" if ok else "FAIL"} '
          f'(worst {worst_first * 1000:.1f} mm, limit {LIMIT * 1000:.0f} mm)')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())