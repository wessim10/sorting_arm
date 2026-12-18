#!/usr/bin/env python3
"""
Reads the results of every run in a batch folder and writes report.md.
This is the success-rate report for requirement R4 (at least 95% over 20 runs).
Usage:  python3 make_report.py test_logs/batch_YYYYMMDD_HHMMSS
Exit code: 0 = R4 met, 1 = R4 not met.
"""
import json
import sys
from datetime import datetime
from pathlib import Path

REQUIRED_RATE = 0.95  # R4: at least 95% of runs must pass


def read_run(run_dir):
    seed = "-"
    pos_file = run_dir / "ball_positions.txt"
    if pos_file.exists():
        seed = pos_file.read_text().split()[0].removeprefix("seed=")
    result_file = run_dir / "result.json"
    if not result_file.exists():
        return run_dir.name, seed, False, "-", "setup error (see console.txt)"
    r = json.loads(result_file.read_text())
    problems = "; ".join(r["failures"]) or "-"
    return run_dir.name, seed, r["passed"], r["duration_s"], problems


def main():
    batch = Path(sys.argv[1])
    rows = [read_run(d) for d in sorted(batch.glob("run_*")) if d.is_dir()]
    if not rows:
        print(f"No runs found in {batch}")
        return 1
    passed = sum(1 for r in rows if r[2])
    rate = passed / len(rows)
    times = [r[3] for r in rows if r[2]]
    r4_met = rate >= REQUIRED_RATE

    lines = [
        "# Sorting arm: success-rate report (R4)",
        "",
        f"Date: {datetime.now():%Y-%m-%d %H:%M}  ",
        f"Runs: {len(rows)}, random ball positions in every run",
        "",
        "| Run | Seed | Result | Time (s) | Problems |",
        "|---|---|---|---|---|",
    ]
    for name, seed, ok, duration, problems in rows:
        lines.append(f"| {name.removeprefix('run_')} | {seed} | "
                     f"{'PASS' if ok else 'FAIL'} | {duration} | {problems} |")
    lines += [
        "",
        f"**Passed: {passed} of {len(rows)} = {rate:.0%}** "
        f"(R4 needs at least {REQUIRED_RATE:.0%})",
        "",
    ]
    if times:
        lines.append(f"Time of passing runs: average {sum(times) / len(times):.1f} s, "
                     f"slowest {max(times):.1f} s")
        lines.append("")
    lines.append(f"**R4: {'MET' if r4_met else 'NOT MET'}**")
    if not r4_met or passed < len(rows):
        lines += ["", "To repeat a failed run: `SEED=<seed> ./tests/run_sim_test.sh`"]

    report = "\n".join(lines) + "\n"
    (batch / "report.md").write_text(report)
    print(report)
    print(f"Saved: {batch / 'report.md'}")
    return 0 if r4_met else 1


if __name__ == "__main__":
    sys.exit(main())