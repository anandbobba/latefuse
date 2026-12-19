"""Runs the real-robot tests and writes results/real.csv and results/noise.csv.

    python tools/real_test.py data/MRCLAM1/MRCLAM_Dataset1 build/latefuse
"""
import csv
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BAD_DAY = "--delay 0.5 --wrong 0.1 --wrong-size 3 --lost 0.2 --runs 20".split()
CASES = {"wrong_map": ([], []), "good_map": (["--fix-labels"], []), "good_map_bad_day": (["--fix-labels"], BAD_DAY)}
# What if the noise settings are not right? (camera noise x, odometry noise x)
NOISE = [(0.5, 1), (1, 1), (2, 1), (3, 1), (1, 2), (2, 2)]
ROW = re.compile(r"(\S+)\s+([\d.]+)\s+([\d.]+)\s+([\d.]+)\s+([\d.]+)%\s+\d+$")

folder, tool = sys.argv[1], str(Path(sys.argv[2]).resolve())


def compare(log, robot, convert_args, faults):
    subprocess.run([sys.executable, ROOT / "tools/mrclam_to_log.py", folder, str(robot), log, *convert_args], check=True)
    text = subprocess.run([tool, "compare", log, *faults], check=True, capture_output=True, text=True).stdout
    return [m.groups() for m in map(ROW.match, text.splitlines()) if m]


with tempfile.TemporaryDirectory() as tmp:
    log = Path(tmp) / "log.csv"
    with open(ROOT / "results/real.csv", "w", newline="") as f:
        out = csv.writer(f, lineterminator="\n")
        out.writerow(["case", "robot", "filter", "rmse", "p95", "worst", "surprising_percent"])
        for case, (args, faults) in CASES.items():
            for robot in range(1, 6):
                out.writerows([case, robot, *row] for row in compare(log, robot, args, faults))
    with open(ROOT / "results/noise.csv", "w", newline="") as f:
        out = csv.writer(f, lineterminator="\n")
        out.writerow(["sensor_noise", "motion_noise", "robot", "filter", "rmse"])
        for sensor, motion in NOISE:
            args = ["--fix-labels", "--sensor-noise", str(sensor), "--motion-noise", str(motion)]
            for robot in range(1, 6):
                out.writerows([sensor, motion, robot, *row[:2]] for row in compare(log, robot, args, []))
print("written: results/real.csv, results/noise.csv")
