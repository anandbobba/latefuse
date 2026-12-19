"""Turns one robot of the UTIAS MR.CLAM dataset into a latefuse log.

    python tools/mrclam_to_log.py data/MRCLAM1/MRCLAM_Dataset1 1 robot1.csv [--fix-labels]

Data (not included here): https://asrl.utias.utoronto.ca/datasets/mrclam/
Leung, Halpern, Barfoot, Liu: "The UTIAS Multi-Robot Cooperative Localization and
Mapping Dataset", IJRR 30(8), 2011.

In dataset 1 the labels of landmarks 11 and 17 look swapped: almost every reading of "11"
fits the place of 17, and the other way round. --fix-labels swaps them back.
"""
import argparse
import math
from pathlib import Path

# Set once by comparing robot 1 with its true path, then used for all robots.
SPEED_NOISE, TURN_NOISE = 0.2, math.radians(12)  # one odometry sample
RANGE_SIGMA, BEARING_SIGMA = 0.15, math.radians(1.5)


def rows(path):
    for line in open(path):
        if line.strip() and not line.startswith("#"):
            yield [float(v) for v in line.split()]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("robot", type=int, choices=range(1, 6))
    ap.add_argument("out", type=Path)
    ap.add_argument("--fix-labels", action="store_true")
    ap.add_argument("--sensor-noise", type=float, default=1, help="multiply the camera noise setting")
    ap.add_argument("--motion-noise", type=float, default=1, help="multiply the odometry noise setting")
    a = ap.parse_args()
    range_sigma, bearing_sigma = a.sensor_noise * RANGE_SIGMA, a.sensor_noise * BEARING_SIGMA

    marks = {int(r[0]): (r[1], r[2]) for r in rows(a.folder / "Landmark_Groundtruth.dat")}
    if a.fix_labels:
        marks[11], marks[17] = marks[17], marks[11]
    subject = {int(code): int(s) for s, code in rows(a.folder / "Barcodes.dat")}
    truth = list(rows(a.folder / f"Robot{a.robot}_Groundtruth.dat"))
    odometry = list(rows(a.folder / f"Robot{a.robot}_Odometry.dat"))
    seen = list(rows(a.folder / f"Robot{a.robot}_Measurement.dat"))

    t0 = max(truth[0][0], odometry[0][0])
    end = min(truth[-1][0], odometry[-1][0])
    start = next(r for r in truth if r[0] >= t0)
    t0 = start[0]
    with open(a.out, "w", newline="\n") as f:
        f.write(f"# UTIAS MR.CLAM, {a.folder.name}, robot {a.robot}, labels fixed: {a.fix_labels}\n")
        f.write(f"noise,{a.motion_noise * SPEED_NOISE},{a.motion_noise * TURN_NOISE},0.01,1e-8\n")
        f.write(f"init,0,{start[1]},{start[2]},{start[3]},0.1,0.05,0.01\n")
        for t, v, w in odometry:
            if t0 <= t <= end:
                f.write(f"input,{t - t0:.3f},{v},0,{w}\n")
        for t, code, r, b in seen:
            s = subject.get(int(code))
            if s in marks and t0 <= t <= end:  # other robots are ignored
                x, y = marks[s]
                f.write(f"landmark,{t - t0:.3f},{t - t0:.3f},{r},{b},{range_sigma},{bearing_sigma},{x},{y}\n")
        last = -1.0
        for t, x, y, _ in truth:
            if t0 <= t <= end and t - t0 - last >= 0.0999:  # 10 per second is enough
                last = t - t0
                f.write(f"truth,{last:.3f},{x},{y}\n")


if __name__ == "__main__":
    main()
