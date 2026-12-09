#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Checks the static acceptance criteria of TODO E01 on an IMU recording.

Record with control_stub.py --record while holding the board still in six
poses, each sensor axis once pointing up and once down, for at least 3 s each
(lay it on a table, or against a box for the edges). Every rest period of at
least MIN_POSE_S is evaluated:

- the axis closest to vertical must read 9.81 +- 0.3 m/s² (gravity),
- the mean angular velocity must stay below 0.05 rad/s on every axis.

Rest periods tilted by more than MAX_TILT_DEG from an axis are listed but not
evaluated. The result is PASS only when all six poses were seen and passed.
Exit code: 0 PASS, 1 FAIL, 2 incomplete (poses missing).

Requirements: pip install numpy matplotlib
Usage:        python check_imu_static.py RECORDING.csv
"""

import argparse
import math
import pathlib
import sys

import numpy as np

from plot_imu import load
from replay_imu import GRAVITY, sample_rate, steady

ACC_TOLERANCE_M_S2 = 0.3
GYRO_LIMIT_RAD_S = 0.05
MIN_POSE_S = 2.0
TRIM_S = 0.25            # ignore the edges of a rest period (settling)
MAX_TILT_DEG = 10.0
POSES = ("+x", "-x", "+y", "-y", "+z", "-z")


def arrays(data):
    acc = np.column_stack([data["ax_m_s2"], data["ay_m_s2"], data["az_m_s2"]])
    gyr = np.column_stack([data["gx_rad_s"], data["gy_rad_s"], data["gz_rad_s"]])
    return acc, gyr, np.asarray(data["t"])


def rest_periods(acc, gyr, t):
    """(start, end) sample indices of rest periods of at least MIN_POSE_S."""
    rate = sample_rate(t)
    # The rest detection uses the median as a rough gyro bias, so a biased
    # gyro still counts as resting; the bias itself is what is evaluated.
    rest = steady(acc, gyr - np.median(gyr, axis=0), rate)
    edges = np.flatnonzero(np.diff(np.concatenate([[0], rest.astype(int), [0]])))
    trim = int(TRIM_S * rate)
    return [(s + trim, e - trim) for s, e in zip(edges[::2], edges[1::2])
            if e - s >= MIN_POSE_S * rate]


def poses(data):
    """One entry per rest period with its pose and the criteria results."""
    acc, gyr, t = arrays(data)
    out = []
    for start, end in rest_periods(acc, gyr, t):
        a = acc[start:end].mean(axis=0)
        g = gyr[start:end].mean(axis=0)
        axis = int(np.argmax(np.abs(a)))
        # Specific force points up: the axis reading +g points up.
        pose = ("+" if a[axis] > 0 else "-") + "xyz"[axis]
        tilt = math.degrees(math.acos(min(1.0, abs(a[axis]) / np.linalg.norm(a))))
        aligned = tilt <= MAX_TILT_DEG
        out.append({
            "start_s": t[start], "end_s": t[end - 1], "pose": pose, "tilt_deg": tilt,
            "axis_m_s2": a[axis], "norm_m_s2": np.linalg.norm(a), "gyro_rad_s": g,
            "aligned": aligned,
            "acc_ok": aligned and abs(abs(a[axis]) - GRAVITY) <= ACC_TOLERANCE_M_S2,
            "gyro_ok": bool(np.all(np.abs(g) < GYRO_LIMIT_RAD_S)),
        })
    return out


def verdict(results):
    """'PASS', 'FAIL' or 'INCOMPLETE' and the missing poses."""
    evaluated = [r for r in results if r["aligned"]]
    missing = [p for p in POSES if p not in {r["pose"] for r in evaluated}]
    if any(not (r["acc_ok"] and r["gyro_ok"]) for r in evaluated):
        return "FAIL", missing
    return ("INCOMPLETE" if missing else "PASS"), missing


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("recording", type=pathlib.Path, help="CSV from control_stub.py --record")
    args = parser.parse_args()

    data = load(args.recording)
    results = poses(data)
    print(f"{args.recording.name}: {len(data['t'])} samples, "
          f"{sum(data['saturated'])} saturated, {len(results)} rest periods")
    print(f"{'time (s)':>13}  pose  tilt  axis (m/s²)  |a| (m/s²)  gyro x/y/z (rad/s)        result")
    for r in results:
        if not r["aligned"]:
            result = "not evaluated (tilted)"
        else:
            result = " ".join(["acc " + ("ok" if r["acc_ok"] else "FAIL"),
                               "gyro " + ("ok" if r["gyro_ok"] else "FAIL")])
        g = r["gyro_rad_s"]
        print(f"{r['start_s']:6.1f}-{r['end_s']:5.1f}  {r['pose']:>4}  {r['tilt_deg']:3.0f}°"
              f"  {r['axis_m_s2']:+10.3f}  {r['norm_m_s2']:10.3f}  "
              f"{g[0]:+.3f} {g[1]:+.3f} {g[2]:+.3f}    {result}")
    status, missing = verdict(results)
    print(f"Criteria: axis 9.81 +- {ACC_TOLERANCE_M_S2} m/s², gyro < {GYRO_LIMIT_RAD_S} rad/s")
    print(f"Result: {status}" + (f" (missing poses: {', '.join(missing)})" if missing else ""))
    sys.exit({"PASS": 0, "FAIL": 1}.get(status, 2))


if __name__ == "__main__":
    main()
