#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Plots IMU samples recorded with control_stub.py --record.

Draws specific force (acceleration including gravity) and angular velocity per
axis over the controller's sampling time t0, and the interval between
consecutive samples (sampling cadence). Saturated samples are marked.

Requirements: pip install matplotlib
Usage:        python plot_imu.py RECORDING.csv [--show] [--out FILE.png]
"""

import argparse
import csv
import pathlib
import sys

import matplotlib

# Categorical slots in fixed order and text inks (same palette as plot_trace.py).
BLUE, ORANGE, AQUA, RED = "#257de0", "#f47230", "#00b894", "#ec4647"
AXIS_COLORS = (BLUE, ORANGE, AQUA)
TEXT, TEXT_2, GRID = "#191919", "#666666", "#e6e6e6"


def load(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        sys.exit(f"{path}: no samples")
    rows.sort(key=lambda r: int(r["t0_us"]))
    t_start = int(rows[0]["t0_us"])
    data = {"t": [(int(r["t0_us"]) - t_start) / 1e6 for r in rows]}
    for key in ("ax_m_s2", "ay_m_s2", "az_m_s2", "gx_rad_s", "gy_rad_s", "gz_rad_s"):
        data[key] = [float(r[key]) for r in rows]
    data["saturated"] = [r["saturated"] == "1" for r in rows]
    data["sample_id"] = [int(r["sample_id"]) for r in rows]
    return data


def style(ax, ylabel):
    ax.set_ylabel(ylabel, color=TEXT_2)
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.tick_params(colors=TEXT_2)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)


def plot(data, title, plt):
    fig, (acc, gyr, cad) = plt.subplots(3, 1, figsize=(12, 8), sharex=True,
                                        gridspec_kw={"height_ratios": [3, 3, 1.4]})
    t = data["t"]
    for name, color in zip("xyz", AXIS_COLORS):
        acc.plot(t, data[f"a{name}_m_s2"], color=color, linewidth=1, label=name)
        gyr.plot(t, data[f"g{name}_rad_s"], color=color, linewidth=1, label=name)
    sat = [ti for ti, s in zip(t, data["saturated"]) if s]
    if sat:
        for ax in (acc, gyr):
            ax.vlines(sat, 0, 1, transform=ax.get_xaxis_transform(), color=RED,
                      linewidth=0.6, alpha=0.5)
    style(acc, "specific force (m/s²)")
    style(gyr, "angular velocity (rad/s)")
    acc.legend(loc="upper right", frameon=False, ncol=3)

    dt_ms = [(b - a) * 1e3 for a, b in zip(t, t[1:])]
    cad.plot(t[1:], dt_ms, color=TEXT_2, linewidth=0.8)
    style(cad, "t0 interval (ms)")
    cad.set_xlabel("time since first sample (s, controller clock)", color=TEXT_2)

    ids = data["sample_id"]
    missing = (ids[-1] - ids[0] + 1) - len(set(ids))
    fig.suptitle(f"{title}: {len(ids)} samples, {missing} missing, "
                 f"{len(sat)} saturated", color=TEXT, x=0.01, ha="left")
    fig.tight_layout()
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("recording", type=pathlib.Path, help="CSV from control_stub.py --record")
    parser.add_argument("--out", type=pathlib.Path, help="PNG file (default: next to the CSV)")
    parser.add_argument("--show", action="store_true", help="also open an interactive window")
    args = parser.parse_args()
    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    data = load(args.recording)
    fig = plot(data, args.recording.stem, plt)
    out = args.out or args.recording.with_suffix(".imu.png")
    fig.savefig(out, dpi=120)
    print(f"Wrote {out}")
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
