#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Plots trace-v1 JSONL runs written by trace_collector.py.

For one run it draws a timeline (response time per transaction, transaction
outcomes per second, sampling interval) and a distribution (response and
electrical time). Several runs are compared in one distribution figure.
Percentiles use the same nearest-rank method as the debug-units auditor.

Requirements: pip install matplotlib
Usage:        python plot_trace.py RUN.jsonl [RUN2.jsonl ...] [--show] [--out-dir DIR]
"""

import argparse
import collections
import json
import math
import pathlib
import sys

import matplotlib

# Categorical slots in fixed order and text inks (dataviz reference palette, light mode).
BLUE, ORANGE, AQUA, RED = "#257de0", "#f47230", "#00b894", "#ec4647"
RUN_COLORS = (BLUE, ORANGE, AQUA)  # at most three runs per comparison
TEXT, TEXT_2, GRID = "#191919", "#666666", "#e6e6e6"


def nearest_rank(values, q):
    """Nearest-rank percentile, as in debug-units check_trace.py."""
    ordered = sorted(values)
    return ordered[max(0, math.ceil(q / 100 * len(ordered)) - 1)]


def median(values):
    ordered = sorted(values)
    n = len(ordered)
    return ordered[n // 2] if n % 2 else (ordered[n // 2 - 1] + ordered[n // 2]) / 2


class Run:
    """Per-transaction view of one trace-v1 file."""

    def __init__(self, path):
        self.path = pathlib.Path(path)
        self.header = None
        self.starts = {}       # key -> t0 (us)
        self.terminals = {}    # key -> (event, time us, outcome)
        self.electrical = {}   # key -> t1 (us)
        self.events = collections.Counter()
        self.drop_reasons = collections.Counter()
        self.discard_reasons = collections.Counter()
        with self.path.open(encoding="utf-8") as f:
            for line in f:
                if not line.strip():
                    continue
                record = json.loads(line)
                if record.get("record_type") == "run":
                    self.header = record
                    continue
                self.add(record)
        if not self.starts:
            sys.exit(f"{self.path}: no transaction_start events")
        self.origin = min(self.starts.values())
        timeout = int((self.header or {}).get("transaction_timeout_us", 50000))
        self.timeout_ms = timeout / 1000
        self.response_target_ms = int((self.header or {}).get("response_deadline_us", 30000)) / 1000
        self.electrical_target_ms = int((self.header or {}).get("electrical_deadline_us", 40000)) / 1000

    def add(self, record):
        event = record["event"]
        self.events[event] += 1
        tx = record.get("transaction")
        key = (tx["controller_id"], tx["session_id"], int(tx["request_seq"])) if tx else None
        t = int(record["mono_us"])
        details = record.get("details", {})
        if event == "transaction_start" and key:
            self.starts[key] = t
        elif event in ("application_response", "transaction_timeout", "input_dropped") and key:
            self.terminals[key] = (event, t, details.get("outcome"))
            if event == "input_dropped":
                self.drop_reasons[details.get("reason", "unknown")] += 1
        elif event == "electrical_feedback" and key:
            self.electrical[key] = t
        elif event == "response_discarded":
            self.discard_reasons[details.get("reason", "unknown")] += 1

    @property
    def label(self):
        return self.path.stem

    def seconds(self, t_us):
        return (t_us - self.origin) / 1e6

    def responses(self):
        """(time s, tr - t0 ms) for every application response."""
        out = []
        for key, (event, t, _outcome) in self.terminals.items():
            if event == "application_response" and key in self.starts:
                out.append((self.seconds(self.starts[key]), (t - self.starts[key]) / 1000))
        return sorted(out)

    def electrical_ms(self):
        return [(t1 - self.starts[k]) / 1000 for k, t1 in self.electrical.items() if k in self.starts]

    def terminal_times(self, event):
        return [self.seconds(self.starts[k]) for k, (e, _t, _o) in self.terminals.items()
                if e == event and k in self.starts]

    def start_intervals(self):
        """(time s, interval ms) between consecutive starts per controller session."""
        by_session = collections.defaultdict(list)
        for (controller, session, seq), t in self.starts.items():
            by_session[(controller, session)].append((seq, t))
        out = []
        for items in by_session.values():
            items.sort()
            for (_s0, a), (_s1, b) in zip(items, items[1:]):
                out.append((self.seconds(b), (b - a) / 1000))
        return sorted(out)

    def summary(self):
        resp = [ms for _t, ms in self.responses()]
        elec = self.electrical_ms()
        open_tx = len(self.starts) - len(self.terminals)
        lines = [
            f"{self.label}",
            f"  transactions {len(self.starts)}: responses {len(resp)}, "
            f"timeouts {len(self.terminal_times('transaction_timeout'))}, "
            f"drops {len(self.terminal_times('input_dropped'))}, open {open_tx}",
        ]
        if resp:
            lines.append(f"  tr - t0 [ms]: median {median(resp):.2f}, p95 {nearest_rank(resp, 95):.2f}, "
                         f"p99 {nearest_rank(resp, 99):.2f}, max {max(resp):.2f}")
        if elec:
            lines.append(f"  t1 - t0 [ms]: median {median(elec):.2f}, p99 {nearest_rank(elec, 99):.2f}, "
                         f"n {len(elec)}")
        if self.drop_reasons:
            lines.append(f"  drop reasons: {dict(self.drop_reasons)}")
        if self.discard_reasons:
            lines.append(f"  discarded responses: {dict(self.discard_reasons)}")
        return "\n".join(lines)


def style(ax, title=None):
    ax.set_facecolor("white")
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(TEXT_2)
    ax.tick_params(colors=TEXT_2, labelsize=9)
    ax.xaxis.label.set_color(TEXT_2)
    ax.yaxis.label.set_color(TEXT_2)
    if title:
        ax.set_title(title, loc="left", fontsize=11, color=TEXT)


LABEL_BOX = {"facecolor": "white", "edgecolor": "none", "pad": 1}


def reference_line(ax, y, text, horizontal=True):
    if horizontal:
        ax.axhline(y, color=TEXT_2, linewidth=1, linestyle="--")
        ax.annotate(text, (1, y), xycoords=("axes fraction", "data"), xytext=(-4, 3),
                    textcoords="offset points", ha="right", fontsize=8, color=TEXT_2, bbox=LABEL_BOX)
    else:
        # Label near the bottom, clear of legends in the upper corners.
        ax.axvline(y, color=TEXT_2, linewidth=1, linestyle="--")
        ax.annotate(text, (y, 0), xycoords=("data", "axes fraction"), xytext=(-3, 6),
                    textcoords="offset points", ha="right", fontsize=8, color=TEXT_2, bbox=LABEL_BOX)


def plot_timeline(run, plt):
    fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True,
                             gridspec_kw={"height_ratios": [3, 2, 2]})
    fig.suptitle(f"Trace timeline: {run.label}", x=0.01, ha="left", fontsize=13, color=TEXT)

    # 1. Response time per transaction, with timeouts at the expiry.
    ax = axes[0]
    style(ax, "Response time tr - t0 per transaction")
    resp = run.responses()
    if resp:
        ax.scatter([t for t, _ in resp], [ms for _, ms in resp], s=8, color=BLUE, linewidths=0,
                   label=f"response ({len(resp)})")
    timeouts = run.terminal_times("transaction_timeout")
    if timeouts:
        ax.scatter(timeouts, [run.timeout_ms] * len(timeouts), s=24, marker="x", color=RED,
                   linewidths=1.2, label=f"local timeout ({len(timeouts)})")
    reference_line(ax, run.response_target_ms, f"p99 target {run.response_target_ms:g} ms")
    reference_line(ax, run.timeout_ms, f"expiry {run.timeout_ms:g} ms")
    ax.set_ylim(0, run.timeout_ms * 1.12)
    ax.set_ylabel("ms")
    # Between the response band and the timeout row.
    ax.legend(loc="center left", bbox_to_anchor=(0, 0.6), fontsize=8, frameon=False)

    # 2. Terminal outcomes per second.
    ax = axes[1]
    style(ax, "Transaction outcomes per second")
    end = max(run.seconds(t) for t in run.starts.values())
    bins = range(0, int(end) + 2)
    for name, event, color in (("responses", "application_response", BLUE),
                               ("timeouts", "transaction_timeout", RED),
                               ("drops", "input_dropped", ORANGE)):
        times = run.terminal_times(event)
        if not times:
            continue
        counts = collections.Counter(int(t) for t in times)
        ax.plot(list(bins), [counts.get(b, 0) for b in bins], color=color, linewidth=2,
                drawstyle="steps-post", label=f"{name} ({len(times)})")
    ax.set_ylabel("per s")
    ax.set_ylim(bottom=0)
    # Between the full-rate line at the top and the zero line.
    ax.legend(loc="center right", fontsize=8, frameon=False)

    # 3. Interval between consecutive transaction starts (sampling cadence).
    ax = axes[2]
    style(ax, "Interval between transaction starts")
    intervals = run.start_intervals()
    if intervals:
        values = [ms for _, ms in intervals]
        ax.scatter([t for t, _ in intervals], values, s=6, color=AQUA, linewidths=0)
        nominal = median(values)
        reference_line(ax, nominal, f"median {nominal:.2f} ms")
        top = max(nearest_rank(values, 99.9) * 1.3, nominal * 2)
        ax.set_ylim(0, top)
        above = sum(v > top for v in values)
        if above:
            ax.annotate(f"{above} intervals above {top:.1f} ms not shown", (0, 1), xycoords="axes fraction",
                        xytext=(4, -12), textcoords="offset points", fontsize=8, color=TEXT_2)
    ax.set_ylabel("ms")
    ax.set_xlabel("time since first transaction [s]")
    fig.tight_layout()
    return fig


def plot_distribution(runs, plt):
    fig, (ax_hist, ax_cdf) = plt.subplots(1, 2, figsize=(12, 4.8))
    title = "Response time distribution" + (f": {runs[0].label}" if len(runs) == 1 else "")
    fig.suptitle(title, x=0.01, ha="left", fontsize=13, color=TEXT)
    style(ax_hist, "Histogram of tr - t0")
    style(ax_cdf, "Cumulative share of responses")
    target = runs[0].response_target_ms

    all_values = [ms for run in runs for _, ms in run.responses()]
    upper = max(all_values + [target]) * 1.05 if all_values else target
    bin_width = max(0.1, upper / 80)
    bins = [i * bin_width for i in range(int(upper / bin_width) + 2)]

    compare = len(runs) > 1
    for run, color in zip(runs, RUN_COLORS):
        values = [ms for _, ms in run.responses()]
        if not values:
            continue
        # Runs of different length are compared as shares, a single run as counts.
        weights = [1 / len(values)] * len(values) if compare else None
        label = f"{run.label} ({len(values)})" if compare else f"responses ({len(values)})"
        ax_hist.hist(values, bins=bins, weights=weights, color=color, alpha=0.65 if compare else 1.0,
                     edgecolor="white", linewidth=0.5, label=label)
        ordered = sorted(values)
        ax_cdf.plot(ordered, [(i + 1) / len(ordered) for i in range(len(ordered))], color=color,
                    linewidth=2, label=f"{run.label}: p99 {nearest_rank(values, 99):.1f} ms")
        if len(runs) == 1:
            for q, name in ((50, "median"), (95, "p95"), (99, "p99")):
                value = median(values) if q == 50 else nearest_rank(values, q)
                ax_hist.axvline(value, color=TEXT, linewidth=1)
                ax_hist.annotate(f"{name} {value:.1f}", (value, 1), xycoords=("data", "axes fraction"),
                                 xytext=(3, -12 - 11 * [50, 95, 99].index(q)), textcoords="offset points",
                                 fontsize=8, color=TEXT, bbox=LABEL_BOX)
        elec = run.electrical_ms()
        if elec:
            ax_cdf.scatter(sorted(elec), [(i + 1) / len(elec) for i in range(len(elec))], s=24,
                           marker="D", color=ORANGE if len(runs) == 1 else color,
                           edgecolors="white", linewidths=1,
                           label=f"{run.label}: LED t1 - t0 (n {len(elec)})")

    for ax in (ax_hist, ax_cdf):
        reference_line(ax, target, f"target {target:g} ms", horizontal=False)
        ax.set_xlabel("ms")
        ax.set_xlim(0, upper)
    ax_hist.set_ylabel("share of responses" if compare else "responses")
    ax_cdf.set_ylabel("share")
    ax_cdf.set_ylim(0, 1.02)
    ax_hist.legend(loc="upper right", fontsize=8, frameon=False)
    ax_cdf.legend(loc="center right", bbox_to_anchor=(0.94, 0.5), fontsize=8, frameon=False)
    fig.tight_layout()
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("runs", nargs="+", type=pathlib.Path, help="trace-v1 JSONL files (at most 3 compared)")
    parser.add_argument("--out-dir", type=pathlib.Path, help="PNG directory (default: next to the first run)")
    parser.add_argument("--show", action="store_true", help="also open interactive windows")
    args = parser.parse_args()
    if len(args.runs) > len(RUN_COLORS):
        sys.exit(f"Compare at most {len(RUN_COLORS)} runs at once.")
    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    runs = [Run(path) for path in args.runs]
    out_dir = args.out_dir or runs[0].path.parent
    out_dir.mkdir(parents=True, exist_ok=True)
    written = []
    for run in runs:
        print(run.summary())
        fig = plot_timeline(run, plt)
        path = out_dir / f"{run.label}.timeline.png"
        fig.savefig(path, dpi=150, facecolor="white")
        written.append(path)
    fig = plot_distribution(runs, plt)
    name = runs[0].label if len(runs) == 1 else "comparison-" + "-vs-".join(r.label for r in runs)
    path = out_dir / f"{name}.distribution.png"
    fig.savefig(path, dpi=150, facecolor="white")
    written.append(path)
    for path in written:
        print(f"Wrote {path}")
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
