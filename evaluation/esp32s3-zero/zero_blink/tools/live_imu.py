#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Live racket view of the controller's IMU stream, with manual HIT/MISS cues.

Plays the Pi physics role like control_stub.py (TCP control connection 41040,
controller_input on UDP 41000) and shows the incoming samples in real time:

* left: the racket orientation (rotation only, the IMU stays at the centre)
* right: specific force and angular velocity of the last few seconds; sent
  cues are marked (HIT aqua, MISS red)

Keys (the plot window needs the keyboard focus):
  space   send a committed HIT feedback_result for the newest sample
  m       send a MISS feedback_result for the newest sample
  c       recalibrate the gyro bias and the heading (hold the board still)
  q       quit (closes the control connection; the controller reconnects)

The network side runs in its own process, so drawing never delays it. The
controller only actuates (LED, optional buzzer, see
overlays/buzzer_gpio38.overlay) if the answer arrives within its 50 ms expiry
after t0, so a key press is answered with the next *fresh* sample: one whose
arrival delay is at most --fresh-ms above the fastest of the last 10 s.
Samples that arrive late (Wi-Fi buffering, e.g. a laptop in power-saving
mode on a phone hotspot) are skipped; without a fresh sample for 1 s the
press is reported as `not sent`.

Each cue's fate is read from the controller's trace stream (UDP 41030):
`applied` (with t1 - t0), or the discard reason (`late`, `cue_expired`, ...).
A discarded cue is repeated up to --retries times as a new answer to a newer
fresh sample. This is a test-tool convenience: it is a new feedback for a new
transaction, not a retransmission (inputs and expired transactions are never
repeated), and the Pi physics does not do this.

This is a test tool, not the Pi physics: the orientation is a simple
complementary filter (gyro integration, tilt pulled towards gravity while the
board is not accelerating). Yaw drifts and the heading is arbitrary; press c
to turn the racket back to pointing away from the viewer.

Start it any time: after a reset or link loss it waits for the controller's
next connection (the controller retries every few seconds), and the stream
picks up again. Requirements: protobuf, grpcio-tools,
matplotlib, numpy.
Usage: python live_imu.py [--window 5] [--forward -y] [--cue-ms 50]
"""

import argparse
import collections
import math
import multiprocessing as mp
import queue
import time
from pathlib import Path

import numpy as np

AXES = ("+x", "-x", "+y", "-y")   # same choices as replay_imu.AXES
CALIBRATION_S = 1.0      # rest time used for the gyro bias after start or c
FLASH_S = 0.4            # how long the HIT/MISS label stays visible
FRAME_MS = 30            # animation interval
MAX_SAMPLES_PER_FRAME = 2000


# -- network process ----------------------------------------------------------

class SlidingMin:
    """Minimum over the last n values (monotonic deque, O(1) amortised)."""

    def __init__(self, n):
        self.n = n
        self.i = 0
        self.q = collections.deque()   # (index, value), values increasing

    def add(self, value):
        while self.q and self.q[-1][1] >= value:
            self.q.pop()
        self.q.append((self.i, value))
        if self.q[0][0] <= self.i - self.n:
            self.q.popleft()
        self.i += 1
        return self.q[0][1]


def trace_reader(args, trace_results):
    """Reads the controller's TraceBatch stream and reports cue fates by request_seq."""
    import socket

    from trace_collector import load_proto_modules

    tpb, _ = load_proto_modules()
    E = tpb.EventType
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((args.bind, args.trace_port))
    while True:
        raw, _ = sock.recvfrom(4096)
        try:
            batch = tpb.TraceBatch.FromString(raw)
        except Exception:  # noqa: BLE001 - not a trace batch
            continue
        for ev in batch.events:
            if not ev.HasField("transaction"):
                continue
            seq = ev.transaction.request_seq
            if ev.type == E.ELECTRICAL_FEEDBACK:
                trace_results.put((seq, "applied", batch.base_mono_us + ev.mono_us_delta))
            elif ev.type in (E.RESPONSE_DISCARDED, E.FEEDBACK_SUPPRESSED):
                trace_results.put((seq, tpb.Reason.Name(ev.reason).lower(), None))


def network_process(args, events, cue_requests):
    """Runs the control stub; reports samples, cues and status through events."""
    import threading

    import control_stub

    trace_results = queue.Queue()
    if args.trace_port:
        threading.Thread(target=trace_reader, args=(args, trace_results), daemon=True).start()

    class LiveStub(control_stub.Stub):
        def __init__(self, pb, args):
            super().__init__(pb, args)
            self.waiting = []       # key presses not yet answered: [outcome, pressed, attempt]
            self.sent = {}          # request_seq -> (outcome, pressed, attempt, t0_us, sent_at)
            self.delay_min = SlidingMin(2000)   # 10 s of samples
            # Batch and cue IDs unique across reconnects: the controller keeps
            # its applied cue IDs over a re-association, so restarting at 1
            # would be suppressed as cue_duplicate.
            self.batch_id = int(time.time() * 1000)

        def on_frame(self, conn, env, clock_sent):
            event = super().on_frame(conn, env, clock_sent)
            if event == "hello_ok":
                events.put(("status", "controller connected, pairing"))
            elif event == "run_start:ok":
                events.put(("status", "running"))
            return event

        def report(self, outcome, attempt, fate, detail=""):
            events.put(("result", outcome, attempt, fate, detail))
            print(f"   {outcome} attempt {attempt}: {fate} {detail}")

        def collect_trace_results(self):
            now = time.perf_counter()
            while True:
                try:
                    seq, fate, t1_us = trace_results.get_nowait()
                except queue.Empty:
                    break
                entry = self.sent.pop(seq, None)
                if entry is None:
                    continue
                outcome, pressed, attempt, t0_us, _ = entry
                if fate == "applied":
                    self.report(outcome, attempt, "applied", f"t1-t0 {(t1_us - t0_us) / 1000:.1f} ms")
                elif attempt <= args.retries:
                    self.report(outcome, attempt, fate, "-> retry on a fresh sample")
                    self.waiting.append([outcome, pressed, attempt + 1])
                else:
                    self.report(outcome, attempt, fate, "-> given up")
            # Without a trace answer (trace datagram lost) the fate stays unknown.
            for seq, (outcome, _, attempt, _, sent_at) in list(self.sent.items()):
                if now - sent_at > 1.0:
                    del self.sent[seq]
                    self.report(outcome, attempt, "unknown", "(no trace record)")

        def on_input(self, udp, raw, addr):
            rx = time.perf_counter()
            env = self.pb.Envelope.FromString(raw)
            if env.WhichOneof("body") != "controller_input":
                return
            sample = env.controller_input
            self.stats["inputs"] += 1
            a, g = sample.specific_force_m_s2, sample.angular_velocity_rad_s
            events.put(("sample", sample.t0_us, (a.x, a.y, a.z), (g.x, g.y, g.z)))

            # Excess one-way delay of this sample over the fastest of the last
            # 10 s (laptop and controller clocks differ by a constant offset).
            delay_us = rx * 1e6 - sample.t0_us
            excess_ms = (delay_us - self.delay_min.add(delay_us)) / 1000

            while True:
                try:
                    outcome, pressed = cue_requests.get_nowait()
                except queue.Empty:
                    break
                self.waiting.append([outcome, pressed, 1])
            self.collect_trace_results()
            if not self.waiting:
                return
            if excess_ms > args.fresh_ms:
                # A stale sample would expire on the controller before the
                # answer arrives; wait for a fresh one (or give up after 1 s).
                for w in list(self.waiting):
                    if rx - w[1] > 1.0:
                        self.waiting.remove(w)
                        self.report(w[0], w[2], "not sent", "(no fresh sample for 1 s)")
                return
            # One cue per sample: a second answer to the same transaction would
            # be discarded as a duplicate. Further presses take the next samples.
            for outcome, pressed, attempt in [self.waiting.pop(0)]:
                pb_outcome = self.pb.HIT if outcome == "HIT" else self.pb.MISS
                self.feedback(udp, addr, sample, outcome=pb_outcome,
                              duration_ms=args.cue_ms)
                self.stats["feedback"] += 1
                seq = sample.transaction.request_seq
                if args.trace_port:
                    self.sent[seq] = (outcome, pressed, attempt, sample.t0_us, rx)
                # perf_counter is system-wide on Windows (QPC), so the GUI's
                # key time is comparable.
                key_to_send_ms = (time.perf_counter() - pressed) * 1000
                events.put(("cue", sample.t0_us, outcome, key_to_send_ms))
                print(f"-> {outcome} attempt {attempt} for sample {sample.sample_id} "
                      f"({key_to_send_ms:.1f} ms after the key press, "
                      f"sample delay +{excess_ms:.1f} ms)")

    # Fields control_stub.Stub expects; the run never stops on its own.
    args.duration = float("inf")
    args.feedback_every = 1
    args.repair_at = 0.0
    args.e17_negative = False
    args.record = None
    pb = control_stub.load_schema(args.proto_dir)
    events.put(("status", "waiting for the controller"))
    while True:
        # A reset or link loss ends one control session; a fresh stub (new
        # session IDs) then waits for the controller's next connection.
        stub = LiveStub(pb, args)
        try:
            rc = stub.run()
        except OSError as e:
            rc = f"error: {e}"
        print(f"Control link ended ({rc}), waiting for the controller to reconnect")
        events.put(("status", f"link ended ({rc}), waiting for the controller"))
        del stub
        time.sleep(0.5)


# -- orientation --------------------------------------------------------------

class Orientation:
    """Real-time complementary filter, same model as replay_imu.orientations()."""

    def __init__(self, forward, rp):
        self.rp = rp            # replay_imu module
        self.forward = forward
        self.q = None
        self.last_t = None
        self.bias = np.zeros(3)
        self.yaw_turn = np.eye(3)
        self.calibrating_until = None
        self.calibration = []

    def recalibrate(self, now_us):
        self.calibrating_until = now_us + CALIBRATION_S * 1e6
        self.calibration = []

    def update(self, t_us, acc, gyr):
        rp = self.rp
        acc = np.asarray(acc)
        gyr = np.asarray(gyr)
        if self.q is None:
            self.q = rp.initial_quat(acc)
            self.last_t = t_us
            self.recalibrate(t_us)
        if self.calibrating_until is not None:
            self.calibration.append(gyr)
            if t_us >= self.calibrating_until:
                self.bias = np.median(np.array(self.calibration), axis=0)
                self.q = rp.initial_quat(acc)
                self.calibrating_until = None
                self.align_heading()
                print(f"Gyro bias {np.round(self.bias, 3)} rad/s")
        dt = (t_us - self.last_t) / 1e6
        if not 0.0 <= dt <= 0.1:
            dt = 0.0  # reset or stream gap: do not integrate across it
        self.last_t = t_us
        omega = gyr - self.bias
        norm = np.linalg.norm(acc)
        if norm > 0 and abs(norm - rp.GRAVITY) < rp.STILL_TOLERANCE * rp.GRAVITY:
            expected = rp.quat_to_matrix(self.q).T @ np.array([0.0, 0.0, 1.0])
            omega = omega + rp.TILT_GAIN * np.cross(acc / norm, expected)
        angle = np.linalg.norm(omega) * dt
        if angle > 0:
            axis = omega / np.linalg.norm(omega)
            self.q = rp.quat_mul(self.q, np.concatenate([[math.cos(angle / 2)],
                                                         axis * math.sin(angle / 2)]))
            self.q /= np.linalg.norm(self.q)

    def align_heading(self):
        # Turn the world about z so the racket points along +y (away from the viewer).
        r = self.rp.quat_to_matrix(self.q)
        f = r @ self.forward
        if math.hypot(f[0], f[1]) < 0.2:
            f = -(r @ np.array([0.0, 0.0, 1.0]))
        yaw = math.pi / 2 - math.atan2(f[1], f[0])
        c, s = math.cos(yaw), math.sin(yaw)
        self.yaw_turn = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])

    def matrix(self):
        return self.yaw_turn @ self.rp.quat_to_matrix(self.q)


# -- GUI ------------------------------------------------------------------------

def run_gui(args, events, cue_requests):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    import replay_imu as rp
    from plot_imu import AXIS_COLORS, BLUE, ORANGE, RED, TEXT, TEXT_2, style

    aqua = AXIS_COLORS[2]
    # Free the keys used here from matplotlib's default bindings (c = back).
    for name in ("keymap.back", "keymap.forward", "keymap.save"):
        plt.rcParams[name] = [k for k in plt.rcParams[name] if k not in ("c", "m", " ")]

    frame = rp.racket_frame(args.forward)
    body = rp.racket_body(frame)
    orientation = Orientation(frame[0], rp)
    history = collections.deque()   # (t0_us, acc, gyr)
    cues = collections.deque()      # (t0_us, outcome)
    state = {"status": "starting", "inputs": 0, "cues": 0, "last_key_ms": None,
             "flash_until": 0.0, "fates": {}}

    fig = plt.figure(figsize=(14, 7.5))
    fig.suptitle("Live IMU  |  space = HIT, m = MISS, c = recalibrate (hold still), q = quit",
                 color=TEXT, x=0.01, ha="left")
    view = fig.add_subplot(1, 2, 1, projection="3d")
    acc_ax = fig.add_subplot(2, 2, 2)
    gyr_ax = fig.add_subplot(2, 2, 4, sharex=acc_ax)

    half = 0.2
    lim = half + rp.HEAD_CENTER + rp.HEAD_HALF_LENGTH
    for setter in (view.set_xlim, view.set_ylim, view.set_zlim):
        setter(-lim, lim)
    view.set_box_aspect((1, 1, 1))
    view.set_xlabel("x (m)", color=TEXT_2)
    view.set_ylabel("y (m)", color=TEXT_2)
    view.set_zlabel("z up (m)", color=TEXT_2)
    view.tick_params(colors=TEXT_2, labelsize=7)
    view.view_init(elev=18, azim=-60)
    for a, b in rp.room_edges(half):
        view.plot(*zip(a, b), color=TEXT_2, linewidth=0.6, alpha=0.4)
    view.plot([0], [0], [0], "o", color=ORANGE, markersize=5)

    # Animated (blitted) artists: only these are redrawn per frame.
    face = Poly3DCollection([body["ring"]], facecolor=BLUE, edgecolor="none", alpha=0.12)
    view.add_collection3d(face)
    strings = [view.plot([], [], [], color=TEXT_2, linewidth=0.5)[0] for _ in body["strings"]]
    throat = [view.plot([], [], [], color=TEXT, linewidth=2)[0] for _ in body["throat"]]
    ring = view.plot([], [], [], color=BLUE, linewidth=3)[0]
    grip = view.plot([], [], [], color=TEXT, linewidth=7, solid_capstyle="round")[0]
    status = view.text2D(0.02, 0.02, "", transform=view.transAxes, color=TEXT_2)
    result = view.text2D(0.02, 0.07, "", transform=view.transAxes, color=TEXT)
    flash = view.text2D(0.5, 0.92, "", transform=view.transAxes, ha="center",
                        fontsize=28, fontweight="bold")

    acc_lines = [acc_ax.plot([], [], color=c, linewidth=0.9, label=n)[0]
                 for n, c in zip("xyz", AXIS_COLORS)]
    gyr_lines = [gyr_ax.plot([], [], color=c, linewidth=0.9, label=n)[0]
                 for n, c in zip("xyz", AXIS_COLORS)]
    acc_ylim, gyr_ylim = (-20.0, 20.0), (-8.0, 8.0)
    # One line per axis and cue kind, vertical segments separated by NaN.
    cue_lines = {(ax, kind): ax.plot([], [], color=color, linewidth=1.5)[0]
                 for ax in (acc_ax, gyr_ax) for kind, color in (("HIT", aqua), ("MISS", RED))}
    style(acc_ax, "specific force (m/s²)")
    style(gyr_ax, "angular velocity (rad/s)")
    gyr_ax.set_xlabel("time relative to the newest sample (s)", color=TEXT_2)
    acc_ax.legend(handles=acc_lines, loc="upper left", frameon=False, ncol=3)
    acc_ax.set_ylim(*acc_ylim)
    gyr_ax.set_ylim(*gyr_ylim)
    acc_ax.set_xlim(-args.window, 0.0)

    animated = [face, ring, grip, *throat, *strings, status, result, flash,
                *acc_lines, *gyr_lines, *cue_lines.values()]

    def on_key(event):
        if event.key == " ":
            cue_requests.put(("HIT", time.perf_counter()))
        elif event.key == "m":
            cue_requests.put(("MISS", time.perf_counter()))
        elif event.key == "c" and orientation.last_t is not None:
            orientation.recalibrate(orientation.last_t)

    fig.canvas.mpl_connect("key_press_event", on_key)

    def drain():
        for _ in range(MAX_SAMPLES_PER_FRAME):
            try:
                ev = events.get_nowait()
            except queue.Empty:
                return
            if ev[0] == "sample":
                _, t0_us, acc, gyr = ev
                if history and t0_us < history[-1][0]:
                    # Controller reset: its clock restarted.
                    history.clear()
                    cues.clear()
                orientation.update(t0_us, acc, gyr)
                history.append((t0_us, acc, gyr))
                state["inputs"] += 1
            elif ev[0] == "cue":
                _, t0_us, outcome, key_ms = ev
                cues.append((t0_us, outcome))
                state["cues"] += 1
                state["last_key_ms"] = key_ms
                flash.set_text(outcome)
                flash.set_color(aqua if outcome == "HIT" else RED)
                state["flash_until"] = time.monotonic() + FLASH_S
            elif ev[0] == "result":
                _, outcome, attempt, fate, detail = ev
                state["fates"][fate] = state["fates"].get(fate, 0) + 1
                summary = ", ".join(f"{k} {v}" for k, v in sorted(state["fates"].items()))
                result.set_text(f"last: {outcome} attempt {attempt} {fate} {detail}\n"
                                f"all attempts: {summary}")
                result.set_color(aqua if fate == "applied" else RED)
            elif ev[0] == "status":
                state["status"] = ev[1]

    def init():
        return animated

    def update(_frame):
        drain()
        if history:
            now_us = history[-1][0]
            while history and history[0][0] < now_us - args.window * 1e6:
                history.popleft()
            while cues and cues[0][0] < now_us - args.window * 1e6:
                cues.popleft()
            t = (np.fromiter((h[0] for h in history), float) - now_us) / 1e6
            acc = np.array([h[1] for h in history])
            gyr = np.array([h[2] for h in history])
            for k in range(3):
                acc_lines[k].set_data(t, acc[:, k])
                gyr_lines[k].set_data(t, gyr[:, k])
            for (ax, kind), line in cue_lines.items():
                ylo, yhi = acc_ylim if ax is acc_ax else gyr_ylim
                xs, ys = [], []
                for t0_us, outcome in cues:
                    if outcome == kind:
                        x = (t0_us - now_us) / 1e6
                        xs += [x, x, np.nan]
                        ys += [ylo, yhi, np.nan]
                line.set_data(xs, ys)

        if orientation.q is not None:
            r = orientation.matrix()
            ring_w = body["ring"] @ r.T
            rp.set_line(ring, ring_w)
            face.set_verts([ring_w])
            rp.set_line(grip, body["grip"] @ r.T)
            for line, segment in zip(throat, body["throat"]):
                rp.set_line(line, segment @ r.T)
            for line, segment in zip(strings, body["strings"]):
                rp.set_line(line, segment @ r.T)

        if time.monotonic() > state["flash_until"]:
            flash.set_text("")
        key = f" | key->send {state['last_key_ms']:.1f} ms" if state["last_key_ms"] else ""
        calibrating = " | calibrating, hold still" if orientation.calibrating_until else ""
        status.set_text(f"{state['status']} | samples {state['inputs']} | "
                        f"cues {state['cues']}{key}{calibrating}")
        return animated

    fig.tight_layout()
    anim = FuncAnimation(fig, update, init_func=init, interval=FRAME_MS, blit=True,
                         cache_frame_data=False)
    # Stop the timer with the window, so no frame is drawn on a closed canvas.
    fig.canvas.mpl_connect("close_event", lambda _event: anim.event_source.stop())
    plt.show()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--bind", default="0.0.0.0")
    parser.add_argument("--control-port", type=int, default=41040)
    parser.add_argument("--udp-port", type=int, default=41000)
    parser.add_argument("--proto-dir", type=Path,
                        default=Path(__file__).resolve().parent.parent / "proto")
    parser.add_argument("--window", type=float, default=5.0,
                        help="seconds of sensor data shown in the plots (default 5)")
    parser.add_argument("--forward", choices=sorted(AXES), default="-y",
                        help="sensor axis from the grip to the racket head (default -y)")
    parser.add_argument("--cue-ms", type=int, default=50,
                        help="cue duration in ms (the firmware clamps to 50 ms)")
    parser.add_argument("--trace-port", type=int, default=41030,
                        help="controller trace stream used to see each cue's fate "
                             "(0 = off, e.g. while trace_collector.py runs)")
    parser.add_argument("--retries", type=int, default=2,
                        help="new cues on fresh samples after a discarded one (default 2)")
    parser.add_argument("--fresh-ms", type=float, default=20.0,
                        help="answer only samples delayed at most this much over the "
                             "fastest of the last 10 s (default 20 ms)")
    args = parser.parse_args()

    events = mp.Queue()
    cue_requests = mp.Queue()
    net = mp.Process(target=network_process, args=(args, events, cue_requests), daemon=True)
    net.start()
    try:
        run_gui(args, events, cue_requests)
    finally:
        net.terminate()


if __name__ == "__main__":
    main()
